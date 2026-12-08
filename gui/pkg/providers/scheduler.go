package providers

import (
	"context"
	"encoding/json"
	"fmt"
	"math"
	"sync"
	"time"

	"github.com/mowglinext/mowglinext/pkg/msgs/mowgli"
	"github.com/mowglinext/mowglinext/pkg/msgs/std"
	"github.com/mowglinext/mowglinext/pkg/types"
	"github.com/sirupsen/logrus"
)

// schedule mirrors api.Schedule exactly. It is redefined here to avoid an
// import cycle (providers ← api). Keep fields in sync with api.Schedule.
type schedule struct {
	ID string `json:"id"`
	// AreaID is the STABLE map area id (MapArea.id, mowglinext#637) this schedule
	// mows; 0 means every area (a plain COMMAND_START). It is resolved to the
	// current positional index only at fire time, because the index shifts
	// whenever the area list is edited. AreaName is a display snapshot.
	AreaID     uint32     `json:"areaId"`
	AreaName   string     `json:"areaName,omitempty"`
	Time       string     `json:"time"`
	DaysOfWeek []int      `json:"daysOfWeek"`
	Enabled    bool       `json:"enabled"`
	CreatedAt  time.Time  `json:"createdAt"`
	LastRun    *time.Time `json:"lastRun,omitempty"`
	// LastSkipReason / LastSkippedAt record the most recent time a due run was
	// deliberately NOT started (soil wet), so the GUI can say why.
	LastSkipReason string     `json:"lastSkipReason,omitempty"`
	LastSkippedAt  *time.Time `json:"lastSkippedAt,omitempty"`
}

const schedulerKeyPrefix = "schedule:"

// maxAreaEnumeration bounds the get_mowing_area walk, matching the GUI's map poll.
const maxAreaEnumeration = 100

// SchedulerProvider polls the database every minute and triggers autonomous
// mowing via the high_level_control ROS2 service when a schedule fires.
// Before triggering it checks that no emergency is active and the robot is
// not already in autonomous or recording state, then asks the soil provider
// (IrriSense) whether the grass is wet.
type SchedulerProvider struct {
	rosProvider  types.IRosProvider
	dbProvider   types.IDBProvider
	soilProvider types.ISoilProvider

	mu                      sync.RWMutex
	checkMu                 sync.Mutex
	lastHighLevelState      uint8
	lastHighLevelStateName  string
	hasHighLevelStatus      bool
	lastEmergency           bool
	highLevelEmergency      bool
	coverageSessionActive   bool
	coverageSessionKnown    bool
	coverageResumeAvailable bool
	coverageResumeKnown     bool
	statusUpdates           chan struct{}
}

// NewSchedulerProvider creates and starts the scheduler background goroutine.
// soilProvider may be nil, in which case no soil gate is applied.
func NewSchedulerProvider(rosProvider types.IRosProvider, dbProvider types.IDBProvider, soilProvider types.ISoilProvider) *SchedulerProvider {
	s := &SchedulerProvider{
		rosProvider:   rosProvider,
		dbProvider:    dbProvider,
		soilProvider:  soilProvider,
		statusUpdates: make(chan struct{}, 1),
	}
	s.subscribeToStatus()
	go s.run()
	return s
}

// schedulerField requires a present, non-null value of the exact JSON type.
// Supported aliases must agree; malformed fields never default to safe zeros.
func schedulerField[T comparable](fields map[string]json.RawMessage, names ...string) (value T, known bool) {
	for _, name := range names {
		raw, present := fields[name]
		if !present {
			continue
		}
		var candidate *T
		if err := json.Unmarshal(raw, &candidate); err != nil || candidate == nil {
			return value, false
		}
		if known && value != *candidate {
			return value, false
		}
		value, known = *candidate, true
	}
	return value, known
}

// subscribeToStatus subscribes to highLevelStatus and emergency so that the
// scheduler can perform pre-flight safety checks without an extra service call.
// Malformed frames revoke knowledge without clearing a stored positive guard.
func (s *SchedulerProvider) subscribeToStatus() {
	// highLevelStatus — tracks robot operational state and its co-reported
	// emergency snapshot. Keep it separate from the hardware emergency topic so
	// an older HLS snapshot can never clear a newer hardware emergency.
	if err := s.rosProvider.Subscribe("highLevelStatus", "scheduler-hls", 0, func(msg []byte) {
		var hls mowgli.HighLevelStatus
		if err := json.Unmarshal(msg, &hls); err != nil {
			// Fallback: try to find the state field by either name variant.
			var raw map[string]json.RawMessage
			if jsonErr := json.Unmarshal(msg, &raw); jsonErr != nil {
				return
			}
			// Accept "state" or "State"
			for _, k := range []string{"state", "State"} {
				if v, ok := raw[k]; ok {
					_ = json.Unmarshal(v, &hls.State)
					break
				}
			}
			// Accept "state_name" or "StateName"
			for _, k := range []string{"state_name", "StateName"} {
				if v, ok := raw[k]; ok {
					_ = json.Unmarshal(v, &hls.StateName)
					break
				}
			}
		}
		s.mu.Lock()
		s.lastHighLevelState = hls.State
		s.lastHighLevelStateName = hls.StateName
		s.highLevelEmergency = hls.Emergency
		s.hasHighLevelStatus = true
		s.mu.Unlock()
		s.wakeStartupRetry()
	}); err != nil {
		logrus.Warnf("Scheduler: failed to subscribe to highLevelStatus: %v", err)
	}
	subscribe("highLevelStatus", "scheduler-hls", func(fields map[string]json.RawMessage) {
		state, stateKnown := schedulerField[uint8](fields, "state", "State")
		name, nameKnown := schedulerField[string](fields, "state_name", "StateName")
		emergency, emergencyKnown := schedulerField[bool](fields, "emergency", "Emergency")
		s.mu.Lock()
		s.lastEmergency = emg.ActiveEmergency
		s.mu.Unlock()
		s.wakeStartupRetry()
	}); err != nil {
		logrus.Warnf("Scheduler: failed to subscribe to emergency: %v", err)
	}

	// coverageSession identifies a live COMMAND_START session even while its
	// high-level state is IDLE (for example, a mid-session recharge hold).
	if err := s.rosProvider.Subscribe("coverageSession", "scheduler-session", 0, func(msg []byte) {
		var session mowgli.CoverageSession
		if err := json.Unmarshal(msg, &session); err != nil {
			return
		}
		s.mu.Lock()
		s.coverageSessionActive = session.SessionActive
		s.coverageSessionKnown = true
		s.mu.Unlock()
		s.wakeStartupRetry()
	}); err != nil {
		logrus.Warnf("Scheduler: failed to subscribe to coverageSession: %v", err)
	}

	// coverageResumeAvailable is latched by the behavior tree. It is the
	// session identity needed to distinguish a fresh IDLE status from a paused
	// mow that COMMAND_START would resume.
	if err := s.rosProvider.Subscribe("coverageResumeAvailable", "scheduler-resume", 0, func(msg []byte) {
		var available std.Bool
		if err := json.Unmarshal(msg, &available); err != nil {
			return
		}
		s.mu.Lock()
		s.coverageResumeAvailable = available.Data
		s.coverageResumeKnown = true
		s.mu.Unlock()
		s.wakeStartupRetry()
	}); err != nil {
		logrus.Warnf("Scheduler: failed to subscribe to coverageResumeAvailable: %v", err)
	}
}

// wakeStartupRetry rechecks the bounded startup minute when any input to
// safeToStart changes. The retained high-level status and coverage provenance
// can arrive in either order, so waking only for status could leave an on-time
// schedule blocked after its final required input becomes known.
func (s *SchedulerProvider) wakeStartupRetry() {
	select {
	case s.statusUpdates <- struct{}{}:
	default:
	}
}

// describeScheduleClock names the clock schedules are matched against. A schedule's
// HH:mm is compared with this process's local time, so a container left on UTC
// fires an 08:15 schedule at 10:15 CEST; logging it once at startup makes that
// visible without having to run `date` inside the container.
func describeScheduleClock(now time.Time) string {
	return fmt.Sprintf("evaluating schedules in time zone %s (now %s)", now.Location(), now.Format("15:04 MST"))
}

func (s *SchedulerProvider) run() {
	startedAt := time.Now()
	ticker := time.NewTicker(1 * time.Minute)
	defer ticker.Stop()

	// Do not wait a full minute after startup: schedules are evaluated for the
	// current minute immediately. safeToStart keeps this fail-closed until the
	// first high-level status is received.
	s.checkSchedulesAt(startedAt)
	for {
		select {
		case <-ticker.C:
			s.checkSchedules()
		case <-s.statusUpdates:
			s.checkStartupUpdateAt(startedAt, time.Now())
		}
	}
}

func (s *SchedulerProvider) checkSchedules() {
	s.checkSchedulesAt(time.Now())
}

// checkSchedulesAt evaluates schedules at now. Keeping the clock explicit
// makes the minute-boundary policy deterministic to test.
func (s *SchedulerProvider) checkSchedulesAt(now time.Time) {
	s.checkMu.Lock()
	defer s.checkMu.Unlock()
	s.checkSchedulesAtLocked(now)
}

// checkStartupUpdateAt retries a startup check only while it remains in the
// calendar minute in which the backend started. This lets delayed admission
// inputs unlock an on-time run without backfilling missed schedules.
func (s *SchedulerProvider) checkStartupUpdateAt(startedAt, now time.Time) {
	if startedAt.Format("2006-01-02 15:04") != now.Format("2006-01-02 15:04") {
		return
	}
	s.checkSchedulesAt(now)
}

func (s *SchedulerProvider) checkSchedulesAtLocked(now time.Time) {
	keys, err := s.dbProvider.KeysWithSuffix(schedulerKeyPrefix)
	if err != nil {
		logrus.Warnf("Scheduler: failed to list schedules: %v", err)
		return
	}

	currentDay := int(now.Weekday())
	currentTime := now.Format("15:04")

	for _, key := range keys {
		data, err := s.dbProvider.Get(key)
		if err != nil {
			logrus.Warnf("Scheduler: failed to read schedule %s: %v", key, err)
			continue
		}

		var sched schedule
		if err := json.Unmarshal(data, &sched); err != nil {
			logrus.Warnf("Scheduler: failed to parse schedule %s: %v", key, err)
			continue
		}

		if !sched.Enabled {
			continue
		}

		if !s.shouldRun(&sched, currentDay, currentTime, now) {
			continue
		}

		if !s.safeToStart() {
			logrus.Infof("Scheduler: skipping schedule %s — safety check failed (emergency or already active)", sched.ID)
			continue
		}

		if blocked, reason := s.soilBlocksStart(); blocked {
			logrus.Infof("Scheduler: skipping schedule %s — soil wet (%s)", sched.ID, reason)
			s.persistSkip(sched, reason, now)
			continue
		}

		// "All areas" (AreaID 0) is a plain COMMAND_START; a schedule bound to
		// one area goes through start_in_area instead, which mows that single
		// area and then docks.
		areaIndex := uint32(0)
		if sched.AreaID != 0 {
			index, reason := s.resolveAreaIndex(sched.AreaID)
			if reason != "" {
				logrus.Warnf("Scheduler: skipping schedule %s — %s", sched.ID, reason)
				s.persistSkip(sched, reason, now)
				continue
			}
			areaIndex = index
		}

		if sched.AreaID == 0 {
			logrus.Infof("Scheduler: triggering autonomous mowing for schedule %s (all areas)", sched.ID)
		} else {
			logrus.Infof("Scheduler: triggering autonomous mowing for schedule %s (area id %d, index %d)",
				sched.ID, sched.AreaID, areaIndex)
		}

		accepted, err := s.startMowing(sched.AreaID != 0, areaIndex)
		if err != nil {
			logrus.Errorf("Scheduler: failed to start mowing for schedule %s: %v", sched.ID, err)
			continue
		}
		// A delivered call is not an accepted one: behavior_tree_node answers
		// success=false while it refuses START (update maintenance). Nothing
		// ran, so LastRun stays untouched and the next tick may retry (#702).
		if !accepted {
			logrus.Warnf("Scheduler: behavior tree rejected START for schedule %s", sched.ID)
			continue
		}

		// Persist last-run time so double-execution within the same minute is prevented.
		// LastRun means "START was accepted", not "the mow completed".
		s.updateRunMetadata(sched.ID, func(current *schedule) {
			current.LastRun = &now
		})
	}
}

// startMowing sends the start command: start_in_area for one area, plain
// COMMAND_START (high_level_control) for all of them. It reports whether the
// behavior tree ACCEPTED the command.
func (s *SchedulerProvider) startMowing(singleArea bool, areaIndex uint32) (bool, error) {
	ctx, cancel := context.WithTimeout(context.Background(), 30*time.Second)
	defer cancel()

	if singleArea {
		var res mowgli.StartInAreaRes
		err := s.rosProvider.CallService(
			ctx,
			"/behavior_tree_node/start_in_area",
			&mowgli.StartInAreaReq{Area: uint8(areaIndex)},
			&res,
			"mowgli_interfaces/srv/StartInArea",
		)
		return res.Success, err
	}

	var res mowgli.HighLevelControlRes
	err := s.rosProvider.CallService(
		ctx,
		"/behavior_tree_node/high_level_control",
		&mowgli.HighLevelControlReq{Command: 1}, // 1 = COMMAND_START
		&res,
	)
	return res.Success, err
}

// resolveAreaIndex maps a stable area id to map_server's CURRENT positional
// index, asking the map server itself (not a cached snapshot) because the
// index shifts whenever the area list is edited. A non-empty reason means
// the run must be skipped, and says why.
func (s *SchedulerProvider) resolveAreaIndex(areaID uint32) (uint32, string) {
	ctx, cancel := context.WithTimeout(context.Background(), 10*time.Second)
	defer cancel()

	for i := uint32(0); i < maxAreaEnumeration; i++ {
		var res mowgli.GetMowingAreaRes
		err := s.rosProvider.CallService(
			ctx,
			"/map_server_node/get_mowing_area",
			&mowgli.GetMowingAreaReq{Index: i},
			&res,
			"mowgli_interfaces/srv/GetMowingArea",
		)
		if err != nil {
			return 0, fmt.Sprintf("could not look up the area (%v)", err)
		}
		if !res.Success {
			break // end of the area list
		}
		if res.Area.Id != areaID {
			continue
		}
		if res.Area.IsNavigationArea {
			return 0, "the scheduled area is a navigation area and cannot be mowed"
		}
		if i > math.MaxUint8 {
			return 0, "the scheduled area index is out of range for start_in_area"
		}
		return i, ""
	}
	return 0, "the scheduled area no longer exists"
}

// updateRunMetadata applies mutate to the schedule AS STORED NOW, never to
// the snapshot read at the top of checkSchedules: the START call in between
// can take up to 30 s, and writing the snapshot back resurrected a schedule
// deleted meanwhile and reverted an edit or a disable (#702). A record that
// is gone stays gone. mutate must only touch execution metadata.
func (s *SchedulerProvider) updateRunMetadata(id string, mutate func(current *schedule)) {
	key := schedulerKeyPrefix + id
	data, err := s.dbProvider.Get(key)
	if err != nil {
		logrus.Infof("Scheduler: schedule %s no longer exists, not recording run metadata", id)
		return
	}
	var current schedule
	if err := json.Unmarshal(data, &current); err != nil {
		logrus.Warnf("Scheduler: failed to parse schedule %s: %v", id, err)
		return
	}
	mutate(&current)
	updated, err := json.Marshal(&current)
	if err != nil {
		logrus.Warnf("Scheduler: failed to encode schedule %s: %v", id, err)
		return
	}
	if err := s.dbProvider.Set(key, updated); err != nil {
		logrus.Warnf("Scheduler: failed to persist run metadata for schedule %s: %v", id, err)
	}
}

// soilBlocksStart asks the soil provider whether the grass is wet. Fail-open:
// no provider, disabled integration, gate switched off, stale or unknown data
// all return false — only a FRESH, positive "wet" verdict skips a run.
func (s *SchedulerProvider) soilBlocksStart() (bool, string) {
	if s.soilProvider == nil {
		return false, ""
	}
	status := s.soilProvider.SoilStatus()
	if !status.BlocksScheduledMowing() {
		return false, ""
	}
	return true, status.Reason
}

// persistSkip records why a due run was not started, so the GUI can show it.
func (s *SchedulerProvider) persistSkip(sched schedule, reason string, now time.Time) {
	s.updateRunMetadata(sched.ID, func(current *schedule) {
		current.LastSkipReason = reason
		current.LastSkippedAt = &now
	})
}

// safeToStart returns true when it is safe to send COMMAND_START.
// It admits starts only from known, non-resumable idle status and coverage
// provenance. A charge hold belongs to a live session only when
// CoverageSession.session_active is true; only then would COMMAND_START be an
// operator manual-resume request.
//
// HIGH_LEVEL_STATE constants:
//
//	0 = NULL (emergency/transitional)
//	1 = IDLE
//	2 = AUTONOMOUS
//	3 = RECORDING
//	4 = MANUAL_MOWING
func (s *SchedulerProvider) safeToStart() bool {
	s.mu.RLock()
	state := s.lastHighLevelState
	stateName := s.lastHighLevelStateName
	hasHighLevelStatus := s.hasHighLevelStatus
	emergency := s.lastEmergency || s.highLevelEmergency
	sessionActive := s.coverageSessionActive
	sessionKnown := s.coverageSessionKnown
	resumeAvailable := s.coverageResumeAvailable
	resumeKnown := s.coverageResumeKnown
	s.mu.RUnlock()

	if !hasHighLevelStatus || emergency || !sessionKnown || !resumeKnown {
		return false
	}
	if state != 1 || sessionActive || resumeAvailable {
		return false
	}
	switch stateName {
	case "IDLE", "IDLE_DOCKED", "CHARGING":
		return true
	case "CRITICAL_BATTERY_CHARGING", "RAIN_WAITING":
		return false
	default:
		return false
	}
}

func (s *SchedulerProvider) shouldRun(sched *schedule, currentDay int, currentTime string, now time.Time) bool {
	if sched.Time != currentTime {
		return false
	}

	dayMatch := false
	for _, d := range sched.DaysOfWeek {
		if d == currentDay {
			dayMatch = true
			break
		}
	}
	if !dayMatch {
		return false
	}

	// Prevent double-execution within the same minute window.
	if sched.LastRun != nil && now.Sub(*sched.LastRun) < 2*time.Minute {
		return false
	}

	return true
}
