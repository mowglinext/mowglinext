# Codemap: mowgli_behavior

> BehaviorTree.CPP v4 mission executor. `behavior_tree_node` ticks `trees/main_tree.xml` at `tick_rate` Hz, owns the
> `HighLevelControl`/`HighLevelStatus` surface the GUI talks to, and runs every safety guard (emergency, sensor, boundary,
> localization), the mow / home / record / manual / stop / idle branches, docking + undocking, and the disk-persisted
> coverage-resume state (`coverage_resume.txt`, incl. `current_command`). It also ships `trees/navigate_to_pose.xml`,
> the default Nav2 `bt_navigator` tree; coverage transits select `navigate_to_pose_transit.xml` per goal.
> Index generated 2026-09-03 at f21729e9; regenerate when files are added/removed.
> Loaded on demand from `ros2/CLAUDE.md`.

`FollowStrip` begins blade-off. Mowing permission is the axle's containment in the
MOW union, recomputed before ON and before each FTC request, never a proof that a
transit succeeded: a contained, nearby first unit (gap ≤ `kSegmentTransitGapM`) is
handed to FTC directly, as before #1084. A transit is forced for a real gap or an
uncontained axle; the transit tree's coverage-only goal checker then grants arrival
on the same containment, so the two cannot ping-pong. Containment allows
`coverage_entry_tolerance_m` outside the recorded line (the planner grows the
outermost ring's field outward by op_width/2): with #1084's strict line and forced
first transit, every boundary start beside a hedge was unreachable and mowing
looped at 0 % (field 2026-11-08). Proximity alone still does not authorize cutting. `coverage_entry.hpp` consumes the existing complete
MOW geometry publication through the shared `mowing_geometry.hpp` parser. It
checks outer-union membership and every raw forbidden ring before ON and
immediately before each FTC request; selected area remains planning identity.
Missing, empty or malformed snapshots deny admission. If the pose leaves the
MOW union during readiness, the blade turns off and the original
unit is reacquired without trimming its path or advancing its cursor. Precision
support still gates the nearby first unit before navigation resumes. The added
first-entry route needs occupied-start recovery coverage as well as ordinary
entry tests; component success does not establish full-mission availability.

## Binding rules

> These rules moved here from the root [`CLAUDE.md`](../../../CLAUDE.md), which lists them by number; they bind every change to this area. Change a rule here, in this one place.

<a id="inv-9"></a>
### Invariant 9 — Emergency auto-reset on dock

**Emergency auto-reset on dock** — When emergency is active and robot is on dock (charging detected), BT auto-sends `ResetEmergency` to firmware. Firmware is sole safety authority and only clears latch if physical trigger is no longer asserted.

<a id="inv-10"></a>
### Invariant 10 — Undock via Nav2 BackUp

**Undock via Nav2 BackUp behavior** — BackUp (`undock_distance` 1.5 m, `undock_speed` 0.16 m/s — template defaults in `mowgli_robot.yaml`, injected into `behavior_tree_node` and read from the blackboard by `main_tree.xml`) via `behavior_server`, not `opennav_docking` UndockRobot (isDocked() unreliable with GPS drift near the dock). Costmaps are cleared after undock.

<a id="no-start-escape"></a>
### Start-pose escape (`EscapeStartBlocked`) gates

Do NOT let the start-pose escape (`EscapeStartBlocked`, issue #487, `mowgli_behavior/start_blocked_escape.hpp`) drift from its gates. It is a BT action node, not a hardware_bridge behaviour, precisely because it must stay OVERRIDABLE: it publishes on `/cmd_vel_nav` so collision_monitor still filters it and it rides the LOWEST twist_mux lane. Do NOT move it into the bridge (that layer only ever REDUCES motion — the dig escape of Invariant 16 lives there for the opposite reason), do NOT publish it past collision_monitor, do NOT fire it on anything but `IsCoverageStartBlocked`'s arming token, do NOT drop the verified-blade-off check or either bound, and do NOT replace the last-motion direction with a fixed one — a fixed reverse is correct mid-mow and drives DEEPER right after an undock, which is the reported case.

<a id="no-undock-robot"></a>
### No opennav_docking `UndockRobot`

Do NOT use opennav_docking UndockRobot — use Nav2 BackUp behavior (isDocked() unreliable with GPS drift)

**Also binding here** (stated in another codemap):

- [Invariant 16 — dig detection, the dig skip zone in `FollowStrip`, `DigObstructionGuard`](mowgli_hardware.md#inv-16)
- [Dig detector and dig recovery rules](mowgli_hardware.md#no-dig)
- [Dock body placement — `main_tree.xml` `BackOutOfStation`, `DockRobot` staging](mowgli_map.md#no-dock-body)

## Where to look
| Task | Start here |
|------|------------|
| Add / rename a BT node | `ros2/src/mowgli_behavior/src/register_nodes.cpp` (`registerAllNodes`) → class in the matching `include/mowgli_behavior/*_nodes.hpp` → `trees/main_tree.xml` |
| Change tree structure / a guard | `ros2/src/mowgli_behavior/trees/main_tree.xml` (Root `ReactiveSequence`: EmergencyGuard → SensorSafetyGuard → BoundaryGuard → LocalizationGuard → GPSModeSelector → Nav2ResumeGuard → MainLogic) |
| Add a subscriber / service / param to the node | `ros2/src/mowgli_behavior/src/behavior_tree_node.cpp` (`setupSubscribers` :140, `setupServiceServer` :543, `setupBehaviorTree` :807) |
| Shared state read by nodes (`ctx->…`) | `ros2/src/mowgli_behavior/include/mowgli_behavior/bt_context.hpp` (`BTContext`; thread-safety contract :77-103) |
| Blade readiness before a new coverage goal (#666) | `include/mowgli_behavior/blade_ready.hpp`, `coverage_nodes.cpp` (`sendFollowGoal`, `bladeReadyForDispatch`); pure `test_blade_ready` and tick-level `test_follow_strip_dig`; limits and physical procedure: `docs/BLADE_READY_VALIDATION.md` |
| High-level command handling (`COMMAND_*`, `~/start_in_area`) | `behavior_tree_node.cpp` :547-608 (`COMMAND_S2`→`COMMAND_START` normalisation :561) |
| Point-to-point GOTO (`~/goto_pose`, `COMMAND_GOTO` = 9) | `include/mowgli_behavior/goto_request.hpp` (`acceptGotoRequest` refusal reasons, `dropStaleGotoTargetLocked`, `GotoRestObserver`), the `~/goto_pose` handler in `behavior_tree_node.cpp`, `GotoSequence` in `trees/main_tree.xml`; contract in [`../high-level-api.md`](../high-level-api.md#point-to-point-goto); tests `test/test_goto_tree.cpp`, `test/test_goto_navigate_to_pose.cpp` |
| GOTO action (`~/goto`, goal ID / result / cancel / feedback) | `include/mowgli_behavior/goto_action.hpp` (`GotoActionServer`, `evaluateGotoMission`), `include/mowgli_behavior/goto_outcome.hpp`, `SetGotoOutcome` (`status_nodes`) before each terminal GOTO status in `trees/main_tree.xml`, `admitGoto` + `afterTick` hook in `behavior_tree_node.cpp`; contract in [`../high-level-api.md`](../high-level-api.md#goto-action-goto); tests `test/test_goto_action.cpp`, `test/test_goto_tree.cpp` |
| `HighLevelStatus` publish + 1 Hz republish with live fields | `src/status_nodes.cpp` (`PublishHighLevelStatus`), `src/status_snapshot.cpp` (`withLiveStatusFields`), `behavior_tree_node.cpp` :694-721 |
| Coverage loop (area iteration, plan, follow, resume) | `src/coverage_nodes.cpp`: `GetNextUnmowedArea` :1461+, `PlanCoverageArea` :1888+, `FollowStrip` :147-1240, `TransitToStrip` :1247+ |
| Resume cursor / restart persistence | `src/coverage_persistence.cpp` (`saveCoverageResumeState` / `loadCoverageResumeState` / `clearCoverageResumeState`, file header `mowgli_coverage_resume v3`) + `behavior_tree_node.cpp` :91-118 (auto-continue on boot) |
| Area re-index safety (mowglinext#637 phase 2) | `src/coverage_nodes.cpp` `GetNextUnmowedArea::processResponse()` id-reconciliation block + `isSkipVerified()` (anonymous namespace, gates `onStart()`/`advanceAndProbe()`'s synchronous fast-skip); `bt_context.hpp` `area_ids` / `current_area_list_generation` / `area_verified_generation`; live generation from `map_server_node`'s `~/area_list_generation` (`std_msgs/UInt64`, transient_local, bumped on every `~/add_area`). Field-confirmed 2026-09-19 this does NOT by itself protect `single_area_target` (see next row) |
| Targeted single-area run identity (mowglinext#637) | `src/coverage_nodes.cpp` `GetNextUnmowedArea::processResponse()`, the `single_area_target`/`single_area_target_id` block right after the id-reconciliation above; `bt_context.hpp` `single_area_target_id`. `single_area_target` is an INDEX (set from `~/start_in_area`'s one-shot `target_area_index`), which the per-index reconciliation does not protect — a live reorder while paused can leave it pointing at a DIFFERENT area than the one the operator selected, and the reconciliation above would happily discard the old occupant's stale state and let the wrong area dispatch. `single_area_target_id` locks in the target's stable id on the first successful probe and is checked on every later probe of that index; a mismatch ends the run (FAILURE, `coverage_all_complete` left false) instead of silently mowing the wrong area — no scan-and-relocate, by design |
| Blade on/off during coverage & transit gap guard | `src/coverage_nodes.cpp` `FollowStrip::sendCurrentSwath` :600-690 (`kSegmentTransitGap` from `mowgli_interfaces/coverage_geometry.hpp:26`), `setBladeEnabled` :1118 |
| Which swath angle / perimeter winding an area is planned with (its own override, else the robot-wide `mow_angle_deg`; winding left to `coverage_server`'s live `ring_direction` unless the area overrides it) | `include/mowgli_behavior/area_coverage_lines.hpp` (pure `ResolveCoverageLines`), used by `PlanCoverageArea::buildGoal` (angle, winding AND the start point) and by `coverage_orientation_service.hpp` for `base_angle_deg`; tests `test/test_area_coverage_lines.cpp` |
| Coverage-completion plausibility cross-check (issue #680) | `include/mowgli_behavior/mow_coverage_plausibility.hpp` (pure: `ComputeMowedFraction`, `PointInPolygon`, `kMinPlausibleMowedFraction`); `FollowStrip::checkCoveragePlausibility` (`src/coverage_nodes.cpp`, called from `advance()` when every swath is done) compares `ctx->latest_mow_progress` (subscribed `behavior_tree_node.cpp`, `/map_server_node/mow_progress`) against `ctx->current_area_polygon`/`current_area_obstacles` (populated by `PlanCoverageArea` alongside `current_strip_*`); sets `ctx->coverage_plausibility_warning`, folded into `HighLevelStatus.sub_state_name` as `"COVERAGE_INCOMPLETE"` by `status_snapshot.cpp`'s live-override projection; cleared by `EndSession` |
| Obstacle detour inside a sub-path | `include/mowgli_behavior/detour_resume.hpp` (`decideDetour`, `footprintClear`) + `FollowStrip::tryStartDetour` `src/coverage_nodes.cpp` :1133+ |
| LocalizationGuard signal (`WAITING_FOR_RTK`) | `include/mowgli_behavior/localization_health.hpp` (`LocalizationHealthMonitor`, `PersistentLatch`) + `behavior_tree_node.cpp` :285-295, :330-340, :427-474, `updateLocalizationHealthLocked` :658 |
| BoundaryGuard soft recovery | `src/navigation_nodes.cpp` `NavigateInsideBoundary` :410-760 (get_recovery_point → keepout off → clear → nav → BackUp fallback → keepout on) |
| Coverage transit that never ends / spins in place | `trees/navigate_to_pose_transit.xml` (`transit_goal_checker`, yaw ignored — docking keeps `stopped_goal_checker` via `navigate_to_pose.xml`), `FollowStrip::transitBehaviorTree` + `armTransitWatchdog` (`transitDeadlineSec`, widened to the planned route by `transitDeadlineForRouteSec` from NavigateToPose feedback, `coverage_nodes.hpp`), `test_transit_tree.cpp`, `test_coverage_transit_gap.cpp`. Field 2026-09-12 |
| LiDAR dropout while mowing (blade pause vs Root halt) | `include/mowgli_behavior/scan_pause.hpp`, `src/coverage_nodes.cpp` `FollowStrip::stepScanPause`, `trees/main_tree.xml` `SensorSafetyGuard` (`IsScanStale max_age_sec=20`) |
| Start-pose-blocked (#487) recovery + escape motion | `include/mowgli_behavior/transit_failure.hpp` (`classifyTransitFailure`), `include/mowgli_behavior/start_blocked_escape.hpp` (`EscapeDecide`, ceilings), `src/escape_nodes.cpp` (`EscapeStartBlocked`), `src/condition_nodes.cpp` `IsCoverageStartBlocked` :885 |
| Docking / undocking flow | `src/docking_nodes.cpp` (`DockRobot` → `/dock_robot`), undock = `BackUp` in `src/navigation_nodes.cpp` :800+ (`/backup`), `main_tree.xml` `UndockSequence` :487-538 |
| Heading calibration on undock / off-dock start | `src/calibration_nodes.cpp` (`RecordUndockStart`, `CalibrateHeadingFromUndock` line-fit → `/fusion_graph_node/set_pose`, `SeedYawFromMotion` drives via `/cmd_vel_teleop`) |
| Resuming an undock stopped mid-reverse (Pause / emergency / failed BackUp) | `include/mowgli_behavior/undock_resume.hpp` (`remainingUndockDistance`, pure) + `IsUndockInterrupted` / `RemainingUndockDistance` in `src/calibration_nodes.cpp`; tree branch `ResumeInterruptedUndock` — finishes the reverse, never `SeedYawFromMotion` |
| Dock-contact alignment log / dock_yaw drift check | `include/mowgli_behavior/dock_alignment.hpp` (`ComputeDockContactDelta`, `EvaluateDockYawDrift`) |
| Battery % derivation, low-battery false trips | `src/battery_filter.cpp` (`BatteryVoltageFilter`, `batteryPercentFromVoltage`), `behavior_tree_node.cpp` :204-229 |
| Rain handling (mode / debounce / dock-and-wait) | `src/condition_nodes.cpp` `IsNewRain`, `IsRainModeAtLeast`; `main_tree.xml` `RainGuard`. Dock-and-pause resume samples `IsCharging` after departure preparation; off-charger resume stops, publishes `RAIN_DOCK_FAILED`, clears the command and holds until the command guard halts it. `test/test_rain_resume.cpp` executes the production rain branch with deterministic motion/wait stubs. |
| Obstacle-stuck / sensor-fault guards | `src/condition_nodes.cpp` `IsObstacleStuck`, `WasRecentlyInCollisionStop`, `IsScanStale`, `IsCollisionStopSustained`; `behavior_tree_node.cpp` :479-538 (collision_monitor + scan liveness latches) |
| Idle Nav2 suspend (`idle_nav2_suspend`) | `src/navigation_nodes.cpp` `SetNav2Lifecycle` :170-255 (`/lifecycle_manager_navigation/manage_nodes`) |
| Transit/mowing speed → live controllers | `src/navigation_nodes.cpp` `SetNavMode` :915-970 (`FollowPath.primary_controller.max_linear_vel`, `FollowCoveragePath.speed_fast` on `/controller_server`) |
| Area recording | `src/recording_nodes.cpp` (`RecordArea`: Douglas-Peucker, `~/recording_trajectory` preview, `/map_server_node/add_area`) |
| Nav2 navigate_to_pose tree (replan-only-if-invalid) | `ros2/src/mowgli_behavior/trees/navigate_to_pose.xml` (wired by `ros2/src/mowgli_bringup/launch/navigation.launch.py` :626-629) |
| Launch wiring / which params get forwarded | `ros2/src/mowgli_bringup/launch/full_system.launch.py` :216-354 (`behavior_tree_node` Node), `sim_full_system.launch.py` :190-199 |

## Files
| File | Lines | Purpose |
|------|-------|---------|
| **`ros2/src/mowgli_behavior/`** | | |
| `CMakeLists.txt` | 612 | One executable `behavior_tree_node`; 20 `ament_add_gtest` targets (each links only the `.cpp` it needs; two get `MOWGLI_MAIN_TREE_PATH` for structural XML checks) |
| `package.xml` | 41 | Deps: ament_index_cpp, rclcpp(_action), behaviortree_cpp, tf2*, nav2_msgs, nav_msgs, geometry_msgs, sensor_msgs, std_msgs, std_srvs, action_msgs, rcl_interfaces, mowgli_interfaces |
| `config/behavior_tree.yaml` | 11 | `behavior_params` for both launch files: `tree_file`, `tick_rate`, `battery_low_pct`, `battery_critical_pct` (the two `_pct` keys are NOT declared param names — ignored) |
| `config/behavior_tree_small_garden.yaml` | 12 | Same + `dock_pose` string; not referenced by any launch file |
| `trees/main_tree.xml` | ~1.1k | The mission tree (`MowgliMain`); every `state_name` the GUI sees is emitted here |
| `trees/navigate_to_pose.xml` | 79 | Nav2 `bt_navigator` tree: ControllerSelector/GoalCheckerSelector/PlannerSelector + replan only if path invalid, RoundRobin recovery |
| **`include/mowgli_behavior/`** | | |
| `action_nodes.hpp` | 33 | Umbrella header; declares `registerAllNodes()` |
| `bt_context.hpp` | ~885 | `BTContext` shared via blackboard key `"context"`; `clearSingleAreaMode()` (a plain START clears the single-area clip unless `startClearsSingleAreaMode()` says it continues the SAME run: Pause→Play from `IDLE`, or a manual "Resume now" out of a `CHARGING` / `CRITICAL_BATTERY_CHARGING` hold); dispatch budgets `kMaxAreaAttempts=5`, `kMaxStartBlockedAttempts=3`, `kMaxGuardHaltedPasses=30`; live `coverage_scan_paused` and `coverage_plausibility_warning` status overlays |
| `condition_nodes.hpp` | 830 | 25 `BT::ConditionNode` classes + ports |
| `coverage_nodes.hpp` | ~610 | `FollowStrip`, `TransitToStrip`, `DetourAroundObstacle`, `GetNextUnmowedArea`, `PlanCoverageArea`; pure helpers `resolveResumeLocation`, `refreshSwathProgress`, `coveragePercentFromCursor`, `forwardSkipIndex`; `kMowAngleAutoDeg=-1` |
| `mow_coverage_plausibility.hpp` | ~180 | Pure, ROS-free: `ComputeMowedFraction`, `PointInPolygon`, `MowProgressGridView`, `kMinPlausibleMowedFraction=0.5`, `kMowedCellThreshold=50` (issue #680, coverage-completion cross-check) |
| `navigation_nodes.hpp` | 389 | `StopMoving`, `ClearCostmap`, `SetNav2Lifecycle`, `NavigateToPose`, `BackUp`, `SetNavMode`, `NavigateInsideBoundary` (phase enum) |
| `docking_nodes.hpp` | 147 | `DockRobot`, `UndockRobot`, `RecordResumeUndockFailure` |
| `escape_nodes.hpp` | 147 | `EscapeStartBlocked` (`kBladeStateMaxAgeSec=2`, `kMaxTickDtSec=0.5`, `kSignalHoldoffSec=1`) |
| `recording_nodes.hpp` | 203 | `RecordArea` (`kMinSampleSpacingM=0.05`, `kDefaultRecordRateHz=10`, preview 2 Hz) |
| `status_nodes.hpp` | ~195 | `PublishHighLevelStatus` (IDLE debounce 3 ticks), `WasRainingAtStart`, `ClearCommand`, `SetStopReason` (reason/detail/overwrite: fills `BTContext::stop_reason`, see `stop_reason.hpp`), `MarkGuardHalt`(reason — sets `guard_halted_reason`), `EndSession` (port `keep_incomplete`: for the unfinished endings — `FailedCoverageDock` and `HomeSequence` — it KEEPS the coverage progress, the single-area target and the resume file when any progress was recorded, sets `BTContext::resume_after_incomplete_end`, and zeroes `current_command` before saving so a restart cannot auto-start; the next plain START then continues the area that was in progress — `keepsSingleAreaOnStart` — unless the kept progress is older than `kIncompleteResumeMaxAge`, 24 h, then it starts fresh; a finished mow still wipes everything), `IncrementSkippedSwaths` |
| `utility_nodes.hpp` | 192 | `SetMowerEnabled`, `WaitForDuration`, `WaitForGpsFix`, `SaveObstacles`, `ResetEmergency` |
| `calibration_nodes.hpp` | 197 | `RecordUndockStart`, `IsUndockInterrupted`, `RemainingUndockDistance`, `CalibrateHeadingFromUndock`, `SeedYawFromMotion` |
| `undock_resume.hpp` | 55 | Pure: `remainingUndockDistance` — reverse left of an interrupted undock (≤ `undock_distance`, 0 below 0.10 m) |
| `localization_health.hpp` | 328 | Header-only `LocalizationHealthMonitor` (GNSS accuracy / fix-lost / stale latches + σ_xy divergence backstop) |
| `start_blocked_escape.hpp` | 329 | Header-only escape policy; compiled ceilings `kEscapeMaxSpeed=0.15`, `kEscapeMaxDistance=0.60`, `kEscapeMaxTimeout=15`, `SanitizeEscapeCfg` |
| `scan_pause.hpp` | 105 | Header-only blade pause across a SHORT LiDAR dropout (`ScanPauseStep`, `kScanPauseMaxAgeSec=1.0`, `kScanResumeFreshSec=0.5`): blade OFF, coverage goal kept, blade back after a continuous fresh window. Driven by `FollowStrip::stepScanPause`; the Root `IsScanStale` halt (`max_age_sec=20`) is the second stage. Field 2026-09-12 |
| `transit_failure.hpp` | 178 | `TransitFailure` enum + `classifyTransitFailure(nav2 error_code)`; `isStartPoseBlocked` |
| `cancel_goal.hpp` | ~150 | Header-only action-goal cancel helpers that never throw: `cancelGoalQuietly` (a goal the client already forgot), and for a goal SENT but not yet ANSWERED (no handle to cancel): `GoalAbandonment` + `cancelWhenAbandoned` (goal-response callback that cancels it the moment the server accepts) + `abandonGoal`; `cancelAllGoalsQuietly` frees a navigator busy with a goal nobody owns. `FollowStrip::cancelTransit` runs at the start of `advance()` so a unit never leaves its blade-off NavigateToPose transit running (field 2026-10-09: the orphan kept `bt_navigator` busy for 7 min and docking failed); tests `test_cancel_on_halt`, `FollowStripDigTest.HaltingBeforeTheTransitIsAnsweredStillCancelsIt` |
| `goto_request.hpp` | ~300 | Header-only GOTO entry logic: `acceptGotoRequest` (settled undocked rest only; reasons `invalid_pose`/`busy`/`critical_dock_failure`/`critical_charge_hold`/`battery_charge_pending`/`docked`/`heading_not_calibrated`/`localization_degraded`/`battery_unknown`/`battery_low`; on acceptance revokes fleet ownership, clears `stop_reason`, stores the map-frame target, sets command 9), `dropStaleGotoTargetLocked` (tick prelude after `refreshFleetYieldLocked`), `GotoRestObserver` (rest read from node statuses, not the published name; `gotoRunning()` for the action's pause feedback), `isValidGotoTimeout` |
| `goto_action.hpp` | ~460 | Header-only `~/goto` action server: `evaluateGotoMission` (end-of-goal order: tree outcome, cancel, command ≠ 9 → `INTERRUPTED`, `CRITICAL_BATTERY_*` takeover, `goto_deadline_sec`), `GotoActionServer` (admission via the node's `admitGoto`, `afterTick` after every tick, standstill check on `/wheel_odom` before success, `map → base_link` result pose, `shutdown`) |
| `goto_outcome.hpp` | ~55 | The outcome strings `SetGotoOutcome` records in `BTContext::goto_outcome` |
| `detour_resume.hpp` | 233 | Header-only costmap footprint test + resume-pose search (`DetourCostmap`, `decideDetour`) |
| `dock_stall.hpp` | ~110 | Header-only `DockStallDetector` (4 s of no 3 cm move / 0.10 rad turn on the fused pose): `DockRobot::onRunning` cancels the dock goal and returns FAILURE when the dock server is CONTROLLING the approach, the mower is not charging and it has stood still — the garage edge over the dock, 2026-10-06. NO retry: the tree's existing dock-failure path then publishes `NAV_TO_DOCK_FAILED`, which the GUI notifier (`blockedStates`) turns into a "blocked" push. Not the same as opennav's `use_stall_detection` (that one means a stall = DOCKED). |
| `unit_resume.hpp` | ~125 | What FollowStrip does with the REST of a unit after an abort: `DecideUnitResume` (same-unit resume, budget = consecutive resumes that drove under ~1 m) and `kUnitResumeLeapM` / `UnitResumeBudgetSpent` (a spent budget leaps 10 m ahead instead of dropping the rest of the unit, which on a hole-free area is the whole zone); `nextUndoneUnit`. Tests: `test_unit_resume.cpp`, `test_follow_strip_dig.cpp::SpentResumeBudgetLeapsPastTheStretchInsteadOfDroppingTheUnit` |
| `strip_progress.hpp` | ~220 | Header-only `advanceProgressCursor`, `findControllerRejoin`, and the end-of-pass accounting `SkippedPathTally` / `pathLengthBetween` / `describeSkippedPath` (FollowStrip logs a WARN with the poses and metres left un-mowed by obstacle detours and controller turn-fallback rejoins, because the unit counters still say "3/3 mowed"). `advanceProgressCursor`: FollowStrip's monotonic progress cursor may advance at most `kMaxProgressAdvanceM` (1.0 m) of ARC LENGTH per update — a pose-count window (400 poses) jumped onto the neighbouring serpentine swath whenever the robot skirted more than half a spacing off its line (field 2026-09-22: units booked MOWED at ~80 %, ~20 m² never driven). Drives `path_progress_idx_` (resume cursor, 95 % completion, detour stuck index). Plus `findControllerRejoin`: when FTC's turn fallback rejoins the unit past a skipped turn it republishes the rest of the unit on `/controller_server/FollowCoveragePath/global_plan`; FollowStrip subscribes to that topic (`ControllerRejoin`, only messages stamped after the goal was sent) and jumps the cursor to the EXACT matching pose ahead (position + orientation within 1e-6, ≤ 12 m of arc) — the bounded search cannot follow such a jump (at a U-turn the cursor's own pose, abeam on the other swath, stays nearest for the rest of the unit). Tests: `test_strip_progress.cpp`, `test_follow_strip_dig.cpp::ControllerRejoinMovesTheProgressCursorPastTheSkippedTurn` |
| `dig_skip.hpp` | ~245 | Header-only session dig skip zones (Invariant 16, the issue-#500 re-dig protection): `DigPoint`, `recordDigPoint`, `insideDigZone`, `nextDrivableRun` (drivable run outside every zone, by arc length), `DigSettleStep` (wait for the bridge's bounded reverse). Driven by `FollowStrip::stepDigRecovery` / `skipUnitFrontPastDigZones` |
| `dock_alignment.hpp` | 129 | Header-only along/cross-track dock delta + `EvaluateDockYawDrift` (`kDockStagingRunwayM=1.5`, σ floor 0.035 rad) |
| `coverage_persistence.hpp` | 73 | save/load/clear resume-state API |
| `battery_filter.hpp` | 108 | `BatteryVoltageFilter` (τ=2 s, min valid 10 V), `batteryPercentFromVoltage` |
| `status_snapshot.hpp` | 55 | `withLiveStatusFields(base, ctx)` |
| **`src/`** | | |
| `behavior_tree_node.cpp` | ~1.2k | `BehaviorTreeNode` (rclcpp::Node `mowgli_behavior_node`, launched as `behavior_tree_node`): subs, services, params, blackboard seeding, tick timer, Nav2 readiness poll, `main()` (MultiThreadedExecutor + `_bt_helper_node`) |
| `register_nodes.cpp` | 105 | `registerAllNodes` — the authoritative node registry (56 nodes) |
| `condition_nodes.cpp` | 917 | Condition ticks (pure reads of `BTContext`, except `PreFlightCheck`/`Nav2Active` which call services) |
| `coverage_nodes.cpp` | ~2.2k | Coverage nodes; resume cursor + fingerprint logic; START_OCCUPIED classification; detour |
| `navigation_nodes.cpp` | 976 | Motion/costmap/lifecycle nodes; `SetNavMode` speed push |
| `docking_nodes.cpp` | 272 | `DockRobot` (feedback-state logging, contact delta), `UndockRobot`, `RecordResumeUndockFailure` |
| `escape_nodes.cpp` | 230 | Bounded open-loop escape on `/cmd_vel_nav` |
| `calibration_nodes.cpp` | 433 | Undock line-fit yaw → `/fusion_graph_node/set_pose`; forward-drive yaw seed |
| `recording_nodes.cpp` | 515 | Area recording, DP simplification, save via `/map_server_node/add_area` |
| `status_nodes.cpp` | 240 | Status publish, `EndSession` (session-scoped clears :159-215), `ClearCommand` |
| `status_snapshot.cpp` | ~88 | Tree-owned vs live field split for `HighLevelStatus`; three exceptions to `sub_state_name`'s passthrough, plus `stop_reason`/`stop_detail` copied from the context, live-overridden from `BTContext`, in ascending priority: `"COVERAGE_INCOMPLETE"` from `coverage_plausibility_warning` (issue #680), `"TRANSIT"` from `transiting` (set by `FollowStrip`, `coverage_nodes.cpp`, consumed by `mowgli_leds`' `kTransit` ring pattern), and `"SCAN_PAUSED"` while stale LiDAR owns the blade-off hold — the safety state wins over a possibly one-tick-stale `TRANSIT` snapshot |
| `utility_nodes.cpp` | 267 | Blade service, waits, `SaveObstacles`, `ResetEmergency` |
| `coverage_persistence.cpp` | ~480 | Text file `coverage_resume.txt` (atomic tmp+rename): `saved_at` (wall-clock s — the age `applyRestoredCommandPolicy` discards progress by after `kIncompleteResumeMaxAge`, and the clock the kept-for-Play flag is aged from at boot; field 2026-10-25), `current_command`, `single_area_target`, `current_area`, `completed_areas`, per-`area` rows (id, pose_count, fingerprint, resume, completed swaths) |
| `battery_filter.cpp` | 85 | Rate-independent low-pass on `v_battery` |
| **`test/`** (gtest + launch tests; all registered in `CMakeLists.txt`) | | |
| `test_coverage_restart.launch.py` | | DDS-isolated process restart: real `behavior_tree_node`, fake map/planner/Nav2; crash between subpaths, reload START and targeted area, check startup log/GUI resume signal and dispatch only the next subpath |
| `test_recording_nodes.cpp` | 561 | 21 tests: DP simplification, spacing gate, area math, save/cancel paths of `RecordArea` |
| `test_obstacle_recovery.cpp` | 305 | 13 tests: `IsObstacleStuck` timing/cap/cooldown against latched collision state |
| `test_docking_boundary_exempt.cpp` | 232 | 8 tests: `IsDocking` + BoundaryGuard blade-off dock-transit exemption |
| `test_set_nav2_lifecycle.cpp` | 243 | 7 tests: `SetNav2Lifecycle` gating + fake `manage_nodes` transition |
| `test_incomplete_resume.cpp` | ~300 | `EndSession(keep_incomplete)` keeps/wipes correctly (progress, targeted area, attempt budgets reset, no START in the file, nothing to keep), the pure helpers (`hasRecordedCoverageProgress`, `keepsSingleAreaOnStart`, 24 h expiry) and structurally that only the two unfinished endings of `main_tree.xml` keep |
| `test_get_next_unmowed_area.cpp` | ~1.4k | 45 tests: nav-only areas skipped, START_OCCUPIED + guard-halted (`MarkGuardHalt`) passes exempt from the no-progress budget, targeted (`~/start_in_area`) runs stay clipped, `EndSession` boundary, mowglinext#637 phase 2 id-reconciliation + fast-skip generation gating, fleet coordination (excluded areas skipped, preferred-start rotation + wrap, yielded pass exempt, `FollowStrip` yields mid-pass) |
| `test_goto_tree.cpp` | ~1.4k | GOTO acceptance/refusal reasons, fleet-hold revoke, stale-target drop, maintenance mid-GOTO, the real `GotoSequence`/`CriticalBatteryResumeOrGotoTerminate` subtrees with stub nodes (no retry, low/critical battery, blade off before motion), tree-structure invariants (root guards exempt 9 only during the dock transit, no `BoundaryRecovery`, time-bounded) |
| `test_goto_action.cpp` | ~480 | `evaluateGotoMission` order as a pure function, and a real action client against `GotoActionServer`: refusal, settled and unsettled success, busy, cancel, interruption, critical-battery takeover, pause, deadline, one result per goal, shutdown |
| `test_goto_navigate_to_pose.cpp` | ~500 | `NavigateToPose` against a fake Nav2 server: cancel on halt before/after acceptance, late result isolation per goal, timeout |
| `test_start_occupied_retry.cpp` | 348 | 13 tests: `classifyTransitFailure`, consume-once `IsCoverageStartBlocked`, structural check of `StartPoseBlockedRetry` in `main_tree.xml` |
| `test_coverage_persistence.cpp` | ~990 | 39 tests: round-trip (incl. `area_ids`, mowglinext#637 phase 2), header/version, malformed rows, `current_command` restore, `saved_at` age-out at boot (stale progress + stale START discarded, fresh kept progress resumed with its real age, cross-hatch phase kept) |
| `test_gnss_status_authority.cpp` | 56 | 2 tests: `mowgli_interfaces::gnss_status_utils` fix-type mapping the BT relies on |
| `test_coverage_transit_gap.cpp` | 50 | Transit threshold wiring plus mandatory blade-off transit at every later sub-path boundary |
| `test_coverage_resume_location.cpp` | 350 | `resolveResumeLocation`, `resolveFirstDrive` and `resolveUnitStartOffsets` (the first unit a pass drives = the first unit not recorded mowed, `nextUndoneUnit` in `unit_resume.hpp`; the cursor's unit is trimmed only when reached) shared by `FollowStrip` and `PlanCoverageArea`'s first transit goal |
| `test_swath_progress.cpp` | 153 | 7 tests: `refreshSwathProgress` / `coveragePercentFromCursor` climb during a pass |
| `test_detour_resume.cpp` | 365 | 15 tests: `footprintClear`, `decideDetour` |
| `test_dig_skip.cpp` | ~290 | 18 tests: `dig_skip.hpp` (zones, dedup/bound of dig points, drivable runs incl. adjacent swaths / short runs / sparse legacy paths, settle wait) |
| `test_follow_strip_dig.cpp` | ~390 | 4 tick-level tests, fake `/follow_path` + `/navigate_to_pose` servers + real TF buffer: a dig while mowing cancels the goal, waits for the reverse, resumes the same unit past the hole; a later unit is cut at a recorded zone and continued past it; a unit wholly inside a zone is booked without any goal; `EndSession` forgets the dig points; per-unit resume progress (`EveryUnitIsTrimmedAtItsOwnRecordedProgress`, `ChangedPlanDiscardsAStateHoldingOnlyPerUnitProgress`) |
| `test_start_blocked_escape.cpp` | 382 | 20 tests: escape direction, stand-downs, bounds, ceilings (safety-critical) |
| `test_localization_health.cpp` | 419 | 16 tests: pivot σ inflation must NOT pause; plain-GPS fallback must; stale feed |
| `test_battery_critical_resume.cpp` | 225 | 3 tests: critical-battery tail auto-continues, only dead charger ends session |
| `test_guard_fallthrough.cpp` | 558 | 10 tests: guard handlers return FAILURE + structural `<AlwaysFailure/>` check on every blocking guard in `main_tree.xml` + `<MarkGuardHalt/>` is the first handler child in `SensorSafetyGuard` / `LocalizationGuard` / `RainGuard` (commit `a4b8a0e0`, "#760") / `BatteryGuard` (commit `becc6508`, "#765") |
| `test_high_level_status_snapshot.cpp` | ~250 | 12 tests: republished status carries live battery/progress, tree-owned state untouched, `transiting` overrides `sub_state_name` to `"TRANSIT"`, `coverage_plausibility_warning` overrides it to `"COVERAGE_INCOMPLETE"` (issue #680), and `coverage_scan_paused` overrides both with `"SCAN_PAUSED"` |
| `test_battery_filter.cpp` | 243 | 13 tests: sag immunity, rate independence, invalid reading never → 0 % |
| `test_dock_alignment.cpp` | 191 | 11 tests: along/cross decomposition, yaw-drift band |
| `test_mow_coverage_plausibility.cpp` | ~185 | 8 tests: `PointInPolygon` inside/outside/degenerate; `ComputeMowedFraction` — headland-only band falls below the floor, fully-mowed interior is plausible, obstacle holes excluded from the denominator, degenerate polygon / empty grid data both read as not-plausible |

## Runtime surface

### Nodes
| Node | Executable | Launched by | Type |
|------|-----------|-------------|------|
| `behavior_tree_node` (class default name `mowgli_behavior_node`; `test_nodes_startup.launch.py` keeps that name) | `behavior_tree_node` | `ros2/src/mowgli_bringup/launch/full_system.launch.py` :216, `sim_full_system.launch.py` :190 | plain `rclcpp::Node`, `MultiThreadedExecutor` also spins helper node `_bt_helper_node` (`behavior_tree_node.cpp` :1143-1146) |

Blackboard: `"context"` = `std::shared_ptr<BTContext>`; keys seeded at startup (`behavior_tree_node.cpp` :837-968): `dock_pose`, `undock_pose`, `undock_speed`, `undock_distance`, `idle_nav2_suspend`, `rain_delay_sec`, `rain_mode`, `rain_debounce_sec`, `battery_low_pct`, `battery_critical_pct`, `battery_full_pct`, `battery_critical_voltage`, `battery_critical_recovery_pct`, `battery_manual_resume_pct`, `mow_angle_deg`, `area_simplification_tolerance`, `area_record_rate_hz`, `bt_tick_rate`. XML consumes `{undock_speed}` `{undock_distance}` `{battery_*_pct}` `{battery_critical_voltage}` `{area_*}` `{current_area_index}`; C++ reads `rain_mode`, `rain_debounce_sec`, `mow_angle_deg`, `idle_nav2_suspend`, `bt_tick_rate`.

### Topics
| Topic | Type | Dir | QoS | Other end / where |
|-------|------|-----|-----|-------------------|
| `/hardware_bridge/status` | `mowgli_interfaces/msg/Status` | sub | 10 | `hardware_bridge_node` `~/status`; `ctx->latest_status` + `last_status_time` (:144) |
| `/hardware_bridge/emergency` | `mowgli_interfaces/msg/Emergency` | sub | 10 | `IsEmergency` treats >2 s silence as emergency (`condition_nodes.cpp` :41-46) |
| `/hardware_bridge/power` | `mowgli_interfaces/msg/Power` | sub | 10 | battery filter → `battery_percent`; `charger_enabled` = `IsCharging` (:204) |
| `/cmd_vel` | `geometry_msgs/msg/TwistStamped` | sub | 10 | twist_mux merged output; last-motion sign for #487 escape (:171) |
| `/map_server_node/replan_needed`, `/boundary_violation`, `/lethal_boundary_violation` | `std_msgs/msg/Bool` | sub | 1 / 10 / 10 | `map_server_node` (:232-269) |
| `/map_server_node/mow_progress` | `nav_msgs/msg/OccupancyGrid` | sub | 1, transient_local | `map_server_node`; `ctx->latest_mow_progress` for `FollowStrip::checkCoveragePlausibility` (issue #680) — no other consumer in this node |
| `/hardware_bridge/dig_event` | `mowgli_interfaces/msg/DigEvent` | sub | depth 10, **VOLATILE** (publisher is transient_local — a replayed dig from a previous session must not become a skip zone) | `hardware_bridge_node` → `session_dig_points` / `dig_event_count` for `FollowStrip` (`dig_skip.hpp`) |
| `/odometry/filtered_map` | `nav_msgs/msg/Odometry` | sub | 5 | `fusion_graph_node`; σ_xy backstop only (:330) |
| `/gps/absolute_pose` | `mowgli_interfaces/msg/AbsolutePose` | sub | 10 | `navsat_to_absolute_pose_node`; `gps_x/y`, undock sample buffer, legacy fix fallback (:345) |
| `/gps/status` | `mowgli_interfaces/msg/GnssStatus` | sub | 10 | GPS bridge container (`sensors/gps/start_gps.sh` :547); authoritative `gps_fix_type` / `gps_is_fixed` (2 s debounce) + LocalizationGuard feed (:427) |
| `/collision_monitor_state` | `nav2_msgs/msg/CollisionMonitorState` | sub | 10 | Nav2 collision_monitor; STOP entry/exit stamps, stale-gap 3 s (:479) |
| `/scan_collision` | `sensor_msgs/msg/LaserScan` | sub | SensorDataQoS | liveness stamp only, for `IsScanStale` (:531) |
| `/global_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | sub | transient_local reliable(1) | `FollowStrip` detour clearance (`coverage_nodes.cpp` :397) |
| `~/high_level_status` → `/behavior_tree_node/high_level_status` | `mowgli_interfaces/msg/HighLevelStatus` | pub | 10 | `PublishHighLevelStatus` on transitions + 1 Hz republish with live fields (:694-721); GUI `gui/pkg/providers/ros.go` :30 |
| `~/coverage_resume_available` | `std_msgs/msg/Bool` | pub | transient_local(1) | GUI "Resume vs Start fresh" (`ros.go` :63) (:642); false once kept progress has aged out, since Start then mows fresh |
| `~/recording_trajectory` | `nav_msgs/msg/Path` | pub | transient_local(1) | `RecordArea` preview (`recording_nodes.cpp` :81); GUI `ros.go` :59 |
| `/coverage/full_plan` | `nav_msgs/msg/Path` | pub | transient_local(1) | `PlanCoverageArea` full-precision plan for non-GUI consumers (`coverage_nodes.cpp`) |
| `/coverage/plan_preview` | `mowgli_interfaces/msg/CoveragePlanPreview` | pub | transient_local(1) | `PlanCoverageArea` simplified display-only GUI preview (`coverage_nodes.cpp`) |
| `/controller_server/FollowCoveragePath/global_plan` | `nav_msgs/msg/Path` | pub | transient_local(1) | `FollowStrip` (`coverage_nodes.cpp` :390) |
| `/fusion_graph_node/set_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | pub | transient_local(1) reliable | `fusion_graph_node` `~/set_pose`; `CalibrateHeadingFromUndock` (:202), `SeedYawFromMotion` (:315) |
| `/cmd_vel_teleop` | `geometry_msgs/msg/TwistStamped` | pub | 10 | `SeedYawFromMotion` forward drive (`calibration_nodes.cpp` :305) |
| `/cmd_vel_emergency` | `geometry_msgs/msg/TwistStamped` | pub | 10 | `StopMoving` zero stream (`navigation_nodes.cpp` :101) |
| `/cmd_vel_nav` | `geometry_msgs/msg/TwistStamped` | pub | 10 | `EscapeStartBlocked` (`escape_nodes.cpp` :160) — lowest twist_mux lane, through collision_monitor |

### Services & actions
Served (`behavior_tree_node.cpp`, with blade control in `blade_control_service.hpp`): `~/blade_control` (`mowgli_interfaces/srv/BladeControl`, map-menu policy acceptance/forwarding/message), `~/high_level_control` (`mowgli_interfaces/srv/HighLevelControl`), `~/start_in_area` (`mowgli_interfaces/srv/StartInArea`), `~/goto_pose` (`mowgli_interfaces/srv/GotoPose`, see `goto_request.hpp`), the `~/goto` action (`mowgli_interfaces/action/Goto`, `goto_action.hpp`), `~/clear_coverage_resume` (`std_srvs/srv/Trigger`, applied at the top of `tickTree` :1805), `~/set_fleet_assignment` (`mowgli_interfaces/srv/SetFleetAssignment`, deferred to the tick thread the same way; fills `BTContext::fleet_excluded_areas` / `fleet_preferred_start`, docs/MULTI_ROBOT.md). Also publishes `~/coverage_session` (`mowgli_interfaces/msg/CoverageSession`, 1 Hz) for the fleet coordinator. GUI callers: `gui/pkg/api/mowglinext.go` :564/:594/:691, `gui/pkg/providers/scheduler.go` :166, `homekit.go` :44, `mqtt.go` :118.

Clients (node → file:line):
| Target | Type | Used by |
|--------|------|---------|
| `/hardware_bridge/mower_control` | `mowgli_interfaces/srv/MowerControl` | `SetMowerEnabled` (`utility_nodes.cpp` :63), `FollowStrip::setBladeEnabled` (`coverage_nodes.cpp` :1122) |
| `/hardware_bridge/emergency_stop` | `mowgli_interfaces/srv/EmergencyStop` | `ResetEmergency` (`utility_nodes.cpp` :243) |
| `/map_server_node/get_mowing_area` | `mowgli_interfaces/srv/GetMowingArea` | `PreFlightCheck` (`condition_nodes.cpp` :508), `GetNextUnmowedArea` (:1468), `PlanCoverageArea` (:1903) |
| `/map_server_node/add_area` | `mowgli_interfaces/srv/AddMowingArea` | `RecordArea` (`recording_nodes.cpp` :441) |
| `/map_server_node/get_recovery_point` | `mowgli_interfaces/srv/GetRecoveryPoint` | `NavigateInsideBoundary` (`navigation_nodes.cpp` :415) |
| `/global_costmap/clear_entirely_global_costmap`, `/local_costmap/clear_entirely_local_costmap` | `nav2_msgs/srv/ClearEntireCostmap` | `ClearCostmap` (:143-148), `NavigateInsideBoundary` (:420) |
| `/global_costmap/keepout_filter/toggle_filter` | `std_srvs/SetBool` | `NavigateInsideBoundary` — disable before clear/plan, re-enable on every exit |
| `/controller_server` `set_parameters` | rcl_interfaces | `SetNavMode` (:922-965): `FollowPath.primary_controller.max_linear_vel`, `FollowCoveragePath.speed_fast` |
| `/lifecycle_manager_navigation/is_active` | `std_srvs/srv/Trigger` | `Nav2Active` (`condition_nodes.cpp` :605) |
| `/lifecycle_manager_navigation/manage_nodes` | `nav2_msgs/srv/ManageLifecycleNodes` | `SetNav2Lifecycle` (:226) |
| `/obstacle_tracker/save_obstacles` | `std_srvs/srv/Trigger` | `SaveObstacles` (`utility_nodes.cpp` :216) — no server exists in the repo; node skips with SUCCESS |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | readiness poll (:758), `NavigateToPose` (:266), `NavigateInsideBoundary` (:430), `FollowStrip` transit (:383), `TransitToStrip` (:1268), `DetourAroundObstacle` (:1398) |
| `/follow_path` | `nav2_msgs/action/FollowPath` | `FollowStrip` (:379) with `controller_id="FollowCoveragePath"`, `goal_checker_id="coverage_goal_checker"` (:581-582) |
| `/backup` | `nav2_msgs/action/BackUp` | `BackUp` (:815) |
| `/dock_robot` / `/undock_robot` | `nav2_msgs/action/DockRobot` / `UndockRobot` | `DockRobot` (`docking_nodes.cpp` :65), `UndockRobot` (:185) + readiness poll (:759) |
| `/plan_coverage` | `mowgli_interfaces/action/PlanCoverage` | `PlanCoverageArea` (`coverage_nodes.cpp` :1914); server `mowgli_coverage` `coverage_server.cpp` :110 |

### Registered BT nodes (source of truth: `src/register_nodes.cpp`)
| Group / file | Nodes |
|--------------|-------|
| Conditions — `condition_nodes.{hpp,cpp}` | `IsEmergency`, `IsCharging`, `IsBatteryLow`(threshold, voltage_threshold), `IsRainDetected`, `NeedsDocking`(threshold %), `IsBatteryAbove`, `IsChargeCurrentBelow`, `IsManualResumeRequested`(min_battery_pct — consumes `ctx->manual_resume_requested`, the Play-while-charging token; refuses + clears it below the floor or after `kManualResumeMaxAgeSec`), `IsCommand`(command), `IsGPSFixed`, `IsCoverageComplete`, `ReplanNeeded`†, `IsBoundaryViolation`, `IsLocalizationDegraded`, `IsLethalBoundaryViolation`, `IsDocking`, `IsNewRain`, `IsRainModeAtLeast`(mode), `IsResumeUndockAllowed`(max_attempts), `IsChargingProgressing`, `PreFlightCheck`(min_battery, min_gps_fix_type, tf_timeout_sec), `Nav2Active`(timeout_sec), `IsObstacleStuck`(min_duration_sec, max_count, cooldown_sec), `WasRecentlyInCollisionStop`(max_age_sec), `IsScanStale`(max_age_sec), `IsCollisionStopSustained`(min_duration_sec, max_state_age_sec), `IsCoverageStartBlocked` |
| Utility — `utility_nodes.{hpp,cpp}` | `SetMowerEnabled`(enabled), `WaitForDuration`(duration_sec), `WaitForGpsFix`(timeout_sec, min_fix_type), `SaveObstacles`, `ResetEmergency` |
| Navigation — `navigation_nodes.{hpp,cpp}` | `StopMoving`(duration_sec), `ClearCostmap`, `SetNav2Lifecycle`(command PAUSE/RESUME), `NavigateToPose`(goal "x;y;yaw", timeout_sec — used by `GotoSequence`, reads `BTContext::goto_target_pose` when `goal` is unset), `BackUp`(backup_dist, backup_speed), `SetNavMode`(mode precise/degraded), `NavigateInsideBoundary` |
| Escape — `escape_nodes.{hpp,cpp}` | `EscapeStartBlocked` |
| Status — `status_nodes.{hpp,cpp}` | `PublishHighLevelStatus`(state, state_name), `WasRainingAtStart`, `ClearCommand`, `MarkGuardHalt`(reason), `EndSession`, `IncrementSkippedSwaths`† |
| Calibration — `calibration_nodes.{hpp,cpp}` | `RecordUndockStart`, `IsUndockInterrupted`, `RemainingUndockDistance`(undock_distance → remaining), `CalibrateHeadingFromUndock`(min_displacement_m), `SeedYawFromMotion`(distance_m, speed_ms, timeout_sec, min_displacement_m) |
| Docking — `docking_nodes.{hpp,cpp}` | `DockRobot`(dock_id, dock_type), `UndockRobot`†(dock_type), `RecordResumeUndockFailure` |
| Coverage — `coverage_nodes.{hpp,cpp}` | `GetNextUnmowedArea`(max_areas → out `area_index`), `FollowStrip`(max_detours_per_segment, detour_footprint_radius_m), `TransitToStrip`(timeout_sec, ≤ 0 = `transitDeadlineSec(gap)` widened to the planned route; a non-START_OCCUPIED failure is recorded in `BTContext::transit_to_strip_failed_at` so FollowStrip skips — not repeats — that first transit), `DetourAroundObstacle`†(forward_m, lateral_m), `PlanCoverageArea`(area_index) |
| Recording — `recording_nodes.{hpp,cpp}` | `RecordArea`(simplification_tolerance, min_vertices, min_area, record_rate_hz, is_exclusion_zone) |

† registered but not referenced by `trees/main_tree.xml`.

`state_name` values emitted by `main_tree.xml` (37): AREA_UNREACHABLE, BOUNDARY_EMERGENCY_STOP, BOUNDARY_RECOVERY, CALIBRATING_HEADING, CHARGER_FAILED, CHARGING, COVERAGE_FAILED_DOCKING, CRITICAL_BATTERY_CHARGING, CRITICAL_BATTERY_DOCKING, CRITICAL_BATTERY_NAV_FAILED, DIG_OBSTRUCTION, DYNAMIC_OBSTACLE_CLEARED, EMERGENCY, IDLE, IDLE_DOCKED, LOW_BATTERY_DOCKING, MANUAL_CHARGING, MANUAL_MOWING, MOWING, MOWING_COMPLETE, NAV_TO_DOCK_FAILED, OBSTACLE_BACKOFF, PLANNING, PREFLIGHT_CHECK, RAIN_DETECTED_DOCKING, RAIN_TIMEOUT, RAIN_WAITING, RECORDING, RECORDING_COMPLETE, RESUMING_AFTER_RAIN, RESUMING_UNDOCKING, RETURNING_HOME, START_POSE_BLOCKED, TRANSIT, UNDOCK_FAILED, UNDOCKING, WAITING_FOR_RTK. (`DIG_OBSTRUCTION` is described in `docs/claude/high-level-api.md`; `MANUAL_CHARGING` — see the `ManualChargeGuard` note below.)

### Parameters
All declared in `behavior_tree_node.cpp` with `declare_parameter`, read ONCE at startup (no set-parameter callback; restart the node to apply). Defaults per CLAUDE.md Invariant 15 live in `ros2/src/mowgli_bringup/config/mowgli_robot.yaml` and are forwarded by `full_system.launch.py` :216-354 — the C++ defaults below are fallbacks only.
| Param | C++ default (line) | Template line | Consumer |
|-------|--------------------|---------------|----------|
| `tick_rate` | 10.0 (:894) | :93 | tick timer :985; `bt_tick_rate` blackboard |
| `tree_file` | "" → `share/mowgli_behavior/trees/main_tree.xml` (:813) | — | `setupBehaviorTree` |
| `coverage_resume_path` | `/ros2_ws/maps/coverage_resume.txt` (:92) | — | `coverage_persistence.cpp`; "" disables |
| `undock_speed` / `undock_distance` | 0.15 / 1.0 (:853-855) | :433 / :432 | `{undock_speed}` `{undock_distance}` in XML BackUps (Invariant 10) |
| `transit_speed` / `mowing_speed` | 0.2 / 0.2 (:873-874) | :310 / :309 | `SetNavMode` → controller params |
| `idle_nav2_suspend` | false (:864) | :170 | `SetNav2Lifecycle` |
| `rain_mode` / `rain_debounce_sec` / `rain_delay_minutes` | 2 / 0.0 / 30 (:877-891) | :508-510 | `IsNewRain`, `IsRainModeAtLeast` (`rain_delay_sec` blackboard key has no consumer). Injected from the merged robot config by `full_system.launch.py:335-337` (commit `e77ed83f`, "#758", 2026-09-24) — no longer compiled-default-only |
| `battery_full_voltage` / `battery_empty_voltage` | 28.0 / 24.0 (:906-908) | :288-289 | `batteryPercentFromVoltage` |
| `battery_low_percent` / `battery_critical_percent` / `battery_full_percent` / `battery_critical_voltage` / `battery_critical_recovery_percent` | 20 / 10 / 95 / 0 / 30 (:913-925) | :290-294 | XML `{battery_low_pct}` `{battery_critical_pct}` `{battery_full_pct}` `{battery_critical_voltage}`; `battery_critical_recovery_pct` is seeded but unused by XML (CriticalBatteryDock resumes at `{battery_full_pct}`, `main_tree.xml` :394) |
| `battery_manual_resume_percent` | 30.0, clamped to `battery_low_percent + 5` if not above it | :296 | XML `{battery_manual_resume_pct}` → `IsManualResumeRequested` in BOTH charge wait loops (`ChargeOrAbort`, `CriticalChargeOrAbort`); the token is set by the `~/high_level_control` handler on a `COMMAND_START` while `last_high_level_status.state_name` is a charge-hold state (`isChargeHoldState`) |
| `battery_charge_tail_current_a` | 0.08 | :394 | XML `{battery_charge_tail_current_a}` → `IsChargeCurrentBelow`, ANDed with `IsBatteryAbove` in BOTH charge wait loops' AUTO exit (issue #759 follow-up — `battery_full_percent` alone reads "full" off raw pack voltage, which stays elevated for the whole CC/CV charge, not just a transient, while the charger is actively pushing current in; mirrors the firmware's own `CHARGE_END_LIMIT_CURRENT`, `board_defaults.h`). Does not gate the manual-resume override (`IsManualResumeRequested`) |
| `loc_gnss_acc_pause_m` / `loc_gnss_acc_resume_m` / `loc_gnss_stale_s` / `loc_sigma_pause_persist_s` / `loc_sigma_resume_persist_s` / `loc_sigma_pause_m` / `loc_sigma_resume_m` / `loc_sigma_backstop_persist_s` | 0.30 / 0.15 / 5 / 3 / 2 / 5 / 2 / 10 (:286-294) | :148-163 | `LocalizationHealthMonitor` → `IsLocalizationDegraded` |
| `start_blocked_escape_enabled` / `_speed` / `_distance` / `_timeout_s` / `_min_signal_speed` / `_signal_max_age_s` | false / 0.10 / 0.40 / 6 / 0.03 / 90 (:309-316), clamped by `SanitizeEscapeCfg` | :546-558 | `EscapeStartBlocked`, `/cmd_vel` tracker; motion is opt-in after the 2026-09-09 field failure |
| `mow_angle_deg` | -1 = AUTO (:947) | :338 | `PlanCoverageArea::buildGoal` → `PlanCoverage.mow_angle_deg` |
| `area_simplification_tolerance` / `area_record_rate_hz` | 0.05 / 10 (:958-961) | :115 / :129 | `RecordArea` ports via XML |
| `goto_timeout_sec` | 300 (:1581; 0 = no limit; invalid → 300 + ERROR) | :240 | blackboard → `NavigateToPose` `timeout_sec` in `GotoSequence` |
| `goto_deadline_sec` | 1800 (:1606; 0 = no limit; invalid → 1800 + ERROR) | :244 | `GotoActionServer`: a `~/goto` goal still active this long after acceptance ends `DEADLINE` (root-guard pauses included) |
| `bt_debug_logging` | false (:973) | :164 | `BT::StdCoutLogger` |
| `dock_pose` / `undock_pose` / `chassis_width` / `chassis_length` | (:841-842, :899-900) | — | declared; no consumer in this package |

### TF frames
Publishes none. `ctx->tf_buffer` (`behavior_tree_node.cpp` :82) is used to look up `map → base_footprint` (`PreFlightCheck` `condition_nodes.cpp` :492, coverage/detour pose queries). Never `base_link` (Invariant 2).

## Build, test, run
- Build only this package (inside the dev container): `cd ros2 && make build-pkg PKG=mowgli_behavior` (`ros2/Makefile` :64 → `scripts/build.sh`), or `colcon build --packages-select mowgli_behavior`.
- Unit tests: `cd ros2 && PACKAGES="mowgli_behavior" ./scripts/test.sh`, or `colcon test --packages-select mowgli_behavior && colcon test-result --verbose`. All 19 gtest targets are pure/in-process (some spin a fake service) — no hardware, no Gazebo. `test_guard_fallthrough` and `test_start_occupied_retry` read the real `trees/main_tree.xml` via `MOWGLI_MAIN_TREE_PATH`.
- Integration: `ros2/src/mowgli_bringup/test/test_nodes_startup.launch.py` (`add_launch_test`, `mowgli_bringup/CMakeLists.txt` :46) launches `behavior_tree_node` as `mowgli_behavior_node` and probes `/mowgli_behavior_node/high_level_status` + `/mowgli_behavior_node/high_level_control`.
- E2E (sim): `cd ros2 && make e2e-test` → `ros2/src/e2e_test.py` calls `/behavior_tree_node/high_level_control` (:215) and watches `/behavior_tree_node/high_level_status` (:173). `docker/docker-compose.simulation.yaml` :77-78 bind-mounts `trees/` and `config/` so XML edits need no rebuild.
- CI: `.github/workflows/ros2-ci.yml` "Build workspace" / "Run tests" steps (:335-350) run the whole workspace `colcon build` + `colcon test --return-code-on-test-failure`. Format: `cd ros2 && make format` (clang-format 18 pinned in CI; uncrustify disabled in `CMakeLists.txt` :112).
- Run live: `ros2 service call /behavior_tree_node/high_level_control mowgli_interfaces/srv/HighLevelControl "{command: 1}"`; watch `ros2 topic echo /behavior_tree_node/high_level_status`; set `bt_debug_logging: true` in the installed `mowgli_robot.yaml` for per-transition BT logs.

## Change coupling — "if you change X, also update Y"
- New/renamed BT node → `src/register_nodes.cpp` AND `trees/main_tree.xml`; add a gtest target in `CMakeLists.txt` (link only the `.cpp` files the test needs — see existing targets).
- New blocking guard in `main_tree.xml` → must end with `<AlwaysFailure/>`; `test/test_guard_fallthrough.cpp` structurally asserts this. A guard whose halt PAUSES a mow (rather than ending the session) must also tick `<MarkGuardHalt reason="…"/>` as the FIRST child of its handler (the `ReactiveFallback` halts the handler the moment the fault clears, so a marker behind `StopMoving`/`WaitForDuration` misses short pauses), or its pauses exhaust the five `GetNextUnmowedArea` dispatch attempts and the mow "completes" at 0 swaths (`SensorSafetyGuard` / `LocalizationGuard` / `RainGuard` (`reason="rain"`, :769) / `BatteryGuard` (`reason="battery"`, :849) do; `test_guard_fallthrough` pins all four, position included). Touching `StartPoseBlockedRetry` → `test/test_start_occupied_retry.cpp`.
- **`ManualChargeGuard`** (inside `StripGuards`, mid-mow, commits `c8da653c`/`fb2b18cb`/`3762f1f4` 2026-09-04–09-24) pauses an in-progress mow when the robot is detected charging (e.g. it drifted onto/near the dock during coverage) — publishes `state_name="MANUAL_CHARGING"`, debounces the charger bit 3.0 s, waits up to 24 h for the operator to physically undock it (no auto-undock), and treats the run as finished on timeout. See `docs/claude/high-level-api.md` for the operator-facing description.
- New `state_name` in `main_tree.xml` → GUI maps `gui/web/src/components/dashboard/constants.ts` (`MOWER_STATES`), `gui/web/src/components/utils.tsx`, `gui/web/src/components/BTStateGraph.tsx` (+ `BTStateGraph.test.tsx`), and `wiki/Behavior-Trees.md`.
- New `HighLevelControl` command → `ros2/src/mowgli_interfaces/srv/HighLevelControl.srv`, the handler in `behavior_tree_node.cpp` :547, an `IsCommand` branch in `main_tree.xml`, the guard whitelists (`SensorSafetyGuard` :86-89, `BoundaryGuard` :155-182, `LocalizationGuard` :262-270), GUI bindings (see `docs/claude/commands.md` codegen), and `docs/claude/high-level-api.md`.
- New `HighLevelStatus` field → `status_snapshot.cpp` (`withLiveStatusFields`) or it will be frozen by the 1 Hz republish; `test/test_high_level_status_snapshot.cpp`; firmware `HL_MODE_*` mirror if `state` values change (see `docs/claude/high-level-api.md`).
- New node parameter → declare in `behavior_tree_node.cpp`, add the default to the TEMPLATE `ros2/src/mowgli_bringup/config/mowgli_robot.yaml` (never the sparse installed file, Invariant 15), forward it in `full_system.launch.py` :216-354 (otherwise the node silently runs its C++ default), and — if operator-facing — `gui/web/src/components/settings/paramCatalog.ts`.
- `kSegmentTransitGap` is single-sourced from `ros2/src/mowgli_interfaces/include/mowgli_interfaces/coverage_geometry.hpp` :26 (`kSegmentTransitGapM = 0.6`) and guards a distant first/legacy unit. Every later planner-produced sub-path transits blade-off regardless of positional gap because its boundary represents a heading or obstacle discontinuity; `test/test_coverage_transit_gap.cpp` pins both rules.
- Per-unit progress (`BTContext::area_unit_progress`, area → unit → local pose): `area_resume_pose_index` is ONE scalar for the unit last dispatched, so a unit abandoned at 99 % lost its progress the moment a later unit was dispatched and restarted from pose 0 (field 2026-10-14: 4× on one unit, ~25 min). `FollowStrip::noteUnitProgress` records the furthest progress wherever the cursor is persisted; `resolveUnitStartOffsets` is the ONE start rule (per unit: the further of the cursor's offset and the unit's own `resumeOffsetForUnit` progress — the cursor can sit behind the progress, since `sendFollowGoal` resets it to the trim offset); `onStart` trims every unit with it and `resolveFirstDrive` (PlanCoverageArea's first transit goal) reads the same entry, so the transit always lands where the first follow goal starts. `markCurrentUnitMowed` erases the unit's entry. Progress alone counts as persisted state for the plan-fingerprint guard (a stale plan discards it). Persisted as `unit_progress <area> <unit> <offset>` rows (unknown tag to older loaders, no `kHeader` bump); wiped with the cursor (`EndSession`, `~/clear_coverage_resume`, plan-fingerprint mismatch, area-id change).
- BoundaryGuard handlers (`LethalBoundaryHandler`, `SoftBoundaryHandler`) tick `<MarkGuardHalt reason="boundary"/>` FIRST (pinned by `test_guard_fallthrough.cpp::BothBoundaryHandlersMarkTheirHalt`): a boundary stop interrupts a pass, it must not be billed to the area's no-progress budget (2026-10-26: five recoveries in four minutes retired two areas at 0 swaths).
- `BTContext::resume_preferred_start` (set by the HighLevelControl START that resumes an unfinished session, to `current_area` when it has a resume cursor) makes `GetNextUnmowedArea` scan from that area first and wrap to the lower indices, reusing the fleet-rotation wrap (`fleet_wrap_pending_`). Kept until that area is completed/retired; cleared by a finished `EndSession`.
- `coverage_resume.txt` layout → bump `kHeader` in `coverage_persistence.cpp` :34 (unknown header = start fresh) and `test/test_coverage_persistence.cpp`.
- mowglinext#637 phase 2: every per-INDEX map on `BTContext` (`completed_areas`, `attempted_areas`, `area_completed_swaths`, `area_resume_pose_index`, `cross_hatch`, …) is reconciled against `ctx->area_ids` (last-observed `MapArea.id`) on every `GetNextUnmowedArea` probe, `coverage_nodes.cpp` `processResponse()` — the GUI's area edit/delete flow rebuilds the whole area list (`map_server` `on_add_area`), which can re-index a live area mid-session, not only across a restart. A new per-index map added to `BTContext` needs its own `.erase(current_area_idx_)` in that reconciliation block or it silently survives a re-index.
- `FollowStrip` goal ids `FollowCoveragePath` / `coverage_goal_checker` (`coverage_nodes.cpp` :581-582) must match `controller_server` plugin names in `ros2/src/mowgli_bringup/config/nav2_params_base.yaml`; `SetNavMode` param names (`FollowPath.primary_controller.max_linear_vel`, `FollowCoveragePath.speed_fast`) must match the RPP/FTC plugin params there.
- `navigate_to_pose.xml` `GoalCheckerSelector` default `stopped_goal_checker` and the selector topics must match `controller_server` `goal_checker_plugins` in `nav2_params_base.yaml`; the path is injected by `navigation.launch.py` :626.
- Topic names consumed here are hard-coded absolute: `map_server_node` `~/boundary_violation` etc. (`map_server_node.cpp` :363-367), `hardware_bridge` `~/status|emergency|power|mower_control|emergency_stop` (`hardware_bridge_node.cpp` :704-818), `fusion_graph_node` `~/set_pose` (`fusion_graph_node_setup_comms.cpp` :196). Renaming a node name on either side breaks the guard silently (see the `/map_server/…` regression note at `behavior_tree_node.cpp` :242-246).
- `EscapeStartBlocked` ceilings (`start_blocked_escape.hpp` :99-105) and `dig_*` in `hardware_bridge` are independent safety envelopes — CLAUDE.md Invariant 16 / What NOT to Do.

## Station without charge

`docking_nodes.cpp::RobotIsAtDockStation` (pure test `dock_alignment.hpp::IsFacingStationInNoPivotZone`, dock pose from the latched `/map_server_node/docking_pose`, zone from `dock_no_pivot_distance_m` / `dock_body_half_width_m` / `dock_body_front_m`): nose toward the station, too close to pivot. The transit planner refuses such a start, so `DockRobot` skips the staging leg there and `main_tree.xml`'s `BackOutOfStation` reverses as an undock, while the forward `SeedYawFromMotion` that would push into the head stands down. A production-tree fixture must register `IsAtDockStation`.

## Pitfalls
- The Root is a `ReactiveSequence`: every guard handler MUST terminate with `<AlwaysFailure/>` or a `SUCCESS` wait lets MainLogic run one tick per cycle (livelock #459/#445; `main_tree.xml` :282-299). `test_guard_fallthrough` enforces it.
- `IsEmergency` returns SUCCESS when `/hardware_bridge/emergency` is >2 s stale (`condition_nodes.cpp` :41-46) — a dead bridge looks like an emergency, by design.
- `SensorSafetyGuard`/`IsCollisionStopSustained` must stay freshness-gated (`max_state_age_sec`): collision_monitor only publishes while `cmd_vel_nav` flows, so a halted tree leaves `collision_action_type` as a stale STOP latch (`bt_context.hpp` :453-460).
- LocalizationGuard keys on `/gps/status` quality, NOT fused covariance; `loc_sigma_pause_m` must stay above fusion_graph's pivot inflation (~2.35 m) or mowing livelocks at 0 % (`behavior_tree_node.cpp` :271-295; `localization_health.hpp`).
- Coverage-tracking maps on `BTContext` are deliberately NOT under `context_mutex`; they rely on the default MutuallyExclusive callback group serialising tick/service/timer callbacks (`bt_context.hpp` :77-103). Do not add locking back, and do not move callbacks to a Reentrant group without re-deriving this. `~/clear_coverage_resume` is deferred to `tickTree` for the same reason (:612-638).
- `FollowStrip::sendCurrentSwath` forces the blade OFF before any transit >`kSegmentTransitGap` and before every later sub-path transition (`coverage_nodes.cpp` :614-640) — structural blade safety.
- `EscapeStartBlocked` only moves behind `IsCoverageStartBlocked`'s arming token (≤30 s old, `bt_context.hpp` :212-228), with blade verified off from a fresh `/hardware_bridge/status`; the `/cmd_vel` tracker ignores samples during `last_motion_suppress_until` so the escape never becomes "the last motion".
- Persisted `current_command` auto-continues mowing on boot ONLY when it was `COMMAND_START` AND `hasCoverageResumeState` finds a cursor, completed area, or non-empty completed-subpath set. Empty completion sets and plan/orientation metadata alone stay IDLE; an explicitly latched critical-charge STOP remains a stop hold. The same predicate drives GUI resume availability. Area identity and plan-fingerprint checks still run before coverage dispatch. `EndSession` clears progress (retaining phase-only metadata when needed); a low-battery dock keeps it.
- `COMMAND_S2` (4) is normalised to `COMMAND_START` in the service handler (:561); there is no separate "next area" branch. A plain `COMMAND_START` clears single-area mode (:579-582); `~/start_in_area` sets `current_command` itself.
- `config/behavior_tree.yaml` `battery_low_pct` / `battery_critical_pct` are not declared parameter names; the real ones are `battery_low_percent` / `battery_critical_percent` forwarded from `mowgli_robot.yaml`. `sim_full_system.launch.py` :190-200 forwards ONLY `behavior_tree.yaml` + `use_sim_time`, so the sim BT runs the C++ fallbacks for every `mowgli_robot.yaml`-sourced knob.
- `BTContext::dock_x/dock_y/dock_yaw` have no writer in this package; `DockRobot::log_contact_delta` (`docking_nodes.cpp` :28) logs against (0,0,0) and `CalibrateHeadingFromUndock::warn_if_dock_yaw_stale` early-returns on `dock_yaw == 0.0` (`calibration_nodes.cpp` :248).
- `SaveObstacles` targets `/obstacle_tracker/save_obstacles`, which nothing in the repo serves — it always logs "service unavailable, skipping" and returns SUCCESS (`utility_nodes.cpp` :219-224).
- Undock is `BackUp` via `/backup`, not `UndockRobot` (Invariant 10); `undock_distance` must exceed `CalibrateHeadingFromUndock` `min_displacement_m` (`main_tree.xml` :534 passes 0.5; the C++ port default is 0.20) or the yaw refinement is skipped — and if the charger is STILL on at that point the node returns FAILURE and the whole undock sequence retries (`calibration_nodes.cpp` :124-152).
- `PreFlightCheck` requires only `min_gps_fix_type=2` on the dock; RTK-Fixed is enforced after undock by `WaitForGpsFix(min_fix_type=4)` (`main_tree.xml` :489-528). Do not raise the dock gate (chicken-and-egg under the canopy).
- `GetNextUnmowedArea` skips `is_navigation_area` areas (`coverage_nodes.cpp`) and retires an area after `kMaxAreaAttempts=5` no-progress dispatches — progress = one more unit fully mowed, or the furthest poses inside unfinished units grown by ≥ 0.5 % of the plan (`area_progress.hpp`, `test_area_progress.cpp`) — (+`kMaxStartBlockedAttempts=3` exempted START_OCCUPIED passes, +`kMaxGuardHaltedPasses=30` exempted guard-interrupted/fleet-yield passes flagged by `MarkGuardHalt`). A retired incomplete area is tracked separately and routes to coverage failure, never `MOWING_COMPLETE`. A one-second scan blip pauses the blade inside `FollowStrip`; Root `IsScanStale` waits >20 s, so the shared cap allows at least ten minutes of blind intervals before normal retirement resumes.
- `BoundaryGuard`/`LocalizationGuard` whitelist commands 7/3/5/6/2 and the blade-off dock transit (`IsCommand 1` or `IsCommand 9`, + `IsDocking`); dropping 5/6 from the whitelist silently loses every finished recording (`main_tree.xml` :146-154).
- `GUI` state maps: `WAITING_FOR_RTK` is emitted but present in none of `constants.ts` / `utils.tsx` / `BTStateGraph.tsx`; `SKIP_STRIP` is listed there but never emitted.

## Generated & vendored — do not hand-edit
- Nothing generated inside `ros2/src/mowgli_behavior/`. Message/service/action types come from `ros2/src/mowgli_interfaces` (`HighLevelStatus.msg`, `HighLevelControl.srv`, `StartInArea.srv`, `PlanCoverage.action`, …); after editing those, regenerate GUI bindings per `docs/claude/commands.md`.
- BehaviorTree.CPP v4 and Nav2 (`nav2_msgs`, `bt_navigator` stock nodes used by `navigate_to_pose.xml`) are system packages, not vendored here.
- **DIG_OBSTRUCTION exit:** `HomeSequence` needs NO dig-keepout clean-up (the `DiscardNearbyDigKeepouts` node and its map_server service were removed): a dig never stamps the keepout mask, so HOME can always plan. `test/test_dig_obstruction_recovery.cpp` (structural) pins that the tag is gone, that COMMAND_HOME bypasses `DigObstructionGuard`, and that the hold publishes state 1.
- **Dig skip zones (issue #500 protection, Invariant 16):** `include/mowgli_behavior/dig_skip.hpp` (pure: `recordDigPoint`, `insideDigZone`, `nextDrivableRun`, `DigSettleStep`). `behavior_tree_node.cpp` subscribes to `/hardware_bridge/dig_event` (**VOLATILE**) → `BTContext::session_dig_points` + `dig_event_count` (under `context_mutex`; points cleared by `EndSession`, the counter is a monotonic edge detector); `dig_skip_radius_m` is injected by `full_system.launch.py` (`robot_config_util.dig_skip_radius`). `FollowStrip` (`coverage_nodes.cpp`): `stepDigRecovery` (a dig while a goal of ours is active → cancel it, blade off, wait for the bridge's reverse to settle, `DecideUnitResume`, `trimUnitAt` past the zone, blade-off transit), `skipUnitFrontPastDigZones` (called by `sendCurrentSwath` and `onStart`), goal truncation in `sendFollowGoal` (`truncated_at_`: reaching the cut is NOT the end of the unit), `unit_exhausted_by_dig_` (nothing drivable left → unit booked). Tests: `test/test_dig_skip.cpp` (pure), `test/test_follow_strip_dig.cpp` (tick-level, fake `/follow_path` + `/navigate_to_pose` servers). Never move this into a costmap — a keepout under the robot refuses every plan from its own pose.

## Precision support during coverage

`PrecisionCoverageSupport` joins original `/gps/fix` and `/gps/status` through
`mowgli_localization::NavSatStatusAssociation` before comparing the immutable
raw fix with `/fusion_graph/gnss_update`. Its 50 ms association window is not a
commit deadline: completed pairs and graph reports are retained separately.
Coverage requires fresh stable PRECISE quality, a matching committed fix of the
same quality, and a published TF support epoch that is already available in
the TF buffer. By default PRECISE means RTK Fixed only. With
`precision_lidar_map_mode` (`lidar_enabled AND use_lidar_map_anchor`, injected
by `full_system.launch.py`) RTK Float, or any fix reporting <= 0.5 m horizontal
accuracy (`NormalizedQuality >= kLidarMapMinQuality` 0.7), also counts as
PRECISE, because the LiDAR map anchor can hold the pose — operator decision
2026-11-09 (field bag 113449Z: strict Fixed-only paused coverage 13 times in
23 min on 2-5 s Float episodes, each costing 5-10 s and a blade restart).
GPS-only robots (no LiDAR, or no map anchor) keep the strict RTK-Fixed
requirement. Fix age uses both the original observation stamp and the first
raw fix delivery in the monotonic clock. Report repetition, duplicates and
graph revision changes do not renew either age. A status below the mode's
PRECISE floor immediately revokes the coverage prerequisite even when the
position sequence has not changed; no usable fix at all pauses coverage in
both modes.

FollowStrip applies this prerequisite only to coverage ownership and dispatch.
It stops the blade and continuously sends emergency-lane zeros, abandons a
pending or active FollowCoveragePath goal, and waits for its terminal result
before resuming the persisted cursor. A blade-off transit retains its existing
coarse localization policy. These observations establish provenance, not a
true-position error bound.
