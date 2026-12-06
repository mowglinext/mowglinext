# Codemap: mowgli_map

> `mowgli_map` is the map-side authority of the ROS2 stack: `map_server_node` owns the recorded
> area polygons (+ per-area obstacle keepouts), persists them to `areas.dat` with a WGS84 datum
> stamp, rasterises them into the Nav2 keepout mask, keeps the "actually mowed" `mow_progress`
> overlay, hosts the dock pose gates, and turns operator/tracker/dig-detector input into
> permanent or pending keepouts. `obstacle_tracker_node` clusters the global costmap into
> tracked obstacles the operator can promote. Index generated 2026-09-03 at f21729e9;
> regenerate when files are added/removed. Loaded on demand from `ros2/CLAUDE.md`.

Garden extents include dock geometry and preserve resolution within `max_grid_cells`.
Map edits publish an empty keepout mask until the settled raster is ready; the latched
`~/planning_grid_error` reports allocation refusal. See [Garden global costmap](../../GARDEN_GLOBAL_COSTMAP.md).

## Binding rules

> These rules moved here from the root [`CLAUDE.md`](../../../CLAUDE.md), which lists them by number; they bind every change to this area. Change a rule here, in this one place.

<a id="inv-14"></a>
### Invariant 14 — grid_map → OccupancyGrid convention

**Coverage grid_map → OccupancyGrid convention** — easy to get wrong. `grid_map::GridMap::getSize()(0)` = cells along X, `getSize()(1)` = cells along Y. grid_map iterates with `r=0 → X_max` (decreasing) and `c=0 → Y_max` (decreasing). `nav_msgs/OccupancyGrid` has `width = X_cells`, `height = Y_cells`, row-major with `data[y_row * width + x_col]`, where `col=0 ↔ origin.x` (X_min) and `row=0 ↔ origin.y` (Y_min). To convert a grid_map cell `(r, c)` to an OccupancyGrid index: `og_col = nx - 1 - r`, `og_row = ny - 1 - c`, `flat_idx = og_row * nx + og_col`. ALWAYS set `mask.info.width = nx` and `mask.info.height = ny` — swapping produces a 90°-rotated mask, which silently marks valid interior polygon cells as lethal and breaks Smac planning with "Start occupied" errors. The reference implementation is the `og_cell` lambda in `MapServerNode::publish_keepout_mask()` (`mowgli_map/src/costmap_filters.cpp`); `test_map_replace.cpp` pins the same mapping.

<a id="no-dock-body"></a>
### Dock body placement and dock/undock exemptions

Do NOT put the dock body back on the lawn behind the dock pose. The robot docks nose-first, so the station is on the +x side of `dock_pose`: `rebuild_dock_polygons` spans `-dock_body_rear_m` to `length - rear` (`robot_config_util.dock_body_extents`, derived from the chassis). Until 2026-11 it spanned `[-0.80, 0]`, which protected open grass and left the real station free to transit and coverage (operator report 2026-11-03, a plan drawn straight under the station). It is one ring with three consumers: the keepout mask (lethal + body band), the transit planner and `coverage_server` (`dock_body` in `/map_server_node/transit_geometry`). Do NOT add it to `get_mowing_area`'s `obstacles`: the GUI's map save writes those back to `areas.dat` and the fleet map push hands them to other robots. **It must never block a dock or an undock**: BackUp and docking_server read only the LOCAL costmap; the planner lets a start in the zone leave; and for the one start it must refuse (facing the head, too close to pivot, e.g. a contact without charge, #515) `DockRobot` sends `navigate_to_staging_pose=false` and `main_tree.xml`'s `BackOutOfStation` reverses (`RobotIsAtDockStation`, `dock_no_pivot_distance_m` ≥ the planner's limit, derived in `robot_config_util`). Other fleet members' stations (`peer_dock` rings, `/fleet/peer_docks`) obey the same rule through `peer_dock_rings.hpp`: overlapping our dock or corridor = ignored, margin reaching the corridor = object only. Do NOT make them stricter than that.

<a id="no-sim-polygon"></a>
### No sim test polygon in `map_server.yaml`

Do NOT reintroduce the hardcoded sim test polygon into `ros2/src/mowgli_map/config/map_server.yaml`. A non-empty default makes a fresh real-robot install try to mow a phantom polygon at the GPS datum the moment `COMMAND_START` fires. The sim injects its polygon via `sim_full_system.launch.py` parameter override.

<a id="no-corridor"></a>
### LiDAR-ignore corridors: the two rules

LiDAR-ignore corridors (operator-drawn lines, `mowgli_map` `LidarIgnoreCorridorEntry`, filter stage 3 of `costmap_scan_filter_node`) are the ONE map primitive that can make `collision_monitor` blind. Which of TWO rules applies to a beam endpoint is decided ONLY by the true recorded-area polygon (`/mowgli/recorded_area_polygons`, `RecordedAreaPolygonArray.msg`, republished by `map_server_node` on every area-list change and consumed by `costmap_scan_filter_node::point_in_any_area`) — **never** by which side of the drawn LINE it falls on, so a sloppily-drawn line can never blind a beam that is genuinely still inside a recorded area:

- **Inside** a recorded (working or navigation) area: dropped when within `width_m` of the line (`point_within_corridor`) — `width_m` honoured IN FULL, not halved.
- **Outside** every recorded area: dropped whenever it falls alongside the line's own span (`point_projects_onto_corridor`, perpendicular-foot test, `t ∈ [0,1]`) — at ANY perpendicular distance, no width limit at all, because nothing out there is ever reachable by the robot, so a distance bound would protect nothing.

Both rules drop the beam on BOTH `/scan_costmap` and `/scan_collision`. That is a deliberate operator choice for boundary-side hedges/grasses (see `wiki/LiDAR-Ignore-Lines.md`) — do NOT extend it to anything automatic (no auto-generated corridors, no default lines), do NOT drop either fail-safe (a stale `/odometry/filtered_map` pose, or an empty/not-yet-received recorded-area list, both mean nothing gets suppressed rather than a guess), do NOT remove the server-side `width_m` clamp (0.05-1.2 m — it still bounds the AREA-side rule; the far-side rule has no width knob to clamp), do NOT let `~/clear_map` clear corridors (the GUI's map save is `clear_map` + `add_area` per area, which then wipes every line on each save; they have their own `~/clear_lidar_ignore_corridors`), do NOT re-halve `width_m` back into a symmetric band, and do NOT give the far-side rule a distance/width limit of its own — both would reopen the exact "the operator has to mentally guess a number for the side that was never load-bearing" problem this two-rule split exists to remove. The corridor list AND the recorded-area-polygon broadcast are both map-frame metres anchored to the datum, so `migrate_areas_datum` must re-project both like an area polygon (it does — see the two `publish_lidar_ignore_corridors`/`publish_recorded_area_polygons` call sites in `area_manager.cpp`). `point_in_any_area` uses each area's OUTER ring only (obstacle holes are not subtracted) — a known, accepted simplification.

**Also binding here** (stated in another codemap):

- [Invariant 16 — dig proposals are inert until the operator accepts them](mowgli_hardware.md#inv-16)
- [Dig detector and dig recovery rules](mowgli_hardware.md#no-dig)

## Where to look

Transit geometry snapshots and dock/obstacle rings are published by
`costmap_filters.cpp::publish_transit_geometry` after the complete keepout mask.
`area_manager.cpp` invalidates snapshots while recorded geometry is edited.
Each ring goes through `ring_repair.hpp::repair_ring` first: its consumers
(`MowingGeometry::parse` in the BT entry check, the entry goal checker, FTC) reject the
WHOLE snapshot on one invalid ring, so a few-cm recording zigzag (a self-crossing loop
with perimeter <= 0.5 m) is removed before publishing; a larger crossing is published
as recorded with an ERROR (field 2026-11-09: one zigzag made every transit spin until
its bound). Only the published snapshot is repaired, never `areas.dat`.
| Task | Start here |
|------|------------|
| Add / rename a `map_server_node` publisher, subscriber, service or parameter | `ros2/src/mowgli_map/src/map_server_node.cpp` constructor `MapServerNode::MapServerNode` (L51-493); members in `include/mowgli_map/map_server_node.hpp` (L515-889) |
| Change how `areas.dat` is written / read (keys, obstacle identity lines) | `ros2/src/mowgli_map/src/area_manager.cpp` `save_areas_to_file` (L1381) / `load_areas_from_file` (L1460); mirror in `install/scripts/migrate_openmower.py` `write_areas_dat` (L286) |
| Datum stamp / datum-change migration (issue #216) | `area_manager.cpp` `migrate_areas_datum` (L1581), constants `kDatumUnsetEpsilonDeg`/`kDatumMatchEpsilonDeg` (L55-60); math in `ros2/src/mowgli_interfaces/include/mowgli_interfaces/wgs84_projection.hpp` `ReprojectEnu` (L57) |
| `~/add_area` behaviour (validation, id minting, atomic auto-save — **no grid work in the callback**) | `area_manager.cpp` `on_add_area`; the LAWN/NO_GO stamping is LAZY (`classification_dirty_` → `ensure_classification_current_locked`, run by the two readers of the layer: `publish_keepout_mask` and `on_save_map`) |
| Cost of a grid rebuild / polygon rasterisation (one ray cast per grid LINE, edge-driven distance bands — bit-identical to the per-cell definition) | `include/mowgli_map/polygon_raster.hpp` (pure); callers `costmap_filters.cpp` `publish_keepout_mask`, `area_manager.cpp` `apply_area_classifications_locked`; pinned by `test/test_map_replace.cpp` |
| Keepout-mask rebuild timing after a map edit (one rebuild after a `clear_map`/`add_area` burst, `kMapEditSettle` 1.5 s) | `map_server_node.hpp` `kMapEditSettle` / `mask_rebuild_not_before_`, `area_manager.cpp` `defer_mask_rebuild`, `map_server_node.cpp` `on_publish_timer` |
| Transactional LiDAR corridor replacement (MAP-01/MAP-02) | `lidar_corridor_manager.cpp::on_replace_lidar_ignore_corridors` validates the full 2D list and stages IDs; `commit_corridors` writes one full areas.dat candidate before swapping live corridors. `areas_state_mutex_` precedes `map_mutex_`, serializes all persisted-state writers and publication; pre-Rename failures preserve old state, post-Rename directory-sync/publication failures report committed-but-unconfirmed outcomes. Existing save callers retain best-effort directory sync. `test/test_corridor_transaction.cpp` covers faults, concurrency, reload and high IDs. |
| `areas.dat` durability (temp file + fsync + rename) | `area_manager.cpp` `save_areas_to_file` / `commit_file_atomically` |
| `~/get_mowing_area` payload (static obstacles + tracker polygons + `obstacle_info`) | `area_manager.cpp` `on_get_mowing_area` (L565); msg `ros2/src/mowgli_interfaces/msg/MapArea.msg`, `MapObstacleInfo.msg` |
| Per-area mow angle / perimeter winding (opt-in overrides of the robot-wide `mow_angle_deg` / `mow_direction`) | `include/mowgli_map/area_coverage_lines.hpp` (pure: `CheckCoverageLines`, `FoldMowAngleDeg`, `StartPointNearPolygon`; a negative angle = AUTO; also the operator's START POINT `has_start_point` / `start_x` / `start_y` — a map-frame point the planner snaps onto the outermost ring; refused by `~/set_area_coverage_lines` when not inside / within 3 m of the area, dropped on add_area / load; persisted as optional `area_N_start_x/_y` at mm precision; **re-projected with the polygon in `migrate_areas_datum`** — a start point is geometry anchored by the datum, Invariant 4); `AreaEntry::coverage_lines`; `area_manager.cpp` `on_set_area_coverage_lines` (`~/set_area_coverage_lines`, by stable id, saves at once, bumps the generation), `on_add_area` / `on_get_mowing_area` carry them, `save_areas_to_file` / `load_areas_from_file` persist them as OPTIONAL `area_N_mow_angle_deg` / `area_N_ring_direction` keys (key present = flag set; an untouched map writes nothing new); tests `test/test_area_coverage_lines.cpp` + `AreaCoverageLinesTest` in `test_map_server.cpp` |
| Stable per-area id (mowglinext#637) — NOT the positional index `GetMowingArea`/`StartInArea` still use | `MapArea.msg`'s `id` field; `AreaEntry::id` + `next_area_id_` (`map_server_node.hpp`); minted/preserved in `on_add_area` (round-trips a caller-supplied non-zero id — the GUI's edit/delete rebuild flow relies on this to keep an untouched area's identity across an edit to a different one — else mints fresh via `next_area_id_++`), echoed in `on_get_mowing_area`, persisted as `area_<i>_id`/`next_area_id` in `save_areas_to_file`/`load_areas_from_file`. A pre-#637 `areas.dat` gets ids minted on first load (recovered as `max(loaded ids)+1`, same shape `obstacle_tracker_node`'s `next_id_` recovery uses) and is immediately re-saved. Also bumps and publishes `~/area_list_generation` (`std_msgs/UInt64`, transient_local) on every `~/add_area` — phase 2's `GetNextUnmowedArea` uses it (`mowgli_behavior.md`) to tell whether the area list has been rebuilt since it last verified a given index, independent of its own probe cadence. Phase 2 (`mowgli_behavior` coverage-resume) now consumes the id too — see `mowgli_behavior.md`. Phase 3 (GUI, `mowingAreaIndexById` in `gui/web/src/utils/mapAreaIndex.ts`) also consumes it — see `gui_frontend.md`. All three phases of #637 are now in |
| Dock pose set gates (charging / RTK σ / yaw convergence / GPS averaging / yaw_source) — and WHICH request kind needs which gate | `include/mowgli_map/dock_set_gates.hpp` `ResolveDockSetGates` + `include/mowgli_map/dock_antenna_capture.hpp` (`DockBaseFromAntenna`, `ClassifyPendingAntenna`) (pure, `test_dock_set_gates`); `on_capture_dock_antenna`; `area_manager.cpp` `on_set_docking_point`; write-back via `mowgli_interfaces/robot_yaml_scalar.hpp` `UpdateDockPose` (L122) |
| Dock body / corridor polygons (lethal body, carved corridor) | `map_server_node.cpp` `rebuild_dock_polygons` (L495); classification in `area_manager.cpp` `apply_area_classifications` (L1758-1797); mask carve `src/costmap_filters.cpp` L334-364 |
| Keepout mask rasterisation, outside-slack band, obstacle margin, Invariant-14 index mapping | `ros2/src/mowgli_map/src/costmap_filters.cpp` `publish_keepout_mask` (L46-385); `kOutsideSlackMaskCost` (L44) |
| Transit boundary clearance / dock exemption (`boundary_inner_margin_m`, `dock_inner_margin_exempt_radius_m`) | `costmap_filters.cpp` `near_dock` + `inner_penalty` (in `publish_keepout_mask`, right after the outer polygon loop); soft mid-cost (`kSoftPenaltyMaskCost`), never lethal |
| `lethal_outside_areas` vs legacy `keepout_nav_margin` policy | `costmap_filters.cpp` L97-98; defaults `config/map_server.yaml` L76-112 |
| Promote a tracker observation / free-form polygon to a permanent keepout | `area_manager.cpp` `on_promote_obstacle` (L1014); `src/progress_tracker.cpp` `apply_promoted_obstacle` (L272) |
| Wheel-slip dig → INERT proposal; accept (= apply + persist) / discard | `area_manager.cpp` `on_dig_event`, `add_obstacle_proposal`, `accept_pending_obstacle`, `discard_pending_obstacle`, `on_discard_obstacle`; listed by `on_get_mowing_area` under `proposed_obstacles` |
| Obstacle de-duplication rule (centroid ε = 0.10 m) | `include/mowgli_map/internal_helpers.hpp` `kObstacleDedupEpsilonM` (L41), `has_duplicate_obstacle` (L78) |
| Dig proposal geometry (wheel ruts, not chassis) + bounds | `internal_helpers.hpp` `dig_proposal_radius`, `dig_proposal_polygon`, `kMinDigProposalRadiusM`, `kMaxDigSlipGrowthM`, `kFallbackDigProposalRadiusM`; accept guard `area_manager.cpp` `robot_inside_accepted_band` / `accept_clearance_m` |
| Mow-progress stamping (blade-verified swept disc) | `map_server_node.cpp` `on_odom` (L624-717), `stamp_mow_progress` (L881); gate `include/mowgli_map/mow_progress.hpp` `GetMowProgressInhibitReason` (L32) |
| `~/mow_progress` publish throttle / cache | `map_server_node.cpp` `on_publish_timer` (L842), `rebuild_mow_progress_cache` (L947) |
| Boundary violation (soft debounce vs lethal) | `progress_tracker.cpp` `check_boundary_violation` (L63); pure classifier `include/mowgli_map/boundary_classifier.hpp` `ClassifyBoundary` (L45) |
| `~/get_recovery_point` pose computation | `progress_tracker.cpp` `on_get_recovery_point` (L155) |
| Map grid geometry / resize to fit areas | `area_manager.cpp` `init_map` (L178), `resize_map_to_areas` (L202, 5 m margin L227) |
| Binary map save/load (`map_file_path`, off by default) | `area_manager.cpp` `on_save_map` (L263), `on_load_map` (L330) |
| CellType enum / layer names | `include/mowgli_map/map_types.hpp` `CellType` (L27-41), `layers::` (L69-72) |
| Obstacle tracker clustering, association, promotion | `ros2/src/mowgli_map/src/obstacle_tracker_node.cpp` `process_costmap` (L258), `associate_clusters` (L1126, `association_dist` 0.5 m L1129), `promote_persistent` (L1313) |
| Obstacle tracker keepout re-detection suppression | `obstacle_tracker_node.cpp` `on_keepout_mask` (L471), `centroid_in_keepout_lethal` (L478) |
| Obstacle tracker boundary fetch / inset | `obstacle_tracker_node.cpp` `fetch_boundary` (L738-836) |
| `obstacles.yaml` persistence | `obstacle_tracker_node.cpp` `save_to_file` (L1364), `load_from_file` (L1403) |
| Tune tracker thresholds | `ros2/src/mowgli_map/config/obstacle_tracker.yaml` |
| Which launch injects which map_server param | `ros2/src/mowgli_bringup/launch/full_system.launch.py` L366-436; sim `sim_full_system.launch.py` L204-235 |

## Files
| File | Lines | Purpose |
|------|-------|---------|
| **`ros2/src/mowgli_map/`** | | |
| `CMakeLists.txt` | ~290 | Two static libs (`mowgli_map_lib`, `mowgli_obstacle_tracker_lib`), two executables, six gtest targets |
| `package.xml` | 41 | ament_cmake deps (grid_map_*, nav2_msgs, map_msgs, tf2, Boost) |
| **`include/mowgli_map/`** | | |
| `map_server_node.hpp` | 893 | `MapServerNode` class: `AreaEntry`/`ObstacleEntry`, all members, test-only accessors (L96-239) |
| `map_types.hpp` | 84 | `CellType` enum, `cell_type_name`, `layers::OCCUPANCY/CLASSIFICATION`, defaults |
| `mow_progress.hpp` | 86 | Header-only `MowProgressInhibitReason`, `GetMowProgressInhibitReason`, `SweepStepCount` |
| `boundary_classifier.hpp` | 71 | Header-only `ClassifyBoundary` (soft debounce + undebounced lethal) |
| `polygon_raster.hpp` | ~260 | Package-private, ROS-free rasterisation: `for_each_cell_inside<Scalar>` (line fill), `for_each_cell_near_edges` (edge-driven distance), `covering_range`, `polygon_window` |
| `internal_helpers.hpp` | 153 | Package-private: dedup ε, dig size constants, `polygon_centroid`, `closest_edge_point`, `point_to_polygon_distance` |
| `obstacle_tracker_node.hpp` | 277 | `ObstacleTrackerNode` class + `TrackedObstacle` struct; friend `ObstacleTrackerAlgorithmTest` |
| **`src/`** | | |
| `map_server_node.cpp` | 992 | Constructor (params, pubs, subs, services), dock polygons, `/map`/status/odom/costmap/tracker callbacks, publish timer, mow-progress stamping |
| `area_manager.cpp` | ~1.8k | Area params, map init/resize, save/load map + areas, `add_area`, `get_mowing_area`, `set_docking_point`, promote/dig/discard, datum migration, `apply_area_classifications` |
| `costmap_filters.cpp` | 387 | `publish_keepout_mask` + one-shot `CostmapFilterInfo` |
| `progress_tracker.cpp` | 324 | `point_in_polygon`, `check_boundary_violation`, `on_get_recovery_point`, `apply_promoted_obstacle` |
| `main.cpp` | 32 | `map_server_node` executable |
| `obstacle_tracker_node.cpp` | ~1.55k | Costmap flood-fill clustering, DBSCAN (map path), hulls, association, merge, promotion, YAML persistence |
| `obstacle_tracker_main.cpp` | 26 | `obstacle_tracker_node` executable |
| **`config/`** | | |
| `map_server.yaml` | 176 | `map_server_node` defaults loaded by both launchers (`map_params`); heavily commented tuning history |
| `obstacle_tracker.yaml` | 18 | Garden-tuned tracker thresholds (`persistence_threshold: 10.0`, `persistence_file: /ros2_ws/maps/obstacles.yaml`) |
| `map_server_small_garden.yaml` | 17 | Alt config: 9×7 m single area (not referenced by any launch file) |
| `map_server_obstacle_test.yaml` | 18 | Alt config: 6×6 m area with two obstacles, `areas_file_path: ""` (not referenced by any launch file) |
| **`test/`** | | |
| `test_map_server.cpp` | ~1.4k | Layers/geometry, area types, promote idempotence, dig proposals, keepout mask policy, transit boundary clearance (soft mid-cost, never lethal) + dock exemption, obstacle margin, datum migration, areas.dat identity round-trip |
| `test_map_replace.cpp` | ~520 | GUI map replace: fast keepout mask bit-identical to the per-cell definition (two scenes), line fill == `grid_map::PolygonIterator`, `add_area` + rebuild budgets on a 1687×1516-cell garden, one mask publish after a burst of edits, atomic `areas.dat` |
| `test_mow_progress.cpp` | 107 | Inhibit gate, sweep step count, full sweep stamping, reset semantics, cache invalidation |
| `test_boundary_classifier.cpp` | 140 | Pure `ClassifyBoundary` cases (no rclcpp) |
| `test_obstacle_tracker.cpp` | 433 | Hull/DBSCAN/merge/point-in-polygon algorithms + keepout suppression (one shared node per suite) |

## Runtime surface

### Nodes
| Node name | Executable | Launched by | Kind |
|-----------|------------|-------------|------|
| `map_server_node` | `map_server_node` | `full_system.launch.py` L366 (unconditional), `sim_full_system.launch.py` L204; `mowgli_bringup/test/test_nodes_startup.launch.py` L71 as name `map_server` | plain `rclcpp::Node`, wall timer at `publish_rate` |
| `obstacle_tracker` | `obstacle_tracker_node` | `full_system.launch.py` L636 gated on `use_obstacle_tracker` (default `true`) AND `use_lidar`; sim L282 gated on `use_lidar` | plain `rclcpp::Node`, publish timer `publish_rate` + 5 s boundary-fetch timer |

### Topics
`~/` resolves to `/map_server_node/` and `obstacle_tracker/` to `/obstacle_tracker/`.

| Topic | Type | Dir | QoS | Other end |
|-------|------|-----|-----|-----------|
| `~/mow_progress` | `nav_msgs/OccupancyGrid` | pub | depth 1, transient_local | GUI `gui/pkg/providers/ros.go` L53, `gui/web/src/hooks/useMowProgress.ts` |
| `/keepout_mask` | `nav_msgs/OccupancyGrid` | pub | depth 1, transient_local | Nav2 `keepout_filter` (both overlays); `obstacle_tracker` (`keepout_topic`) |
| `/costmap_filter_info` | `nav2_msgs/CostmapFilterInfo` | pub (once) | depth 1, transient_local | `nav2_params_base.yaml` L782-785 `keepout_filter.filter_info_topic` |
| `~/replan_needed` | `std_msgs/Bool` | pub | depth 1 | `mowgli_behavior/src/behavior_tree_node.cpp` L233 |
| `~/boundary_violation` | `std_msgs/Bool` | pub (every odom tick) | depth 1 | `behavior_tree_node.cpp` L248; `ros2/src/e2e_test.py` L209 |
| `~/lethal_boundary_violation` | `std_msgs/Bool` | pub (every odom tick) | depth 1 | `behavior_tree_node.cpp` L262 |
| `~/outside_area` | `std_msgs/Bool` | pub (every odom tick, `check_boundary_violation`) | depth 1 | raw "outside every area" for the reverse gates (`FTCController`, `hardware_bridge_node` dig escape) |
| `~/docking_pose` | `geometry_msgs/PoseStamped` | pub | depth 1, transient_local | GUI `gui/pkg/providers/ros.go` L360 |
| `/map` | `nav_msgs/OccupancyGrid` | sub → occupancy layer | depth 1 | **no publisher in `ros2/src`** (dead input; see Pitfalls) |
| `/hardware_bridge/status` | `mowgli_interfaces/Status` | sub | depth 1 | `mow_enabled`, `mower_esc_status`, `mower_motor_rpm`, `blade_status_stamp`, `is_charging` |
| `odom_topic` (default `/odometry/filtered_map`) | `nav_msgs/Odometry` | sub (tick only; pose taken from TF) | depth 1 | `fusion_graph_node` |
| `costmap_topic` (default `/global_costmap/costmap`) | `nav_msgs/OccupancyGrid` | sub → cached | depth 1, reliable | Nav2 global costmap; consumer `is_costmap_blocked` has **no callers** |
| `/gps/pose_cov` | `geometry_msgs/PoseWithCovarianceStamped` | sub | SensorDataQoS | `navsat_to_absolute_pose_node`; only feeds `set_docking_point` gates/averaging |
| `/obstacle_tracker/obstacles` | `mowgli_interfaces/ObstacleArray` | sub (snapshot for id→polygon) | depth 1 | `obstacle_tracker` |
| `/hardware_bridge/dig_event` | `mowgli_interfaces/DigEvent` | sub (only if `dig_obstacle_enabled`) → inert proposal only | depth 10, transient_local (matches `hardware_bridge_node.cpp`) | `hardware_bridge_node` |
| `obstacle_tracker/obstacles` | `mowgli_interfaces/ObstacleArray` | pub (1 Hz, all tracked, `status` TRANSIENT/PERSISTENT) | depth 1 | `map_server_node`, GUI `ros.go` L57, `TrackedObstaclesPanel.tsx` |
| `obstacle_tracker/markers` | `visualization_msgs/MarkerArray` | pub | depth 1 | Foxglove |
| `/global_costmap/costmap` + `/global_costmap/costmap_updates` | `OccupancyGrid` / `map_msgs/OccupancyGridUpdate` | sub (tracker cluster source, cost ≥ 50) | depth 1 | Nav2 global costmap (delta mode) |
| `map_topic` (default `/map`) | `nav_msgs/OccupancyGrid` | sub (tracker DBSCAN path) | KeepLast(1), transient_local | dead — nothing publishes `/map` |

### Services & actions
No actions. All `map_server_node` services are declared in `map_server_node.cpp` L290-421.

| Service | Type | Callers |
|---------|------|---------|
| `~/replace_lidar_ignore_corridors` | `mowgli_interfaces/srv/ReplaceLidarIgnoreCorridors` (whole 2D list + correlation → explicit commit/durability/publication outcome and canonical IDs) | GUI `set_lidar_ignore_corridors`; no Clear/Add fallback; 64 KiB staging payload budget, finite XY/Z=0, clamp 0.05–1.2 m |
| `~/add_area` | `mowgli_interfaces/srv/AddMowingArea` | `mowgli_behavior/src/recording_nodes.cpp` L441; GUI `gui/pkg/api/mowglinext.go` L114, L189 |
| `~/get_mowing_area` | `mowgli_interfaces/srv/GetMowingArea` (index → `MapArea` + `obstacle_info`) | `coverage_nodes.cpp` L1469/L1904, `condition_nodes.cpp` L509 (readiness probe), `obstacle_tracker_node.cpp` L193, GUI `ros.go` L417 |
| `~/set_docking_point` | `mowgli_interfaces/srv/SetDockingPoint` (`use_gps_position` / `use_pending_antenna` / `preserve_position` — at most one, `yaw_source` PRESERVE/REQUEST/MOTION, `yaw_rad` → `success`, `message`, `stored_pose`) | `mowgli_localization/src/calibrate_imu_yaw_node.cpp` L310; GUI `mowglinext.go` L238 |
| `~/promote_obstacle` | `mowgli_interfaces/srv/PromoteObstacle` (`pending_id` path, else `polygon`, else `obstacle_id` lookup) | GUI `mowglinext.go` L628 |
| `~/discard_obstacle` | `mowgli_interfaces/srv/ClearObstacle` (`obstacle_id` = pending id) | GUI `mowglinext.go` L651 |
| `~/get_recovery_point` | `mowgli_interfaces/srv/GetRecoveryPoint` | `mowgli_behavior/src/navigation_nodes.cpp` L415 (`NavigateInsideBoundary`) |
| `~/save_areas`, `~/load_areas`, `~/clear_map` | `std_srvs/srv/Trigger` | GUI `mowglinext.go` L138 (`DELETE /map` → clear_map), L176/L189/L193 (OpenMower import: clear_map → add_area×N → save_areas → set_docking_point); `~/load_areas` has no caller found |
| `~/save_map`, `~/load_map` | `std_srvs/srv/Trigger` | no caller found; no-op unless `map_file_path` set. `test_nodes_startup.launch.py` L204 still asserts `/map_server/save_map` is *advertised*, so removing it reddens CI |
| `obstacle_tracker/clear_obstacle` | `mowgli_interfaces/srv/ClearObstacle` | none found |
| `obstacle_tracker/clear_all`, `obstacle_tracker/save`, `obstacle_tracker/load` | `std_srvs/srv/Trigger` | BT `utility_nodes.cpp` L216 calls `/obstacle_tracker/save_obstacles` — **name mismatch**, never resolves |
| client → `/map_server_node/get_mowing_area` | | `obstacle_tracker_node.cpp` L193, index 0 only, retried every 5 s |

### Parameters
Defaults: `ros2/src/mowgli_map/config/map_server.yaml` (`map_params`, `full_system.launch.py` L173) overlaid by launch-injected values from `mowgli_robot.yaml` (`full_system.launch.py` L366-436: `dock_pose_x/y/yaw`, `dock_body_length_m/width_m`, `chassis_width`, `max_obstacle_avoidance_distance`, `obstacle_margin`, `lethal_outside_areas`, `enforce_boundary_margin_m`, `boundary_inner_margin_m`, `dock_inner_margin_exempt_radius_m`, `tool_width`, `datum_lat/lon`). All declared in `map_server_node.cpp` unless noted; read once at construction except the "dynamic" rows.

| Parameter | Default | Declared at | Notes |
|-----------|---------|-------------|-------|
| `resolution`, `map_size_x`, `map_size_y`, `map_frame` | 0.05, 20, 20, `map` | L55-58 | size overridden by `resize_map_to_areas` (+5 m margin) |
| `tool_width` | 0.18 | L59 | mow-progress disc radius = `tool_width/2` (see CLAUDE.md Invariant 6) |
| `dig_obstacle_enabled`, `dig_proposal_radius` | true, 0.19 (fallback) | `map_server_node.cpp` | subscription only created when enabled; `dig_obstacle_enabled` is injected from the robot template/GUI Settings. `dig_proposal_radius` is DERIVED by `full_system.launch.py` (`robot_config_util.dig_proposal_radius` = hypot(wheel_track/2 + wheel_width/2, wheel_radius/2), 0.189 shipped): the disc covering both drive-wheel ruts, grown per event by map_distance/2 (≤ 0.10) and floored at 0.10. Replaces `dig_obstacle_size` (0.60, chassis length) |
| `areas_file_path` | `""` (yaml: `/ros2_ws/maps/areas.dat`) | L78 | empty = no persistence at all |
| `datum_lat`, `datum_lon` | 0/0 | L83-84 | 0/0 disables stamp + migration |
| `robot_yaml_path` | `/ros2_ws/config/mowgli_robot.yaml` | L85 | dock-pose splice target; tests redirect |
| `publish_rate`, `mow_progress_publish_period_s` | 1.0, 2.0 | L86-87 | |
| `mow_progress_tool_frame`, `mow_progress_min_blade_rpm`, `mow_progress_blade_telemetry_max_age_s` | `blade_link`, 1000, 1.0 | L88-92 | all three gate stamping |
| `keepout_nav_margin` | 0.45 | L93 | only honoured when `lethal_outside_areas=false` |
| `lethal_outside_areas`, `enforce_boundary_margin_m` | true, 0.40 | L101-102 | outside slack band = mask 50, not 0. `enforce_boundary_margin_m` is INJECTED and **floored at `chassis_circumscribed_radius`** (0.597 m shipped) by `full_system.launch.py` — the 0.40 here only applies to a standalone run. That floor is now WIDER than `lethal_boundary_margin_m` (0.5): see Pitfalls |
| `lethal_boundary_margin_m`, `soft_boundary_margin_m`, `boundary_debounce_samples` | 0.5, 0.30, 3 | L109-134 | yaml has no override; code defaults rule |
| `boundary_recovery_offset_m`, `boundary_inner_margin_m` | 0.8, 0.20 | L135-136 | `boundary_inner_margin_m` adds a SOFT mid-cost penalty (never lethal) to the GLOBAL costmap only (transit planning); coverage/mowing tracks the LOCAL costmap and is unaffected. Injected from the template since 2026-09 (`full_system.launch.py`); was 0.0/disabled before. Deliberately soft, not lethal — see Pitfalls below |
| `obstacle_transit_margin_m` | 0.0 compiled-in; 0.30 in `map_server.yaml` + template | `map_server_node.cpp` (declared right after `boundary_inner_margin_m_`); painted in `costmap_filters.cpp` (`stamp_soft_band`, BEFORE the lethal obstacle passes) | SOFT mid-cost band (`kSoftPenaltyMaskCost`) from the lethal `keepout_obstacle_margin` band out to that + this distance around every drawn / promoted obstacle (pending proposals excluded). Only free cells inside an area are touched, the dock exemption radius applies, never lethal (mowglinext#975). Tests: `ObstacleTransitMarginTest.*` in `test_map_server.cpp`. |
| `dock_inner_margin_exempt_radius_m` | 2.5 | `map_server_node.cpp` (declared alongside `boundary_inner_margin_m_`) | radius (m) around `docking_pose_`, in every direction, exempt from the `boundary_inner_margin_m` penalty — unlike `dock_corridor_polygon_` (a fixed rectangle), this doesn't depend on the corridor's orientation. Only active once a dock pose is set. Not load-bearing for safety with the soft-cost design (a soft-cost cell never fails "Start occupied"), but keeps the dock approach bias-free rather than merely non-blocking |
| `keepout_obstacle_margin` | -1.0 = derive `chassis_width/2`; clamped [0,1] | `full_system.launch.py` (`robot_config_util.keepout_obstacle_margin`, ≈0.276 shipped) | lethal band around drawn / promoted / ACCEPTED-dig obstacle polygons (a pending proposal is not in the mask) = the body half-width, counted ONCE (Smac 2D is a point check; the mask is not inflated). NOT `coverage_server.obstacle_margin` |
| `dock_body_length_m/width_m`, `dock_approach_corridor_length_m/half_width_m` | 0.80/0.55, 1.5/0.40 | L159-170 | |
| `auto_promote_persistent_obstacles` | false | L180-181 | true = tracker PERSISTENT auto-stamped once per id |
| `odom_topic`, `costmap_topic`, `costmap_obstacle_threshold`, `costmap_max_age_s` | see Topics, 99, 2.0 | L231-249 | |
| `dock_set_gps_accuracy_max_m`, `dock_set_gps_max_age_s`, `dock_set_status_max_age_s` | 0.04, 2.0, 3.0 | L262-267 | **dynamic** (`get_parameter` in `area_manager.cpp` L655-679); gate (2), freshness/accuracy only — read from `/gps/pose_cov`'s latest sample, unrelated to the antenna-averaging path below |
| GPS-position capture: raw antenna averaging + one-shot lever-arm correction (issue #446) | `dock_set_gps_avg_window_s`/`_min_samples` (12.0, 10) | `on_set_docking_point`'s `use_gps_position` branch, `area_manager.cpp` ~L821-927 | Averages RAW `/gps/fix` antenna ENU (`recent_gps_antenna_enu_`, RTK-Fixed only, populated by `gps_fix_sub_` in `map_server_node.cpp`), then lever-arm-corrects it ONCE with `docking_pose_.orientation`'s yaw — already set per `req->yaw_source` (PRESERVE/REQUEST/MOTION) before this block runs. Replaced an earlier gate (2b) that cross-checked the fused yaw against `/imu/cog_heading` and REJECTED on disagreement: that gate also rejected the MOTION calibration call (the only non-circular fix for a stale yaw), since a fresh COG sample is essentially unavailable while stationary on the dock (`cog_to_imu_node`'s stationary latch). Lever arm resolved lazily from TF `base_footprint→gps_link`, cached in `lever_arm_known_`/`_x_`/`_y_` (`map_server_node.hpp`) — fails closed (rejects) if not yet resolved. `dock_set_gps_avg_window_s`/`_min_samples` are **dynamic** parameters (issue #497: the pre-#446 `/gps/pose_cov` averager they were sized for pushed every message unfiltered, so 3.0 s/10 was easily reached at the raw publish rate; filtering to RTK-Fixed-only made the same window require a sustained ≥3.3 Hz Fixed rate, unreachable at a 1 Hz `gnss_profile_rate_hz` — widened to 12.0 s). See `test_map_server.cpp`'s `DockCalibrationCaptureTest` suite. **`yaw_source=MOTION` calls (the one-click dock calibration) no longer take this branch** — since the same follow-up issue #446 fix, they send `use_gps_position=false` with a position already averaged and frozen by `calibrate_imu_yaw_node`'s OWN copy of this exact technique (`wait_for_dock_position()`, `raw_gps_fix_cb()`, `mowgli_localization` codemap), captured BEFORE the reverse leg rather than at persist time — this branch is now reached only by the on-dock GUI capture path (PRESERVE/REQUEST). |
| `yaw_convergence_threshold_rad/window_s/min_samples` | 0.00873, 5.0, 20 | L72-76 | **dynamic** (`map_server_node.cpp` L658, `area_manager.cpp` L729-732) |
| `dock_pose_x/y/yaw` | 0/0/0 | L429-431 | all-zero = "no dock"; read BEFORE areas load so migration can move it |
| `area_names/area_polygons/area_is_navigation/area_obstacles` | empty | `area_manager.cpp` L104-111 | file load (if any) replaces them |
| `strip_boundary_margin_m`, `mow_angle_deg`, `chassis_width`, `bypass_safety_margin_m`, `max_obstacle_avoidance_distance` | — | L137-149 | **declared, stored, never read** (leftovers of the removed strip planner) |
| tracker: `cluster_tolerance`, `min_cluster_points`, `persistence_threshold`, `transient_timeout`, `min/max_obstacle_radius`, `inflation_radius`, `persistence_file`, `map_frame`, `publish_rate`, `map_topic`, `occupied_threshold`, `map_obstacle_min_dist_from_boundary`, `boundary_margin`, `keepout_topic`, `keepout_lethal_threshold` | `obstacle_tracker_node.cpp` L50-66 | `obstacle_tracker.yaml` overrides 12 of them (not `map_topic`, `occupied_threshold`, `keepout_*`) | promotion needs age ≥ `persistence_threshold` AND ≥ 50 % of `age*publish_rate` observations AND ≥ 3 |

### TF frames
- `map_server_node` looks up `map_frame → base_footprint` on every odom tick (`map_server_node.cpp` L634) for boundary checks / yaw window, and `map_frame → mow_progress_tool_frame` (`blade_link`, L695) for stamping. Publishes no TF.
- `obstacle_tracker` creates a TF buffer (L82-83) but performs no lookup; both cluster sources are already in `map_frame`.

## Build, test, run
```bash
cd ros2 && make build-pkg PKG=mowgli_map          # ./scripts/build.sh, PACKAGES=mowgli_map
cd ros2 && make test                              # ./scripts/test.sh (whole workspace)
# direct colcon (inside the devcontainer / ros:lyrical image):
colcon build --packages-select mowgli_map --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test  --packages-select mowgli_map --return-code-on-test-failure && colcon test-result --verbose
# single binary after build:
./build/mowgli_map/test_map_server --gtest_filter='DigProposalTest.*'
```
CI: `.github/workflows/ros2-ci.yml` job `build-and-test` runs `colcon build` + `colcon test --return-code-on-test-failure` over the whole workspace (L336-350); results uploaded from `ros2/build/**/test_results`. Integration: `mowgli_bringup/test/test_nodes_startup.launch.py` (launch_testing, `mowgli_bringup/CMakeLists.txt` L46) starts `map_server_node` with default params.

| Test target | File | Pins |
|-------------|------|------|
| `test_map_server` | `test/test_map_server.cpp` | `MapServerTest`: 2 layers + geometry + defaults + `clear_map`; `AreaTypeTest`: navigation vs mowing areas, save/load round-trip, `PromoteObstacleIsIdempotent`, dig inside/outside/nav-only/repeat, `mowing_area_containing`, keepout mask lethal-outside / nav-allowed / empty, drawn obstacle edge-tight; `BoundaryInnerMarginTest` (7 cases — interior stays free; an edge far from the dock gets the soft mid-cost penalty, never lethal; the outermost coverage ring's own band is never lethal, directly pinning the chassis_safety_inset collision the maintainer flagged; the SAME edge distance near the dock carries no penalty at all within `dock_inner_margin_exempt_radius_m`; a narrow seam between two adjacent areas stays crossable, never lethal; radius=0 falls back to the soft penalty but still never lethal; margin=0 disables the penalty entirely); `ObstacleMarginTest` (`obstacle_margin` 0.3 band); `DatumMigrationTest` (stamp on save, same-datum no-op, re-projection of areas+obstacles+dock, unstamped legacy adopt, 0/0 never migrates — uses `robot_yaml_path` temp file); `DockCalibrationCaptureTest` (antenna averaging + lever arm, yaw sources, the yaw-only MOTION fallback, and the pending-antenna flow: `capture_dock_antenna` gates, antenna + motion yaw written together off the dock (field geometry 2026-09-17), fresh install, yaml content, absent/expired/RTK-rejected capture, samples kept only while charging, a rejected capture leaves the stored pose untouched; a live GPS capture stays rejected off the dock)and the two-step calibration persistence: yaw-only MOTION write passes off the dock / keeps X/Y / writes only `dock_pose_yaw` to the yaml / still needs RTK / needs a stored position; a GPS position capture stays rejected off the dock)AreaTypeTest.DigEventLeavesTheKeepoutMaskAndTheCoverageHolesUntouched` (requirement pin: a dig changes neither the mask nor the `get_mowing_area` holes); `DigProposalTest` (dig never reaches areas.dat, pending is neither lethal nor a coverage hole, accept applies + persists with `_source: 2`, unknown id fails, discard writes nothing, accepted cannot be discarded, name round-trip, legacy file loads) |
| `test_mow_progress` | `test/test_mow_progress.cpp` | inhibit-reason truth table, `SweepStepCount`, straight-sweep stamping, no sweep across reset, cache invalidation |
| `test_boundary_classifier` | `test/test_boundary_classifier.cpp` | soft needs N consecutive samples, lethal immediate, reset on inside, exact-margin is inside, counter saturates |
| `test_obstacle_tracker` | `test/test_obstacle_tracker.cpp` | `boundary_hull` L/circle/small, `convex_hull`, `inflate_hull`, `merge_overlapping`, DBSCAN, point-in-polygon, `ClusterOnKeepoutCellIsDropped`, `NoKeepoutMaskFailsOpen` |

All node tests call handlers directly through the `*_for_test` accessors (`map_server_node.hpp` L96-239) — no executor spin, no DDS peers.

## Change coupling — "if you change X, also update Y"
- `areas.dat` key format (`area_<i>_…`, `_obstacle_<j>[_name|_source]`, `datum_lat/lon`) → `install/scripts/migrate_openmower.py` `write_areas_dat` (L286) writes the same format by hand; loader must stay tolerant of files without identity lines (`area_manager.cpp` L1534-1539).
- `MapArea.msg`, `MapObstacleInfo.msg`, `DigEvent.msg`, `ObstacleArray.msg`/`TrackedObstacle.msg`, `PromoteObstacle.srv`, `SetDockingPoint.srv`, `GetRecoveryPoint.srv` → regenerate `gui/pkg/msgs/mowgli/types_generated.go` (`cd gui && ./generate_go_msgs.sh`, `LC_ALL=C`) and `gui/web/src/types/ros.generated.ts` (`./generate_ts_types.sh`; `ros.ts` is only a one-line re-export barrel); drift gate `.github/workflows/msg-codegen-drift.yml`. `docs/claude/commands.md` has the full workflow.
- `MapObstacleInfo::SOURCE_*` values are mirrored in `ObstacleEntry::source` (`map_server_node.hpp` L247-261) and serialised as ints in `areas.dat` `_source:` lines — renumbering breaks existing files.
- The keepout band (`keepout_obstacle_margin`, map_server) and the F2C hole buffer (`obstacle_margin`, coverage_server) are **deliberately different numbers**, both derived in `robot_config_util`: the band is the body half-width (Smac's whole body model), the hole buffer is larger (FTC clearance + tracking slack / band + raster slack) so a robot on its coverage line is never START_OCCUPIED. The derivation assumes the global plugin order `[.., inflation_layer, keepout_filter]`. accepting a dig proposal is refused while the robot centre is within the BAND (+1 cell) of its polygon (`robot_inside_accepted_band`); GUI field `gui/web/src/components/settings/ObstaclesSection.tsx` L91-96.
- `tool_width` → CLAUDE.md Invariant 6 (`robot_config_util.DEFAULT_TOOL_WIDTH_M`); never hardcode a second default.
- `dock_pose_x/y/yaw` → every writer of `mowgli_robot.yaml` goes through `robot_yaml_scalar::UpdateDockPose` (Invariant 6): this node (`area_manager.cpp` `on_set_docking_point`, datum migration) — the ONLY file that calls it; `calibrate_imu_yaw_node` persists through `~/set_docking_point`. `mowgli_behavior/src/calibration_nodes.cpp` no longer persists the dock pose (`calibration_nodes.cpp` L42-48: it only publishes a `/set_pose` seed), so CLAUDE.md Invariant 6's "third writer" is stale. `hardware_bridge` reads them as parameters at startup (`hardware_bridge_node.cpp` L346-348).
- `datum_lat/lon` → must be the same `robot_params` read as `navsat_to_absolute_pose` (Invariant 4); sim injects its own pair (`sim_full_system.launch.py` L229-230).
- `/keepout_mask` semantics (0 free / 50 slack / 100 lethal) → `nav2_params_base.yaml` `keepout_filter` (L782-785, `base 0 / multiplier 1` set in `costmap_filters.cpp` L380-381) and plugin ORDER `inflation_layer` BEFORE `keepout_filter` in `nav2_params_lidar.yaml` / `nav2_params_no_lidar.yaml` (the mask is not inflated); `obstacle_tracker` treats ≥ `keepout_lethal_threshold` (100) as promoted.
- `~/boundary_violation` / `~/lethal_boundary_violation` / `~/replan_needed` → `BTContext` flags in `mowgli_behavior/include/mowgli_behavior/bt_context.hpp` L358-367 and `behavior_tree_node.cpp` L232-268.
- `mow_progress_tool_frame` (`blade_link`) → the link is defined in `ros2/src/mowgli_bringup/urdf/mowgli.urdf.xacro` (pinned by `mowgli_bringup/test/test_urdf_xacro.py`); renaming it there without updating the param inhibits stamping (warn-throttled, `map_server_node.cpp` L698-708).
- `Status.msg` blade fields (`mow_enabled`, `mower_esc_status`, `mower_motor_rpm`, `blade_status_stamp`, `is_charging`) → `on_mower_status` (`map_server_node.cpp` L614-622) and the `set_docking_point` charging gate.
- New `map_server_node` parameter with an operator-facing default → template `ros2/src/mowgli_bringup/config/mowgli_robot.yaml` + launch injection block (`full_system.launch.py` L366-437), NOT the installed sparse file (Invariant 15). Params passed by launch but not `declare_parameter`'d (e.g. `chassis_safety_inset`, L395-398) are silently ignored.

## Pitfalls
- **Never do per-cell × per-vertex work on the grid, and never do grid work inside a service callback.** `map_server_node` spins ONE thread (`main.cpp`), so anything slow blocks every service, the odom-driven boundary monitor and the publish timer. Until 2026-09-20 `publish_keepout_mask` asked `point_in_polygon` + `point_to_polygon_distance` of every area for EVERY cell (5.6 s measured on a desktop core for ~2350 m² / 750 boundary vertices / 10 obstacles at 0.05 m — 0.01 s now; a Pi 4 sharing its cores with Nav2 is several times slower, not measured), `on_add_area` rasterised the whole area list (twice for the new one), and the 1 Hz timer rebuilt the mask between every two `add_area` calls of a GUI "Save map" — which is the field error `CallService /map_server_node/add_area: context deadline exceeded`. Use `polygon_raster.hpp`; if you add a reader of the CLASSIFICATION layer, call `ensure_classification_current_locked()` first.
- **`/keepout_mask` lags a `clear_map` / `add_area` by `kMapEditSettle` (1.5 s) + one timer tick, on purpose**: a half-built map (first area only, everything else lethal) must not reach Nav2 mid-replace. Every OTHER `masks_dirty_` source (promote / discard / dock set / load) still rebuilds on the next tick.
- **A dig is an INERT PROPOSAL, never a keepout** (`area_manager.cpp` `add_obstacle_proposal`). `ObstacleEntry::pending` entries are skipped by EVERY consumer of `AreaEntry::obstacles`: the keepout mask (`costmap_filters.cpp`, extent + lethal pass), `apply_area_classifications` (no NO_GO), `on_get_mowing_area` (`proposed_obstacles`, never `obstacles` → never a coverage hole, the plan stays deterministic), `save_areas_to_file`. `~/promote_obstacle{pending_id}` APPLIES (obstacle_polygons_ + masks_dirty_ + NO_GO + replan) and persists; `~/discard_obstacle` just erases the entry; a restart, `clear_map` or a GUI map save (clear + add_area) forgets proposals. A new consumer of `obstacles` MUST skip `pending`. Why: the robot stands ~0.2–0.3 m from a fresh dig, and the old session keepout refused every plan from its own pose (START_OCCUPIED strand, 2026-09-10 + 2026-09-17). The issue-#500 re-dig protection is FollowStrip's dig skip zone (`mowgli_behavior/dig_skip.hpp`).
- Invariant 14 index mapping lives at `costmap_filters.cpp` L192-194 and L311-313/L327-329/L358-360 — four copies; change all or the mask rotates 90°. `build_keepout_mask_for_test` exists to pin it.
- Masks are (re)published only when `masks_dirty_` (`map_server_node.cpp` L854-858); `/costmap_filter_info` is sent ONCE per lifetime (`costmap_filters.cpp` L373-384) and the flag is reset by `~/clear_map` / `~/load_areas` only. Republishing every tick made Nav2 reload the filter and drop plans.
- `/map` is subscribed by both nodes but nothing in `ros2/src` publishes it (only `/no_lidar_static_map` from `mowgli_bringup/scripts/empty_static_map_pub.py`). The occupancy layer stays 0 and `obstacle_tracker::on_map` never runs; the tracker's live source is `/global_costmap/costmap` + `_updates`.
- `speed_mask_pub_`, `speed_filter_info_pub_`, `grid_map_pub_` are declared (`map_server_node.hpp` L819-827) but never created; `publish_speed_mask` is declared (L473) with **no definition** — calling it is a link error. No speed mask or `~/grid_map` topic exists.
- `keepout_nav_margin` is dead while `lethal_outside_areas=true` (default); the outside band is `enforce_boundary_margin_m` at cost 50 (`costmap_filters.cpp` L44, L97-98). Since 2026-09-17 that width is floored at the chassis circumscribed radius (0.597 m shipped, was effectively the 0.40 launch fallback), so the traversable band now extends PAST `lethal_boundary_margin_m` (0.5 m): a plan that actually puts the robot centre in the outer 0.1 m of the band would trip `/lethal_boundary_violation` and `BoundaryGuard`'s emergency stop. Only `kSoftPenaltyMaskCost` (mid-cost, never free) keeps the planner out of there — watch it in the field. Setting `lethal_outside_areas=false` only swaps the band WIDTH to `keepout_nav_margin`; the band cost stays 50 in both branches, never free (the "free band" wording in `map_server.yaml` L76/L93 and `costmap_filters.cpp` L96 is stale).
- The dock body lies ON the station: `-dock_body_rear_m` to `length - rear` along +x of the dock pose (`rebuild_dock_polygons`, extents injected from `robot_config_util.dock_body_extents`). Until 2026-11 it lay BEHIND the docked robot, on the lawn. It is lethal in `/keepout_mask` with the obstacle body band (stamped just before the corridor carve-out, which then reopens the corridor; the `OBSTACLE_PERMANENT` classification is only a label, the mask overlay reads `NO_GO_ZONE`), and a forbidden ring in `/map_server_node/transit_geometry` under its own marker namespace `dock_body` (margin = `keepout_obstacle_margin_m_`, `scale.y` = dock pose ahead of the rear edge), so the transit planner can let a START in the zone plan its way out while goals and paths keep it forbidden (field 2026-10-16: START_OCCUPIED after a stop near the dock). `coverage_server` reads the same ring. It never appears in `get_mowing_area` obstacles: the GUI saves those back into `areas.dat`.
- `resize_map_to_areas` reallocates and wipes CLASSIFICATION (`area_manager.cpp` L243-253); always follow with `apply_area_classifications` (as `on_add_area` does, L534-539).
- `apply_promoted_obstacle` and `apply_area_classifications` take `map_mutex_` themselves (`progress_tracker.cpp` L278-283) — calling either with the lock held deadlocks. `on_obstacles` collects under lock then applies outside (`map_server_node.cpp` L779-790).
- Centroid dedup ε 0.10 m (`internal_helpers.hpp` L41) makes promotion / reload idempotent but also collapses two genuinely distinct keepouts closer than 10 cm.
- `set_docking_point` rejects unless charging + status < 3 s, `/gps/pose_cov` σ ≤ 4 cm and < 2 s old, ≥ 20 yaw samples with circular std ≤ 0.5°, and (GPS mode) ≥ 10 GPS samples no older than `dock_set_gps_avg_window_s` (pruned by age at READ time too — the subscription only trims when a new RTK-Fixed sample arrives, so under a Float dock canopy the deque kept the APPROACH's samples). `yaw_source` defaults to `PRESERVE` (0): a caller that omits it never changes the yaw. The rejection reason is returned in `response.message` (and `message` is non-empty on SUCCESS when the pose was applied in memory but the yaml write failed).
- **TWO request kinds are exempt from the charging + fused-yaw-convergence gates, both `yaw_source=MOTION`, both the dock calibration's** (`dock_set_gates.hpp`): `use_pending_antenna` (normal: x/y from the pending on-dock antenna capture + motion yaw, one write; needs a usable capture, consumes it) and `preserve_position` (fallback: yaw only, stored X/Y kept server-side; needs a stored position). The yaw is measured by reversing OFF the dock, so the robot is ~1.5 m from the charger and the charging gate can never pass (a live position capture sent from there failed every run, 2026-09-17). Both keep the RTK-accuracy gate. Neither lets the CALLER supply a position. Do NOT widen it: anything that captures a position NOW or takes one from the request keeps every gate; any other flag combination is rejected as invalid.
- **`~/capture_dock_antenna` (`std_srvs/Trigger`)** runs the charging + RTK-accuracy + min-Fixed-samples gates and stores the averaged RAW antenna ENU as `pending_antenna_` — memory only, single-use, `dock_antenna_capture_ttl_s` (300 s). No yaw, no write. The antenna window (`recent_gps_antenna_enu_`) only accepts samples WHILE CHARGING and is cleared the moment charging drops (`update_charging_status`), so it can never hold approach samples.
- **A measured dock position is never read from the fused pose, `/gps/absolute_pose` or `/gps/pose_cov`'s position** (only that topic's covariance/age gate the write): on the dock they are pinned to the STORED dock pose. `on_set_docking_point` assembles the new pose in a local and commits last — a rejected capture used to leave `docking_pose_` at the request's (0, 0) in memory.
- Dock pose is NOT in `areas.dat` (`area_manager.cpp` L1452-1455); stale `dock_x/dock_qw` keys in old files are ignored (L1560-1562). Migration re-projects it and splices `mowgli_robot.yaml` (L1663-1680).
- Datum migration runs inside `load_areas_from_file` BEFORE `resize_map_to_areas` (L1564-1575) and re-saves the file; a 0/0 launch datum disables it; `kDatumMatchEpsilonDeg` 1e-8° absorbs formatting round-trips.
- `mow_progress` is never written to disk (no save path touches `mow_progress_map_`; `on_save_map` writes occupancy+classification only, L305-315) and is reset on every `init_map`/resize. Resume state lives in the BT swath-completion model (`bt_context.hpp` L264), not here.
- Stamping needs `mow_enabled` AND blade telemetry ≤ 1 s old AND `mower_esc_status != 0` AND RPM ≥ 1000 AND a `map→blade_link` TF (`map_server_node.cpp` L672-709); any gap breaks the sweep (`have_last_mow_tool_position_ = false`) so a gap is never bridged.
- `boundary_violation` is debounced (3 samples) but `lethal_boundary_violation` is not (`boundary_classifier.hpp` L66-67); both topics publish every odom tick even when idle on the dock.
- `obstacle_tracker` filters clusters against area **index 0 only**, with a naive vertex-toward-centroid inset (`obstacle_tracker_node.cpp` L738-800); multi-area or concave sites are mis-filtered.
- Tracker promotion requires ~1 observation/s; delta-mode costmap updates are what keep the cadence (`obstacle_tracker_node.cpp` L104-115). Removing the `_updates` subscription silently stops promotion.
- BT `SaveObstacles` (`utility_nodes.cpp` L216) targets `/obstacle_tracker/save_obstacles`; the node serves `/obstacle_tracker/save` (`obstacle_tracker_node.cpp` L166). The call never completes.
- `test_obstacle_tracker` deliberately builds ONE node per suite (`test_obstacle_tracker.cpp` L33-50) — per-test node teardown deadlocked in CI. Keep new tests stateless or reset in `SetUp`.
- Do not add `area_names: []` etc. to `map_server.yaml` — ROS2 cannot type an empty YAML list and lifecycle bring-up throws (`map_server.yaml` L171-176); the sim injects its polygon via launch override. See CLAUDE.md "What NOT to Do".
- `map_server_small_garden.yaml` / `map_server_obstacle_test.yaml` are not loaded by any launch file; edit `map_server.yaml` for real defaults.
- `boundary_inner_margin_m` MUST stay a soft mid-cost value (`kSoftPenaltyMaskCost`, `costmap_filters.cpp`), never lethal (100). A lethal version was tried during review and rejected on two grounds: (1) it collides with `chassis_safety_inset`, which defaults to the SAME 0.20 m — the outermost coverage ring's centreline sits exactly that far inside the line, so a lethal band there plus `inflation_radius` (0.20 m, global costmap) would swallow the ring itself and reopen the START_OCCUPIED skip cascade (issue #487); (2) it walls off any area-to-area seam narrower than roughly twice the inflated margin, mowing/navigation areas included. An even earlier lethal attempt (0.15 m) was also reverted on 2026-04-23 (commit 7f4b43d5) after GNSS drift near a dock close to the recorded edge landed the robot's own position in a lethal cell the planner couldn't route out of. Do not turn this back into a lethal band without re-reading all three failure modes.
- `dock_corridor_polygon_` (the existing carve-out, `rebuild_dock_polygons`) only covers a fixed rectangle on the `-X` (staging) side of the dock frame. `dock_inner_margin_exempt_radius_m` is a separate, isotropic (any-direction) exemption that doesn't depend on the corridor's fixed shape — it keeps the dock approach bias-free (0 penalty, not just non-lethal) wherever GNSS drift actually puts the robot. The two carve-outs are independent and both apply; neither is required for safety any more with the soft-cost design, but the isotropic one still improves it.
- `boundary_inner_margin_m` only affects the **global** costmap (point-to-point TRANSIT planning). It does NOT change where mowing/coverage actually cuts — FTC tracks the F2C path against the **local** costmap, which never carries this mask (Invariant 5). Don't "fix" a coverage-path-too-close-to-edge complaint here; that's `chassis_safety_inset` / `strip_boundary_margin_m` territory instead.

## Generated & vendored — do not hand-edit
- Nothing generated inside `ros2/src/mowgli_map`. Downstream generated artefacts of its interfaces: `gui/pkg/msgs/mowgli/types_generated.go`, `gui/web/src/types/ros.generated.ts` (regen scripts in `gui/`).
- `grid_map_*`, `nav2_msgs`, `map_msgs`, Boost come from the ROS Lyrical image (`grid_map_*` from the pinned source build in `/opt/lyrical_vendor`); `/opt/fields2cover-300` is not used here.
- **DIG_OBSTRUCTION exit:** the `~/discard_dig_keepouts_near_robot` service (and its test hooks) were REMOVED — nothing is stamped at a dig any more, so there is nothing under the robot to drop before a HOME.
