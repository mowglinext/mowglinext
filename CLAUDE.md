# MowgliNext

Open-source autonomous robot mower monorepo: ROS2 Lyrical (Ubuntu 26.04 containers), Nav2, a GTSAM iSAM2 factor-graph localizer (`fusion_graph`, `ros2/src/fusion_graph/`) that is the **sole** localizer and owns **both** `map→odom` and `odom→base_footprint`, BehaviorTree.CPP v4, and multi-area continuous-subpath coverage (Fields2Cover v3). The robot_localization dual-EKF, slam_toolbox, Kinematic-ICP, scan-to-scan ICP and loop closure were all removed. **Drive base:** the STM32 firmware closes both the per-wheel velocity loop and the gyro yaw-rate loop; ROS2 sends `cmd_vel` straight through with no host-side shaping. Full background: [`docs/claude/architecture-invariants.md` § Background](docs/claude/architecture-invariants.md#background). Steady-state architecture for humans: [`wiki/Architecture.md`](https://github.com/mowglinext/mowglinext/wiki/Architecture#optional-factor-graph-localizer-fusion_graph) (`docs/HANDOFF_FUSION_GRAPH.md` is the historical migration record).

**Website:** https://mowgli.garden | **Wiki:** https://github.com/mowglinext/mowglinext/wiki | **First-boot checklist:** [`docs/FIRST_BOOT.md`](docs/FIRST_BOOT.md)

Lyrical migration, pinned source dependencies and acceptance procedure: [`docs/ROS2_LYRICAL_MIGRATION.md`](docs/ROS2_LYRICAL_MIGRATION.md). Historical Kilted hardware observations do not validate Lyrical.

## Reference Index

This file holds what every task needs: this router, the working conventions, Safety, the Monorepo Layout, the Architecture Invariants and What NOT to Do. Everything else is split out and **loaded on demand — read the relevant file when you work in that area.**

**Nested `CLAUDE.md` files load automatically** when you touch files under their directory, on top of this one: [`ros2/CLAUDE.md`](ros2/CLAUDE.md), [`gui/CLAUDE.md`](gui/CLAUDE.md), [`firmware/CLAUDE.md`](firmware/CLAUDE.md), [`install/CLAUDE.md`](install/CLAUDE.md), [`docker/CLAUDE.md`](docker/CLAUDE.md), [`sensors/CLAUDE.md`](sensors/CLAUDE.md). Each names the codemaps and commands for its component.

### Cross-cutting indexes

| File | Read it when… |
|------|---------------|
| [`docs/claude/architecture-invariants.md`](docs/claude/architecture-invariants.md) | You are changing code an invariant or a "What NOT to Do" rule covers — the full rule text, the failures behind it and the tests that pin it |
| [`docs/claude/doc-index.md`](docs/claude/doc-index.md) | You need to know **which document is authoritative** and which is historical — start here when a doc and the code disagree |
| [`docs/claude/ros-interfaces.md`](docs/claude/ros-interfaces.md) | You need the **real** topic / service / action / TF name, its type, and who publishes and consumes it |
| [`docs/claude/parameters.md`](docs/claude/parameters.md) | You are adding, renaming, or chasing a parameter through template → launch → node → GUI schema |
| [`docs/claude/testing-ci.md`](docs/claude/testing-ci.md) | You need the command that runs a test, or the CI job that will fail |

### Per-area codemaps ([`docs/claude/codemaps/`](docs/claude/codemaps/))

One index per source area: a "Where to look" task table, every file with its purpose, the runtime surface, build/test commands, change-coupling rules, and pitfalls. **Open the codemap for an area before grepping it.**

| Area | Codemap |
|------|---------|
| Factor-graph localizer | [`fusion_graph.md`](docs/claude/codemaps/fusion_graph.md) |
| Behavior tree | [`mowgli_behavior.md`](docs/claude/codemaps/mowgli_behavior.md) |
| Launch, config template, Nav2 params | [`mowgli_bringup.md`](docs/claude/codemaps/mowgli_bringup.md) |
| Coverage planning (F2C) | [`mowgli_coverage.md`](docs/claude/codemaps/mowgli_coverage.md) |
| Hardware bridge, dig detector | [`mowgli_hardware.md`](docs/claude/codemaps/mowgli_hardware.md) |
| Messages, services, actions | [`mowgli_interfaces.md`](docs/claude/codemaps/mowgli_interfaces.md) |
| LED ring | [`mowgli_leds.md`](docs/claude/codemaps/mowgli_leds.md) |
| Wheel odom, GNSS, IMU, calibration | [`mowgli_localization.md`](docs/claude/codemaps/mowgli_localization.md) |
| Map server, areas, mow progress | [`mowgli_map.md`](docs/claude/codemaps/mowgli_map.md) |
| Diagnostics, MQTT bridge | [`mowgli_monitoring.md`](docs/claude/codemaps/mowgli_monitoring.md) |
| FTCController, goal checker | [`mowgli_nav2_plugins.md`](docs/claude/codemaps/mowgli_nav2_plugins.md) |
| Webots simulation | [`mowgli_simulation.md`](docs/claude/codemaps/mowgli_simulation.md) |
| Makefile, scripts, Docker, submodules | [`ros2_workspace_tooling.md`](docs/claude/codemaps/ros2_workspace_tooling.md) |
| GUI Go backend | [`gui_backend.md`](docs/claude/codemaps/gui_backend.md) |
| GUI React frontend | [`gui_frontend.md`](docs/claude/codemaps/gui_frontend.md) |
| STM32 firmware | [`firmware.md`](docs/claude/codemaps/firmware.md) |
| Installer, compose, sensor images | [`deploy.md`](docs/claude/codemaps/deploy.md) |
| CI workflows, hooks, repo tooling | [`ci_repo_tooling.md`](docs/claude/codemaps/ci_repo_tooling.md) |

### Topic guides

| File | Read it when… |
|------|---------------|
| [`docs/claude/high-level-api.md`](docs/claude/high-level-api.md) | Touching `HighLevelControl`/`HighLevelStatus`, BT states, area recording, or manual mowing |
| [`docs/claude/ros2-specifics.md`](docs/claude/ros2-specifics.md) | Working on the localizer, navigation, coverage, GPS fusion, IMU calibration, or Nav2 tuning (detail behind the invariants) |
| [`docs/WEBOTS_SIM.md`](docs/WEBOTS_SIM.md) | Touching the Webots world, the MowgliMower PROTO, or `kinematic_drive.py` (ODE quirks that WILL bite you) |
| [`docs/MQTT_CONTROL.md`](docs/MQTT_CONTROL.md) | Touching `mqtt_bridge_node`, or integrating an external tool (Home Assistant, a mobile app) over MQTT — the topic/JSON/command contract |
| [`docs/claude/commands.md`](docs/claude/commands.md) | Building/testing, or after changing `.msg`/`.srv` files (code-generation workflow) |
| [`docs/claude/session-monitoring.md`](docs/claude/session-monitoring.md) | Running a mowing/tuning test — record the JSONL session timeline in parallel |
| [`docs/claude/contributing.md`](docs/claude/contributing.md) | Code style, commit conventions, git/branch workflow, recommended skills/agents |

Also: [`.claude/rules/ros2.md`](.claude/rules/ros2.md) — ROS2 node/QoS/launch/testing/safety conventions. [`AGENTS.md`](AGENTS.md) — formatting and non-root build rules for any code agent.

## Working in this repo

- **Branches and PRs:** branch off `dev` with a `feat/`, `fix/`, `refactor/`, `chore/` or `perf/` prefix (CI push triggers match exactly these), open the PR against `dev` (`main` is the release branch), fill in [`.github/PULL_REQUEST_TEMPLATE.md`](.github/PULL_REQUEST_TEMPLATE.md), and keep one focused change per PR. Details: [`docs/claude/contributing.md`](docs/claude/contributing.md).
- **Commits:** conventional `<type>: <description>` (`feat`, `fix`, `refactor`, `docs`, `test`, `chore`, `perf`, `ci`), focused on *why*, **no `Co-Authored-By` lines**.
- **Before a PR:** run what [`docs/claude/testing-ci.md` § Before opening a PR](docs/claude/testing-ci.md#before-opening-a-pr) lists for the files you touched. The gates that catch most PRs:

  ```bash
  # C++ under ros2/: changed lines must be clang-format 18 clean (mirrors CI)
  git-clang-format-18 --binary clang-format-18 --style=file:ros2/.clang-format \
    --diff "$(git merge-base origin/main HEAD)" -- ros2/src
  # one package's tests (devcontainer, /ros2_ws)
  colcon test --packages-select <pkg> --return-code-on-test-failure && colcon test-result --verbose
  # mowgli_robot.yaml touched
  python3 ros2/scripts/check_config_drift.py
  # mowgli_interfaces touched: run the three generators, sync the hand-mirrored HL_MODE
  # constants and the protocol version — docs/claude/commands.md § Code Generation Workflow
  ```

- **Build as the normal user, never as root**, and keep `ros2/` C++ clang-format 18 clean — [`AGENTS.md`](AGENTS.md).
- **Find before you grep:** open the area's codemap (table below) first. When a doc and the code disagree, the code wins — check [`docs/claude/doc-index.md`](docs/claude/doc-index.md) for which docs are historical, and fix the stale doc in the same PR when you are already in it.
- **Hardware claims:** never generalise a field measurement beyond the commit, firmware, robot and receiver it was taken on; record an open physical question as `HARDWARE_REQUIRED` / `HARDWARE_PENDING` with procedure and pass/fail criterion — [`AGENTS.md` § Evidence and hardware claims](AGENTS.md#evidence-and-hardware-claims).

## Safety — READ FIRST

This robot has spinning blades. The STM32 firmware is the sole blade safety authority.

- NEVER bypass firmware blade safety checks from ROS2
- On the **OpenMower backend** (`HARDWARE_BACKEND=openmower`, `sensors/openmower/`) the stock OpenMower controllers have no such policy — the bridge on the host is in the actuation path (zero duty on any emergency / stale link / stale `cmd_vel`, blade only in AUTONOMOUS or MANUAL_MOWING — `blade_policy.hpp`). Treat every change there as safety-critical too.
- Blade commands from ROS2 are fire-and-forget — firmware decides whether to execute
- Emergency stop is handled by firmware, not software
- `hardware_bridge` keeps the board inert (zero wheels, blade OFF, mode IDLE) until the firmware handshake reports the image's protocol (`mowgli_hardware/firmware_interlock.hpp`); never add a motion/blade/mode packet path that bypasses it
- Flag ANY change that could affect physical behavior as safety-critical in PR reviews

## Monorepo Layout

| Directory | Language | Build | Description |
|-----------|----------|-------|-------------|
| `ros2/` | C++20, Python | `colcon build` | ROS2 stack: 12 first-party packages (Nav2, fusion_graph localizer, BT, F2C v3 multi-area coverage server, hardware bridge, LED ring) + 2 vendored submodule packages that are actually built (`universal_gnss_ros2`, `opennav_coverage_msgs`) |
| `install/` | Shell | `./mowglinext.sh` | Interactive installer, hardware presets, modular Docker Compose configs |
| `gui/` | Go, TypeScript/React | `go build`, `yarn build` | Web interface for config, map editing, monitoring |
| `docker/` | YAML, Shell | `docker compose` | Manual deployment configs, DDS, service orchestration |
| `sensors/` | Dockerfile, C++ | `docker build` | Dockerized sensor drivers (GPS, LiDAR) + the OpenMower hardware-bridge sidecar (`sensors/openmower/`, `HARDWARE_BACKEND=openmower`: stock LowLevel + xESC firmware behind a bridge that publishes the `/hardware_bridge` contract; `mowgli.launch.py` skips the STM32 bridge for any backend but `mowgli`) |
| `firmware/` | C | `pio run` | STM32F103 firmware (motor, IMU, blade, battery) |
| `docs/` | HTML, CSS, JS, Markdown | GitHub Pages | Landing page + install composer at mowgli.garden; also the Claude reference set (`docs/claude/`, incl. `docs/claude/codemaps/`) and the operator/handoff docs |

## Architecture Invariants (DO NOT VIOLATE)

Each invariant below is the binding rule. The linked entry in [`docs/claude/architecture-invariants.md`](docs/claude/architecture-invariants.md) holds the mechanism, the field incidents behind it and the tests that pin it — **read it before changing code the invariant covers.** Numbers are referenced from code, tests and docs; keep them stable.

1. **Localizer = `fusion_graph` (GTSAM iSAM2), sole and default** — [detail](docs/claude/architecture-invariants.md#inv-1). `navigation.launch.py` launches `fusion_graph_node` unconditionally (no `use_fusion_graph` arg — do not write one from the GUI); it publishes both `map→odom` and `odom→base_footprint`. It subscribes to raw `/gps/fix` directly and projects it itself (datum from `mowgli_robot.yaml`, `GnssLeverArmFactor`), plus `/imu/cog_heading` and `/imu/mag_yaw`; it does **not** subscribe to `/gps/pose_cov` (that feeds `map_server_node`'s dock gate, the GUI and the BT). Two independent stuck-receiver backstops guard `/gps/fix`: the `localization_monitor_node` DEAD_RECKONING verdict (only while fresh, ≤ 2 s) and the load-bearing payload-value gate `gps_stuck_gate.hpp` (wheel distance since lat/lon last changed > `gps_stuck_min_wheel_dist_m`). LiDAR enters only as scan-to-map XY factors from the RTK-built tile map (`use_lidar_map_anchor`, opt-in — template default `false` — and ANDed with `use_lidar`); no ICP scan-between, loop closure or ICP relocalization exists any more. slam_toolbox, Kinematic-ICP and FusionCore are gone.
2. **TF chain follows REP-105** — [detail](docs/claude/architecture-invariants.md#inv-2). `map → odom → base_footprint → base_link → sensors`; only `fusion_graph_node` publishes `map→odom` and `odom→base_footprint`. Nav2 uses `base_footprint` as the robot frame; `base_link` stays at the rear wheel axis.
3. **Cyclone DDS** — not FastRTPS (stale shm issues on ARM).
4. **Map frame = GPS frame** — [detail](docs/claude/architecture-invariants.md#inv-4). X=east, Y=north, no rotation. Persisted geometry (`areas.dat`, dock pose) is anchored only by `datum_lat`/`datum_lon`; `map_server_node` stamps the datum into `areas.dat` and re-projects on a datum change (`mowgli_interfaces/wgs84_projection.hpp`). Never strip the stamp or give map_server a datum different from navsat's.
5. **Coverage is never replanned around costmap obstacles** — [detail](docs/claude/architecture-invariants.md#inv-5). The F2C route is driven as planned. FTC handles obstacles as a bounded LOCAL deviation, in order: lateral skirt planned as a whole profile (`use_offset_lattice`) → turn fallback for a blocked TURN (`ftc_turn_fallback.hpp`) → Bug2-style contour bypass (`ftc_contour_bypass.hpp`) → WEDGED → reverse-escape → hold → abort. Detection reads only the LOCAL costmap `obstacle_layer` (a lethal cell is an obstacle, nothing subtracted); the global keepout costmap only confines the skirt (`confine_deviation_to_zone`). `keepout_filter` is a filter of the GLOBAL costmap only (`filters:`, after `inflation_layer`, so the mask is never inflated); never put it in the local costmap.
6. **`dock_pose` and `tool_width` live in `mowgli_robot.yaml`** — [detail](docs/claude/architecture-invariants.md#inv-6). Exactly one writer persists the dock pose: `map_server_node`'s `/set_docking_point` (`area_manager.cpp`, `robot_yaml_scalar::UpdateDockPose`). A measured dock position comes from the raw `/gps/fix` antenna captured on the dock (`~/capture_dock_antenna`), lever-arm-corrected once — never from the fused pose or `/gps/pose_cov`, which are pinned to the stored dock pose while charging. The capture happens on the dock before the reverse leg; do not move it after the re-dock, and do not send a live `use_gps_position` capture from off the dock. `tool_width` is the one source for `map_server.tool_width` and `coverage_server.operation_width = tool_width − swath_overlap`; launch fallbacks import `robot_config_util.DEFAULT_TOOL_WIDTH_M`.
7. **Multi-area coverage = explicit segments from `plan_coverage` (F2C v3, no turn planning)** — [detail](docs/claude/architecture-invariants.md#inv-7). `map_server_node` owns polygons and `mow_progress`; the BT loops areas and calls `mowgli_coverage`'s `plan_coverage`, which returns discrete segments plus hole-free `drivable_subpaths` joined by forward turn-around arcs and pivot joins. `FollowStrip` drives each sub-path as ONE `FollowCoveragePath` goal, bridges sub-paths with a blade-off transit, and resumes by a pose cursor that relies on the plan being deterministic. Too-small areas are rejected by the server. `num_headland_passes`: `< 0` = no rings, `0` = auto, `> 0` = forced count.
8. **FTCController for coverage; RotationShim+RPP for transit** — [detail](docs/claude/architecture-invariants.md#inv-8). `FollowCoveragePath` = `mowgli_nav2_plugins/FTCController` (PRE_ROTATE once, tracks the continuous path, PIVOT at planner pivot corners); `FollowPath` = RotationShim around RPP. Nav2 params are `nav2_params_base.yaml` deep-merged with `nav2_params_lidar.yaml` or `nav2_params_no_lidar.yaml` (selected by `use_lidar`): shared params go in the base, variant params in the overlay; `test_nav2_params.py` pins the merged result.
9. **Emergency auto-reset on dock** — when emergency is active and the robot is charging on the dock, the BT sends `ResetEmergency`; the firmware clears the latch only if the physical trigger is gone.
10. **Undock via Nav2 BackUp** — [detail](docs/claude/architecture-invariants.md#inv-10). `behavior_server` BackUp (`undock_distance`, `undock_speed` from the template), not opennav_docking `UndockRobot`; costmaps are cleared after undock.
11. **Zero-odom only when charging** — `hardware_bridge_node` forces wheel and yaw velocity to zero while `is_charging_`, so the stationary dock cannot corrupt the fused heading.
12. **Battery current for dock detection** — the bridge publishes `abs(charging_current)` while charging and `0.0` otherwise (`SimpleChargingDock`).
13. **Docking server cmd_vel** — remapped to `/cmd_vel_docking` through twist_mux (priority 15).
14. **grid_map → OccupancyGrid convention** — [detail](docs/claude/architecture-invariants.md#inv-14). `og_col = nx - 1 - r`, `og_row = ny - 1 - c`, `flat_idx = og_row * nx + og_col`, and always `width = nx`, `height = ny`; swapping rotates the mask 90° and breaks Smac with "Start occupied".
15. **Robot config = SPARSE installed file over a TEMPLATE of defaults** — [detail](docs/claude/architecture-invariants.md#inv-15). Defaults live in `ros2/src/mowgli_bringup/config/mowgli_robot.yaml`; the installed `/ros2_ws/config/mowgli_robot.yaml` holds only install choices, calibration outputs and genuine overrides; `robot_config_util.load_robot_params` deep-merges `template ← backends/<HARDWARE_BACKEND>.yaml ← installed`. To restore a default, delete the key. A backend file only replaces existing defaults: no new keys, no `openmower_*`/`mavros_*` copy of a shared setting, and never seed backend values into the installed file. `lidar_enabled` has no template default, resolves from the config only (absent → `false`, equal to the GUI schema default); the ROS2 stack never reads the `LIDAR_ENABLED` env var.
16. **Wheel-slip dig detection lives in `hardware_bridge_node`** — [detail](docs/claude/architecture-invariants.md#inv-16). It is the only stuck-check that does not trust the wheels: worst-wheel tyre travel vs NET displacement of the GNSS-anchored fused pose, with fresh RTK-Fixed displacement as a false-positive veto; it stands down on poor receiver accuracy, on a GYRO-measured turn, or on stale inputs. On a dig the bridge hard-stops and drives a bounded reverse. A dig never marks any costmap cell, keepout, NO_GO cell or coverage hole: `map_server` records an inert proposal the operator accepts or rejects, and re-dig protection is `FollowStrip`'s session dig skip zone. Repeated digs latch `dig_escalated`, which only the charger, moving clear, or the operator (`~/clear_dig_escalation`) releases. Operators tune it through one knob, `dig_sensitivity`.

## What NOT to Do

Each linked entry in [`docs/claude/architecture-invariants.md`](docs/claude/architecture-invariants.md#what-not-to-do--full-text) explains the failure the rule prevents; read it before working near the rule.

**Platform and safety**

- Do NOT add ROS1 patterns (rosserial, roscore, catkin) — this is ROS2 only
- Do NOT use FastRTPS — Cyclone DDS is required
- Do NOT mock the database/firmware in integration tests — use real interfaces
- Do NOT send blade commands without firmware safety checks
- Do NOT hardcode GPS coordinates, dock poses, or NTRIP credentials
- Do NOT add a `locks:` block to `twist_mux.yaml` without first wiring a publisher in `hardware_bridge_node`; the real e-stop path is the `/hardware_bridge/emergency_stop` service — [why](docs/claude/architecture-invariants.md#no-twist-mux-locks).

**Localization and frames**

- Do NOT publish `map→odom` or `odom→base_footprint` from any node other than `fusion_graph_node` — [why](docs/claude/architecture-invariants.md#no-tf-owner).
- Do NOT re-introduce slam_toolbox, Kinematic-ICP, FusionCore or any ICP configuration/execution path — [why](docs/claude/architecture-invariants.md#no-slam).
- Do NOT use `base_link` as robot_base_frame in Nav2/robot_localization — use `base_footprint` (REP-105)
- Do NOT build a GPS wrong-fix gate on an unbounded "since last accepted fix" motion accumulator; compare the GPS step with bounded per-interval travel — [why](docs/claude/architecture-invariants.md#no-unbounded-gate).
- Do NOT give the stuck-receiver gate's two accumulators the same reset rule: the wheel-distance one resets only when lat/lon changes, the rotation one on every GPS message — [why](docs/claude/architecture-invariants.md#no-stuck-gate-reset).

**Coverage, controller and costmaps**

- Do NOT use RPP or MPPI for coverage — the coverage slot is FTCController fed the continuous path — [why](docs/claude/architecture-invariants.md#no-rpp-mppi-coverage).
- Do NOT re-introduce F2C turn planning (Dubins / CC-Dubins / Reeds-Shepp) into coverage — [why](docs/claude/architecture-invariants.md#no-f2c-turns).
- Do NOT use `StoppedGoalChecker` for `coverage_goal_checker` — use `mowgli_nav2_plugins/PathProgressGoalChecker` — [why](docs/claude/architecture-invariants.md#no-stopped-checker).
- Do NOT use the upstream `opennav_coverage` server; only `opennav_coverage_msgs` is linked into the workspace, and `mowgli_coverage` (Fields2Cover 3.0.0) is the planner — [why](docs/claude/architecture-invariants.md#no-opennav-server).
- Do NOT build headland ring paths on the BT side — the coverage server owns headland traversal — [why](docs/claude/architecture-invariants.md#no-bt-headland).
- Do NOT leave `controller_server.odom_topic` (or `docking_server.controller.odom_topic`) unset or `"odom"` — [why](docs/claude/architecture-invariants.md#no-odom-topic-default).
- Do NOT make FTC's obstacle DETECTION consult the global costmap, either to subtract or to add obstacles — [why](docs/claude/architecture-invariants.md#no-global-detection).
- Do NOT widen the turn fallback or the contour bypass into a general obstacle bypass, and do NOT give a new stage motion code outside the shared PIVOT/FOLLOWING execution path; everything either stage plans must use the check that will execute it — [why](docs/claude/architecture-invariants.md#no-wider-fallback).
- Do NOT restore FTC's `use_footprint_clearance: false` line model without re-reading why it went — [why](docs/claude/architecture-invariants.md#no-line-model).
- Do NOT count the robot's body more than once per consumer, and know each consumer's body model (Smac point check, F2C centreline, FTC footprint) before growing an obstacle. Do NOT add `custom_inscribed_radius` to the global inflation layer — [why](docs/claude/architecture-invariants.md#no-body-twice).
- Do NOT hardcode the robot's width or any chassis dimension; derive it through `robot_config_util`. Keep `chassis_safety_inset` (boundary only, default 0.0) and `obstacle_margin` (floored at `planning_obstacle_margin_floor`) separate — [why](docs/claude/architecture-invariants.md#no-chassis-hardcode).
- Do NOT put the dock body back on the lawn behind the dock pose, add it to `get_mowing_area`'s obstacles, or let it block a dock or an undock — [why](docs/claude/architecture-invariants.md#no-dock-body).
- Do NOT extend LiDAR-ignore corridors to anything automatic, drop their fail-safes, decide the rule by the side of the drawn line, remove the server-side `width_m` clamp, halve `width_m`, give the far-side rule a distance limit, or let `~/clear_map` clear them — [why](docs/claude/architecture-invariants.md#no-corridor).

**Dig detection and recovery**

- Do NOT make the dig detector trust a wheel-derived signal, re-measure its wheel side as chassis-centre distance or its map side as a sum of per-tick steps, gate it on `fusion_graph`'s covariance, or weaken the firmware `ANTIDIG_*` gate to compensate — [why](docs/claude/architecture-invariants.md#no-dig).
- Do NOT make a detected dig apply anything to the map on its own (`areas.dat`, keepout mask, NO_GO, coverage hole), and do NOT drop or move into a costmap the session dig skip zone that replaced the old keepout: `FollowStrip` cancels its coverage goal on a dig, `dig_skip_radius_m` stays derived (`robot_config_util.dig_skip_radius`), and every new consumer of `MapServerNode::AreaEntry::obstacles` must skip `pending` entries — [why](docs/claude/architecture-invariants.md#no-dig).
- Do NOT drop `~/promote_obstacle{pending_id}`'s refusal while the robot is within the accepted obstacle's keepout band, and do NOT size a dig proposal to the chassis (`dig_proposal_radius` is the wheel ruts) — [why](docs/claude/architecture-invariants.md#no-body-twice).
- Do NOT move the start-pose escape (`EscapeStartBlocked`) into the bridge, publish it past collision_monitor, drop its gates and bounds, or replace its last-motion direction with a fixed one — [why](docs/claude/architecture-invariants.md#no-start-escape).

**Robot config**

- Do NOT refer to `mower_width` — the param is `tool_width` — [why](docs/claude/architecture-invariants.md#no-mower-width).
- Do NOT copy pure defaults into the *installed* `mowgli_robot.yaml`; add a new default to the template — [why](docs/claude/architecture-invariants.md#no-installed-defaults).
- Do NOT re-introduce the `LIDAR_ENABLED` env-var fallback into the ROS2 launch files, add a template default for `lidar_enabled`, or un-gate `use_lidar_map_anchor` from `use_lidar` — [why](docs/claude/architecture-invariants.md#no-lidar-env).
- Do NOT reintroduce the hardcoded sim test polygon into `ros2/src/mowgli_map/config/map_server.yaml` — [why](docs/claude/architecture-invariants.md#no-sim-polygon).
- Do NOT use opennav_docking UndockRobot — use Nav2 BackUp behavior (isDocked() unreliable with GPS drift)
