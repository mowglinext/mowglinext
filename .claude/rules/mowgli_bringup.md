---
paths:
  - "ros2/src/mowgli_bringup/**"
---

# mowgli_bringup: binding rules

Before changing files in `ros2/src/mowgli_bringup/`, read the **Binding rules** section of [`docs/claude/codemaps/mowgli_bringup.md`](../../docs/claude/codemaps/mowgli_bringup.md#binding-rules). It states these rules in full; this file only names them:

- [Invariant 13 — Docking server cmd_vel through twist_mux](../../docs/claude/codemaps/mowgli_bringup.md#inv-13)
- [No `twist_mux` `locks:` without a publisher](../../docs/claude/codemaps/mowgli_bringup.md#no-twist-mux-locks)
- [`controller_server.odom_topic` must be set](../../docs/claude/codemaps/mowgli_bringup.md#no-odom-topic-default)

Also binding here, stated in another codemap:

- [Invariant 5 — obstacle handling and the `keepout_filter` costmap order](../../docs/claude/codemaps/mowgli_nav2_plugins.md#inv-5)
- [Invariant 8 — Nav2 base + overlay params, controller slots](../../docs/claude/codemaps/mowgli_nav2_plugins.md#inv-8)
- [No RPP or MPPI for coverage](../../docs/claude/codemaps/mowgli_nav2_plugins.md#no-rpp-mppi-coverage)
- [No `use_footprint_clearance: false` line model](../../docs/claude/codemaps/mowgli_nav2_plugins.md#no-line-model)
- [FTC obstacle detection reads the local costmap only](../../docs/claude/codemaps/mowgli_nav2_plugins.md#no-global-detection)
- [No `StoppedGoalChecker` for coverage](../../docs/claude/codemaps/mowgli_nav2_plugins.md#no-stopped-checker)
- [Dock body placement — `robot_config_util.dock_body_extents`, `dock_no_pivot_distance_m`](../../docs/claude/codemaps/mowgli_map.md#no-dock-body)
