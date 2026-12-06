---
paths:
  - "ros2/src/mowgli_nav2_plugins/**"
---

# mowgli_nav2_plugins: binding rules

Before changing files in `ros2/src/mowgli_nav2_plugins/`, read the **Binding rules** section of [`docs/claude/codemaps/mowgli_nav2_plugins.md`](../../docs/claude/codemaps/mowgli_nav2_plugins.md#binding-rules). It states these rules in full; this file only names them:

- [Invariant 5 — Coverage is never replanned around costmap obstacles](../../docs/claude/codemaps/mowgli_nav2_plugins.md#inv-5)
- [Invariant 8 — FTCController for coverage; RotationShim+RPP for transit](../../docs/claude/codemaps/mowgli_nav2_plugins.md#inv-8)
- [No `use_footprint_clearance: false` line model](../../docs/claude/codemaps/mowgli_nav2_plugins.md#no-line-model)
- [FTC obstacle detection reads the local costmap only](../../docs/claude/codemaps/mowgli_nav2_plugins.md#no-global-detection)
- [Turn fallback and contour bypass are the only sanctioned widenings](../../docs/claude/codemaps/mowgli_nav2_plugins.md#no-wider-fallback)
- [No RPP or MPPI for coverage](../../docs/claude/codemaps/mowgli_nav2_plugins.md#no-rpp-mppi-coverage)
- [No `StoppedGoalChecker` for coverage](../../docs/claude/codemaps/mowgli_nav2_plugins.md#no-stopped-checker)
