---
paths:
  - "ros2/src/mowgli_coverage/**"
  - "ros2/scripts/sync_workspace_packages.sh"
---

# mowgli_coverage: binding rules

Before changing files in `ros2/src/mowgli_coverage/`, read the **Binding rules** section of [`docs/claude/codemaps/mowgli_coverage.md`](../../docs/claude/codemaps/mowgli_coverage.md#binding-rules). It states these rules in full; this file only names them:

- [Invariant 7 — Multi-area coverage = explicit segments from `plan_coverage`](../../docs/claude/codemaps/mowgli_coverage.md#inv-7)
- [No F2C turn planning](../../docs/claude/codemaps/mowgli_coverage.md#no-f2c-turns)
- [No upstream `opennav_coverage`](../../docs/claude/codemaps/mowgli_coverage.md#no-opennav-server)
- [The coverage server owns headland traversal](../../docs/claude/codemaps/mowgli_coverage.md#no-bt-headland)

Also binding here, stated in another codemap:

- [Dock body placement — `coverage_server` reads `dock_body` from `transit_geometry`](../../docs/claude/codemaps/mowgli_map.md#no-dock-body)
