---
paths:
  - "ros2/src/mowgli_map/**"
---

# mowgli_map: binding rules

Before changing files in `ros2/src/mowgli_map/`, read the **Binding rules** section of [`docs/claude/codemaps/mowgli_map.md`](../../docs/claude/codemaps/mowgli_map.md#binding-rules). It states these rules in full; this file only names them:

- [Invariant 14 — grid_map → OccupancyGrid convention](../../docs/claude/codemaps/mowgli_map.md#inv-14)
- [Dock body placement and dock/undock exemptions](../../docs/claude/codemaps/mowgli_map.md#no-dock-body)
- [No sim test polygon in `map_server.yaml`](../../docs/claude/codemaps/mowgli_map.md#no-sim-polygon)
- [LiDAR-ignore corridors: the two rules](../../docs/claude/codemaps/mowgli_map.md#no-corridor)

Also binding here, stated in another codemap:

- [Invariant 16 — dig proposals are inert until the operator accepts them](../../docs/claude/codemaps/mowgli_hardware.md#inv-16)
- [Dig detector and dig recovery rules](../../docs/claude/codemaps/mowgli_hardware.md#no-dig)
