---
paths:
  - "ros2/src/mowgli_behavior/**"
---

# mowgli_behavior: binding rules

Before changing files in `ros2/src/mowgli_behavior/`, read the **Binding rules** section of [`docs/claude/codemaps/mowgli_behavior.md`](../../docs/claude/codemaps/mowgli_behavior.md#binding-rules). It states these rules in full; this file only names them:

- [Invariant 9 — Emergency auto-reset on dock](../../docs/claude/codemaps/mowgli_behavior.md#inv-9)
- [Invariant 10 — Undock via Nav2 BackUp](../../docs/claude/codemaps/mowgli_behavior.md#inv-10)
- [Start-pose escape (`EscapeStartBlocked`) gates](../../docs/claude/codemaps/mowgli_behavior.md#no-start-escape)
- [No opennav_docking `UndockRobot`](../../docs/claude/codemaps/mowgli_behavior.md#no-undock-robot)

Also binding here, stated in another codemap:

- [Invariant 16 — dig detection, the dig skip zone in `FollowStrip`, `DigObstructionGuard`](../../docs/claude/codemaps/mowgli_hardware.md#inv-16)
- [Dig detector and dig recovery rules](../../docs/claude/codemaps/mowgli_hardware.md#no-dig)
- [Dock body placement — `main_tree.xml` `BackOutOfStation`, `DockRobot` staging](../../docs/claude/codemaps/mowgli_map.md#no-dock-body)
