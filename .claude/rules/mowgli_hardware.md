---
paths:
  - "ros2/src/mowgli_hardware/**"
---

# mowgli_hardware: binding rules

Before changing files in `ros2/src/mowgli_hardware/`, read the **Binding rules** section of [`docs/claude/codemaps/mowgli_hardware.md`](../../docs/claude/codemaps/mowgli_hardware.md#binding-rules). It states these rules in full; this file only names them:

- [Invariant 11 — Zero-odom only when charging](../../docs/claude/codemaps/mowgli_hardware.md#inv-11)
- [Invariant 12 — Battery current for dock detection](../../docs/claude/codemaps/mowgli_hardware.md#inv-12)
- [Invariant 16 — Wheel-slip dig detection lives in `hardware_bridge_node`](../../docs/claude/codemaps/mowgli_hardware.md#inv-16)
- [Dig detector: references, measurement and map side-effects](../../docs/claude/codemaps/mowgli_hardware.md#no-dig)
