---
paths:
  - "ros2/src/fusion_graph/**"
---

# fusion_graph: binding rules

Before changing files in `ros2/src/fusion_graph/`, read the **Binding rules** section of [`docs/claude/codemaps/fusion_graph.md`](../../docs/claude/codemaps/fusion_graph.md#binding-rules). It states these rules in full; this file only names them:

- [Invariant 1 — Localizer = `fusion_graph`, sole and default](../../docs/claude/codemaps/fusion_graph.md#inv-1)
- [No slam_toolbox, Kinematic-ICP or FusionCore](../../docs/claude/codemaps/fusion_graph.md#no-slam)
- [No GPS wrong-fix gate with an unbounded accumulator](../../docs/claude/codemaps/fusion_graph.md#no-unbounded-gate)
- [Stuck-receiver gate: two different reset semantics](../../docs/claude/codemaps/fusion_graph.md#no-stuck-gate-reset)
