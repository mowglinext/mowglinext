# AGENTS.md

Repository-local working rules for code agents.

## Where the repository index lives

These files are the maintained map of the tree — read the relevant one before changing code, instead of grepping blind. They apply to every agent, not only Claude.

- [`CLAUDE.md`](CLAUDE.md) — safety rules, monorepo layout, architecture invariants, "what NOT to do".
- Per-tree notes: [`ros2/CLAUDE.md`](ros2/CLAUDE.md), [`gui/CLAUDE.md`](gui/CLAUDE.md), [`firmware/CLAUDE.md`](firmware/CLAUDE.md), [`install/CLAUDE.md`](install/CLAUDE.md), [`docker/CLAUDE.md`](docker/CLAUDE.md), [`sensors/CLAUDE.md`](sensors/CLAUDE.md).
- [`docs/claude/doc-index.md`](docs/claude/doc-index.md) — which document is authoritative and which is a historical record.
- [`docs/claude/codemaps/`](docs/claude/codemaps/) (per-package file maps), [`ros-interfaces.md`](docs/claude/ros-interfaces.md) (every topic/service/action/TF), [`parameters.md`](docs/claude/parameters.md) (every config key and its default), [`testing-ci.md`](docs/claude/testing-ci.md) (every test and the CI job that gates it).

Repository ownership and agent reports

Each repository owns its code, documentation, tests, audits, logs, and validation reports.

Before working in ros2/src/external/<submodule>/, read and follow that submodule's AGENTS.md, including its required reporting and artifact locations.

Never store submodule-specific reports or evidence in MowgliNext. Follow the paths defined by the submodule's own agent instructions.

MowgliNext retains only its own reports and cross-repository integration summaries, referencing submodule evidence instead of duplicating it.

Keep temporary logs, build outputs, and intermediate artifacts outside version control. Do not generate large evidence archives unless explicitly requested.

## ROS2 formatting

- Any change under `ros2/` that touches C++ source or headers (`.cpp`, `.hpp`, `.h`) must be `clang-format` clean before finishing.
- **`ros2/` is the whole scope — do not apply this to C++ elsewhere.** `sensors/gps/mowgli_gnss_bridge` is C++ that `ros2/scripts/format.sh` has never walked (its `find` starts at `ros2/src/`), so it follows ament's uncrustify profile instead and its `CMakeLists.txt` keeps that linter enabled. Running clang-format there restyles ~180 lines and then fails CI. See [`sensors/CLAUDE.md`](sensors/CLAUDE.md).
- Use **clang-format 18** and the repository style file. CI installs `clang-format-18`, `ros2/scripts/format.sh` expects major 18 (it only *warns* on a mismatch) and `ros2/.pre-commit-config.yaml` pins `v18.1.8` — any other major reformats lines CI never asked about, and the opt-in `.githooks/pre-push` hook will amend them into a `chore: auto-format C++ files` commit.

```bash
clang-format -i -style=file:ros2/.clang-format <touched-files>
```

- Before concluding work on `ros2/` files, verify formatting explicitly. Preferred check — this mirrors the CI job `Formatting (clang-format)`, which gates only the **changed lines** against the merge-base with `origin/main` (yes, `main`, even though PRs target `dev`):

```bash
git clang-format --style=file:ros2/.clang-format \
  --diff "$(git merge-base origin/main HEAD)" -- <touched-files>
```

- If `origin/main` is unavailable locally, at minimum run:

```bash
clang-format -n -style=file:ros2/.clang-format <touched-files>
```

## Non-root builds and tools

- Never build as `root`.
- Never run `pio`, `platformio`, `colcon`, `cmake`, `make`, `ninja`, `go`, `yarn`, `npm`, formatters, or generated-file workflows as `root`.
- Always use the normal project user so the repository does not accumulate root-owned files.
- If a previous run created root-owned artifacts, fix ownership or remove those artifacts before continuing.

Ne modifie, ne crée et ne supprime aucun fichier sans mon autorisation explicite. Avant toute commande susceptible d’écrire sur le disque, demande mon accord.Tu ne fais que des proposition et c'est moi qui fait.Je te rappelle ussi que deux instances de sim_full_system.launch.py. tourne l'une avec debug a fale dans un terminal externe et l'autre avec debug = true dans VsCode et que les fichiers .launch .wdf .json .yaml ne sont pas du soft
