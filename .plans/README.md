# FluidForge Plans & Contributor Roadmap (`.plans/`)

This folder holds FluidForge's **active and upcoming technical plans**. Every document here is written so external contributors and AI assistants can immediately understand what is planned, why it matters, and exactly which files and interfaces to start from.

> **Historical plans** from completed Phases 1–4 are archived locally and excluded from the public repository so this directory stays concise and actionable.

---

## Active & Upcoming Plans

| Document | Topic | Status | Who Is It For? |
|---|---|---|---|
| [`ROADMAP.md`](ROADMAP.md) | High-level project vision, architecture principles, and milestone sequence | Active | Everyone — start here for the big picture |
| [`FUTURE_IMPROVEMENTS.md`](FUTURE_IMPROVEMENTS.md) | Curated post-release backlog of known limitations, bugfixes, and engineering improvements (with exact codebase entry points & difficulty tags) | Open | **Best starting point for external contributors** |
| [`phase4_6_vascular_physarum.md`](phase4_6_vascular_physarum.md) | Path B biological flow-network synthesizer (`PhysarumTopologySynthesizer`) supporting loops & anastomoses | Open | Contributors interested in vascular topology synthesis & graph algorithms |
| [`phase5_docker_container.md`](phase5_docker_container.md) | Optional Docker / Apptainer container images (`base` / `full`) for zero-friction setup | Open | Contributors interested in DevOps, HPC / Apptainer, and packaging |
| [`phase5_llm_code_evolution.md`](phase5_llm_code_evolution.md) | Phase 5 vision: LLM-driven C# geometry & topology evolution backed by FluidForge's deterministic verification harness | Concept / Open | Contributors interested in AI-assisted engineering & MCP/diagnostics interfaces |

---

## How to Pick Up a Task & Contribute

1. **Choose a scoped item** from [`FUTURE_IMPROVEMENTS.md`](FUTURE_IMPROVEMENTS.md) or one of the phase plans above. Each entry lists the exact C#/Python files, interfaces, and test suites involved.
2. **Verify your local setup** (no Linux CFD solvers are required for unit tests):
   ```powershell
   dotnet build FluidForge.sln
   dotnet test FluidForge.sln --filter "Category!=Integration&Category!=AtlasV5"
   ```
3. **Respect the Core vs. Project Architecture Boundary:**
   - Keep `src/FluidForge/` strictly **problem-independent** — never put project-specific hacks or tuning shortcuts into the core framework.
   - Put every concrete component or study in its own folder under `src/projects/<Name>/` (see [`docs/creating-a-project.md`](../docs/creating-a-project.md)).
   - Develop core features and bugfixes on a dedicated branch with unit tests (`ArchitectureBoundaryTests`, `PresetAndSchemaTests`, and `HandbookCoverageTests` guard architecture and documentation consistency automatically).
4. **Update documentation & schemas when adding settings:**
   - Adding a JSON configuration property requires updating `docs/config-reference.md` and regenerating the corresponding file in `schemas/` (enforced automatically by `HandbookCoverageTests` and `PresetAndSchemaTests`).
5. **Open a Pull Request** referencing the plan item you implemented, including unit tests and verification output.
