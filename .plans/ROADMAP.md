# FluidForge Roadmap

> **Status:** Phases 1–4 and public release preparation are complete (core engine, physics presets & literature validation benchmarks, general 3D vascular routing engine, the `TwoTierRing` showcase, and repository cleanup). Open engineering work is tracked in [`FUTURE_IMPROVEMENTS.md`](FUTURE_IMPROVEMENTS.md) and the Phase 4.6 / Phase 5 plans below.

---

## 1. Strategic Vision

**FluidForge** is a lean, physically verifiable, code-first open-source platform for computational engineering and automated shape optimization (inspired by LEAP 71 / Noyron, `PicoGK` + `LEAP71_ShapeKernel`, and LLM-driven code evolution):

- **Core Focus:** Complex, topologically variable, 3D-printable **internal fluidics** (manifolds, cooling channels, organic vascular trees) built with **`PicoGK` + `LEAP71_ShapeKernel` + `OpenFOAM`**, complemented by a NASA-TMR-validated 2D/3D **external aerodynamics/hydrodynamics** pipeline powered by **`SU2`** and **`OpenFOAM`**.
- **Verifiable Engineering Harness:** Deterministic automated gates (`--smoke-test`, `checkMesh`, boundary-layer coverage, mass balance, $y^+$, steady/unsteady convergence judging, GCI mesh independence, champion Bouncer verification, and configuration fingerprinting) ensure physically sound results — both for engineers today and as a verification backend for **LLM-assisted topology/code evolution** in Phase 5.
- **Core vs. Project Separation:** `src/FluidForge/` stays strictly problem-independent and domain-neutral; every concrete part lives self-contained under `src/projects/<Name>/`.

---

## 2. Architecture Principles

| Principle | Current Implementation |
|---|---|
| **Objectives, Constraints & Optimizers** | Separate pre-CFD and post-CFD constraints; single- and multi-objective (Pareto). Built-in C# `Bayes` as zero-dependency default, plus optional JSON Ask/Tell bridge to Python (`BoTorch` `qLogEI` / `qLogNEHVI`, `pymoo` `NSGA-II`). |
| **Dual CFD Solvers** | **OpenFOAM** (`snappyHexMesh` + `simpleFoam`) for `Internal3D` and optional `External3D`; **SU2** (`Gmsh` + `SU2_CFD`) for `External2D`, local Windows/Linux testing, and optional `External3D` / compressible flows. |
| **Presets with Full Transparency** | 3x3 preset matrix (`External2D`/`External3D`/`Internal3D` x `FastConcept`/`StandardRans`/`VerificationFine`) so new projects start with ~10–15 JSON keys, while every low-level knob stays overridable and audited via `effective-config.json` & `--print-config`. |
| **Multi-Stage Extensibility** | `Core/` is physics- and geometry-neutral. `SolverStage[]` and `ModelRecord.Artifacts` already lay the foundation for multi-case CFD and future CFD+FEM pipelines. |

---

## 3. Milestone Overview

```text
  [Done] Phases 1–3.5: Clean Core, Presets, ShapeKernel, OpenFOAM, BoTorch/pymoo, Multi-Fidelity
                                        |
                                        v
  [Done] Phase 4: Literature Benchmarks, General 3D Vascular Engine v5 & TwoTierRing Showcase
         - Literature validation: NACA 0012, DARPA SUBOFF (OpenFOAM & SU2),
           Straight Pipe Friction, 5-Outlet Manifold, Naca2D 3-seed optimizer study
         - General 3D vascular routing engine (Geodesic BOT + Variational Elastic Splines)
         - TwoTierRing 1-to-20 distributor showcase & technical report
                                        |
                                        v
  [Done] Public Release Preparation
         - Archived benchmarks & legacy projects, cleaned scripts & docs, solver rename
           (Solvers/Su2 + Solvers/Common), 30% trailing window preset rollout,
           AutoStop 2D hypervolume fix, and zero-risk core bugfixes
                                        |
                                        v
  [Open] Post-Release Improvements & Community Contributions -> FUTURE_IMPROVEMENTS.md
         - Vascular thick-branch junction seam fix, snappyHexMesh layer/y+ robustness,
           BoTorch failure-aware GP, C# multi-objective Bayes, multi-simulation config,
           built-in result compaction
                                        |
                                        v
  [Open] Phase 4.6: Physarum Flow-Network Synthesizer (Loops / Anastomoses)
         -> phase4_6_vascular_physarum.md
         - Plugs directly into IVascularTopologySynthesizer alongside Geodesic BOT
                                        |
                                        v
  [Open] Phase 5: Containerization & LLM-Driven Topology / Code Evolution
         -> phase5_docker_container.md        (Optional Docker / Apptainer toolchain)
         -> phase5_llm_code_evolution.md      (MCP/Diagnostics facade, SHA gate, OpenEvolve)
```

---

## 4. Planned Future Milestones (Open for Contributions)

| Milestone | Plan Document | Status | Best Starting Point |
|---|---|---|---|
| **Post-Release Engineering Backlog** | [`FUTURE_IMPROVEMENTS.md`](FUTURE_IMPROVEMENTS.md) | Open | Great entry point for external contributors (tagged by difficulty) |
| **Phase 4.6 — Physarum Vascular Networks** | [`phase4_6_vascular_physarum.md`](phase4_6_vascular_physarum.md) | Open | `src/FluidForge/Kernels/Vascular/IVascularTopologySynthesizer.cs` |
| **Phase 5 — Docker / Apptainer Toolchain** | [`phase5_docker_container.md`](phase5_docker_container.md) | Open | `src/FluidForge/setup_server.sh`, `scripts/optimizers/environment_opt.yml` |
| **Phase 5 — LLM Code Evolution** | [`phase5_llm_code_evolution.md`](phase5_llm_code_evolution.md) | Concept / Open | `src/FluidForge/Core/Pipeline/WorkflowController.cs`, `src/FluidForge/Cli/` |
| **Future — Structural FEM Coupling (`CalculiX`)** | Parked (post-Phase 5) | Architectural hooks ready | `SolverStage[]`, `ModelRecord.Artifacts`, prefixed metrics (`Fem_*`) |

---

## 5. Multi-Physics & FEM Readiness

Structural FEM coupling (e.g. `CalculiX`) and multi-case CFD runs (such as bidirectional flow or multi-operating-point evaluation) are intentionally deferred until after the initial release, while keeping the required architectural boundaries protected by unit tests (`ArchitectureBoundaryTests`):

1. `src/FluidForge/Core/` remains strictly independent of geometry kernels and physics solvers.
2. Sequential `SolverStage[]` execution (`src/FluidForge/Core/Models/SolverStage.cs`, `WorkflowController.cs`) already supports chained solver stages with shared meshers.
3. Prefixed metric keys (e.g. `Su2_*`, `OpenFoam_*`, future `Fem_MaxVonMises`, `Fem_MaxDisplacement`) plug directly into constraints, objectives, and Pareto reporting.
4. Multi-patch boundary exports (`inlet`, `outlet`, `wall`) extend naturally to mechanical boundary zones (`mount`, `load_surface`).
