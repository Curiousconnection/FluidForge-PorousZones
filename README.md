# FluidForge — Automated CFD Shape Optimization

## Preface

Inspired by various ideas across the internet and in publications — not least by LEAP 71 — I really wanted to explore what an optimization framework could look like that generates and optimizes complex shapes purely through code, completely independent of bulky CAD programs and cumbersome GUI menus.
What mattered most to me was keeping the optimization pipeline free from proprietary third-party black boxes so it can scale to arbitrary complexity. There are no artificial limits on the number of parameters, the objective function, model complexity, runtime, or choice of algorithm. Looking ahead, the long-term vision is to hook up a neural network / LLM that writes the C# geometry code for PicoGK itself, while taking over the evaluation of $n$-dimensional optimization problems that are far too complex for deterministic brute-force methods.

Of course, a lot of this was built with the help of AI — I'm not a software developer by trade, and that's why I'm very open to feedback and constructive criticism.

### How it works

You describe the shape you want to optimize in C# code and define the variables you want the optimizer to tune — for example length and height, or much more complex mathematical functions (in theory, you could just as well optimize a Mandelbrot set, for whatever reason you might want to do that). Next, you define passive parameters that aren't tuned directly but result from the generated shape, such as volume, surface area, or frontal area.
Then you decide what objective function (`Objectives` / `Fitness`) the algorithm should optimize for — plus optional constraints. Here you really have to think carefully about what you actually want. A classic example would be `Fitness = Volume / Drag` (i.e., maximizing volume while keeping drag as low as possible), or a multi-objective Pareto optimization (e.g., minimizing pressure drop while minimizing outlet flow imbalance via `BoTorch` `qLogNEHVI` or `pymoo` `NSGA-II`) so you can inspect the full trade-off front and pick the best compromise.

Now you send your component through the optimization loop, and at the end the algorithm outputs the parameter values that achieve the best score (fitness) among all feasible designs:

`--> "Our component works best at 30 cm length and 5 cm height to achieve the optimal ratio of volume to drag."`
And you immediately get the printable `.stl` model right along with it!

The optimization algorithms and the physics solvers are modular and interchangeable, while the underlying principle stays the same. You can choose between native C# **Bayesian Optimization** (`Bayes`, default) and an **Inverse-Distance-Weighting baseline** (`IdwBaseline`), or hybrid Python optimizers (**`BoTorch`** `qLogEI` / `qLogNEHVI` and **`pymoo`** `NSGA-II`) for single- and multi-objective Pareto optimization. You can calibrate your complexity level along the classic trade-off: **Speed vs. Accuracy**. Running at lower accuracy saves expensive CFD compute time while still evaluating every candidate with real physics and validating the best results at the end. I try to keep the core framework as problem-independent as possible; it supports 2D and 3D external aerodynamics (`External2D`, `External3D`), 3D internal flow (`Internal3D`), and organic branched-channel **Vascular 3D routing** (showcased by the `TwoTierRing` 1-to-20 distributor ring).

For all the technical details, check out the guides and `.md` files linked below. They cover everything you need to know about configuration and settings. (And hallelujah, there are a lot of them by now — I even lost track myself in a few places, which is why we now have physics presets like `External3D:Turbulent:StandardRans` and `Internal3D:Turbulent:StandardRans` so you can get started with just a handful of settings and only touch the deep knobs when you want to.)

For my work so far, I have used **SU2**, **Gmsh**, and **OpenFOAM** (`Internal3D` / Vascular 3D / `TwoTierRing`) for meshing and CFD simulation. The 3D geometry kernel is **PicoGK** (paired with **`LEAP71_ShapeKernel`** for implicit pipes and ducts and `Kernels.Vascular` for organic branched networks), the 2D kernel is **`Planar2D`**, and optimization supports both native C# (`Bayes`, `IdwBaseline`) and hybrid Python backends (**`BoTorch`** / **`pymoo`**)!

I'm happy about any ideas, feedback, and interest!

~ Leonardo Pleißner

---

## Technical Overview

FluidForge is a code-first optimization framework that couples parametric C# geometry generation (3D voxel modeling via PicoGK, implicit/lattice pipe & duct generation via `LEAP71_ShapeKernel`, and analytical 2D contours via `Planar2D`), automated meshing (`Gmsh`, `snappyHexMesh`, `cfMesh`), and CFD flow solving (`SU2` and `OpenFOAM` for `Internal3D` / `PipeBend90` and optional `External3D`) with online Bayesian optimization (`Bayes`), an inverse-distance-weighted baseline (`IdwBaseline`), hybrid Python optimizers (`BoTorch` `qLogEI`/`qNEHVI`, `pymoo` `NSGA-II`), and Two-Stage Multi-Fidelity screening (`TwoStageFilter`).

Every project lives in its own folder under `src/projects/<Name>/` with clean JSON configuration files, curated physics presets, and JSON Schema autocomplete for VS Code.

## 5-Minute Quickstart

1. **Create a new project** from the 3D, 2D, Internal3D, or Vascular3D template:
   ```powershell
   .\scripts\new-project.ps1 MyComponent                      # External 3D (PicoGK -> Gmsh 3D -> SU2)
   .\scripts\new-project.ps1 MyAirfoil -Template 2D         # External 2D (Planar2D -> Gmsh 2D -> SU2)
   .\scripts\new-project.ps1 MyPipe -Template Internal3D    # Internal 3D (PicoGK / ShapeKernel -> OpenFOAM)
   .\scripts\new-project.ps1 MyManifold -Template Vascular3D # Organic branched channels (docs/vascular-routing.md)
   ```
2. **Edit geometry, fitness, and parameters:**
   - Parameters & bounds (`project.json`, Single Source of Truth)
   - Geometry (`<Name>GeometryGenerator.cs`)
   - Objective function (`<Name>FitnessCalculator.cs`, framework maximizes `Fitness`)
   - Preset & overrides (`simulation.json`, e.g. `"Preset": "External3D:Turbulent:StandardRans"`)
3. **Verify configuration & run unit tests locally (no CFD solvers needed):**
   ```powershell
   dotnet build FluidForge.sln
   dotnet test FluidForge.sln --filter "Category!=Integration"
   dotnet run --project src\FluidForge --no-build -- MyComponent --print-config
   dotnet run --project src\FluidForge --no-build -- MyComponent --smoke-test
   ```
4. **Deploy and run on the Linux compute server:**
   - **First-Time Server Setup:** Run [`src/FluidForge/setup_server.sh`](src/FluidForge/setup_server.sh) once on a fresh Ubuntu server (rootless, installs Miniforge3 into `~/miniconda`, `conda-forge` packages, SU2, MPICH, Gmsh, PicoGK, .NET 9, and `opt-py`). Configure an SSH host alias + key in `~/.ssh/config` and enter the alias once as default of `$Server` in [`scripts/sim.ps1`](scripts/sim.ps1). See [`scripts/README.md`](scripts/README.md) for details.
   ```powershell
   .\scripts\sim.ps1 doctor -Project MyComponent
   .\scripts\sim.ps1 run    -Project MyComponent
   .\scripts\sim.ps1 log
   .\scripts\sim.ps1 fetch  -Project MyComponent
   ```

## Physics & Workflow Presets

Instead of tuning dozens of solver and meshing knobs manually, `simulation.json` can select a curated Layer 1.5 preset (`Domain:FlowRegime:Accuracy`, e.g. `External3D:Turbulent:StandardRans`; all current presets are `Turbulent`, steady, incompressible and isothermal):

> **The presets are still experimental.** Only the highest level (`VerificationFine`) was checked for plausibility against literature. What each preset is valid for: [validity table](docs/physics-presets.md#21-validity).

| Domain \ Accuracy | `FastConcept` | `StandardRans` | `VerificationFine` |
|---|---|---|---|
| `External2D` | 2D manual 1.5x mesh, $y^+ \approx 1.5$, 200c farfield | 2D auto-calibrated (5%), $y^+ \approx 1.0$, 500c farfield | 2D manual 0.5x mesh, $y^+ \approx 0.8$, 10k SU2 iters |
| `External3D` | 3D manual 1.5x mesh, prism $y^+ \approx 2.0$, fast budget (OpenFOAM: blockwise convergence, 30% trailing avg) | 3D auto-calibrated (5%), prism $y^+ \approx 1.5$, Top-3 verify (OpenFOAM: blockwise convergence, 30% trailing avg) | 3D manual 0.8x mesh, prism $y^+ \approx 1.0$, DetailBox on (OpenFOAM: wall functions, $y^+ \approx 30$, 30% trailing avg) |
| `Internal3D` | OpenFOAM auto-sized ($D_h$, 10 cells/$D_h$), auto layers, $y^+ \approx 50$, blockwise convergence, 30% trailing avg | OpenFOAM auto-calibrated (5%, 20 cells/$D_h$), auto layers, $y^+ \approx 50$, blockwise convergence, 30% trailing avg | OpenFOAM 32 cells/$D_h$, auto layers, $y^+ \approx 30$, 2nd-order turb., blockwise convergence, 30% trailing avg |

> **Literature agreement of `VerificationFine` (2026-11):** NACA 0012 $C_D$ +1.0 % (0°) / +2.1 % (10°), straight pipe friction +1.5 %, DARPA SUBOFF drag +1.3 % (OpenFOAM) / -1.5 % (SU2), and 5-outlet `BenchmarkManifold` flow-distribution validation. Higher accuracy on smooth bodies is possible with wall-resolved OpenFOAM layers, see [Wall-resolved option](docs/physics-presets.md#23-wall-resolved-openfoam-layers-expert-option-not-a-preset).

Inspect presets and effective values anytime via CLI:
```powershell
dotnet run --project src\FluidForge -- --dump-preset
dotnet run --project src\FluidForge -- --dump-preset External3D:Turbulent:StandardRans
```

## Documentation (`docs/` & Guides)

- **[Creating a New Project (`docs/creating-a-project.md`)](docs/creating-a-project.md)** — 2D/3D quickstart, `project.json` Single Source of Truth, geometry, fitness, and local checks.
- **[Physics Presets & Configuration Layers (`docs/physics-presets.md`)](docs/physics-presets.md)** — Preset matrix, Layer 1–4 precedence, `--print-config`, `--dump-preset`, and VS Code JSON Schemas (`schemas/`).
- **[Server Workflow (`docs/server-workflow.md`)](docs/server-workflow.md)** — Deploying, monitoring, fetching, resuming, calibrating, and rechecking with `scripts/sim.ps1`.
- **[Server, Deployment & Setup Guide (`scripts/README.md`)](scripts/README.md)** — SSH key setup, one-time rootless `setup_server.sh`, deployment internals, and troubleshooting.
- **[Configuration Reference (`docs/config-reference.md`)](docs/config-reference.md)** — Exhaustive key-by-key reference for `simulation.json`, `project.json`, `solvers/su2.json`, `solvers/gmsh.json`, and `solvers/openfoam.json`.
- **[Project Folder Overview (`src/projects/README.md`)](src/projects/README.md)** — Templates (`_Template3D`, `_Template2D`, `_TemplateInternal3D`, `_TemplateVascular3D`) and showcase project (`TwoTierRing`); see [`docs/archive/README.md`](docs/archive/README.md) for benchmarks, comparison parts, and archived legacy examples.
- **[Vascular Routing (`docs/vascular-routing.md`)](docs/vascular-routing.md)** — New organic branched-channel part (manifold, cooling channels) in 5 steps, without touching the routing kernel.
- **[3D Geometry Kernel: PicoGK (`src/FluidForge/Kernels/PicoGk/README.md`)](src/FluidForge/Kernels/PicoGk/README.md)** — Voxel modeling (`Lattice`, `Voxels`, `Mesh`, `Offset`, `StlSmoother`).
- **[2D Geometry Kernel: `Planar2D` (`src/FluidForge/Kernels/Planar2D/README.md`)](src/FluidForge/Kernels/Planar2D/README.md)** — Analytical 2D contours (`Shape2D`, `Lattice2D`, corner detection).
- **[Architecture & Developer Guide (`src/FluidForge/README.md`)](src/FluidForge/README.md)** — Clean architecture, interfaces, pipeline internals, and test suite.
- **[Local Override Escape Hatch (`config/README.md`)](config/README.md)** — Machine-specific `*.local.json` rules.
- **[Third-Party Notices (`THIRD_PARTY_NOTICES.md`)](THIRD_PARTY_NOTICES.md)** — PicoGK, LEAP 71 ShapeKernel, Clipper2, SU2, OpenFOAM, Gmsh, MPICH, BoTorch, and pymoo licenses.

## Roadmap & Contributing

Contributions, bug reports, and ideas are welcome!
- **[Contributing Guide (`CONTRIBUTING.md`)](CONTRIBUTING.md)** — Local build/test commands, Core Integrity Rule, coding conventions, and PR checklist.
- **[Planning & Roadmap (`.plans/README.md`)](.plans/README.md)** — Active milestones ([`.plans/ROADMAP.md`](.plans/ROADMAP.md)) and prioritized backlog ([`.plans/FUTURE_IMPROVEMENTS.md`](.plans/FUTURE_IMPROVEMENTS.md)).

## License

Licensed under the [MIT License](LICENSE). See [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md) for third-party components.
