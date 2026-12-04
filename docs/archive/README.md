# FluidForge Public Archive

This directory holds archived validation benchmarks, benchmark runner scripts, and legacy example projects that are no longer part of the active `src/projects/` workspace.

Archived C# project files remain compiled by `tests/FluidForge.Tests/FluidForge.Tests.csproj` (not `src/FluidForge/FluidForge.csproj`) so regression tests continue to run and archived definitions stay API-compatible as the framework evolves, without cluttering `--list-projects` or production builds.

## Directory Layout

### `benchmarks/` — Validation & Optimizer Benchmarks

| Folder / File | Purpose |
|---|---|
| `benchmarks/BenchmarkBackstep/` | 3D backward-facing step OpenFOAM validation case (Driver & Seegmiller reattachment benchmark). |
| `benchmarks/BenchmarkManifold/` | 5-outlet internal-flow manifold OpenFOAM benchmark (pressure drop and flow distribution). |
| `benchmarks/BenchmarkNaca0012/` | 2D NACA 0012 airfoil SU2 / Gmsh validation case (NASA TMR benchmark). |
| `benchmarks/BenchmarkPipeBend90/` | 3D 90-degree pipe bend OpenFOAM validation case (Dean vortex / pressure-loss coefficient). |
| `benchmarks/BenchmarkPipeFriction/` | 3D straight pipe friction-factor OpenFOAM validation case (Princeton Superpipe reference). |
| `benchmarks/BenchmarkSuboffOpenFoam/` | 3D DARPA SUBOFF bare-hull external-flow OpenFOAM validation case. |
| `benchmarks/BenchmarkSuboffSu2/` | 3D DARPA SUBOFF bare-hull external-flow SU2 / Gmsh validation case. |
| `benchmarks/Naca2D/` | 2D NACA airfoil optimizer benchmark (Bayes, IDW baseline, and BoTorch multi-seed comparison). |
| `benchmarks/scripts/` | Archived server benchmark runners (`run_physics_benchmarks_on_server.sh`, `run_naca2d_benchmark.sh`, `run_b1_after_benchmark_on_server.sh`) and vascular gallery plotting scripts (`plot_vascular_gallery.py`, `plot_vascular_3d_gallery.py`). |

### Legacy Example Projects

| Folder / File | Purpose |
|---|---|
| `MantaAuv/` | Early 3D external-flow AUV hull optimization project (PicoGK + Gmsh + SU2). |
| `PipeBend90/` | Early 3D internal-flow pipe bend optimization project (OpenFOAM). |
| `TwoTierRingReference/` | Ring main with constant branches — conventional comparison part for the `TwoTierRing` showcase. |
| `MantaAuv_TestlaufBericht_v1.pdf` | Early test-run report for `MantaAuv`. |

## How to Re-Enable an Archived Project Locally

To run any archived project via the FluidForge CLI (`dotnet run --project src/FluidForge -- <ProjectName>`):

1. Copy the desired project folder into `src/projects/<ProjectName>/` (do not move it out of `docs/archive/` if you want the test suite to keep resolving it from the archive, or temporarily exclude the duplicate from `FluidForge.Tests.csproj` if you copy it locally so there are no duplicate C# type names in the test assembly).
2. If copying from `docs/archive/benchmarks/<ProjectName>/`, adjust the `$schema` relative paths in the copied JSON files up by one directory level:
   - `project.json` and `simulation.json`: `../../../../schemas/` -> `../../../schemas/`
   - `solvers/*.json`: `../../../../../schemas/` -> `../../../../schemas/`
   (Projects directly under `docs/archive/<ProjectName>/` already match the `src/projects/<ProjectName>/` depth.)
3. Build and verify discovery:
   ```powershell
   dotnet build FluidForge.sln
   dotnet run --project src\FluidForge --no-build -- --list-projects
   ```

## Archive Minimalism Policy

This policy applies both to this Git-tracked archive and to any local result archive:

- **Keep:** project source code (`.cs`), JSON configuration files (`project.json`, `simulation.json`, `solvers/*.json`), `README.md`, summary CSVs/logs (`results.csv`, `effective-config.json`, `simulation.log`, convergence histories), and at most the final winning geometry / ParaView visualization files.
- **Strip:** intermediate volume meshes, raw solver field dumps, restart directories, temporary working folders, and non-winning variant artifacts.
- **No internal hostnames or personal paths:** sanitize server aliases and local filesystem paths before committing archived configs or scripts.

Keeping archives minimal preserves full reproducibility and regression coverage without accumulating gigabytes of binary bloat.
