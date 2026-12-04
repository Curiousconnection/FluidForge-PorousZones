# Contributing to FluidForge

Thank you for your interest in contributing to FluidForge!

## Core Integrity Rule (for Humans & AI Agents)

> **Core Integrity Rule:** Project-specific modifications, workarounds, or hacks inside `src/FluidForge/` are **strictly forbidden**. All project-specific geometry, constraints, fitness formulas, and settings belong exclusively inside `src/projects/<Name>/`. If a genuinely problem-independent improvement or bugfix to `src/FluidForge/` core is needed, implement it on a dedicated feature branch with unit tests and merge it cleanly as a framework update — never silently patch core code to tune a single project.

## Local Build & Test

No CFD solvers or Linux server are required for local development and unit testing on Windows/Linux/macOS (only **.NET 9 SDK**):

```powershell
dotnet build FluidForge.sln
dotnet test FluidForge.sln --filter "Category!=Integration&Category!=AtlasV5"
dotnet run --project src\FluidForge --no-build -- --list-projects
dotnet run --project src\FluidForge --no-build -- TwoTierRing --print-config
```

## Where to Find Open Tasks

- **[`.plans/README.md`](.plans/README.md)** — Overview of active planning documents.
- **[`.plans/ROADMAP.md`](.plans/ROADMAP.md)** — Active milestones and release roadmap.
- **[`.plans/FUTURE_IMPROVEMENTS.md`](.plans/FUTURE_IMPROVEMENTS.md)** — Prioritized backlog of framework improvements, solver/optimizer ideas, and open issues.
- **`.plans/phase*.md`** — Detailed design and implementation notes for ongoing phases.

## Coding Conventions

- **Language:** Write all code, comments, tests, commit messages, and documentation in **English**.
- **Architecture boundaries:** `src/FluidForge/Core/` must remain free of references to `Projects`, `Solvers`, or `Kernels` (enforced by `ArchitectureBoundaryTests`).
- **Configuration & JSON Schemas:** Whenever you add or change a property in `SimulationConfig`, `ProjectConfig`, or `solvers/*.json` option classes:
  1. Regenerate schemas: `dotnet run --project src\FluidForge -- --export-schemas schemas`
  2. Document the key in [`docs/config-reference.md`](docs/config-reference.md) (verified by `HandbookCoverageTests`).
- **Tests:** Add or update xUnit tests in `tests/FluidForge.Tests/` for every bugfix or feature.

## Pull Request Checklist

- [ ] `dotnet build FluidForge.sln` succeeds with 0 errors.
- [ ] `dotnet test FluidForge.sln --filter "Category!=Integration&Category!=AtlasV5"` passes 100%.
- [ ] No project-specific logic leaked into `src/FluidForge/` (Core Integrity Rule respected).
- [ ] JSON schemas (`schemas/`) and [`docs/config-reference.md`](docs/config-reference.md) updated if config models changed.
- [ ] No absolute local machine paths, secrets, or generated `results/` artifacts committed.
