# Phase 4.6: Biological Flow-Network Topology Synthesizer (`PhysarumTopologySynthesizer`, Path B)

> **Status:** Planned post-release extension (not yet implemented).  
> **Prerequisites:** The general 3D vascular engine is implemented and verified — including Path A (`GeodesicBotTopologySynthesizer`), the `IVascularTopologySynthesizer` interface, the graph-capable `VariationalSplineOptimizer`, the graph-based `VascularHydraulics1D` solver, and `VascularVoxelBuilder`.  
> **Goal:** Complement **Path A** (continuous 3D geodesic branched-optimal-transport trees, ideal for Bayesian optimization via `BoTorch qNEHVI`) with a switchable second topology synthesizer (**Path B**) — a **biologically inspired, self-organizing flow network** (*Physarum polycephalum* slime-mold & vascular adaptation following Tero et al., *Science* 2010 and Hu & Cai, *PRL* 2013). Without assuming a tree topology upfront, Path B grows organic vascular networks — including optional cross-connections and anastomoses (loops) — around arbitrary 3D obstacles purely from flow physics.

---

## 1. Scientific Principle & Seamless Integration with the Vascular Engine

1. **Zero Topological Prior:** The navigable 3D design space ($\phi_{\text{clear}}(\mathbf{x}) \ge r_{\min} + t_{\text{wall}}$) is populated with a regular BCC/tetrahedral or Voronoi 3D support graph $G_0 = (V_0, E_0)$ (~800–2,500 nodes, ~4,000–12,000 edges). All inlet and outlet ports are connected directly to their nearest free support nodes.
2. **Flow Adaptation (Poiseuille / Murray Dynamics):**
   - In each adaptation step ($k = 1 \dots K_{\text{adapt}}$, typically 40–80 iterations, pure C# using a sparse conjugate-gradient solver in < 60 ms), the nodal pressure distribution is solved:
     $$\sum_{j \in N(i)} \frac{D_{ij}}{L_{ij}}(p_i - p_j) = q_i \qquad \text{(ports: } q_{\text{in}} > 0,\; q_{\text{out}} < 0\text{)}$$
   - Tube conductivities $D_{ij}$ then adapt proportionally to the flow rate $Q_{ij} = \frac{D_{ij}}{L_{ij}}(p_i - p_j)$:
     $$\frac{\mathrm{d}D_{ij}}{\mathrm{d}t} = f(|Q_{ij}|) - \mu\,D_{ij}, \qquad f(Q) = \frac{Q^\gamma}{1 + Q^\gamma} \;\text{or}\; Q^\gamma$$
   - **Emergent morphology controlled solely by the adaptation exponent $\gamma$ (`PhysarumGamma`) and load-case fluctuations (`AnastomosisStrength`):**
     - $\gamma > 1.2$: strong competition causes unused branches to decay completely, yielding an **emergent, obstacle-avoiding 3D vascular tree** without any clustering heuristics.
     - $\gamma \in [0.85, 1.15]$ or deterministic/alternating outlet pressure pulses (`AnastomosisStrength > 0`): yields **emergent cross-connections and pressure-equalizing loops (anastomoses)**, analogous to leaf venation or coronary arteries.
3. **Seamless Handoff to the Existing Vascular Pipeline:**
   - Pruning weak edges ($D_{ij} < \epsilon_{\text{prune}}$), contracting degree-2 chains into single edges, and collapsing very short edges directly produces a compact `VascularTopologyGraph`.
   - **Everything downstream reuses the existing engine unchanged:**
     1. `VariationalSplineOptimizer` (L-BFGS + augmented Lagrangian) smooths all edges and junctions (including loops) into $C^2$ B-splines with guaranteed obstacle and clearance margins.
     2. `VascularHydraulics1D` (already a general graph nodal-pressure solver) evaluates pressure drop and flow distribution accurately, including closed loops.
     3. `VascularVoxelBuilder` sweeps each edge once with a rotation-minimizing frame (RMF) and smooth junction blending.

---

## 2. Project Configuration & DNA Parameters (`project.json`)

- Add a synthesizer selector under `OptimizationTargets` (usable across all vascular projects, including `_TemplateVascular3D` and custom user manifolds):
  - `"TopologySynthesizer": 0` — **Path A (`GeodesicBot`, default — smooth response surface ideal for `BoTorch`)**
  - `"TopologySynthesizer": 1` — **Path B (`Physarum`, fully emergent — trees & looped networks)**
- Additional optional design-space (DNA) parameters active in Path B mode:
  - `PhysarumGamma` (`[0.85, 1.65]`): controls the continuous transition from meshed looped networks to lean trees.
  - `AnastomosisStrength` (`[0.0, 1.0]`): amplitude of alternating outlet load-case modes (encourages purposeful pressure-equalizing cross-links rather than random dead ends).
  - `CorridorCenteringWeight` (`[0.0, 1.0]`): bias favoring higher baseline conductivity in the center of free corridors relative to near-wall regions.

---

## 3. Planned Work Packages

- [ ] **B.1 — 3D Support Graph & Sparse-CG Pressure Solver (`PhysarumFlowSolver.cs`):** Build a deterministic BCC/tetrahedral 3D lattice clipped against `KeepIn`/`Obstacles`, implement a zero-dependency pure-C# sparse conjugate-gradient linear solver, and add convergence and determinism unit tests.
- [ ] **B.2 — `PhysarumTopologySynthesizer : IVascularTopologySynthesizer`:** Implement conductivity adaptation dynamics (including deterministic alternating outlet load cases for `AnastomosisStrength`), edge pruning, degree-2 chain contraction, junction degree cleanup (target max degree 3–4), and emission of `VascularTopologyGraph`.
- [ ] **B.3 — Engine Integration, Switch & A/B Comparison (Path A vs. Path B):**
  - Wire the `TopologySynthesizer` switch into `VascularEngine`, vascular showcase projects, and `_TemplateVascular3D`.
  - Run visual, diagnostic-atlas, and 1D-hydraulic comparisons of **Path A (Geodesic BOT tree)** vs. **Path B (Physarum tree & Physarum looped network)** on multi-outlet 3D manifold problems, followed by an optional 3D OpenFOAM CFD comparison.
- [ ] **B.4 — Documentation & Continuity Trade-off Analysis:** Document in `docs/vascular-routing.md` when Path A (smoother objective landscape for Bayesian optimization) vs. Path B (maximum topological freedom, anastomoses, complex multi-inlet labyrinths) is the better choice.

---

## 4. Contributor Entry Points (Where to Start)

If you want to contribute to Path B, start by reading these files:

- [`src/FluidForge/Kernels/Vascular/IVascularTopologySynthesizer.cs`](../src/FluidForge/Kernels/Vascular/IVascularTopologySynthesizer.cs) — The exact synthesizer contract that `PhysarumTopologySynthesizer` should implement.
- [`src/FluidForge/Kernels/Vascular/GeodesicBotTopologySynthesizer.cs`](../src/FluidForge/Kernels/Vascular/GeodesicBotTopologySynthesizer.cs) — Reference implementation (Path A) showing how signed-distance fields, obstacles, and port connections are consumed.
- [`src/FluidForge/Kernels/Vascular/VascularEngine.cs`](../src/FluidForge/Kernels/Vascular/VascularEngine.cs) — Orchestration entry point where the synthesizer is selected and handed off to spline smoothing, 1D hydraulics, and voxelization.
- [`src/FluidForge/Kernels/Vascular/VascularGraphTypes.cs`](../src/FluidForge/Kernels/Vascular/VascularGraphTypes.cs) — Graph data structures (`VascularTopologyGraph`, nodes, edges, radii) shared across Path A and Path B.
- [`src/FluidForge/Kernels/Vascular/VascularProblemSpec.cs`](../src/FluidForge/Kernels/Vascular/VascularProblemSpec.cs) — Problem definition (keep-in volume, obstacles, inlet/outlet ports, clearance rules).
- [`src/FluidForge/Kernels/Vascular/VascularHydraulics1D.cs`](../src/FluidForge/Kernels/Vascular/VascularHydraulics1D.cs) — Existing general-graph 1D hydraulic solver (already supports loops; useful both as a reference for sparse nodal solves and for validating Path B graphs).
- [`tests/FluidForge.Tests/VascularKernelTests.cs`](../tests/FluidForge.Tests/VascularKernelTests.cs) — Unit test suite where new determinism, solver convergence, and topology-synthesis tests should be added.
