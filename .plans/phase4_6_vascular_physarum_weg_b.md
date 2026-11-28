# Phase 4.6 (Folgeplan nach Showcase): Weg B — Biologisches Fluss-Netzwerk (`PhysarumTopologySynthesizer` inkl. emergenter Querverbindungen/Schleifen)

> **Status (27.11.2026):** **Geplant als Folgepaket direkt nach dem `StatorCoolingRing`-Showcase (`AP 4.3b`) und `_TemplateVascular3D` (`AP 4.4`).**  
> **Voraussetzung:** Die allgemeine 3D-Engine aus [`phase4_3a_vascular_v5_general_3d_engine.md`](phase4_3a_vascular_v5_general_3d_engine.md) (Weg A + `IVascularTopologySynthesizer` + Graph-fähiger `VariationalSplineOptimizer` + Graph-`VascularHydraulics1D` + `VascularVoxelBuilder`) ist fertig und verifiziert.  
> **Ziel:** Neben **Weg A** (stetiger 3D-Geodäten-BOT-Baum, optimal für `BoTorch qNEHVI`) soll FluidForge als umschaltbaren zweiten Topologie-Generator **Weg B** bieten — ein **biologisch inspiriertes, selbstorganisierendes Fluss-Netzwerk** (Schleimpilz / *Physarum polycephalum* & Gefäß-Adaptation nach Tero et al. *Science* 2010 / Hu & Cai *PRL* 2013), das komplett ohne Baum-Annahme aus reiner Strömungsphysik organische Adernetze **inkl. optionaler Querverbindungen / Anastomosen (Schleifen)** um beliebige 3D-Hindernisse wachsen lässt!

---

## 1. Wissenschaftliches Prinzip & Warum es perfekt an `v5` andockt

1. **Null Topologie-Vorwissen:** Der freie 3D-Bauraum ($\phi_{\text{clear}}(\mathbf{x}) \ge r_{\min} + t_{\text{wall}}$) wird mit einem regulären oder Voronoi-/BCC-3D-Trägergraphen $G_0 = (V_0, E_0)$ (~800–2.500 Knoten, ~4.000–12.000 Kanten) gefüllt; alle Ein- und Auslass-Ports werden direkt an die nächstgelegenen freien Knoten angebunden.
2. **Strömungs-Adaptation (Poiseuille-/Murray-Dynamik):**
   - In jeder Iteration ($k = 1 \dots K_{\text{adapt}}$, typisch 40–80 Schritte, reines C# mit Sparse-Conjugate-Gradient < 60 ms) wird die Druckverteilung im Netz gelöst:
     $$\sum_{j \in N(i)} \frac{D_{ij}}{L_{ij}}(p_i - p_j) = q_i \qquad \text{(Ports: } q_{\text{in}} > 0,\; q_{\text{out}} < 0\text{)}$$
   - Danach passen sich die Rohr-Leitfähigkeiten $D_{ij}$ proportional zum realen Durchfluss $Q_{ij} = \frac{D_{ij}}{L_{ij}}(p_i - p_j)$ an:
     $$\frac{\mathrm{d}D_{ij}}{\mathrm{d}t} = f(|Q_{ij}|) - \mu\,D_{ij}, \qquad f(Q) = \frac{Q^\gamma}{1 + Q^\gamma} \;\text{oder}\; Q^\gamma$$
   - **Emergente Morphologie allein über den Adaptations-Exponenten $\gamma$ (`PhysarumGamma`) & Fluktuation / Lastfälle (`AnastomosisStrength`):**
     - $\gamma > 1.2$: starke Konkurrenz → ungenutzte Äste sterben komplett ab → **emergenter, hindernisumschlängelnder 3D-Gefäßbaum** (völlig ohne Clustering-Heuristik!).
     - $\gamma \in [0.85, 1.15]$ oder stochastisch/deterministisch alternierende Auslass-Druckpulse (`AnastomosisStrength > 0`): **emergente Querverbindungen und Druckausgleichs-Schleifen (Anastomosen)** — wie in echten Blättern oder Koronararterien!
3. **Nahtlose Übergabe an die bestehende `v5`-Pipeline:**
   - Ausdünnen schwacher Kanten ($D_{ij} < \epsilon_{\text{prune}}$), Vereinfachen von Grad-2-Ketten zu Kanten und Kollabieren extrem kurzer Kanten → ergibt direkt ein kompaktes `VascularTopologyGraph`!
   - **Ab hier übernimmt 100 % unverändert die `v5`-Engine:**
     1. `VariationalSplineOptimizer` (L-BFGS + ALM) glättet alle Kanten und Knoten (inkl. Schleifen!) zu $C^2$-B-Splines mit garantierter Hindernis- und Giftspalt-Freiheit.
     2. `VascularHydraulics1D` (bereits ein allgemeiner Graph-Druck-Solver!) bewertet Druckverlust und Flussverteilung exakt inkl. Schleifen.
     3. `VascularVoxelBuilder` sweept jede Kante einmalig mit RMF + organischen Smooth-Blend-Knoten.

---

## 2. Umschaltbarkeit im Programm (`project.json`)

- Neuer Key unter `OptimizationTargets` (gilt für `StatorCoolingRing`, `_TemplateVascular3D` und jedes eigene Projekt):
  - `"TopologySynthesizer": 0` → **Weg A (`GeodesicBot`, Default — stetig & ideal für `BoTorch`)**
  - `"TopologySynthesizer": 1` → **Weg B (`Physarum`, voll emergent — Bäume & Schleifen)**
- Zusätzliche optionale DNA-Parameter im Weg-B-Modus:
  - `PhysarumGamma` (`[0.85, 1.65]`): steuert den Übergang von vermaschten Netzwerken/Schleifen bis hin zu schlanken Bäumen.
  - `AnastomosisStrength` (`[0.0, 1.0]`): Stärke alternierender Druckausgleichs-Moden (fördert kontrollierte Querverbindungen statt zufälliger Dead-Ends).
  - `CorridorCenteringWeight` (`[0.0, 1.0]`): wie stark die Grundleitfähigkeit im freien Korridorzentrum gegenüber Randzonen bevorzugt wird.

---

## 3. Geplante Arbeitspakete (`AP 4.6`)

- [ ] **B.1 — 3D-Trägergraph & Sparse-CG-Drucklöser (`PhysarumFlowSolver.cs`):** Deterministisches BCC-/Tetraeder-3D-Gitter aus `KeepIn`/`Obstacles`, schneller Sparse-Conjugate-Gradient-Löser (Pure C#, 0 externe Abhängigkeiten), Konvergenz- & Determinismus-Unit-Tests.
- [ ] **B.2 — `PhysarumTopologySynthesizer : IVascularTopologySynthesizer`:** Adaptations-Dynamik (inkl. deterministischer Auslass-Lastfälle für `AnastomosisStrength`), Pruning, Grad-2-Ketten-Kontraktion, Knoten-Grad-Bereinigung (max. Grad 3–4) und Übergabe als `VascularTopologyGraph`.
- [ ] **B.3 — Integration, Umschalter & A/B-Vergleich (Weg A vs. Weg B):**
  - Verdrahtung des `TopologySynthesizer`-Schalters in `VascularEngine`, `StatorCoolingRing` und `_TemplateVascular3D`.
  - Visueller + Atlas- + 1D-Hydraulik-Vergleich **Weg A (BOT-Baum) vs. Weg B (Physarum-Baum & Physarum-Netzwerk mit Schleifen)** auf `StatorCoolingRing` und `BoxCoolingManifold1to6` (und optional kurzem OpenFOAM-CFD-Vergleich auf `BIC_12`!).
- [ ] **B.4 — Doku & Stetigkeits-Bewertung:** Ehrliche Bewertung in `docs/vascular-routing.md`, wann Weg A (glatter für Bayesian Optimization) und wann Weg B (maximale topologische Freiheit, Schleifen, komplexe Multi-Inlet-Labyrinthe) die bessere Wahl ist.
