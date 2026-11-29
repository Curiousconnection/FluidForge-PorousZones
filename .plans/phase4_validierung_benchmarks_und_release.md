# Phase 4: Validierung, Physik-Benchmarks, Showcase, Vascular-Kern & Community-Release

> **Status (26.11.2026):** Aktiv — **`4.1` (Server-/Ergonomie-Audit) und `4.2a` (`Naca2D` 3-Seed-Vergleich) sind abgeschlossen.**  
> **Aktueller Fokus:** `4.2b` — Run 2 der 4 Physik-Benchmarks ist ausgewertet (27.11.2026, [`docs/report/01_physik_benchmarks/`](../docs/report/01_physik_benchmarks/README.md)): **noch nicht paper-reif** → AP 6 (P0-Core-Fixes + gezielte Nachrechnungen) in [`phase4_openfoam_su2_presets_und_benchmarks.md`](phase4_openfoam_su2_presets_und_benchmarks.md) §7/§8. Optimierervergleich `Naca2D` ausgewertet ([`docs/report/02_optimierer_vergleich_naca2d/`](../docs/report/02_optimierer_vergleich_naca2d/README.md)): Kernaussage belastbar.  
> **Ziel:** Das System physikalisch nachweisbar genau, skaleninvariant und nutzerfreundlich machen, das große Showcase (`TwoTierRing`, ersetzt `StatorCoolingRing`) rechnen, die vaskuläre Engine sauber ins Hauptprogramm übernehmen, alles auswerten (LaTeX-Bericht + Plots/ParaView) und als Open-Source-Release mit der CFD-Community teilen.

---

## 1. Überblick: Was ist fertig — was steht noch an?

| Block | Thema | Status | Detailplan |
| :--- | :--- | :--- | :--- |
| **AP 4.1** | Stabilitäts-, Ergonomie- & „Zero-to-First-Run“-Audit (`BIC_09`) | **✔ fertig** | archiviert in [`.old/phase4_ap41_und_b1_naca0012.md`](.old/phase4_ap41_und_b1_naca0012.md) |
| **AP 4.2a** | 3-Seed-Optimierer-Vergleich `Naca2D` (`Bayes`, `BoTorch`, `IdwBaseline`) & Calibration-Suffix-Bugfix | **✔ fertig** | `results/Naca2D_Benchmark/summary.md` (`9/9` Läufe `rc=0`) |
| **AP 4.2b** | **Physik-Benchmarks (B1–B3) & allgemeine Solver-/Preset-Reife** (Naca0012 0°-Diagnose, OpenFOAM-Konvergenz/AutoRestart/Auto-Meshing/$y^+$, `MaxCells3D = 15M`, Re-Run auf `BIC_12`) | **▶ JETZT** — Run 2 ausgewertet, AP 6 (Fixes + Nachrechnung) offen | **[`phase4_openfoam_su2_presets_und_benchmarks.md`](phase4_openfoam_su2_presets_und_benchmarks.md)** |
| **AP 4.3a** | **Allgemeine 3D-Gefäßnetz-Engine (`v5`: 3D-Geodäten-BOT + Variationelle Elastic-Splines, direkt in `Kernels/Vascular/`)** | **✔ abgeschlossen und nach `main` gemergt** *(Detailplan §9.10)* | [`phase4_3a_vascular_v5_general_3d_engine.md`](phase4_3a_vascular_v5_general_3d_engine.md) |
| **AP 4.3b** | **Showcase `TwoTierRing` (`v5`-Engine, siehe `phase4_8`) vollständig rechnen** (Kalibrierung, `BoTorch qNEHVI` Pareto-Front, Feinprüfung auf `BIC_12`) | **offen** | [`phase4_3a_vascular_v5_general_3d_engine.md`](phase4_3a_vascular_v5_general_3d_engine.md) |
| **AP 4.4** | **Vascular-Projektvorlage (`_TemplateVascular3D`), `new-project.ps1` & Doku** *(Kern & Stator-Dogfooding bereits in `4.3a-v5`)* | **✔ erledigt** (in 4.3a-v5 §9.10.3; Plan archiviert: [`.old/phase4_5_vascular_routing_core_engine.md`](.old/phase4_5_vascular_routing_core_engine.md)) |
| **AP 4.5** | **Gesamtauswertung, Visualisierungen, Prof-/Literatur-Preset-Abgleich, LaTeX-Bericht & Community-Release** | **offen** | *(in diesem Masterplan unten)* |
| **AP 4.6** | **Weg B: Biologisches Physarum-Flussnetzwerk (`PhysarumTopologySynthesizer`, umschaltbar gegen Weg A)** | **geplant (Folgepaket)** | [`phase4_6_vascular_physarum_weg_b.md`](phase4_6_vascular_physarum_weg_b.md) |

---

## 2. Dauerhafte Literatur-Benchmark-Suite (AP 4.2)

| # | Benchmark | Projekt(e) | Domäne / Solver | Literatur-Referenz | Stand 26.11.2026 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **B1** | **NASA TMR NACA 0012** ($Re = 6\cdot 10^6$, $\alpha = 0^\circ, 10^\circ$) | `BenchmarkNaca0012` | `External2D` / **SU2** | NASA TMR (`CL`, `CD`, `Cp`, `Cf`) | **Run 2 (27.11.):** $\alpha=0^\circ$ $C_D$ **+0,47 %** ✔ (Limiter-Fix bestätigt); $\alpha=10^\circ$ **regressiert** ($C_D$ +10,6 %, $C_L$ −2,2 % PG) – Grenzzyklus mit `VENKAT 0.5` + vorzeitiger SU2-Cauchy-Stopp, Drift nicht erkannt → Limiter-A/B nur α = 10° + Drift-Erkennung (AP 6). Run 1 (`0.05`) bleibt bei 10° bester Wert (+0,11 % / +0,28 %). |
| **B2** | **90°-Rohrkrümmer** (intern, turbulent, $D = 30\text{ mm}$) | `BenchmarkPipeBend90` | `Internal3D` / **OpenFOAM** + `ShapeKernel` | Idelchik / Ito Krümmerbeiwert $\zeta_b$ | **Run 2:** läuft (101.581 Zellen, 36 s); $\zeta_b$ = 0,170 (FluidForge-Def.) vs. 0,138 energiekonsistent vs. Literatur 0,171–0,185 → **WARN**, Zerlegung nicht eindeutig (λ_CFD +18–29 %, 5 D Blockprofil-Einlauf, 8 Zellen/D) → Geradrohr-Zwilling, längere Tangenten, Netzstudie, `PressureDrop`-Fix (AP 6). |
| **B3** | **DARPA SUBOFF (Bare Hull AFF-1)** ($Re = 1.2\cdot 10^7$, Symmetrieebene) | `BenchmarkSuboffOpenFoam` + `BenchmarkSuboffSu2` | `External3D` / **OpenFOAM** vs. **SU2** | Liu & Huang (1998) $C_T \approx 0{,}00314\text{–}0{,}0033$ (Primärquelle noch verifizieren) | **Run 2:** SU2 $C_T$ = 0,00347 (+5,3 % zur Bandgrenze, **WARN**; Reibung −3,7 % ITTC ✔, Überschuss im Druckanteil). OpenFOAM 0,00444 (+41 %, **FAIL**; Layer gescheitert, y⁺ Median 194 statt 5; Restart-Fehlalarm durch `ResultMetrics`-Merge-Bug) → AP 6. |

*Zusätzlich (abgeschlossen & ausgewertet):* **3-Seed-Optimierer-Vergleich** auf `Naca2D` (`9/9` Läufe `rc=0`; Auswertung [`docs/report/02_optimierer_vergleich_naca2d/`](../docs/report/02_optimierer_vergleich_naca2d/README.md)): `Bayes` `53.23 ± 0.08` / Verified `66.92 ± 0.33`, `BoTorch` `53.32 ± 0.14` / Verified `66.97 ± 0.25`, `IdwBaseline` `50.04 ± 1.15` / Verified `59.80 ± 0.60`. **Bewertung:** GP-Verfahren gleichwertig (p = 0,39), beide signifikant besser als IDW (+6,4 % grob / +12 % fein, p < 0,05) → Kernaussage belastbar. **Einschränkungen fürs Paper:** Faktor-2,0-Netz mit +23 % Fitness-Bias (Top-3-Ranking in 0/9 Läufen netzstabil), `MinThicknessMm` prüft Bounding-Box-Höhe statt echter Dicke (alle Champions < 4,5 mm echte Dicke), Optimum an `MaxCamber = 8 %`. Optionaler Re-Run „Naca2D v2“ (echte Dicke, Camber ≤ 12 %, Faktor 1,41, 5 Seeds + Zufalls-Baseline, ≈ 25 h) nur falls das Paper Bayes-vs-BoTorch-Effizienz oder physikalische Profile zeigen soll.

---

## 3. Detaillierte Checkliste Phase 4 (in exakter Arbeitsreihenfolge)

### AP 4.1: Stabilitäts-, Ergonomie- & „Fremdnutzer“-Audit — ✔ Abgeschlossen
- [x] **Fresh-Clone-Test („Zero-to-First-Run“)** auf sauberem Ubuntu-Server `BIC_09` vollständig rootless via `setup_server.sh` + `sim.ps1 doctor` + 2D (`Naca2D`) & 3D (`MantaAuv`, `PipeBend90`) verifiziert (`891347d`, `b85091c`, `75e9355`).
- [x] **Fehlermeldungen & Diagnostics** (`OptimizeCommand.Report`, SSH `BatchMode=yes`, `tmux`-FD-Fix, vollständiger `sim.ps1 doctor`-Check).
- [x] **Methodik-Schärfung & Calibration-Bugfix:** `*:VerificationFine` auf manuell höchste Detailstufe umgestellt; Non-Monotonic / False-Coarse-Match-Bug in `CalibrationEvaluator` & `MeshCalibration` behoben (`1074/1074` Tests grün).

> *Hinweis:* Optionales Docker-/Apptainer-Container-Setup ist nach Phase 5 verschoben ([`phase5_docker_container.md`](phase5_docker_container.md)).

### AP 4.2: Physik-Benchmarks (B1–B3) & allgemeine Solver-/Preset-Reife — ▶ JETZT AKTIV
- [x] **4.2a:** 3-Seed-Optimierer-Vergleich `Naca2D` abgeschlossen, heruntergeladen (`results/Naca2D_Benchmark/`) und in `summary.md` zusammengefasst.
- [ ] **4.2b (Detailplan: [`phase4_openfoam_su2_presets_und_benchmarks.md`](phase4_openfoam_su2_presets_und_benchmarks.md)):**
  - [x] Kurze `BenchmarkNaca0012` ($\alpha = 0^\circ$) A/B-Diagnose auf `BIC_12` → `VENKAT_LIMITER_COEFF = 0.05` eindeutig isoliert (`0.5` trifft NASA TMR auf `+0,45 %`); `VenkatLimiterCoeff` in `Su2SolverOptions` & `External2D:VerificationFine = 0.5` umgesetzt.
  - [x] **OpenFOAM-Konvergenz auf SU2-Niveau:** `ResultMetrics`-Filter, `MetricTolerance`, Stationaritäts-/Wirbelerkennung (`OpenFoam_Unsteady` + `TailMean`) und `AutoRestartOnDrift` (echte Prüfung, ob Zielgröße noch driftet) umgesetzt.
  - [x] **`MaxCells3D = 15.000.000`** (inkl. `OpenFoam.MaxGlobalCells = 15.000.000`) + klare Doku zum Anpassen/Abschalten (`0`) umgesetzt.
  - [x] **Skaleninvariantes OpenFOAM-Auto-Meshing** (`Internal3D` nach $D_h$, `External3D` nach $L$ + Wake-Box) + physikbasiertes `TargetYPlus`-`firstLayerThickness` + `nutUSpaldingWallFunction` + 2nd-Order-Turbulenz in `VerificationFine` umgesetzt.
  - [x] Alle **4 Physik-Benchmarks (B1, B2, B3a, B3b)** auf `BIC_12` gerechnet (Run 2, alle `rc = 0`), heruntergeladen und gegen Literatur ausgewertet (`docs/report/01_physik_benchmarks/`). Ergebnis: B1 α = 0° PASS, B1 α = 10° FAIL (Konvergenz), B2 WARN, B3a FAIL, B3b WARN; 91 % der 20 h Rechenzeit vermeidbar (Bouncer, Läufe nach Stationarität, Restart-Fehlalarm). Zum `VenkatLimiterCoeff`-Verdacht: SUBOFF-SU2 zeigt *zu hohen* (nicht zu niedrigen) Druckwiderstand – A/B bleibt sinnvoll, Bewertung über $C_{D,p}$.
  - [ ] **AP 6:** P0-Core-Fixes (Bouncer für Einzel-Benchmarks aus, `ResultMetrics`-Merge, SU2-Drift-/Grenzzyklus-Erkennung, `PressureDrop` massenstromgewichtet, Mesh-Qualitätsgate) + P1-Nachrechnungen (B1 α = 10° Limiter-A/B, B2 Zwilling/Netzstudie, B3a Layerstrategie, B3b Druckanteil-A/B) gemäß [`phase4_openfoam_su2_presets_und_benchmarks.md`](phase4_openfoam_su2_presets_und_benchmarks.md) §8. **Stand 27.11. 17:30:** NACA-Limiter-A/B läuft auf `BIC_09` (Handover + Zwischenergebnisse: Plan §9; kein Code geändert, Branch `feat/phase4-ap6-preset-robustness` in `.worktrees/ap6`).

### AP 4.3: Showcase-Projekt `TwoTierRing` (früher `StatorCoolingRing`) (Review + Optimierungslauf)
- [x] **Mechanik-Basis (`v2`) & Topologie-Evolution (`v3`) implementiert & verifiziert:** Emergentes 12-Pfad-Gefäßnetz (`14D`-DNA, Force-Directed Edge Bundling, 3D-SDF-Hindernis-Lernen, Murray’s Law, maskierte 1D-Vorbalancierung, Rippenmatrix, Post-Fillet-SW-24-Sechskant; `1077/1077` Tests, `BIC_09` `--smoke-test` `6/6`, `14/14 EFFECTIVE`, `87 %` Feasibility, `69 s` `snappyHexMesh`).
- [ ] **4.3a — Allgemeine 3D-Gefäßnetz-Engine (`v5`, Detailplan: [`phase4_3a_vascular_v5_general_3d_engine.md`](phase4_3a_vascular_v5_general_3d_engine.md)):** Vollständig problemunabhängiger Neubau direkt unter `src/FluidForge/Kernels/Vascular/` + `VascularVoxelBuilder` (3D-Geodäten-BOT + variationelle Elastic-Spline-Optimierung L-BFGS/ALM, organische Smooth-Blend-Gabelungen, Kreis + 45°-Teardrop, echte Physik-Gates, Zwei-Domänen-Beweis `StatorCoolingRing` + `BoxCoolingManifold1to6`, Weg-B-Schnittstelle `IVascularTopologySynthesizer`).
- [ ] **4.3b — Vollständigen Optimierungslauf (gekürte Gewinner-Version) auf `BIC_12` rechnen:** `StandardRans` + automatische Netzkalibrierung + Pre-/Post-Constraints + `BoTorch qNEHVI` Pareto-Front (`PressureDrop` vs. `FlowImbalance`) + `FinalTopN`-Feinprüfung durchführen und alle Daten + Gewinner-STLs sauber archivieren.

### AP 4.4: Beste Showcase-Routing-Engine als Kernmodul & Preset ins Hauptprogramm
- [x] **Erledigt (28.11.2026) in 4.3a-v5 §9.10.3** (`_TemplateVascular3D`, `new-project.ps1 -Template Vascular3D`, `docs/vascular-routing.md`, `PlateSpreader1to16`); ursprünglicher Detailplan [`.old/phase4_5_vascular_routing_core_engine.md`](.old/phase4_5_vascular_routing_core_engine.md) — **verbindlich auf Basis der finalen, im Showcase (`4.3a/b`) verwendeten Gewinner-Version** (Ziel: `v4` BOT/GCO-Baum):
  - Pure-C#-Modul `src/FluidForge/Kernels/Vascular/` (`M×N`-Ports, SDF-KeepIn/KeepOut, DNA-Profile, `Core/` bleibt 100 % physik-/geometrieneutral!).
  - PicoGK-Brücke `VascularVoxelBuilder` unter `src/FluidForge/Kernels/PicoGk/InternalFlow/`.
  - Projektvorlage `_TemplateVascular3D` + `scripts/new-project.ps1 -Template Vascular3D` + englische Doku `docs/vascular-routing.md`.
  - Dogfooding-Refaktorierung von `StatorCoolingRing` (Zero-Regression auf alle Tests & Morphologien).

### AP 4.5: Gesamtauswertung, Technischer LaTeX-Bericht & Community-Release
- [ ] **Auswertung & Visualisierungen:**
  - Benchmarks B1–B3 (`BenchmarkNaca0012`, `BenchmarkPipeBend90`, `BenchmarkSuboffOpenFoam` vs. `BenchmarkSuboffSu2`) und 3-Seed-`Naca2D`-Vergleich vollständig auswerten. *(Stand 27.11.: Run 2 + `Naca2D` ausgewertet – Markdown-Basis mit PNG-Tabellen/Abbildungen unter `docs/report/` (Index `docs/report/README.md`, Skripte `docs/report/scripts/`); nach AP 6 Bericht per `eval_physics_benchmarks.py` neu erzeugen.)*
  - Konvergenz-, GCI-, Pareto- und ARD-Sensitivitätsplots (`scripts/*.py`) + ParaView-Renderings (Stromlinien, Druckfelder, $y^+$, Schnittansichten inkl. `StatorCoolingRing` + `*_context_environment.stl`).
  - *(Bonus, falls Lust & Zeit):* Gewinner-STL von `StatorCoolingRing` real 3D-drucken.
- [ ] **Fachlicher Preset-Abgleich vor Veröffentlichung:** Preset-Einstellungen aller Physik-Vorlagen gemeinsam mit Professor / aktueller Literatur nochmals gegenprüfen, damit Nutzer „out of the box“ wissenschaftlich fundierte Vorgaben erhalten.
- [ ] **Englisches technisches Dokument / Showcase-Bericht (LaTeX):** Kompakt, wissenschaftlich sauber, mit Architekturüberblick, Benchmark-Validierung (B1–B3 + 3-Seed-Optimierer), Showcase-Ergebnissen (`StatorCoolingRing` + Vascular-Engine), ehrlicher Diskussion der Grenzen (Low-$Re$/Transition, RANS) und Ausblick auf Phase 5 (LLM) & FEM (Notizen: `docs/report/report_notes.md`).
- [ ] **GitHub-Release-Reife prüfen:**
  - `LICENSE` (MIT) & vollständige `THIRD_PARTY_NOTICES.md` (PicoGK, LEAP71_ShapeKernel, Clipper2, SU2, Gmsh, OpenFOAM, MPICH, optional BoTorch/pymoo).
  - Starke englische `README.md` mit klarem Wertversprechen, Titelbild/ParaView-Visualisierung, Benchmark-Tabelle und 5-Minuten-Quickstart.
- [ ] **Community-Feedback einholen:** Gezielt vorstellen und ehrliche Kritik einsammeln (z. B. **CFD-Online**, **r/CFD**, **LEAP 71 PicoGK GitHub Discussions**, **SU2 / OpenFOAM Community**) und in Phase 5 spiegeln.

---

## 4. Abnahmekriterien für Phase 4

1. Alle drei Literatur-Benchmarks (B1, B2, B3) sind mit den allgemeinen `*:VerificationFine`-Presets vollständig gerechnet, reproduzierbar dokumentiert und liegen innerhalb physikalisch plausibler RANS-Toleranzen (mit ausgewiesenem `y+` und Konvergenzstatus).
2. `StatorCoolingRing` ist vollständig optimiert (Pareto-Front + Feinprüfung) und der vaskuläre Algorithmus ist als allgemeines Modul + `_TemplateVascular3D`-Vorlage im Hauptprogramm verankert.
3. Ein Außenstehender kann ohne Vorwissen anhand der englischen `README.md` in `< 15` Minuten einen ersten Lauf starten und verstehen.
4. Preset-Vorgaben sind mit Literatur/Professor abgeglichen und Community-Feedback ist eingesammelt.
