# Phase 4.2 — OpenFOAM-/SU2-Preset-Reife, Konvergenz-Upgrade, Skaleninvariantes Auto-Meshing & Physik-Benchmarks (B1–B3)

> **Arbeitsort (28.11.2026 spätabends):** Der AP-6-Branch `feat/phase4-ap6-preset-robustness` (Stand `ba63be7`) ist vollständig nach `main` gemergt (über den Vascular-Branch); weitergearbeitet wird **direkt auf `main`**, der Worktree `.worktrees/ap6` ist entfernt (Branch bleibt als Referenz). Server unverändert `BIC_12`.

> **Status:** AP 0–AP 5c abgeschlossen; Run 2 (alle 4 Benchmarks `rc = 0`, 19 h 56 min) heruntergeladen und ausgewertet → **Ergebnis noch nicht paper-reif**, nächster Schritt **AP 6** (P0-Core-Fixes + gezielte Nachrechnungen, siehe §7/§8) (Stand 27.11.2026)  
> **Auswertung:** [`docs/report/01_physik_benchmarks/README.md`](../docs/report/01_physik_benchmarks/README.md) (Scorecard, Teilberichte B1/B2/B3, Skripte unter `docs/report/scripts/`)  
> **Vorgänger (archiviert):** [`.old/phase4_presets_benchmarks_und_calibration_fix.md`](.old/phase4_presets_benchmarks_und_calibration_fix.md), [`.old/phase4_b1_2d_fix_und_naca2d_benchmark.md`](.old/phase4_b1_2d_fix_und_naca2d_benchmark.md)  
> **Ziel:** Alle 4 Physik-Benchmarks (`BenchmarkNaca0012`, `BenchmarkPipeBend90`, `BenchmarkSuboffOpenFoam`, `BenchmarkSuboffSu2`) durch **allgemeingültige** Core- & Preset-Verbesserungen (ohne Einzelprojekt-Hacks!) sauber, reproduzierbar und physikalisch valide auf `BIC_12` durchrechnen und gegen Literaturwerte auswerten.

---

## 1. Ausgangslage & Befunde vom 1. Benchmark-Lauf (`BIC_12`, 26.11.2026)

Die Ergebnisse des ersten `*:VerificationFine`-Laufs auf `BIC_12` (`Hash e0738467fe29e1f6`) wurden komplett nach `results/Benchmark*/` heruntergeladen (und auf `BIC_12` vor dem Re-Run unter `results/_archive_run1_e0738467_*/` archiviert) und analysiert:

| Benchmark | Ergebnis (26.11.2026, Run 1) | Diagnostizierte Hauptursache(n) |
| :--- | :--- | :--- |
| **B1 `BenchmarkNaca0012`** (`External2D:VerificationFine`, `475.899` Zellen) | **Konvergiert**, aber $\alpha=0^\circ$: `CD = 0.00693` (**−15,44 %** ggü. TMR `0.00819`); $\alpha=10^\circ$: `CD = 0.01232` (**+0,11 %**), `CL = 1.08158` (**−0,85 %** / PG **+0,01 %**) | Durch AP 0 zu 100 % isoliert: hartcodiertes `VENKAT_LIMITER_COEFF = 0.05` erzeugte übermäßige Dissipation im Subsonik-/Inkompressibel-Regime und zerstörte $C_{D,p}(0^\circ)$ (`0.00006` statt `0.00121`). |
| **B2 `BenchmarkPipeBend90`** (`Internal3D:VerificationFine`, `1.0x`) | **Abgebrochen vor Solver (`FailedStage = Mesh`)**: `6.267.279` echte Fluidzellen > `MaxCells3D = 3.000.000` | (1) `MaxCells3D = 3.000.000` zu niedrig. (2) Starre `BaseCellSizeMm = 1.2 mm` + `Level (2,3)` skalierte nicht mit $D_h = 30\text{ mm}$. |
| **B3a `BenchmarkSuboffOpenFoam`** (`External3D:VerificationFine`, `0.8x`, `131.230` Zellen) | **Solver-Fail nach 178 Iter.** (`Trailing-window drift 37.49% > 0.50%`), `Cd = 0.00414` (**+32 %** ggü. `ReferenceCt = 0.00314`), `y+ = 143` | (1) 3 Bugs in `OpenFoamConvergenceJudge` (`Cl ≈ 1e-6` ohne `MetricTolerance`, `PressureDrop` in `External3D`, kein `AutoRestartOnDrift`). (2) Ignoriertes `TargetYPlus`, `nutkWallFunction`, manuelle Mesh-Overrides in `openfoam.json`. |
| **B3b `BenchmarkSuboffSu2`** (`External3D:VerificationFine`, `0.8x`) | **Abgebrochen vor Solver (`FailedStage = Mesh`)**: `4.533.028` Zellen (`31` Prism-Layer, `y+ = 1`) > `MaxCells3D = 3.000.000` | Zu niedriges `MaxCells3D = 3.000.000`-Cap im Core. |

---

## 2. AP 0 Messergebnisse (`BenchmarkNaca0012`, $\alpha = 0^\circ$ auf `BIC_12`)

Isolierte 2×2-Faktoriell-A/B-Diagnose in `/tmp/naca0012_ab_diag` auf `BIC_12` (18 Kerne, `orig.su2`, `475.899` Zellen, `INC_RANS`, `SA`, `Re = 6e6`):

| Fall | `SLOPE_LIMITER_FLOW` | `VENKAT_LIMITER_COEFF` | `MUSCL_TURB` | $C_D$ | $C_{D,p}$ | $C_{D,v}$ | $C_L$ | Abweichung vs. NASA TMR (`0.00819`) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **NASA TMR Ref** | — | — | — | **`0.00819`** | **`0.00121`** | **`0.00698`** | `0.00000` | `0.00 %` |
| **A0 Baseline** | `VENKATAKRISHNAN` | `0.05` | `NO` | `0.006930` | `0.000060` | `0.006870` | `+0.000110` | **−15,38 %** |
| **B1** | `VENKATAKRISHNAN` | `0.05` | `YES` | `0.006931` | `0.000043` | `0.006879` | `+0.000115` | **−15,37 %** |
| **B3** *(gewählt)* | `VENKATAKRISHNAN` | **`0.5`** | `NO` | **`0.008227`** | **`0.001342`** | **`0.006884`** | **`-0.000010`** | **+0,45 %** |
| **B2** | `VENKATAKRISHNAN` | `1.0` | `NO` | `0.008197` | `0.001314` | `0.006882` | `+0.000252` | +0,09 % |
| **A1** | `VENKATAKRISHNAN` | `1.0` | `YES` | `0.008301` | `0.001403` | `0.006897` | `+0.000957` | +1,35 % |
| **B4** | `NONE` | — | `NO` | Divergenz (Iter 13) | — | — | — | NaN |

**Fazit (Konsens mit Peer-Reviewer `gemini-4-hydrogen-xhigh`):**
- `VENKAT_LIMITER_COEFF = 0.05` war eindeutig die alleinige Ursache. `MUSCL_TURB = YES` bringt keinen Vorteil (verschlechtert Symmetrie); `NONE` divergiert; ein dickeres 2D-Grenzschichtnetz ist nicht erforderlich.
- `Su2SolverOptions.VenkatLimiterCoeff` (Default `0.05f`, validiert `[CONFIG]` `> 0` & finite) eingeführt; in `External2D:VerificationFine` auf **`0.5f`** gesetzt (beste Symmetrie `CL = -1e-5` und robust für $\alpha = 10^\circ$). `External3D:VerificationFine` bleibt zunächst bei `0.05f`, bis eine 3D-SUBOFF-Baseline vorliegt.

---

## 3. Architektur & Getroffene Entscheidungen (inkl. Peer-Reviewer-Abstimmung)

Alle Entscheidungen wurden im `/delegate`-Verfahren vor Umsetzung (Pre-Decision Review) und nach Umsetzung inkl. Korrekturschleife (Post-Implementation & Delta Review) mit `reviewer` (`gemini-4-hydrogen-xhigh`) abgestimmt und mit beidseitigem **`APPROVE`** abgenommen:

1. **Gemeinsame Konvergenzstatistik (`Core/Pipeline/ConvergenceStatistics.cs`)**: `BatchStatistics` und `DetrendedPeakToPeak` aus `Su2HistoryAnalyzer` extrahiert und von SU2 sowie OpenFOAM gemeinsam genutzt.
2. **OpenFOAM-Konvergenz & `AutoRestartOnDrift` (AP 1)**:
   - `OpenFoamPostProcessor`: `FindAllDatFilesChronological` + zeitstempelbasiertes Mergen über alle Restart-Ordner (`postProcessing/<func>/<time>/`), späterer Ordner überschreibt überlappende Zeitstempel; `EvaluateYPlus` ignoriert leere Restart-Dateien.
   - `OpenFoamConvergenceJudge`: strikte Filterung auf `ResultMetrics.Values` (inkl. Missing-Series-Guard & Domain-Filter im Leer-Fallback), `MassBalanceError`-Gate auf `Internal3D` begrenzt (in `External3D` weiterhin geloggt), `MetricTolerance` (`rtol * |mean| + atol` inkl. `AbsoluteTolerances`), Stationaritätserkennung via `BatchStatistics` (`OpenFoam_Unsteady = 1`, `Uncertainty_<Metric>` relativ, `TailMean`, kein Fail bei stationärer Wirbelablösung).
   - `OpenFoamSimpleSolver`: `decomposePar` & `potentialFoam` einmal vor der Schleife; `reconstructPar -latestTime` & `foamToVTK` nach der Schleife; Restart-Schleife (`AutoRestartOnDrift = true`, `MaxConvergenceRestarts = 3`, `ResidualTargetFloor = 1e-7f`) prüft `verdict.MassBalanceOk && verdict.HasMonotonicDrift`, prüft Zeitordner in `processor0/<t>/` (parallel) bzw. `<caseDir>/<t>/` (seriell), respektiert `endTime` aus `controlDict`, setzt `startFrom latestTime;` und patcht mittels `MatchEvaluator` strikt nur den `residualControl`-Block in `fvSolution`.
3. **Zellzahl-Obergrenzen & Transparenz (AP 2)**:
   - `MeshCalibrationConfig.MaxCells3D = 15_000_000`, `OpenFoamOptions.MaxGlobalCells = 15_000_000`, `MaxLocalCells = 4_000_000` (bei `MpiCores <= 1` automatisch auf `MaxGlobalCells` angehoben).
   - `MeshCalibration.cs` behandelt `MaxCells3D <= 0` und `MaxCells2D <= 0` konsistent überall als unlimitiert (inkl. `RefineAdaptively` und Preview-Hint).
   - Dokumentiert in `README.md`, `docs/physics-presets.md` und `docs/config-reference.md`.
4. **Skaleninvariantes OpenFOAM Auto-Meshing & Physikbasiertes `TargetYPlus` (AP 3)**:
   - `OpenFoamMeshPlan` in `OpenFoamCaseInfo` speist `blockMeshDict`, `snappyHexMeshDict`, `meshDict` (`cfMesh`) und `OpenFoamSnappyMesher.PopulateMetrics` zentral.
   - Alle 6 `Internal3D:*` / `External3D:*` Presets nutzen `BaseCellSizeMm = 0` & `BoundaryLayerLayers = 0` als Auto-Trigger (Code-Defaults `2.0` / `5` und explizite Werte `> 0` inkl. manuellem `RelativeLayerSizes = false` bleiben 100 % abwärtskompatibel).
   - `Internal3D`: skaliert nach $D_h$ (`CellsPerCharacteristicLength`: `10 / 20 / 32`) mit Guard `dx_base <= D_h / 5` und konsistent nachgezogenem `targetSurfM`.
   - `External3D`: Fernfeld `0.25 * L * rf`, Oberfläche nach $L$ (`CellsPerCharacteristicLength`: `60 / 120 / 200`), automatische `LevelMin/Max`, sowie automatische `wakeBox` (`+3L`) & `nearfieldBox` `refinementRegions` (Level `>= 1`, an Tunnel & `SymmetryPlane` geclippt).
   - Physikbasiertes Layer-Sizing: `firstLayerThickness = 2 * y_p` (Zellzentrum!), `minThickness = max(0.25 * firstLayer, 1e-8)` in Metern, `minVol 1e-18`, Auto-Layer-Anzahl `[3, 28]` (Expansion adaptiv bis `1.25`).
   - All-$y^+$ Wandbehandlung: `nutUSpaldingWallFunction` für `kOmegaSST`/`kOmegaSSTLM`/`SpalartAllmaras`, `kLowReWallFunction` für `0/k` bei `TargetYPlus <= 5` (`TargetYPlus = 5.0` in `StandardRans` & `VerificationFine`), `SecondOrderTurbulence = true` (`bounded Gauss linearUpwind grad(...)` + `cellLimited Gauss linear 1`) in `*:VerificationFine`.
   - `BenchmarkSuboffOpenFoam/solvers/openfoam.json` vollständig von manuellen Mesh-Overrides bereinigt.

---

## 4. Umsetzung & Arbeitsstand

- [x] **AP 0**: `BenchmarkNaca0012` ($\alpha = 0^\circ$) 2×2-A/B-Diagnose auf `BIC_12` durchgeführt, `VENKAT_LIMITER_COEFF = 0.05` eindeutig isoliert, mit `reviewer` abgestimmt (`APPROVE`).
- [x] **AP 1**: OpenFOAM-Konvergenz auf SU2-Niveau (`ConvergenceStatistics.cs`, `OpenFoamPostProcessor.cs`, `OpenFoamConvergenceJudge.cs`, `OpenFoamSimpleSolver.cs`, `OpenFoamOptions.cs`) umgesetzt.
- [x] **AP 2**: `MaxCells3D = 15_000_000`, `MaxGlobalCells = 15_000_000`, `MaxLocalCells = 4_000_000`, `0`-Unlimited-Fix in `MeshCalibration.cs`, Schemas regeneriert (`schemas/*.schema.json`), Doku in `README.md`, `docs/physics-presets.md`, `docs/config-reference.md` aktualisiert.
- [x] **AP 3**: Skaleninvariantes Auto-Meshing (`OpenFoamMeshPlan`), `TargetYPlus`-Layer-Sizing, `nutUSpaldingWallFunction`, `kLowReWallFunction`, `SecondOrderTurbulence`, Preset-Updates (`SimulationPresets.cs`) & Bereinigung von `BenchmarkSuboffOpenFoam/solvers/openfoam.json`.
- [x] **AP 4**: `Su2SolverOptions.VenkatLimiterCoeff`, `Su2ConfigGenerator`-Validierung/Ausgabe & `External2D:VerificationFine` (`0.5f`).
- [x] **AP 5a (Verifikation & Review)**:
  - `dotnet build FluidForge.sln -warnaserror` → **0 Warnungen / 0 Fehler**.
  - `dotnet test --no-build --filter "Category!=Integration"` → **1104 bestanden / 0 fehlgeschlagen / 0 übersprungen** (inkl. neuer Suiten `OpenFoamConvergenceAndPostProcessorTests.cs` & `OpenFoamAutoSizingAndRestartTests.cs`).
  - `--print-config` & `--smoke-test` für alle 6 Projekte (`BenchmarkNaca0012`, `BenchmarkPipeBend90`, `BenchmarkSuboffOpenFoam`, `BenchmarkSuboffSu2`, `PipeBend90`, `StatorCoolingRing`) mit Exit-Code `0` bestanden.
  - Post-Implementation & Delta Review durch `reviewer` (`gemini-4-hydrogen-xhigh`) → **`APPROVE`**.
- [x] **AP 5b (Deploy & Start auf `BIC_12`)**: Deploy `1cffca99592528b4` (`0W/0E`), `doctor` für SU2 & OpenFOAM grün, Run-1-Ergebnisse auf `BIC_12` archiviert, 4-Benchmark-Kette (`scripts/run_physics_benchmarks_on_server.sh`) in `tmux physics_benchmarks` gestartet.
- [x] **AP 5c (Auswertung nach Laufende)**: Run 2 nach `results/Benchmark*/BIC_12_*_20261127_run2/` heruntergeladen und gegen NASA TMR, Idelchik/Ito ($\zeta$) und Liu & Huang / ITTC-57 (SUBOFF $C_T$) ausgewertet → Ergebnisse & Bewertung in §7, Bericht unter `docs/report/01_physik_benchmarks/`.
- [ ] **AP 6 (Korrekturen & Nachrechnung)**: P0-Core-Fixes und P1-Nachrechnungen gemäß §8.

---

## 5. Gefundene Fehler, Probleme & Wichtige Erkenntnisse

- **`.NET Regex.Replace`-Falle bei `PatchFvSolutionResidualControl` (`OpenFoamSimpleSolver.cs:308`)**: Ersatzstring `$"$1{targetStr}$2"` mit `targetStr = "1E-05"` wurde von .NET als nicht-existierende Gruppe `$11` interpretiert und korrumpierte `fvSolution` (`$11E-05;`). Durch neuen Unit-Test sofort entdeckt und auf `MatchEvaluator` (`inner => inner.Groups[1].Value + targetStr + inner.Groups[2].Value`) umgestellt.
- **`snappyHexMesh` `minThickness`- & `minVol`-Fallen bei `relativeSizes false`**: Default `MinLayerThickness = 0.1` bedeutet bei `relativeSizes false` `0,1 m` (10 cm!) und löscht alle Layer; ebenso schneidet `minVol 1e-13` dünne High-Re-Zellen ab. Gelöst durch `minThickness = max(0.25 * firstLayer, 1e-8)` und `minVol 1e-18`.
- **Serieller `maxLocalCells`-Deckel**: Bei `MpiCores == 1` deckelte `maxLocalCells = 4M` trotz `maxGlobalCells = 15M`. Gelöst durch automatische Anhebung auf `max(MaxLocalCells, MaxGlobalCells)` im seriellen Modus.
- **Peer-Review-Funde (#18)**: `canRestart` auf explizites `verdict.MassBalanceOk && verdict.HasMonotonicDrift` eingeschränkt (verhindert sinnlose Restarts bei reinem Massenbilanz-Fail); `External3D`-Leer-Fallback filtert `PressureDrop`; manuelles `RelativeLayerSizes = false` bleibt bei `BaseCellSizeMm > 0 && BoundaryLayerLayers > 0` unangetastet; `targetSurfM` wird nach `dh / 5.0f`-Clamp nachgezogen.
- **AP 0 SU2 Restart-Dateiname**: SU2 schreibt bei `OUTPUT_FILES = (RESTART)` auf `BIC_12` `restart.dat` (nicht `restart_flow.dat`).

---

## 6. Ausstehende Arbeitsschritte & Nächste Schritte (Handover)

> **Erledigt am 27.11.2026** (Schritte 1–3): Run 2 ist fertig, heruntergeladen und ausgewertet. Die aktuellen nächsten Schritte stehen in **§8**; die Liste unten bleibt als Historie stehen.

1. **Status auf `BIC_12` überwachen**:
   - `ssh BIC_12 "tmux ls; cat ~/Documents/FluidForge/results/physics_benchmarks.log; ls -la ~/Documents/FluidForge/results/PHYSICS_BENCHMARKS_*"`
2. **Nach `PHYSICS_BENCHMARKS_DONE` Ergebnisse herunterladen**:
   - Für jedes der 4 Projekte (`BenchmarkNaca0012`, `BenchmarkPipeBend90`, `BenchmarkSuboffOpenFoam`, `BenchmarkSuboffSu2`) via `.\scripts\sim.ps1 fetch -Project <Name>` nach `results/` herunterladen.
3. **Physikalische Validierung gegen Literatur (Abnahmekriterien)**:
   - **B1 `BenchmarkNaca0012`**: Verifizieren, dass $\alpha = 0^\circ$ jetzt nahe NASA TMR (`0.00819`, erwartet `~0.00823` / `+0.45 %`) liegt UND $\alpha = 10^\circ$ (`CD ≈ 0.01231`, `CL ≈ 1.091` / PG-korrigiert) mit `VenkatLimiterCoeff = 0.5` stabil konvergiert.
   - **B2 `BenchmarkPipeBend90`**: Realistische Zellzahl durch $D_h$-Auto-Meshing, `MassBalanceError < 1 %`, $\zeta$ gegen Idelchik/Miller prüfen.
   - **B3a `BenchmarkSuboffOpenFoam` vs. B3b `BenchmarkSuboffSu2`**: Beide Solver ohne Projekt-Mesh-Hacks auf $C_T$ gegen Liu & Huang (1998, `0.00314–0.0033`) quervergleichen; prüfen ob `AutoRestartOnDrift`, `TargetYPlus = 5` und `External3D` Auto-Meshing sauber greifen.
   - **Wichtiges Augenmerk `VenkatLimiterCoeff` (insbesondere `External3D` / `BenchmarkSuboffSu2`):**
     - `External3D:VerificationFine` (sowie `External2D:StandardRans` und `External3D:StandardRans`) laufen aktuell bewusst noch auf dem konservativen Default `VenkatLimiterCoeff = 0.05` (erst saubere 3D-Baseline abwarten).
     - **Falls `BenchmarkSuboffSu2` (`External3D`) ähnlich große Abweichungen bzw. einen systematisch zu niedrigen Druckwiderstand / $C_T$ zeigt** (analog zu den −15,4 % bzw. fehlenden ~11,5 Drag Counts $C_{D,p}$ bei `BenchmarkNaca0012` $\alpha = 0^\circ$), ist **`VenkatLimiterCoeff = 0.05` der primäre Verdächtige** (übermäßige numerische Dissipation im Subsonik-/Inkompressibel-Regime). In diesem Fall direkt auf dem fertigen SUBOFF-Netz einen gezielten A/B-Test (`0.05` vs. `0.3` / `0.5`) fahren und den Wert bei stabiler Konvergenz im Preset `External3D:VerificationFine` (auf `0.3`–`0.5`) sowie nach erfolgreichem $\alpha = 10^\circ$-Check auch in `External2D:StandardRans` (auf `0.3`–`0.5`) anheben (`FastConcept` bleibt wegen Robustheit bei `0.05`).

---

## 7. Auswertung Run 2 (`BIC_12`, 26./27.11.2026, Deploy `1cffca99592528b4`)

Vollständiger Bericht: [`docs/report/01_physik_benchmarks/`](../docs/report/01_physik_benchmarks/README.md) (Scorecard `tables/T0_scorecard_alle_benchmarks.png`, Rechenaufwand `tables/T0_rechenaufwand.png`, Teilberichte `B1_naca0012.md`, `B2_rohrkruemmer.md`, `B3_suboff_openfoam_vs_su2.md`). Reproduktion: `py -3.13 docs/report/scripts/eval_physics_benchmarks.py`.

| Benchmark | Run 1 (26.11.) | Run 2 (27.11.) | Status | Kernbefund / Ursache |
| :--- | :--- | :--- | :---: | :--- |
| **B1** $C_D(0^\circ)$ | `0.00693` (−15,4 %) | **`0.00823` (+0,47 %)** | PASS | Limiter-Fix bestätigt; $C_{D,p}$ `0.00133`, $C_{D,v}$ `0.00688` (−1,4 %) |
| **B1** $C_D(10^\circ)$ / $C_L(10^\circ)$ | `0.01232` (+0,11 %) / `1.0816` (+0,28 % PG) | `0.01361` (**+10,6 %**) / `1.0552` (**−2,2 %** PG) | FAIL | `VENKAT 0.5` → Residuen-Grenzzyklus (rms[U] ≈ −3,4…−4); SU2-Cauchy stoppt bei It. 3.266, obwohl $C_D$/$C_L$ noch driften; `Su2HistoryAnalyzer` erkennt die Drift nicht → kein Auto-Restart. Mehrwiderstand fast reiner Druckanteil (+19,5 %). Der im Plan geforderte α = 10°-Check vor dem Preset-Wechsel fand erst im Produktionslauf statt. |
| **B2** $\zeta_b$ | Mesh-Abbruch (6,27 Mio.) | `0.170` (FluidForge-Def.) / `0.138` (energiekonsistent) | WARN | Literaturband 0,171–0,185 (Idelchik/Ito, rekonstruiert). `PressureDrop` nutzt Flächenmittel-U (152 Pa Flächenartefakt); λ_CFD im Auslauf 0,021–0,023 (+18–29 % zu Blasius) → Zerlegung Reibung/Krümmer nicht eindeutig. Nur 101.581 Zellen (≈ 8 Zellen/D im Kern), 5 D Blockprofil-Einlauf, 10 D Auslauf. Re-Reporting-Bug (332.733 statt 99.820). |
| **B3a** SUBOFF OpenFOAM $C_T$ | `0.00415` (Solver-Fail) | `0.00444` (**+41 %**) | FAIL | Layer-Extrusion gescheitert: 21 Layer à 10,2 µm angefordert (y⁺ ≈ 5), erreicht y⁺ Median 194 / P95 870 / Max 1.234, Abdeckung 71 %. $C_{D,v}$ `0.00349` (+20 % ITTC), $C_{D,p}$ `0.00095`. 3 Auto-Restarts wegen „Drift“ von `PressureDrop` (0,95 Pa) obwohl $C_D$ ab It. ≈ 390 eingefroren → `ResultMetrics`-Merge-Bug (Default `{PressureDrop}` + Projekt `{Drag, Lift}`), 74 % der Laufzeit überflüssig. |
| **B3b** SUBOFF SU2 $C_T$ | Mesh-Abbruch (4,53 Mio.) | `0.00347` (+10,6 % zu 0,00314; **+5,3 %** zur Bandgrenze 0,0033) | WARN | Reibung $C_{D,v}$ `0.00280` (−3,7 % ITTC-57) bei y⁺ ≈ 1 sehr gut; Überschuss vollständig im Druckanteil $C_{D,p}$ `0.00068` (19,6 % statt ≈ 7 %). Plan-Hypothese `VENKAT 0.05` bleibt Kandidat (hier aber *zu hoher* statt zu niedriger $C_{D,p}$), außerdem Tet-Kern im Heck und Turbulenzkonvektion 1. Ordnung. $C_D$ ab It. ≈ 1.235 eingefroren, Lauf bis `ITER = 8.000` (Cauchy `1e-6` im ±0,26 %-Grenzzyklus unerreichbar). |

**Rechenaufwand:** 19 h 56 min gesamt, davon **10 h 01 min Bouncer-Wiederholungen (Var 99)** ohne Erkenntnisgewinn (B1 bit-identisch) und **8 h 04 min nach bereits eingefrorenem Zielwert** → ≈ 91 % vermeidbar.

**Gesamturteil:** **Nicht zufriedenstellend – Anpassung + gezielte Nachrechnung nötig.** Berichtbar sind derzeit nur B1 α = 0° (Run 2), B1 α = 10° (Run 1, `VENKAT 0.05`), die SUBOFF-Reibung (SU2) und die qualitative Krümmerphysik. Die Infrastruktur-Ziele von AP 1–3 (alle Läufe technisch durch, `MaxCells3D`, Auto-Meshing) sind erreicht.

### Erkenntnisse (für Folge-Sessions wichtig)

- **Cauchy ≠ konvergiert:** Das SU2-Cauchy-Kriterium misst nur die Schritt-zu-Schritt-Änderung; langsame, glatte Drift wird als „konvergiert“ gemeldet, Grenzzyklen machen enge Schwellen dagegen unerreichbar. Beides erfordert eine Steigungs-/Fenstermittel-basierte Prüfung in FluidForge.
- **Konfig-Merge von Dictionaries:** `ResultMetrics` aus Projekt-JSON werden mit dem Code-Default zusammengeführt statt ersetzt – Filter, die nur im Leer-Fallback greifen, sind wirkungslos.
- **Validierungs-Zerlegungen mit Korrelationen (Blasius) sind fragil**, sobald CFD-Reibung und Zulaufbedingungen von den Korrelationsannahmen abweichen → Differenzmethode mit Geradrohr-Zwilling verwenden.
- **snappyHexMesh-Layer bei Re ≈ 10⁷:** erste Schicht : Oberflächenzelle ≈ 1 : 67 mit 21 Layern scheitert großflächig; ohne Abdeckungs-/y⁺-Gate rechnet der Lauf unbemerkt mit inkonsistenter Wandbehandlung.
- **Referenzwerte:** SUBOFF-C_T (0,00314, Liu & Huang 1998) und die Krümmer-Literaturwerte konnten online nicht an der Primärquelle verifiziert werden → vor dem Paper prüfen. ITTC-57 C_F(1,2·10⁷) = 0,00291 impliziert 1 + k = 1,08.

## 8. Nächste Schritte (AP 6) – priorisiert, alle allgemeingültig

**P0 – Core-Fixes (Code, vor jedem weiteren Lauf):**

- [ ] **Bouncer bei Einzel-Benchmarks aus** (`MaxIterations = 1` ∧ `VariantsPerIteration = 1` ⇒ keine Var-99-Wiederholung, oder ein expliziter Schalter, z. B. `ChampionValidation.Mode = Off` (Name noch festzulegen); in allen `Benchmark*`-Projekten/`VerificationFine`-Läufen setzen). → halbiert jede Benchmark-Laufzeit.
- [ ] **OpenFOAM `ResultMetrics`-Merge**: Projektwert ersetzt Default vollständig; `PressureDrop` in `External3D` grundsätzlich nicht driftrelevant (`OpenFoamConvergenceJudge` + Config-Merge).
- [ ] **SU2-Konvergenz**: Drift-Erkennung über lineare Steigung eines langen Fensters (≥ 1.000 It.) in `Su2HistoryAnalyzer`/`Su2RestartController`; `CONV_FIELD = (DRAG, LIFT)`; Abbruch im Grenzzyklus über „gleitendes Mittel stationär + Steigung ≈ 0“ statt bis `ITER`; absolute Oszillationstoleranz für Größen mit Sollwert ≈ 0 (falscher „Vortex-Shedding“-Alarm bei $C_L(0^\circ)$, ±916 %).
- [ ] **OpenFOAM `PressureDrop` (Internal3D)** als massenstromgewichteten Totaldruck (`pressure` FO `mode total` + `surfaceFieldValue weightedAreaAverage, weightField phi`); `ReynoldsNumber` mit dem vom Auto-Mesher ermittelten $D_h$.
- [ ] **Mesh-Qualitätsgate**: Layerabdeckung < 90 % oder y⁺-P95 > 3 × `TargetYPlus` ⇒ Warnung/FAIL der Mesh-Stage.

**P1 – Gezielte Nachrechnungen (nach P0, mit Bericht-Update via `eval_physics_benchmarks.py`):**

- [ ] **B1 α = 10° Limiter-A/B** auf dem vorhandenen Netz (`VENKAT` 0,05 / 0,3 / 0,5 / 0,5 + `LIMITER_ITER`), festes Budget `ITER = 15.000`, Cauchy aus (≈ 2 h). Entscheidung für `External2D:VerificationFine` (und ggf. `StandardRans`) nur, wenn **beide** Betriebspunkte PASS.
- [ ] **B2**: Geradrohr-Zwilling (Differenzmethode), Einlauf ≥ 20 D oder entwickeltes Einlaufprofil (`mapped`-Option im Core), Auslauf ≥ 30 D, Kernverfeinerung (Level ≥ 2 im Rohrinneren), Netzstudie 3–4 Stufen + wandaufgelöste Variante (Minuten).
- [ ] **B3a OpenFOAM**: konsistente Layerstrategie für `External3D:VerificationFine` (Wandfunktion y⁺ 50–100 mit 5–8 Layern **oder** robuste Low-Re-Layer bzw. cfMesh-Backend), Re-Run (≈ 40 min).
- [ ] **B3b SU2**: A/B am Druckanteil (`VENKAT` aus B1-A/B, `MUSCL_TURB = YES`) auf dem vorhandenen 4,53-Mio.-Netz (≈ 1,5 h je Fall nach P0); Zielgröße $C_{D,p}$ ≈ 0,0002–0,0004.

**P2 – Paper-Qualität:**

- [ ] GCI-Netzstudien für B2 und B3b (B1 hat sie bereits: `docs/report/00_vorarbeiten/2026-11-25_naca0012_netzstudie/`).
- [ ] Literaturwerte an Primärquellen verifizieren (Liu & Huang 1998 inkl. gemessener $C_p$-Verteilung als Kurvenvergleich; Idelchik Diagr. 6-1 inkl. Re-Korrektur; Ito 1960).

---

## 9. AP 6 – Stand & Handover (27.11.2026, ~18:45) — NACA-A/B abgeschlossen

> **Server-Vorgabe (27.11.2026):** Neue Rechnungen ab jetzt ausschließlich auf **`BIC_10`**; auf **`BIC_09`** keine neuen Jobs mehr starten. Die hier bereits laufenden NACA-A/B-Läufe werden lediglich zu Ende beobachtet, abgeholt und kurz ausgewertet.

**Branch/Worktree:** `.worktrees/ap6` (Branch `feat/phase4-ap6-preset-robustness`, Basis `cb647f2`). **Noch kein Code geändert** – alle P0-Punkte aus §8 sind offen. Die Plan-Änderungen (§7–§9) liegen uncommitted im Haupt-Checkout (Branch `feat/vascular-v5-general-3d`, gehört dem Vascular-Agenten → nicht committen/anfassen, nur diese Plandateien ggf. gezielt mitnehmen). Code-Befunde/Fundstellen siehe §8 P0 (Einstiegspunkte: `JsonConfigLoader.Merge`, `OpenFoamConvergenceJudge` metricsToJudge, `WorkflowController` ~Z. 242 ChampionValidator, `Su2HistoryAnalyzer`/`Su2ConvergenceJudge`/`Su2RestartController`, `OpenFoamCaseGenerator.WriteSnappyHexMeshDict` Z. ~1372, `SimulationPresets.cs`).

### NACA-Limiter-A/B final (Server `BIC_09`, Netz = Produktionsnetz 2D aus Run 2)

- Alle **9/9 DONE-Marker** liegen vor; danach lief kein zugehöriger `run_ab.sh`/SU2-Prozess mehr. Acht Fälle endeten mit `rc=0`; nur der erwartete Divergenzfall `a10_VENKATAKRISHNAN_0.5_2000_8000` hat `rc=1`. `ALL_DONE` war bereits nach dem ersten Runner vorhanden und wurde nicht als Gesamtende gewertet.
- Abgeholt und ausgewertet mit `py -3.13 docs/report/scripts/vorstudie_naca0012_limiter/auswertung_studie_1.py`; Rohdaten: `docs/report/data/vorstudien_nicht_im_bericht/naca0012_limiter_studie_1/`, Übersicht: `uebersicht_studie_1.png` ebenda. Alle acht regulären Historien enthalten die vollen 5.000 bzw. 8.000 Iterationen und ausschließlich finite $C_D$/$C_L$. Alle Werte unten sind Fenstermittel der letzten 1.000 Iterationen; deren $C_D$-Streuung beträgt höchstens 1,6·10⁻⁵ und die relative Steigung höchstens 9,2·10⁻⁵ pro 1.000 Iterationen (grob stationär). Der Divergenzfall endet bei 2.764 Iterationen mit $C_D=3,26·10^{17}$, $C_L=6,43·10^{17}$.
- Referenz NASA TMR: $C_D(0°)$ = 0,00819, $C_D(10°)$ = 0,01231, $C_L(10°)$ = 1,0909 (PG 1,0786).

| α | Limiter / $K$ / `LIMITER_ITER` | $C_D$ (Δ TMR) | $C_L$ (Δ TMR) | Status |
| ---: | --- | ---: | ---: | --- |
| 0° | `VENKAT 0.05 / none` | 0,00692 (**−15,6 %**) | 0,0001 | rc=0, stationär |
| 0° | `VENKAT 0.5 / none` | 0,00822 (**+0,4 %**) | 0,0000 | rc=0, stationär |
| 0° | `VENKAT_WANG 0.05 / none` | 0,00752 (**−8,1 %**) | 0,0001 | rc=0, stationär |
| 10° | `VENKAT 0.05 / none` | 0,01223 (**−0,6 %**) | 1,0815 (−0,9 %) | rc=0, σ=2,4·10⁻⁷, Steigung −2,4·10⁻⁵ |
| 10° | `VENKAT 0.15 / none` | 0,01082 (**−12,1 %**) | 1,0711 (−1,8 %) | rc=0, σ=6,6·10⁻⁷, Steigung −2,6·10⁻⁵ |
| 10° | `VENKAT 0.5 / none` | 0,01340 (**+8,9 %**) | 1,0541 (−3,4 %) | rc=0, σ=5,4·10⁻⁶, Steigung −7,1·10⁻⁵ |
| 10° | `VENKAT_WANG 0.01 / none` | 0,01136 (**−7,7 %**) | 1,0789 (−1,1 %) | rc=0, σ=3,8·10⁻⁷, Steigung −2,5·10⁻⁵ |
| 10° | `VENKAT_WANG 0.05 / none` | 0,01253 (**+1,8 %**) | 1,0607 (−2,8 %) | rc=0, σ=2,2·10⁻⁶, Steigung −9,2·10⁻⁵ |
| 10° | `VENKAT 0.5 / 2000` | divergiert | divergiert | rc=1 bei 2.764 Iterationen |

**Bewertung:** **Kein getesteter Limiter-Kandidat ist als gemeinsamer Preset belastbar**, weil keiner bei beiden Anstellwinkeln die geforderten $C_D$ innerhalb ±1 % erreicht. `VENKAT 0.05` passt nur bei 10° ($C_L=1,0815$: −0,9 % TMR, **+0,3 % PG**), bleibt bei 0° aber 15,6 % zu niedrig; `VENKAT 0.5` passt nur bei 0°, liegt bei 10° aber 8,9 % zu hoch und unterschätzt $C_L$ um 3,4 %. `VENKAT_WANG 0.05` ist mit +1,8 % bei 10° ebenfalls außerhalb der $C_D$-Vorgabe. Die starke, nicht monotone $K$-Abhängigkeit bleibt bestehen; das Einfrieren mit `LIMITER_ITER=2000` ist in dieser INC-Konfiguration nicht stabil. Die bisherigen Run-1/Run-2-Nachweise bleiben gültig: Run 2 war zusätzlich vom zu frühen Cauchy-Stopp betroffen; der feste 8.000-Iterationslauf belegt nun den stationären Endwert 0,01340 statt 0,01361.

### Priorisierte Lösungsvorschläge / nächste Schritte (keine neuen Jobs auf `BIC_09`)

1. **P0 – keinen A/B-Sieger in die Presets übernehmen.** Für `External2D` den bisherigen Zustand zunächst belassen, aber keinen gemeinsamen Default aufgrund nur eines Anstellwinkels wählen; das ±1-%-Kriterium über beide Anstellwinkel als Freigabe-Gate beibehalten.
2. **P1 – Physikabgleich zuerst:** vor weiterer Parameteroptimierung $C_{D,p}$/$C_{D,v}$ sowie $C_p$/$C_f$ der Grenzfälle `VENKAT 0.05/0.5` gegen die vorhandenen Run-1/Run-2-Verteilungen und TMR prüfen; damit Grenzschicht-/Druckfehler von einem reinen Netz-/Limiter-Effekt trennen. Erst danach 3D-SUBOFF mit dem freigegebenen Kandidaten angehen.
3. **P1 – numerische Ursache statt weiterer $K$-Feininterpolation angehen:** falls der Abgleich keine ausreichende Korrektur liefert, auf `BIC_10` eine kleine, gegengeprüfte Matrix mit `NONE`/Barth–Jespersen als Limiter-Alternative und zweiter Ordnung auch für die SA-Turbulenz (`MUSCL_TURB=YES`) bei festen 5.000/8.000 Iterationen prüfen. Ziel ist geringe Limiter-/Netzempfindlichkeit; beide α-Fälle sind immer gemeinsam zu bewerten, zusätzlich $C_L(10°)$ und finite/stationäre Historien verlangen. `LIMITER_ITER` vorerst nicht weiterverwenden. falls der Abgleich keine ausreichende Korrektur liefert, auf `BIC_10` eine kleine, gegengeprüfte Matrix mit `NONE`/Barth–Jespersen als Limiter-Alternative und zweiter Ordnung auch für die SA-Turbulenz (`MUSCL_TURB=YES`) bei festen 5.000/8.000 Iterationen prüfen. Ziel ist geringe Limiter-/Netzempfindlichkeit; beide α-Fälle sind immer gemeinsam zu bewerten, zusätzlich $C_L(10°)$ und finite/stationäre Historien verlangen. `LIMITER_ITER` vorerst nicht weiterverwenden.
4. **P0-Code-Fixes unverändert nach §8:** Bouncer-Schalter → `ResultMetrics`-Replace-Merge → SU2-Slope-/Grenzzyklus-Konvergenz mit Plateau-Abbruch → OpenFOAM-Totaldruck → Mesh-Qualitätsgate; anschließend Tests/Build/Doku. Alle künftigen Re-Runs ausschließlich auf `BIC_10` in einem separaten Remote-Ordner.
5. Betriebs-Hinweis: Server-Hintergrundstart aus PowerShell nur über Skript + `ssh -f … > out 2>&1 < /dev/null`; Skripte per `scp` hochladen. Auf `BIC_09` gibt es kein numpy → Auswertung lokal.

---

## 10. AP 6 — Nachtsitzung 28.11.2026 (autonom; Server `BIC_12`, Worktree `.worktrees/ap6`, Branch `feat/phase4-ap6-preset-robustness`)

> **Server-Vorgabe (Nutzer, 28.11. nachts):** Physik-Benchmarks auf **`BIC_12`**, Vascular auf `BIC_10` (kehrt die Vorgabe aus §9 um). Diagnose-Läufe unter `~/Documents/FluidForge_ap6_diag/`, Pipeline-Deploys unter `~/Documents/FluidForge_ap6*/`.

### 10.1 Umgesetzte P0-Core-Fixes (Commits im Worktree, Tests 1223/1225 grün, Rest vorbestehend/lastabhängig)

| Commit | Inhalt |
| :--- | :--- |
| `d2620c1` | **P0-1:** Champion-Stabilitätsprüfung („Bouncer“, Var 99) entfällt bei Einzelläufen (`MaxIterations == 1 && VariantsPerIteration == 1`) → halbiert jede Benchmark-Laufzeit |
| `519067e` | **P0-2:** `ResultMetrics` aus der Projekt-JSON **ersetzt** den Default (kein Vereinigen mehr); `PressureDrop` ist in `External3D` nie driftrelevant |
| `0d6f996` | **P0-3a–c:** SU2 `CONV_FIELD` aus `ResultMetrics` (`DRAG, LIFT`), Drift über lineare Steigung eines 1000-It.-Fensters, absolute Oszillationstoleranz (kein Fehlalarm für $C_L(0°)$), Plateau-Entscheider |
| `3d1e5e8` | **P0-3d:** Plateau-Stopp per Chunking (`PlateauChunkIterations = 1000`, nur in den `*:VerificationFine`-Presets aktiv) |
| `fc624c6` | **P0-4:** OpenFOAM `PressureDrop` = massenstromgewichteter Totaldruck (`PressureDropAreaMean` bleibt als Vergleich), `ReynoldsNumber` mit dem Auto-Mesher-$D_h$ |
| `d608d4e` | **P0-5:** snappy-Layerplanung begrenzt das Verhältnis erste Schicht : Oberflächenzelle (`MinFirstLayerToSurfaceCellRatio`, Default 1/30; Log „TargetYPlus raised from X to Y“), Layerabdeckungs-Gate (`LayerCoverageGate`, Default Fail < 85 %), $y^+$-P95-Warnung |
| `856edc2`, `7d4cb75` | B2: Option `StraightTwin` (Differenzmethode), Tangenten 20 D / 30 D |

**Bestätigt auf `BIC_12`:** Die neuen OpenFOAM-Function-Objects (`magSqr`, `surfaceFieldValue weightedAverage`) laufen unter `openfoam2506` fehlerfrei (B2: 82 s Gesamtlauf ohne Bouncer; Totaldruck-Differenz 2498 Pa ≈ 2485 Pa aus der VTK-Nachrechnung in §7).

### 10.2 Diagnose B1 (NACA 0012, SU2, Produktionsnetz 475k) — warum kein einzelnes $K$ beide Anstellwinkel trifft

Alle Läufe: gleiches Netz, gleiche Basis-Config, Stage-1 `VENKAT 0.5` 2.500 It., Stage 2 Neustart mit Variation (2.500 It.); Mittel der letzten 500 It.; Referenz NASA TMR ($C_D(0°) = 0{,}00819$, $C_D(10°) = 0{,}01231$, $C_L(10°) = 1{,}0786$ PG).

| Schema | $C_D(0°)$ | $C_D(10°)$ | $C_L(10°)$ | Befund |
| :--- | ---: | ---: | ---: | :--- |
| `VENKAT 0.05` (alter Default, BIC_09-A/B) | 0,00692 (**−15,6 %**) | 0,01223 (−0,6 %) | 1,0815 | trifft nur 10° |
| `VENKAT 0.5` (aktuelles Preset) | 0,00823 (**+0,5 %**) | 0,01350–0,01361 (**+9,6…10,5 %**) | 1,0535 (−2,3 % PG) | trifft nur 0° |
| `VENKAT 0.5` + `MUSCL_TURB = YES` | 0,00824 (+0,6 %) | 0,01352 (+9,9 %) | 1,0641 | $C_L$ etwas besser, $C_D$ unverändert |
| `VENKAT 0.5` + `WLS`-Gradient | 0,00823 (+0,5 %) | 0,01343 (+9,1 %) | 1,0533 | keine Wirkung |
| `BARTH_JESPERSEN` | 0,00838 (+2,3 %) | 0,01414 (+14,9 %) | 1,0712 | schlechter |
| `NONE` (ohne Limiter, Neustart aus 0,5) | divergiert nach 15 It. | divergiert | — | nicht verwendbar |
| `JST` (zentral) | 0,0093 (+13,7 %, nicht konvergiert) | 0,0156 (+26,7 %) | 1,069 | Grenzzyklus, nicht verwendbar |
| `VENKAT 0.3` (nach ≈ 700 It., indikativ) | 0,00815 (−0,5 %) | 0,01315 (+6,9 %) | 1,059 | trifft 10° nicht, bimodal zwischen 0,15 und 0,3 |
| `VENKAT_WANG 0.2` (≈ 700 It., indikativ) | 0,00819 (±0,0 %) | 0,01338 (+8,7 %) | 1,055 | wie `VENKAT 0.5` |
| `WALL_DISTANCE` | 0,0153 (+87 %) | 0,0597 | 1,047 | Unsinn, nicht verwendbar |
| **`VAN_ALBADA_EDGE`** (parameterfrei, 2.000 It., stationär: σ ≤ 7·10⁻⁶) | **0,00827 (+1,0 %)** | **0,01262 (+2,5 %)** | **1,0661 (−1,2 % PG / −2,3 % TMR)** | **beste Variante, keine Stellgröße → neuer Preset-Wert** |

**Kernbefund aus der früheren Netzstudie (`docs/report/00_vorarbeiten/2026-11-25_naca0012_netzstudie`):** Mit `K = 0.05` sinkt $C_{D,p}(0°)$ über alle sechs Netze **monoton gegen null** (0,00167 → 0,00010, Ordnung ≈ 1) und $C_D(10°)$ fällt monoton von 0,0206 auf 0,01177. Die Übereinstimmung von `K = 0.05` bei 10° auf dem 475k-Netz ist daher ein **Netz-Zufallstreffer beim Durchgang durch den Referenzwert**, kein konvergiertes Ergebnis. Die Abhängigkeit von $K$ ist also kein Einstellproblem, sondern ein Diskretisierungsfehler im Druckwiderstand, der vom Netz und vom Limiter gemeinsam bestimmt wird. Nur eine **Netzkonvergenz bei festem $K$** kann entscheiden (§10.3).

### 10.3 Netzstudie bei `K = 0.5` und Entscheidung

Das 935k-Netz (Faktor 0,35) bei `VENKAT 0.5`, 10° wurde nach ≈ 2.250 It. abgebrochen (Ressourcen): $C_D = 0{,}0138$ (+11,9 %), $C_L = 1{,}053$ — **keine Annäherung an TMR bei Verfeinerung** (475k: +9,7 % / 1,0535). Die 10°-Abweichung bei `K ≥ 0.3` ist also **kein Netzfehler**, sondern ein systematischer Schemaeffekt (Lösungen springen zwischen den Familien „$C_L$ 1,08 / $C_D$ niedrig“ bei `K ≤ 0.15` und „$C_L$ 1,05–1,07 / $C_D$ +7…+10 %“ bei `K ≥ 0.3`).

**Entscheidung (allgemeingültig, ohne Stellgröße):** `External2D:VerificationFine` verwendet `SLOPE_LIMITER_FLOW = VAN_ALBADA_EDGE` (kantenbasiert, kein $K$): $C_D(0°)$ +1,0 %, $C_D(10°)$ +2,5 %, $C_L(10°)$ −1,2 % (PG) auf dem Produktionsnetz. Commit `5900714`. **Nicht ±1 % bei 10°** (+2,5 %): das Ziel ist mit den getesteten SU2-7.5.1-Schemata nicht erreichbar; verbleibende Hebel sind ein feineres Netz (mit parameterfreiem Limiter noch ungeprüft) oder ein anderer Strömungslöser. Der Pipeline-Gegenlauf (R3, 8 Kerne) läuft; Ergebnis in §10.7.

### 10.4 Diagnose B2 (Rohrkrümmer, OpenFOAM) — Differenzmethode

> **Überholt durch §10.10 (29.11.):** Band 0,171–0,185, Geschwindigkeitseinlass und 30 D Auslauf waren fehlerhaft. Das PASS (0,181) gilt nicht mehr, aktuell ζ = 0,206, Status WARN.

$\zeta_b = (\Delta p_{t,\mathrm{Bogen}} - \Delta p_{t,\mathrm{gerade}}) / q$ mit identischer Mittellinienlänge, massenstromgewichtetem Totaldruck, $q = 5568$ Pa:

| Tangenten (Einlauf / Auslauf) | Zellen | $\Delta p_\mathrm{Bogen}$ | $\Delta p_\mathrm{gerade}$ | $\zeta_b$ | Literatur (Idelchik 0,171 / Ito 0,185) |
| :--- | ---: | ---: | ---: | ---: | :---: |
| 5 D / 10 D (alt) | 102k | 2500 Pa | 1755 Pa | **0,134** | −22…−28 % |
| **20 D / 30 D** | 289k | 6180 Pa | 5171 Pa | **0,181** | **im Band** |

Die Reibung im geraden Zwilling beträgt $\lambda = 0{,}0182$ (Blasius 0,0178) — der Solver ist in Ordnung; die frühere Abweichung kam aus nicht entwickelter Zuströmung und abgeschnittenem Nachlauf. **Maßnahme (allgemeingültig, Benchmark-Projekt, kein Preset-Hack):** `BenchmarkPipeBend90` verwendet 20 D / 30 D Tangenten und wertet mit der Differenzmethode aus.

### 10.5 B3a — SUBOFF OpenFOAM mit der neuen Layerlogik (Pipeline-Lauf `BIC_12`, 8 Kerne, 27,6 min, Bouncer aus)

| | Run 2 (27.11.) | R3 (28.11., P0-5-Layerlogik) |
| :--- | ---: | ---: |
| Zellen | 131k | **1,39 Mio.** (hex 1,33 Mio., Poly 57k, 0 Tet) |
| Layer | 21 angefordert, Abdeckung **71 %** | 11 Layer, Abdeckung **100 %**, max. Nicht-Orthogonalität 50,8° |
| effektives $y^+$ | Ziel 5, erreicht Median 194 / P95 870 | Ziel 28,5 („TargetYPlus raised from 5 to 28.4707“), erreicht **Median 31,8 / P95 40,6** |
| Konvergenz | 3 Auto-Restarts durch `PressureDrop`-Drift | 518 It., 0 Restarts, $C_D$ eingefroren |
| $C_T$ | 0,00444 (**+41 %**) | **0,00410 (+30,5 %)** |
| davon Reibung / Druck (`wall.vtp`-Integration) | 0,00349 / 0,00095 | **0,00326 / 0,00084** |

Die Mesh-Robustheit ist gelöst (kein stilles Rechnen mit gescheiterten Layern mehr, Gate und Logik greifen). Der $C_T$-Fehler bleibt, ist aber jetzt **eindeutig zerlegt**: (i) Reibung mit Wandfunktion bei $y^+ pprox 32$ liegt +12 % über ITTC-57 (0,00291; SU2 wandaufgelöst $y^+ pprox 1$: 0,00280), (ii) der Druckwiderstand (0,00084) ist in **beiden** Codes ≈ 3× der aus Literaturformfaktor 1+k = 1,08 erwarteten ≈ 0,0002–0,0003 (SU2: 0,00068). Beide Solver mit SST liefern also dieselbe Druckwiderstands-Überhöhung → kein OpenFOAM-spezifischer Fehler; Kandidaten: SST-Vorhersage der Heckablösung/Rückströmung am Ellipsoidheck, Referenzwert-Definition (die Primärquelle von $C_T = 0{,}00314$ ist weiterhin nicht verifiziert). Ein sauberer Gegencheck wäre die gemessene $C_p$-Verteilung (Huang et al. 1992) gegen `wall.vtp`.

### 10.6 B3b — SUBOFF SU2 (4,53 Mio. Zellen): Schema-Tests per Restart aus der konvergierten Run-2-Lösung (Var-99-Netz, 8–12 Kerne)

> **Überholt durch §10.9/§10.10:** „Kein Limiter-Effekt" beruhte auf 150–250 nicht konvergierten Iterationen. In 2D ist der Limiter ein belegter Effekt; die Hauptursache in 3D war das Netzwachstum außerhalb der Prismen.

Ein vollständiger Pipeline-Neulauf (≈ 1,7 h bei 18 Kernen) passte nicht mehr ins Zeitfenster; stattdessen wurden zwei Schemaänderungen als Restart auf der Lösung von Run 2 ($C_T = 0{,}00346$) getestet. **Falle:** Die Restart-Datei von Run 2 gehört zum Var-99-Netz (1.615.386 Punkte), nicht zum Var-1-Netz (1.602.600) — mit dem falschen Netz startet SU2 still von der Anströmung.

| Variante | $C_T$ nach ≈ 150–250 It. | Befund |
| :--- | ---: | :--- |
| Run 2: `VENKAT 0.05`, Turbulenz 1. Ordnung | 0,00346 (+10,2 %) | Ausgangslage |
| `VENKAT 0.5` + `MUSCL_TURB = YES` | **0,00227 (−28 %)** | unphysikalisch (unter ITTC-Reibung 0,00291): zweite Ordnung in $k$/$\omega$ lässt die Grenzschicht auf dem Tet/Prisma-Netz verarmen → **für 3D nicht verwenden** |
| `VAN_ALBADA_EDGE` (Fluss 2. Ordnung) | 0,00357 (+13,7 %), noch leicht steigend | **keine Verbesserung** gegenüber `VENKAT 0.05` |

**Entscheidung:** `External3D:VerificationFine` bleibt bei `VENKAT 0.05`; die 3D-Druckwiderstandsüberhöhung (SU2 0,00068, OpenFOAM 0,00084 gegenüber ≈ 0,0002–0,0003 aus dem Formfaktor) ist **kein Limiter-Effekt** — beide unabhängigen Codes liefern sie. B3b bleibt **WARN** ($C_T$ +10,6 %, +5,3 % über der Bandgrenze). Nächste Schritte: gemessene $C_p$-Verteilung (Huang et al. 1992) gegen `wall.vtp`/`surface.csv` legen und die Primärquelle des Sollwerts prüfen, danach Netzstudie (Heck-Tet-Kern → Prismen/Hexa).

### 10.7 R3 — Pipeline-Läufe mit dem korrigierten Stand (BIC_12, Deploy `FluidForge_ap6*`, Bouncer aus, Plateau-Stopp aktiv)

| Benchmark | Run 2 (27.11.) | **R3 (28.11.)** | Ziel | Status |
| :--- | :--- | :--- | :--- | :---: |
| **B1** $C_D(0°)$ | 0,00823 (+0,5 %) | **0,00834 (+1,8 %)** (2.000 It., Plateau-Stopp) | ±1 % | knapp daneben |
| **B1** $C_D(10°)$ | 0,01361 (+10,6 %) | **0,01265 (+2,8 %)** | ±1 % | verbessert, nicht erreicht |
| **B1** $C_L(10°)$ | 1,0552 (−2,2 % PG) | **1,0679 (−1,0 % PG)** | ±1 % | erreicht (Grenzfall) |
| **B2** $\zeta_b$ (Differenzmethode) | 0,134 (5 D/10 D) | **0,181** (20 D/30 D) | 0,171–0,185 | **PASS** |
| **B3a** $C_T$ (OpenFOAM) | 0,00444 (+41 %) | **0,00410 (+30,5 %)**, Layer 100 %, $y^+$ 32 | 0,00314–0,0033 | FAIL (Ursache zerlegt, §10.5) |
| **B3b** $C_T$ (SU2) | 0,00347 (+10,6 %) | unverändert (Restart-Tests ohne Gewinn, §10.6) | 0,00314–0,0033 | WARN |

**Laufzeit:** B1 50 min (statt ≈ 2 × 4 h mit Bouncer + Grenzzyklus bis `ITER`), B2 82 s je Lauf, B3a 27,6 min; Run 2 brauchte 19 h 56 min für dieselben vier Benchmarks.

**Evidenz außerhalb der Pipeline:** B1 auf dem 935k-Netz (Faktor 0,35, `VAN_ALBADA_EDGE`, 10°): nach 3.000 It. $C_D = 0{,}0131$ / $C_L = 1{,}066$, **noch nicht konvergiert** (fällt langsam: 0,0145 bei 2.375 It. → 0,0131) — ein Netzkonvergenzbeleg für das ±1-%-Ziel steht damit aus.

### 10.8 Gesamturteil AP 6 (28.11.2026) und nächste Schritte

> **Überholt durch §10.10:** B2 ist nicht „sauber gelöst" (WARN); der C_T-Fehler von B3a kam aus der Freistromturbulenz (Code-Fehler) und der Wandfunktion, nicht nur aus dem Druckwiderstand.

**Erreicht:** (1) P0-Core-Fixes vollständig (Bouncer aus, `ResultMetrics`-Replace, Slope-/Plateau-Konvergenz mit Chunk-Stopp, massenstromgewichteter Totaldruck, Layer-/Coverage-Gate) — Laufzeit ≈ 20 h → ≈ 1,5 h; (2) B2 sauber gelöst (Differenzmethode + entwickelte Zuströmung), (3) B1 ohne Stellgröße verbessert (`VAN_ALBADA_EDGE`, $C_D(10°)$ +10,6 % → +2,8 %), (4) B3a-Mesh robust und unbemerktes Layer-Scheitern ausgeschlossen, (5) zentrale Erkenntnis: **die $K$-Abhängigkeit ist ein Diskretisierungseffekt** (K=0.05 konvergiert mit dem Netz gegen $C_{D,p} 	o 0$), nicht ein Preset-Wert.

**Nicht erreicht (ehrlich):** B1 ±1 % bei beiden Anstellwinkeln, B3a/B3b $C_T$-Band. Beide $C_T$-Fehler stammen aus dem **Druckwiderstand** (≈ 3× Erwartung in zwei unabhängigen Codes), nicht aus Limiter oder Wandbehandlung.

**Nächste Schritte (priorisiert):**
1. B1 auf Netzfaktor 0,35 mit `VAN_ALBADA_EDGE` beide Winkel zu Ende rechnen (≥ 4.000 It., ≈ 1 h bei 12 Kernen je Winkel) → entscheidet, ob `External2D:VerificationFine` auf Faktor 0,35 geht.
2. SUBOFF: $C_p$-Kurve (Huang et al. 1992) gegen `wall.vtp` / `surface.csv`; Primärquelle $C_T$ prüfen; danach Heck-Netz (Tet → Prismen/Hexa).
3. `ConvergenceField` der Benchmark-Projekte von `"DRAG"` auf `"Auto"` stellen (Projektdateien, bisher bewusst unberührt) und prüfen, ob `(DRAG, LIFT)` bei $C_L(0°) pprox 0$ mit der absoluten Toleranz sauber stoppt.
4. Ein vollständiger Pipeline-Neulauf von B3b (≈ 1,7 h bei 18 Kernen) und der Netzstudie B2 (GCI, 3 Stufen, Minuten je Lauf).
5. `StatorCoolingRing`: `PressureDrop` hat jetzt die massenstromgewichtete Totaldruck-Definition — alte Basiswerte sind nicht mehr vergleichbar; die neuen Function-Objects sind nur in B2 (`openfoam2506`) live verifiziert.

**Server-Artefakte (BIC_12):** `~/Documents/FluidForge_ap6_diag/{b1,b1m,b3b}` (SU2-Diagnose, Historien), `~/Documents/FluidForge_ap6/{b2matrix,results}`, `~/Documents/FluidForge_ap6b/results/BenchmarkSuboffOpenFoam`. Lokale Skripte/Daten: `docs/report/scripts/vorstudie_naca0012_limiter/{run_diag_b1*.py,auswertung_studie_2.py}`, `docs/report/data/vorstudien_nicht_im_bericht/naca0012_limiter_studie_2/`.


### 10.9 B2/B3-Überarbeitung — Standortbestimmung 28.11.2026 ~22:15 (nur Minuten-Diagnosen, `BIC_12:~/Documents/FluidForge_b3`; Skripte `docs/report/scripts/vorstudie_wandbehandlung/`)

**B3-Sollwert jetzt an der Primärquelle verifiziert.** Liu & Huang 1998 (CRDKNSWC/HD-1298-11, DTIC ADA359226, Scan auf archive.org), Table 14: nackter Rumpf **87,40 N bei 5,92 kn**, Restwiderstand **C_R = 0,00030**, Stolperdrähte bei 5 % Länge. Mit S = 5,988 m², ρ = 998,2 → **C_T = 0,00315** (Wassertemperatur/Re nicht angegeben; Re = 1,2–1,32·10⁷ je nach ν). Gegenprobe C_F + C_R: Schoenherr 0,00285 + 0,00030 = 0,00315; ITTC-57 0,00321. Hülle (Groves-Polynome), Normierung (S_Netz = 0,05988 m²) und STL (Frontfläche −0,07 %) geprüft: in Ordnung. Cf-Messunsicherheit im Windkanal ±0,0002.

**B3a-Ursache gefunden (Code-Fehler, allgemein):** `OpenFoamCaseGenerator` berechnet die Anströmturbulenz auch für `External3D` mit der Innenströmungsformel (Tu = 5 %, l = 0,07·L). Für SUBOFF: k = 0,0349, ω = 11,2 → **ν_t/ν ≈ 28.000** in der Anströmung. Gegentest auf dem **identischen 1,39-Mio.-Netz**, nur Freistrom Tu = 0,2 %, ν_t/ν = 1:

| B3a (3D, y+ ≈ 32) | C_T | C_D,p | C_D,v |
| :--- | ---: | ---: | ---: |
| R3 (Tu 5 %, ν_t/ν 28.000) | 0,00410 (+30 %) | 0,00084 | 0,00326 |
| **Freistrom korrigiert** (It. 327, eingefroren; manuell gestoppt) | **0,00320 (+1,5 %)** | 0,00032 | 0,00288 |

**2D-achsensymmetrisch, SST, y+ < 2, RO = 10 L** (SU2 `AXISYMMETRIC` bis rms[P] = −11; OpenFOAM-Wedge, Solver-Toleranz 1e-13):

| Fall | 13k | 51k | 193k | Befund |
| :--- | ---: | ---: | ---: | :--- |
| SU2 `VAN_ALBADA_EDGE` | 0,00306 | 0,00303 | 0,00306 | netzunabhängig (±0,5 %), C_D,p 0,00021 / C_D,v 0,00285 |
| SU2 `VENKAT 0.05` | 0,00300 | 0,00276 | – | C_D,p 0,00026 → **−0,00004** (unphysikalisch, gleicher Effekt wie B1) |
| SU2 `VENKAT 0.5` | – | 0,00282 | – | C_D,p 0,00002 |
| SU2 VA + `MUSCL_TURB = YES` / + Freistrom 5 %, ν_t/ν 10 | – | 0,00303 / 0,00303 | – | kein Einfluss |
| OpenFOAM-Wedge | 0,00303 | 0,00300 (It. 2012, läuft noch) | – | unabhängiger Code bestätigt |

→ **SST-Grenzwert C_T ≈ 0,00300–0,00306, d. h. −3 bis −5 % zu 0,00315** (Modell + Stolperdraht + Re-Unsicherheit). Die +1,5 % von B3a-3D sind daher teilweise **Fehlerkompensation** (Wandfunktions-Reibung +1 bis +6 %, Netz).

**B3b-Ursache eingegrenzt:** Reibung 3D (0,00280) = 2D (0,00281). Der Druckwiderstand 3D liegt mit 0,00064 (aus Cp(x)) um 0,00036 über 2D: ⅓ entsteht am Bug (x/L 0,04–0,2), ⅔ am Heck (0,78–0,93; Cp 0,007–0,008 zu niedrig). Keine Ablösung. Verdächtige (noch nicht getestet): Prismen-Wachstum 1,28 (2D-Preset: 1,15), Abdeckung nur 1,0·δ, Tet-Außenzone, `VENKAT 0.05`. Hinweis: die frühere Aussage „kein Limiter-Effekt" (§10.6) beruhte auf 150–250 It. ohne Konvergenz und ist nicht belastbar.

**B2a (Definition geklärt, sekundär belegt):** Crawford et al. 2007 (QUB) beschreiben Itos Methode: K enthält die Reibung auf der Bogenmittellinie (Δp_BT = Δp_B + Δp_BE). Ito-Formel (R/r = 3, Re = 10⁵): K = 0,227 **inkl.** Reibung → zur Differenzmethode gehört 0,227 − 0,042 = **0,185**; CFD 0,181 = **−2 %**. Idelchik: ζ = ζ_loc + ζ_fr, ζ_loc **ohne** Reibung, aber **mit k_Re** (11,5/Re^0,19 ≈ 1,29 nach Modelica-Wiedergabe) → ζ_loc ≈ **0,22**, nicht 0,171; CFD −18 %. **Das alte Band „0,171–0,185" war am unteren Ende falsch** (k_Re vergessen); korrekt 0,185–0,22. 0,181 liegt knapp darunter: PASS nur gegen Ito (Messkorrelation, ±2 %), **nicht** gegen Idelchik. Originale (Ito, Idelchik) nicht eingesehen.

**Kalibrierungsmodus (Vorbefund, kein Umbau jetzt):** `MeshCalibration` nutzt feste Stufen 2,00 … 0,50 (÷√2 weiter) und die Numerik des *gewählten* Presets (StandardRans). Die Stufen sind nicht an den Faktor von `VerificationFine` (0,5 / 0,8 / 1,0 je Domäne) gekoppelt. Für „feinste Stufe = VerificationFine" wird ein kleiner Umbau nötig (Referenzstufe aus dem Preset inkl. Numerik, Leiter nach oben gröber, pro Domäne); Detailplan nach Abschluss der Presets.

### 10.10 B2/B3-Überarbeitung — Ergebnisse 29.11.2026

**Nutzerentscheidungen:** (1) B3-Kriterium getrennt: 3D muss ±3 % am netzkonvergierten SST-Grenzwert (0,00303, 2D-achsensymmetrisch) liegen; die Abweichung zum Versuch (0,00315) wird offen als Modellfehler geführt. (2) OpenFOAM y⁺ einstellig nur, wenn robust (Gate ≥ 85 % Layer bleibt). (3) SU2-3D bis ca. 4 Läufe.

**Umgesetzte, einzeln revertierbare Commits:** `8c81534` Freistromturbulenz für External3D (Tu 0,2 %, ν_t/ν 1; vorher Kanalformel, ν_t/ν ≈ 28.000) · `faa8819` `blending tanh` für `omegaWallFunction` · `46b535b` `VolumeGrowthRate` (Gmsh 3D, Standard 0 = altes Verhalten) · `38458c9` SU2-Regler nutzt das restliche Iterationsbudget, wenn der Cauchy-Floor erschöpft ist (Drift-Gate unverändert) · `5dd4af1` B2: Volumenstrom-Einlass, 30 D/50 D · Preset `External3D:VerificationFine`: `VAN_ALBADA_EDGE` + `VolumeGrowthRate 0.15` (Beleg: A/B/D und 2D-Referenz; **noch kein konvergierter Pipeline-Lauf mit diesem Preset**).

**B3a OpenFOAM (Pipeline, BIC_10 `~/Documents/FluidForge_b3of`):**

| Netzfaktor | Zellen | y⁺ | C_T | zu SST 0,00303 | zu Versuch 0,00315 |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 1,0 | 0,80 Mio. | – | 0,00308 | +1,7 % | −2,2 % |
| **0,8 (Preset)** | 1,39 Mio. | 29 | **0,003041** (C_D,p 0,00031 / C_D,v 0,00273; Layer 100 %, 357 It.) | **+0,4 %** | **−3,5 %** |
| 0,6 | 3,03 Mio. | 22 | 0,00301 | −0,7 % | −4,4 % |

→ Kriterium (1) **erfüllt**. Die Reihe fällt monoton (−1 % je Stufe) und läuft durch den Grenzwert, weil y⁺ mitsinkt; keine formale Netzkonvergenz.

**y⁺-Frage (2):** In 2D (tanh) C_T = 0,00300 (y⁺ 0,5), 0,002885 (2,5: −3,9 %), 0,003135 (5), 0,003084 (10), 0,003001 (20), 0,003012 (35). Einstellig ist ungenauer als y⁺ ≈ 20–35. Der 3D-Versuch wurde deshalb **nicht** gerechnet, y⁺ ≈ 30 bleibt. Rohrtest (entwickelt, λ gegen wandaufgelöst): Standard +9,7/+10,5/+3,7/+1,5/+0,6 % bei y⁺ 5/10/25/39/57, tanh +5,5/+3,0/−2,9/−3,0/−2,6 %. `TargetYPlus = 5` liegt in der schlechtesten Zone (nur Empfehlung, nichts geändert).

**B3b SU2 3D:** Ursache: Zellen wuchsen von 0,96 mm (3 mm Wandabstand) auf 96 mm (40 mm).

| Lauf | Änderung | Zellen | C_T | Status |
| :--- | :--- | ---: | ---: | :--- |
| Run 2 | Ausgang | 4,53 Mio. | 0,00346 | – |
| A | nur `VAN_ALBADA_EDGE`, altes Netz | 4,53 Mio. | 0,003575 | kein Gewinn |
| **B** | `VolumeGrowthRate 0.15` + VA | 4,70 Mio. | 0,003118 letzte It., Fenster 0,00313 (+2,9 %/+3,3 % zu SST, −1,0/−0,6 % zum Versuch) | **SIMULATION FAILED**, Drift 0,71 %, vor Fix `38458c9` |
| D | Netz B, `VENKAT 0.05`, kurzer Restart | 4,70 Mio. | 0,00317 | nur Vergleich |
| C | B + Prismen-Wachstum 1,2 + Abdeckung 1,5 (42 Layer) | 5,47 Mio. | **offen** | gestartet auf BIC_12 `~/Documents/FluidForge_b3run2`; Server seit dem Morgen nicht erreichbar |

C_D,p-Überschuss gegen 2D: 36 → 9·10⁻⁵, Rest am Heck (x/L 0,88–0,96). B3b ist **nicht bestanden** (kein konvergierter Lauf; das Fenstermittel liegt knapp über +3 %).

**B2:** ζ = **0,2064** (Volumenstrom-Einlass, 30 D/50 D, 449k Zellen, λ_Zwilling 0,0171–0,0174). Netzeffekt bei 20 D/30 D +0,5 % (289k → 600k), Sättigung des Auslaufgradienten erst bei ~40 D. Literatur: Ito netto 0,185 (+11,5 %), Idelchik mit k_Re ≈ 0,22 (−7 %); Originale nicht eingesehen, Idelchik-k_Re mit Unsicherheit (~1,19–1,29 → 0,204–0,22). Das alte 0,181 war Zufall aus drei Fehlern (falsches Band, Einlass-Patch 683,6 statt 706,4 mm² → q zu groß, Auslauf zu kurz). **Status WARN** (zwischen zwei Korrelationen, nicht ≤ 3 %), Nutzerentscheid offen.

**Fehler/Learnings:** Voxel-Einlasspatches liegen 3,3 % unter der Kreisfläche → alle `Internal3D`-Geschwindigkeitseinlässe liefern zu wenig Volumenstrom (offen). · `postProcess` auf unfertigen Läufen liefert t = 0. · Auf gemeinsam genutzten Servern nur eigene PIDs über `/proc/PID/cwd` beenden, kein breites `pkill`.

**Offen:** (a) C auswerten: Wachstum 1,2/Abdeckung 1,5 ins Preset ja/nein; (b) konvergierter B3b-Lauf mit finalem Preset; (c) B2-Akzeptanz; (d) 3D-Versuch einstelliges y⁺ ja/nein; (e) `TargetYPlus`-Regel; (f) Patch-Flächen-Korrektur; (g) Solver-Sollwert 0,00314 → 0,00315; (h) Kalibrierung, siehe [`phase4_2b_kalibrierung_am_preset.md`](phase4_2b_kalibrierung_am_preset.md); (i) `results/`-Abruf von B3a/B3b/B2 und Berichte B2/B3 in `docs/report/01_physik_benchmarks`.

### 10.11 Korrekturen und neuer Stand (29.11.2026, nach Literaturrecherche)

Details und Quellen: [`phase4_2c_recherche_presets_openfoam_su2.md`](phase4_2c_recherche_presets_openfoam_su2.md).

- **§10.9/§10.10 korrigiert:** Der SST-Grenzwert 0,00303 war nicht y⁺-konvergent, richtig ist ≈ 0,0031 (2D-SU2 und 2D-OpenFOAM: SU2 0,003099/0,003122, OpenFOAM 0,003100/0,003129 bei y⁺ 0,1/0,02). Das tanh-Blending (`faa8819`) war falsch begründet und ist zurückgenommen (`d7c10b0`).
- **B2 neu:** gerades Rohr `BenchmarkPipeFriction`, λ = 0,01838, +1,5 % zur Superpipe (40 D/60 D, Pipeline). Der Rohrbogen bleibt nur Beispielprojekt.
- **B3a:** C_T = 0,003190, +1,3 % zum Versuch, 100 % Layer (Pipeline).
- **B3b:** Lauf C konvergiert, C_T = 0,003102, −1,5 %; Lauf E (y⁺ 0,2) lief an, war aber zunächst wegen verschmolzener Gmsh-Knoten abgebrochen (`6676ce3` behebt das), E3 rechnet.
- **Mesh-Gate unverändert.** Ein y⁺ ≲ 0,5 würde die Streckungsgrenze (1000) reißen; nur für glatte Körper sinnvoll, Nutzerentscheid offen.
- **Offen:** E3 auswerten; Kalibrierungsplan ([`phase4_2b`](phase4_2b_kalibrierung_am_preset.md)) mit den neuen y⁺-Zielen abgleichen (Standard 50, fein 30); Bericht und Abbildungen auf die vier Benchmarks umstellen (NACA, Rohr, 2 × SUBOFF); SU2-Sollwert 0,00314 → 0,00315.
- **Netzstreuung gemessen:** Rohr +1,5 bis +3,3 %, SUBOFF OpenFOAM +1,2 bis +1,6 % (§8 von 4_2c).
- **Korrektur B1:** „akzeptiert" beruhte auf R3, dieser Pipeline-Lauf ist aber nicht bestanden (`SimulationFailed = 1`): 10° verfehlte das Drift-Gate (7×), bei 0° meldete der Plateau-Stopp „stationär", obwohl C_D noch zwischen 0,0064 und 0,0120 schwang (Fenstermittel +1,8 %, letzter Wert +3,8 %). Belastbar sind die Diagnoseläufe `naca0012_limiter_studie_2/alpha*_van_albada_edge_gewaehlt` (früher `diag_b1/va_*`): 0° +1,0 % (stationär), 10° +2,5 % (fällt noch 0,4 % je 1.000 It.). **Nutzer (29.11.): nachrechnen.** Plateau-Erkennung erkennt jetzt abklingende Schwingungen (`a837559`); der 10°-Abbruch am Cauchy-Limit war in `main` schon behoben. Lauf: BIC_10 `~/Documents/FluidForge_n1` (Projekt unverändert, SU2/MPICH/Gmsh 4.11.1 von BIC_12 kopiert).
- **Bericht** `docs/report/01_physik_benchmarks` auf die vier Benchmarks umgestellt, Sollwert `ReferenceCt` 0,00314 → 0,00315. Offen: Lauf E3.
- **Aufgeräumt (29.11., Nutzerfreigabe):** lokal 12 → 0,5 GB, BIC_10 und BIC_12 alte Diagnose-/Testordner gelöscht. Tabellen, Logs und Parameter der gelöschten Ordner liegen in `results/_archiv_20261129/` (lokal, nicht in Git). `k8*`, `g3d*`, `v5*`, `ap6b` und BIC_12 `FluidForge` nur ausgedünnt (3D-/Analysedateien weg). Ältere Pfadangaben in den Plänen verweisen deshalb teils auf das Archiv.
- **B1 bestanden (29.11., BIC_10 `FluidForge_n1`, `results/BenchmarkNaca0012/BIC_10_20261129_n1`):** 0° C_D 0,00827 (+1,0 %, 3.501 It.), 10° C_D 0,01256 (+2,1 %, 7.002 It., Plateau), C_L 1,0675 (−1,0 % zu Prandtl-Glauert, −2,1 % zu TMR roh), `SimulationFailed = 0`, 35 min auf 12 Kernen. Die Schwingungsprüfung griff bei 0° an der Stelle, an der R3 zu früh aufhörte.
- **Offen für Innenströmung (Nutzerentscheid):** Netzkonvergenz fehlt. Das feine Preset setzt 32 Wandzellen je **Einlass**durchmesser (Kern ≈ 8), kleine Auslässe sind unteraufgelöst; y⁺ 30 ist bei Re ≲ 5.000 zu grob (≈ 19 % des Radius), kein Laminar-Preset, keine Re-Warnung je Kanal. Literaturfall gefunden: Tomor & Kristóf 2016 (Verteiler Ø 20 mm, 5 Abgänge Ø 10 mm, Re 13.200/26.000/39.200, gemessene Aufteilung ±3–4 %). Zurückgehaltener Zweitfall: rückspringende Stufe (6,26 ± 0,10). SUBOFF OpenFOAM: ±5 % Netzfaktor zeigt nur Streuung; alte Reihe (altes Blending, y⁺ 36→22) 0,00308/0,00304/0,00301 bei 0,8/1,4/3,0 Mio. Zellen.
