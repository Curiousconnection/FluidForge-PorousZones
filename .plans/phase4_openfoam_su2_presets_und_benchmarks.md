# Phase 4.2 — OpenFOAM-/SU2-Preset-Reife, Konvergenz-Upgrade, Skaleninvariantes Auto-Meshing & Physik-Benchmarks (B1–B3)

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

## 9. AP 6 – Stand & Handover (27.11.2026, ~17:30) — Läufe auf `BIC_09` laufen

**Branch/Worktree:** `.worktrees/ap6` (Branch `feat/phase4-ap6-preset-robustness`, Basis `cb647f2`). **Noch kein Code geändert** – alle P0-Punkte aus §8 sind offen. Die Plan-Änderungen (§7–§9) liegen uncommitted im Haupt-Checkout (Branch `feat/vascular-v5-general-3d`, gehört dem Vascular-Agenten → nicht committen/anfassen, nur diese Plandateien ggf. gezielt mitnehmen). Code-Befunde/Fundstellen siehe §8 P0 (Einstiegspunkte: `JsonConfigLoader.Merge`, `OpenFoamConvergenceJudge` metricsToJudge, `WorkflowController` ~Z. 242 ChampionValidator, `Su2HistoryAnalyzer`/`Su2ConvergenceJudge`/`Su2RestartController`, `OpenFoamCaseGenerator.WriteSnappyHexMeshDict` Z. ~1372, `SimulationPresets.cs`).

### Laufender NACA-Limiter-A/B (Server `BIC_09`, 20 Kerne, Netz = Produktionsnetz 2D aus Run 2)

- Paket lokal: `docs/report/scripts/ab_naca/` (`naca.geo`, `base_a0/a10.cfg`, `run_ab.sh`); Remote: `BIC_09:~/Documents/FluidForge_ap6_ab/naca/a<α>_<Limiter>_<K>_<LIMITER_ITER|none>_<ITER>/` (`su2.log`, `history.csv`, `DONE` = `rc=… dur=…`; `ALL_DONE` je Runner). Feste Iterationszahl, Cauchy aus (`1e-14`), 5 Kerne/Fall, ≈ 0,6 s/Iteration.
- Runner 1 (α = 10°, 6 Fälle, Start ≈ 16:35): 4 fertig; **`VENKAT 0.15` und `VENKAT_WANG 0.01` bei ≈ It. 4.500/8.000, fertig ≈ 18:00**.
- Runner 2 (α = 0°, Start 17:23, `ITER = 5000`): `VENKAT 0.05`, `VENKAT_WANG 0.05` (fertig ≈ 18:15), danach `VENKAT 0.5` als Gegenprobe (fertig ≈ 19:05). Runner läuft über `nohup setsid`, unabhängig von der SSH-Sitzung.
- **Abholen & Auswerten:** `py -3.13 docs/report/scripts/ab_naca_limiter_eval.py --fetch` → Konsole + `docs/report/01_physik_benchmarks/tables/T_ab_naca_limiter.png`. Referenz NASA TMR: $C_D(0°)$ = 0,00819, $C_D(10°)$ = 0,01231, $C_L(10°)$ = 1,0909 (PG 1,0786). Zwischenstand-Rohdaten liegen schon in `docs/report/data/ab_naca_limiter/`.

### Zwischenergebnisse α = 10° (letzte 1.000 It.)

| Fall | It. | $C_D$ (Δ TMR) | $C_L$ (Δ TMR) | Bemerkung |
| :--- | ---: | :--- | :--- | :--- |
| `VENKAT 0.05` | 8000 | 0,01223 (−0,6 %) | 1,0815 (−0,9 %) | glatt konvergiert, σ 2·10⁻⁷ — **bester Kandidat** |
| `VENKAT 0.5` (Run-2-Setting) | 8000 | 0,01340 (**+8,9 %**) | 1,0541 (−3,4 %) | **kein Grenzzyklus**, stationär; Run 2 (+10,6 %) war zusätzlich ein *zu früher Cauchy-Stopp* bei It. 3.266 ($C_D$ bei It. 3000 = 0,01362) |
| `VENKAT_WANG 0.05` | 8000 | 0,01253 (+1,8 %) | 1,0607 (−2,8 %) | glatt, aber $C_L$ zu niedrig |
| `VENKAT 0.5` + `LIMITER_ITER 2000` | 2764 | – | – | **divergiert** (NaN, rc = 1) → Limiter-Einfrieren in INC unbrauchbar |
| `VENKAT 0.15` | 4532 | 0,01084 (−12,0 %) | 1,0706 (−1,9 %) | noch laufend, driftet leicht; **nicht monoton in K** (0,05 → −0,6 %, 0,15 → −12 %, 0,5 → +8,9 %) |
| `VENKAT_WANG 0.01` | 4522 | 0,01138 (−7,6 %) | 1,0784 (−1,1 %) | noch laufend |

**Vorläufige Erkenntnis:** Die Lösung hängt stark und nicht monoton vom Limiter-Koeffizienten ab ⇒ der Limiter wirkt in der Grenzschicht mit (Skalen-/Netzabhängigkeit der Venkat-Schwelle). Ein *Preset-Default* sollte daher einen Limiter wählen, dessen Wirkung klein und unempfindlich gegen K ist (K ≈ 0,05 oder gar `NONE`/Barth–Jespersen-freie Alternative im Grenzschichtbereich testen) und **mit zwei K-Werten gegengeprüft werden** (Preset-Robustheit). Zu klärende Fragen für die Auswertung: (1) Verhalten von `VENKAT 0.05` bei α = 0° (Run 1 hatte −15,4 %!, daher α = 0°-Fälle laufen), (2) ob ein Wert nahe 0 / `NONE` stabil bleibt, (3) bleibt `VENKAT 0.05` bei 3D-SUBOFF (Run 1 → B3b) sinnvoll.

### Nächste Schritte für den Folge-Chat

1. `--fetch` + Auswertung ausführen; Entscheidung Limiter/K für `External2D:*` nur, wenn **α = 0° und 10° beide ≤ ±1 %** ($C_D$) liegen; Ergebnis in `docs/report/01_physik_benchmarks/B1_naca0012.md` einarbeiten.
2. P0-Code-Fixes in `.worktrees/ap6` umsetzen (Liste §8, Reihenfolge: Bouncer-Schalter → `ResultMetrics`-Replace-Merge → SU2-Slope-/Grenzzyklus-Konvergenz mit Plateau-Abbruch (Befund: Cauchy 5·10⁻⁶ stoppte bei It. 3.266, obwohl $C_D$ noch 0,01362 → 0,01340 driftete) → OpenFOAM-Totaldruck → Mesh-Qualitätsgate), Unit-Tests, `dotnet build -warnaserror`, Schema regenerieren, Doku (`README.md`, `docs/physics-presets.md`, `docs/config-reference.md`).
3. Presets generisch neu setzen (nach §8 P1), dann Re-Runs B1–B3 auf `BIC_09` über einen **separaten** Remote-Ordner (`scripts/sim.ps1 -Server BIC_09 -RemoteDir …`), nicht in den A/B-Ordner.
4. Betriebs-Hinweis: Server-Hintergrundstart aus PowerShell nur über Skript + `ssh -f … > out 2>&1 < /dev/null` (ein `ssh … "nohup … &; sleep"` hängt die Sitzung auf); Skripte per `scp` hochladen (Pipe nach `ssh bash -s` bringt den BOM mit); auf BIC_09 gibt es kein numpy → Auswertung lokal.
