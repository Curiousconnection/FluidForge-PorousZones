# Phase 4.8b — Bouncer-Schalter & Problemunabhängiges OpenFOAM-Konvergenz-Preset

Umsetzungs- und Übergabeplan (gesteuert über `/delegate`: Supervisor ⇄ Peer `reviewer` auf `gemini-4-neon-medium`, Ausführung über `neon-worker`).

## 1. Ziel & Kontext

Aus der Fehleranalyse von A10 Seed 2 auf `BIC_12` (60/100 Varianten, siehe [`phase4_8_agentenplan_bis_bericht.md`](phase4_8_agentenplan_bis_bericht.md) und [`kleinere_verbesserungen.md`](kleinere_verbesserungen.md) Eintrag 2) ergaben sich zwei strukturelle Probleme:
1. **Bouncer nicht abschaltbar:** Obwohl `ChampionVerification.Mode = "Off"` ist, lief `ChampionValidator` (`Var99`) jede Iteration mit, verbrauchte 21,9 % der Rechenzeit und disqualifizierte 7 gültige Varianten durch zufällige Drift-Treffer im Jitter-Lauf (wodurch BoTorch nach 60 Varianten noch im `Sobol_ColdStart` hing).
2. **Starres `EndTime = 2000` & kurzes 100-Iterationen-Fenster:** Langperiodische Ablösungs-Oszillationen (Periode ~150–300 Iterationen) wurden im 100er-Fenster fälschlich als monotoner Drift verworfen; zudem griff `AutoRestartOnDrift` bei erschöpftem `EndTime = 2000` nie (`verdict.Iterations < endTimeBudget`).

**Auftrag (Nutzer 01.12.2026):**
- `BouncerEnabled`-Schalter implementieren (Standard `true`, für A10 `false`).
- `Internal3D:Turbulent:VerificationFine` verbessern: relatives Mittelungsfenster (20 % der gerechneten Iterationen), Sicherheits-Obergrenze `EndTime = 10000`, blockweiser Konvergenz-Check (`ConvergenceCheckInterval = 1000`) mit sofortigem Stopp bei Konvergenz oder stationärer Oszillation.
- Betroffene OpenFOAM-Benchmarks (`BenchmarkPipeFriction`, `BenchmarkManifold` 3× Re) auf `BIC_12` neu verifizieren (`External3D` / SUBOFF-OF bleibt unverändert; `BIC_10` bleibt aus).
- Bei bestandenen Benchmarks A10 Seed 1 (10 × 10, `BouncerEnabled = false`) auf `BIC_12` starten (nach Sicherung & Stopp des laufenden Seed-2-Jobs).

## 2. Architektur & Getroffene Entscheidungen (inkl. Reviewer-Abstimmung)

Abgestimmt im Pre-Decision Review mit Peer `reviewer` (`gemini-4-neon-medium`, Board #2 — alle 6 Einwände 1:1 übernommen):

1. **Bouncer-Schalter (`SimulationConfig.BouncerEnabled`):**
   - `public bool BouncerEnabled { get; set; } = true;` in `SimulationConfig` (rückwärtskompatibel; Presets behalten `true`).
   - `ChampionValidator.ShouldSkipValidation(SimulationConfig config)` gibt `true` zurück bei `!config.BouncerEnabled || config.BouncerJitter <= 0f || (config.MaxIterations == 1 && config.VariantsPerIteration == 1)`.
   - Skip-Logmeldung in `ChampionValidator.ValidateChampion` differenziert klar nach Ursache (`BouncerEnabled=false` / `BouncerJitter<=0` / single-variant).
2. **Relatives Mittelungsfenster (`OpenFoamOptions.TrailingWindowFraction`):**
   - `public float TrailingWindowFraction { get; set; } = 0.0f;` (Default `0.0f` = rückwärtskompatibel: nutzt festes `TrailingWindowIterations`).
   - Wenn `> 0f`: Clamp auf `[0.01f, 0.33f]` (konsistent mit bestehendem `maxTail = sampleCount / 3`), berechnet als `Math.Max(50, (int)MathF.Round(sampleCount * clampedFraction))`, anschließend gedeckelt durch `maxTail` (bei kurzen Läufen ≤ 8 Samples: `sampleCount`, sonst `Math.Max(4, sampleCount / 3)`).
   - Zentrale Methode `OpenFoamPostProcessor.ResolveEffectiveTailCount(int sampleCount, int configuredWindow, float windowFraction = 0f)` (plus Convenience-Überladung mit `OpenFoamOptions`) wird **überall** genutzt: `OpenFoamPostProcessor` (inkl. `TailMean*`, `EvaluateForceCoeffs`, `TryComputeMassFluxPressureDrop`) und `OpenFoamConvergenceJudge`.
3. **Blockweises Weiterrechnen bis Sicherheits-Obergrenze (`OpenFoamOptions.ConvergenceCheckInterval`):**
   - `public int ConvergenceCheckInterval { get; set; } = 0;` (Default `0` = bisheriges Verhalten; 1 Property genügt analog zu SU2 `PlateauChunkIterations`, kein extra Initial-Property nötig).
   - **Schleifenlogik in `OpenFoamSimpleSolver.cs`:**
     - `maxEndTime = ReadEndTimeBudget(caseDir, _options.EndTime)`.
     - Wenn `ConvergenceCheckInterval > 0 && ConvergenceCheckInterval < maxEndTime`:
       - `blockEnd = Math.Min(ConvergenceCheckInterval, maxEndTime)` zu Beginn in `controlDict` patchen.
       - `writeInterval`-Absicherung: Sicherstellen, dass `writeInterval` das `ConvergenceCheckInterval` bzw. `blockEnd` teilt (sonst schreibt `simpleFoam` bei `stopAt endTime` kein `latestTime` am Blockende).
       - Nach jedem Lauf: `OpenFoamPostProcessor.Evaluate` + `OpenFoamConvergenceJudge.Judge`.
       - **Abbruch- & Fortsetzungsregeln (Reviewer-Konsens):**
         - `ExitCode != 0` oder `verdict.DivergedOrNaN`: **sofort abbrechen** (Fail).
         - `verdict.Converged == true` (glatt oder `IsUnsteadyStationary`): **sofort fertig** (OK).
         - `!verdict.MassBalanceOk`: **kein** Früh-Fail im Zwischenblock — weiterrechnen lassen, bis `maxEndTime` erreicht oder kein Fortschritt möglich; erst am Ende failen!
         - **Trennlinie `SolverStoppedEarly` vs. Blockende:**
           - Falls `verdict.SolverStoppedEarly` (also über `residualControl` vor `blockEnd` gestoppt, aber Drift/nicht konvergiert): `residualControl *= 0.1` (bis `ResidualTargetFloor`), zählt auf `MaxConvergenceRestarts` (`OpenFoam_Restarts`). Wenn `AutoRestartOnDrift == false` oder `restartsUsed >= maxRestarts` oder `currentResidualTarget <= floor`: **sofort abbrechen** (sonst rennt jeder Folgeblock nach 1 Iteration sofort wieder in `residualControl`).
           - Falls `blockEnd` ausgeschöpft (nicht früh gestoppt) und `blockEnd < maxEndTime` und `latestTime > lastTime`: `startFrom latestTime`, `endTime = Math.Min(blockEnd + ConvergenceCheckInterval, maxEndTime)`, `residualControl` unverändert lassen. Zählt **nicht** gegen `MaxConvergenceRestarts` (und erhöht `OpenFoam_Restarts` nicht).
4. **Preset-Update (`Internal3D:Turbulent:VerificationFine`):**
   - `EndTime = 10000` (Sicherheits-Obergrenze, statt `2000`)
   - `WriteInterval = 500` (teilt `1000`; `purgeWrite 2;` ist in `OpenFoamCaseGenerator.cs:1311` bereits aktiv)
   - `TrailingWindowFraction = 0.20f` (20 % der gerechneten Iterationen)
   - `ConvergenceCheckInterval = 1000` (Block-Check alle 1.000 Iterationen)
   - `External3D:Turbulent:VerificationFine` bleibt unverändert (SUBOFF OpenFOAM damit nicht betroffen).

## 3. Umsetzung & Arbeitsstand

- [x] Schritt 1: Kontextprüfung & Pre-Decision Review mit Peer `reviewer` (`gemini-4-neon-medium`)
- [x] Schritt 2: Umsetzungsplan in `.plans/phase4_8b_bouncer_und_konvergenz_preset.md` anlegen
- [ ] Schritt 3: Code-, Schema-, Doku- & Test-Umsetzung via `neon-worker` (`gemini-4-neon-medium`)
  - `SimulationConfig` + `ChampionValidator` (`BouncerEnabled`)
  - `OpenFoamOptions` + `OpenFoamPostProcessor` + `OpenFoamConvergenceJudge` (`TrailingWindowFraction`)
  - `OpenFoamSimpleSolver` (`ConvergenceCheckInterval` + getrennte Block-/Restart-Schleife + `writeInterval`-Absicherung)
  - `SimulationPresets` (`Internal3D:Turbulent:VerificationFine`)
  - JSON-Schemas (`schemas/simulation.schema.json`, `schemas/openfoam.schema.json`) & Doku (`docs/physics-presets.md`, `docs/config-reference.md`)
  - Unit-Tests (Bouncer-Skip, relatives Fenster inkl. Edge-Cases, Block-Weiterrechnen inkl. Früh-Stopp, `!MassBalanceOk`-Fortsetzung, `SolverStoppedEarly`-Floor-Abbruch, Preset-Check)
- [ ] Schritt 4: Verifikation (Build + Tests) & Post-Implementation Review mit Peer `reviewer` + Konsens-Korrekturschleife
- [x] Schritt 5: Saubere, revertierbare Commits auf `main` (`2dceee9`, `db9dbec`, `1b53c0d`, kein Push), Sicherung (`~/Documents/FluidForge_archiv/a10_s2_stopped_20261201`) & Stopp des laufenden Seed-2-Jobs auf `BIC_12`, Deploy & Build (`src8`) auf `BIC_12`
- [~] Schritt 6: Betroffene OpenFOAM-Benchmarks auf `BIC_12` laufen (`bench_v8.sh`: `BenchmarkPipeFriction`, `BenchmarkManifold` Re 13.200 / 26.000 / 39.200; gestartet 15:38, Wecker 25 min)
- [ ] Schritt 7: Falls alle Benchmarks bestanden → vor dem Start von A10 Seed 1 in `src/projects/TwoTierRing/project.json` die Parameter-Untergrenzen gegen `LayerCoverage < 85%`-Abbrüche leicht und physikalisch sinnvoll anheben (`BaseChannelScale` Min `0.85` → `0.92`, `TargetBranchAngleDeg` Min `20.0` → `45.0`, `HydraulicBalanceGain` bleibt `0.00–1.00`; eigener kleiner Commit, im Plan dokumentieren), danach A10 Seed 1 (`TwoTierRing`, 10 × 10, `BouncerEnabled = false`) auf `BIC_12` starten; sonst stoppen und berichten

## 4. Gefundene Fehler, Probleme & Wichtige Erkenntnisse

- `purgeWrite 2;` ist in `OpenFoamCaseGenerator.cs:1311` bereits gesetzt (Plattenplatz bei längeren Läufen sicher).
- `BIC_10` ist derzeit aus/nicht erreichbar (Nutzervorgabe: ignorieren).

## 5. Ausstehende Arbeitsschritte & Nächste Schritte (Handover)

- Nach Umsetzung & Commit von Schritt 3–5 werden die Benchmark- und A10-Ergebnisse sowohl hier als auch in [`phase4_8_agentenplan_bis_bericht.md`](phase4_8_agentenplan_bis_bericht.md) und [`kleinere_verbesserungen.md`](kleinere_verbesserungen.md) (Eintrag 2.1/2.2 abhaken) nachgetragen.
# Phase 4.8b — Bouncer-Schalter & Problemunabhängiges OpenFOAM-Konvergenz-Preset

Umsetzungs- und Übergabeplan (gesteuert über `/delegate`: Supervisor ⇄ Peer `reviewer` auf `gemini-4-neon-medium`, Ausführung über `neon-worker`).

## 1. Ziel & Kontext

Aus der Fehleranalyse von A10 Seed 2 auf `BIC_12` (60/100 Varianten, siehe [`phase4_8_agentenplan_bis_bericht.md`](phase4_8_agentenplan_bis_bericht.md) und [`kleinere_verbesserungen.md`](kleinere_verbesserungen.md) Eintrag 2) ergaben sich zwei strukturelle Probleme:
1. **Bouncer nicht abschaltbar:** Obwohl `ChampionVerification.Mode = "Off"` ist, lief `ChampionValidator` (`Var99`) jede Iteration mit, verbrauchte 21,9 % der Rechenzeit und disqualifizierte 7 gültige Varianten durch zufällige Drift-Treffer im Jitter-Lauf (wodurch BoTorch nach 60 Varianten noch im `Sobol_ColdStart` hing).
2. **Starres `EndTime = 2000` & kurzes 100-Iterationen-Fenster:** Langperiodische Ablösungs-Oszillationen (Periode ~150–300 Iterationen) wurden im 100er-Fenster fälschlich als monotoner Drift verworfen; zudem griff `AutoRestartOnDrift` bei erschöpftem `EndTime = 2000` nie (`verdict.Iterations < endTimeBudget`).

**Auftrag (Nutzer 01.12.2026):**
- `BouncerEnabled`-Schalter implementieren (Standard `true`, für A10 `false`).
- `Internal3D:Turbulent:VerificationFine` verbessern: relatives Mittelungsfenster (20 % der gerechneten Iterationen), Sicherheits-Obergrenze `EndTime = 10000`, blockweiser Konvergenz-Check (`ConvergenceCheckInterval = 1000`) mit sofortigem Stopp bei Konvergenz oder stationärer Oszillation.
- Betroffene OpenFOAM-Benchmarks (`BenchmarkPipeFriction`, `BenchmarkManifold` 3× Re) auf `BIC_12` neu verifizieren (`External3D` / SUBOFF-OF bleibt unverändert; `BIC_10` bleibt aus).
- Bei bestandenen Benchmarks A10 Seed 1 (10 × 10, `BouncerEnabled = false`) auf `BIC_12` starten (nach Sicherung & Stopp des laufenden Seed-2-Jobs).

## 2. Architektur & Getroffene Entscheidungen (inkl. Reviewer-Abstimmung)

Abgestimmt im Pre-Decision Review mit Peer `reviewer` (`gemini-4-neon-medium`, Board #2 — alle 6 Einwände 1:1 übernommen):

1. **Bouncer-Schalter (`SimulationConfig.BouncerEnabled`):**
   - `public bool BouncerEnabled { get; set; } = true;` in `SimulationConfig` (rückwärtskompatibel; Presets behalten `true`).
   - `ChampionValidator.ShouldSkipValidation(SimulationConfig config)` gibt `true` zurück bei `!config.BouncerEnabled || config.BouncerJitter <= 0f || (config.MaxIterations == 1 && config.VariantsPerIteration == 1)`.
   - Skip-Logmeldung in `ChampionValidator.ValidateChampion` differenziert klar nach Ursache (`BouncerEnabled=false` / `BouncerJitter<=0` / single-variant).
2. **Relatives Mittelungsfenster (`OpenFoamOptions.TrailingWindowFraction`):**
   - `public float TrailingWindowFraction { get; set; } = 0.0f;` (Default `0.0f` = rückwärtskompatibel: nutzt festes `TrailingWindowIterations`).
   - Wenn `> 0f`: Clamp auf `[0.01f, 0.33f]` (konsistent mit bestehendem `maxTail = sampleCount / 3`), berechnet als `Math.Max(50, (int)MathF.Round(sampleCount * clampedFraction))`, anschließend gedeckelt durch `maxTail` (bei kurzen Läufen ≤ 8 Samples: `sampleCount`, sonst `Math.Max(4, sampleCount / 3)`).
   - Zentrale Methode `OpenFoamPostProcessor.ResolveEffectiveTailCount(int sampleCount, int configuredWindow, float windowFraction = 0f)` (plus Convenience-Überladung mit `OpenFoamOptions`) wird **überall** genutzt: `OpenFoamPostProcessor` (inkl. `TailMean*`, `EvaluateForceCoeffs`, `TryComputeMassFluxPressureDrop`) und `OpenFoamConvergenceJudge`.
3. **Blockweises Weiterrechnen bis Sicherheits-Obergrenze (`OpenFoamOptions.ConvergenceCheckInterval`):**
   - `public int ConvergenceCheckInterval { get; set; } = 0;` (Default `0` = bisheriges Verhalten; 1 Property genügt analog zu SU2 `PlateauChunkIterations`, kein extra Initial-Property nötig).
   - **Schleifenlogik in `OpenFoamSimpleSolver.cs`:**
     - `maxEndTime = ReadEndTimeBudget(caseDir, _options.EndTime)`.
     - Wenn `ConvergenceCheckInterval > 0 && ConvergenceCheckInterval < maxEndTime`:
       - `blockEnd = Math.Min(ConvergenceCheckInterval, maxEndTime)` zu Beginn in `controlDict` patchen.
       - `writeInterval`-Absicherung: Sicherstellen, dass `writeInterval` das `ConvergenceCheckInterval` bzw. `blockEnd` teilt (sonst schreibt `simpleFoam` bei `stopAt endTime` kein `latestTime` am Blockende).
       - Nach jedem Lauf: `OpenFoamPostProcessor.Evaluate` + `OpenFoamConvergenceJudge.Judge`.
       - **Abbruch- & Fortsetzungsregeln (Reviewer-Konsens):**
         - `ExitCode != 0` oder `verdict.DivergedOrNaN`: **sofort abbrechen** (Fail).
         - `verdict.Converged == true` (glatt oder `IsUnsteadyStationary`): **sofort fertig** (OK).
         - `!verdict.MassBalanceOk`: **kein** Früh-Fail im Zwischenblock — weiterrechnen lassen, bis `maxEndTime` erreicht oder kein Fortschritt möglich; erst am Ende failen!
         - **Trennlinie `SolverStoppedEarly` vs. Blockende:**
           - Falls `verdict.SolverStoppedEarly` (also über `residualControl` vor `blockEnd` gestoppt, aber Drift/nicht konvergiert): `residualControl *= 0.1` (bis `ResidualTargetFloor`), zählt auf `MaxConvergenceRestarts` (`OpenFoam_Restarts`). Wenn `AutoRestartOnDrift == false` oder `restartsUsed >= maxRestarts` oder `currentResidualTarget <= floor`: **sofort abbrechen** (sonst rennt jeder Folgeblock nach 1 Iteration sofort wieder in `residualControl`).
           - Falls `blockEnd` ausgeschöpft (nicht früh gestoppt) und `blockEnd < maxEndTime` und `latestTime > lastTime`: `startFrom latestTime`, `endTime = Math.Min(blockEnd + ConvergenceCheckInterval, maxEndTime)`, `residualControl` unverändert lassen. Zählt **nicht** gegen `MaxConvergenceRestarts` (und erhöht `OpenFoam_Restarts` nicht).
4. **Preset-Update (`Internal3D:Turbulent:VerificationFine`):**
   - `EndTime = 10000` (Sicherheits-Obergrenze, statt `2000`)
   - `WriteInterval = 500` (teilt `1000`; `purgeWrite 2;` ist in `OpenFoamCaseGenerator.cs:1311` bereits aktiv)
   - `TrailingWindowFraction = 0.20f` (20 % der gerechneten Iterationen)
   - `ConvergenceCheckInterval = 1000` (Block-Check alle 1.000 Iterationen)
   - `External3D:Turbulent:VerificationFine` bleibt unverändert (SUBOFF OpenFOAM damit nicht betroffen).

## 3. Umsetzung & Arbeitsstand

- [x] Schritt 1: Kontextprüfung & Pre-Decision Review mit Peer `reviewer` (`gemini-4-neon-medium`)
- [x] Schritt 2: Umsetzungsplan in `.plans/phase4_8b_bouncer_und_konvergenz_preset.md` anlegen
- [x] Schritt 3: Code-, Schema-, Doku- & Test-Umsetzung via `neon-worker` (`gemini-4-neon-medium`)
  - `SimulationConfig` + `ChampionValidator` (`BouncerEnabled`)
  - `OpenFoamOptions` + `OpenFoamPostProcessor` + `OpenFoamConvergenceJudge` (`TrailingWindowFraction`)
  - `OpenFoamSimpleSolver` (`ConvergenceCheckInterval` + getrennte Block-/Restart-Schleife + `writeInterval`-Absicherung mit `count: 1` gegen `functions`-Überschreibung)
  - `SimulationPresets` (`Internal3D:Turbulent:VerificationFine`: `EndTime=10000`, `WriteInterval=500`, `TrailingWindowFraction=0.20f`, `ConvergenceCheckInterval=1000`)
  - JSON-Schemas (`schemas/simulation.schema.json`, `schemas/openfoam.schema.json`) & Doku (`docs/physics-presets.md`, `docs/config-reference.md`)
  - Unit-Tests (179 relevante Tests bestanden, 0 Fehler/Warnungen im Release-Build)
- [x] Schritt 4: Verifikation (Build + Tests) & Post-Implementation Review mit Peer `reviewer` + Konsens-Korrekturschleife (`APPROVE` nach Regex-Fix `count: 1` in `EnsureWriteIntervalCompatibleWithChunks` + Regressionstest)
- [x] Schritt 5: Saubere, revertierbare Commits auf `main` (`2dceee9`, `db9dbec`, `1b53c0d`, kein Push), Sicherung (`~/Documents/FluidForge_archiv/a10_s2_stopped_20261201`) & Stopp des laufenden Seed-2-Jobs auf `BIC_12`, Deploy & Build (`src8`) auf `BIC_12`
- [x] Schritt 6: Betroffene OpenFOAM-Benchmarks auf `BIC_12` gerechnet & **alle 4 bestanden** (`bench_v8.sh`, `queue_bench_v8.done` 16:07):
  - `BenchmarkPipeFriction` (60 D): 565 Iterationen, `SimulationFailed=0`, `Feasible=1`, `OpenFoam_Converged=1`, `Unsteady=0`, 1,248 Mio. Zellen, `BL=100%`, `y+=28,82`, `MassErr=0,000%`, `dP=6194,21 Pa` (10,2 min).
  - `BenchmarkManifold` (A7, 4,5 D): **15 / 15 Auslässe innerhalb der Messfehlerbalken** (alle `Failed=0`, `Feas=1`, `Conv=1`, `Unst=0`, `Restarts=0`):
    - Re 13.200 (638 Iters, 5,1 min): `16,18 | 18,20 | 19,92 | 21,56 | 24,14 %` (5/5)
    - Re 26.000 (702 Iters, 5,5 min): `15,79 | 18,14 | 20,07 | 21,66 | 24,34 %` (5/5)
    - Re 39.200 (1000 Iters — sauberer Block-1-Stopp!, 7,7 min): `15,59 | 18,10 | 20,04 | 21,76 | 24,51 %` (5/5)
- [x] Schritt 7: Parameter-Untergrenzen in `src/projects/TwoTierRing/project.json` angehoben (`BaseChannelScale` Min `0.85` -> `0.92`, `TargetBranchAngleDeg` Min `20.0` -> `45.0`, Commit `85d9029`) & A10 Seed 1 (`work_a10_s1_v8`, 10 × 10, `BouncerEnabled=false`, 18 Kerne, `ExportVtk=false`, `janitor.sh` aktiv, 100 GB frei) um 16:10 auf `BIC_12` gestartet (`queue_a10s1_v8.done`).

## 4. Gefundene Fehler, Probleme & Wichtige Erkenntnisse

- `purgeWrite 2;` ist in `OpenFoamCaseGenerator.cs:1311` bereits gesetzt (Plattenplatz bei längeren Läufen sicher).
- **Post-Implementation Review Fund (behoben vor Commit):** `EnsureWriteIntervalCompatibleWithChunks` hätte ohne `count: 1` auch `writeInterval 1;` in `functions`-Blöcken von `controlDict` überschrieben. Mit `count: 1` gefixt und per Regressionstest abgesichert (`db9dbec`).
- `BIC_10` ist derzeit aus/nicht erreichbar (Nutzervorgabe: ignoriert).
- **Backup alter Seed-2-Lauf:** Tabellen, Logs, `effective-config.json`, `pareto_front.json`, `resume/` und `analysis/` liegen auf `BIC_12` unter `~/Documents/FluidForge_archiv/a10_s2_stopped_20261201/` (Ordner verschoben nach `work_a10_s2_stopped_20261201`, nichts gelöscht).

## 5. Ausstehende Arbeitsschritte & Nächste Schritte (Handover)

1. **A10 Seed 1 (`work_a10_s1_v8`) auf `BIC_12` fertig laufen lassen** (fertig bei `~/Documents/FluidForge_a6/queue_a10s1_v8.done`).
2. Nach Abschluss: Auswertung der Pareto-Front, Abbruchraten (Mesh/Solver), BoTorch-qNEHVI-Übergang und Vergleich gegen die Ringe (E-Auto-28) sowie Netz-Gegenprüfung (Faktor 0,90 / 1,10) und druckbares STL für den Gewinner.
3. Optional danach (sobald `BIC_10` wieder an ist oder im Anschluss auf `BIC_12`): Seed 2 (`a10_v8.sh a10s2_v8 2`) rechnen.
4. Commits sind alle lokal auf `main` (`2dceee9`, `db9dbec`, `1b53c0d`, `85d9029`) — **nicht gepusht** (Regel 5).

