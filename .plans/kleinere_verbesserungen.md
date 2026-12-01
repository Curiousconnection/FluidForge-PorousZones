# Kleinere Verbesserungen

> Sammelplan, **unabhängig von den Phasen**. Hier stehen gefundene Probleme und Ideen, die nicht dringend sind. Umsetzen erst, wenn der Nutzer es sagt; nichts davon während eines laufenden A10 ändern. Erledigtes mit `[x]` und Commit abhaken.

## Eintrag 1 — Probleme aus A9 / A10 (30.11.2026)

Herkunft: Läufe und Codeprüfung rund um A10 ([`phase4_8`](phase4_8_agentenplan_bis_bericht.md), E-Auto-22 bis 30). „Geprüft“ heißt im Code oder in den Läufen nachgesehen.

### Optimierung und AutoStop

- [ ] **1.1 AutoStop misst bei mehreren Zielen das Falsche (geprüft).** `AutoStop.Evaluate` vergleicht nur die beste Einzelnote (`Fitness`) über 20 Varianten, die Pareto-Front zählt nicht. Bei `TwoTierRing` macht der Druckverlust rund 80 % des Nenners der Note aus (#167), eine bessere Verteilung bleibt fast unsichtbar. Vorschlag: bei mindestens zwei Zielen das Hypervolumen benutzen (wird von BoTorch je Iteration schon ausgegeben; für zwei Ziele gibt es `ParetoFrontCalculator.ComputeHypervolume2D`), Bezugspunkt fest; bei einem Ziel wie bisher.
- [ ] **1.2 AutoStop kann in der Startphase abbrechen (geprüft).** Die Prüfung beginnt, sobald das Fenster voll ist; Ausfälle zählen in das Fenster. Vorschlag: erst nach dem Ende der Startphase prüfen, Ausfälle nicht ins Fenster zählen, Schwelle nicht unter das Netzrauschen legen (A9: 5 % ΔP, 10 Punkte `FlowImbalance`).
- [ ] **1.3 Startphase von BoTorch zählt nur Punkte mit Zielwerten (geprüft).** `min_init = max(2·d, 4)`, bei 9 Parametern 18. Ausfälle zählen nicht, das Budget läuft aber weiter. Vorschlag: beim Start warnen, wenn `MaxIterations × VariantsPerIteration` deutlich zu klein ist; Startgröße einstellbar machen; im Log sagen, wann die Startphase endet.
- [ ] **1.4 BoTorch lernt nicht aus Ausfällen (geprüft).** `botorch_worker.py` überspringt `Failed` und `Disqualified` ganz (auch Ausfall an Schichtdeckung oder Drift). Der Optimierer kann deshalb immer wieder in derselben Gegend vorschlagen. Nur Geometrie-Gates lernt er als Nebenbedingung. Vorschlag: Ausfälle als eigene 0/1-Nebenbedingung mitlernen. Drift-Ausfälle getrennt behandeln, sie sind auch Rauschen.
- [ ] **1.5 Laufende Läufe lassen sich nicht verlängern (geprüft).** `RunResume.Prepare` lehnt jede geänderte Einstellung ab, auch ein größeres `MaxIterations`. Vorschlag: eine Vergrößerung von `MaxIterations` zulassen und im Journal vermerken.

### Netz, Gate und Auswertung

- [ ] **1.6 Viele Ausfälle am Drift-Gate (geprüft).** A9: 3 von 15 Läufen; Ringe 4 mit Drift 2,3 bis 11,8 % (Grenze 0,5 %) nach 2.000 Iterationen. Gate **nicht aufweichen**. Zu untersuchen: ob diese Läufe wirklich instationär sind (dann als stabil gemittelt werten, wenn die Mittelwerte stehen) oder nur mehr Iterationen brauchen; zusätzliche Iterationen nur für Fälle kurz über der Grenze.
- [ ] **1.7 Schichtdeckung scheitert bei kleinen Ringen und einzelnen Bäumen (geprüft).** Ø 8 bis Ø 10 mit Rippe, Ø 8 und Ø 9 ohne Rippe 82,9 bis 84,9 % gegen 85 %; A10 Seed 1 Variante 3 mit 83,4 %. Vorschlag: Ursache in `snappyHexMesh` suchen, nicht die Schwelle ändern.
- [ ] **1.8 `FlowImbalance` (Spannweite / Mittel) rauscht stark (geprüft).** Hängt an zwei einzelnen Auslässen; A9-Grenze 10 Punkte bei Werten von 70 bis 120. Vorschlag: Cv als Ziel prüfen (A9-Grenze 0,022 bei Werten von 0,16 bis 0,27). Nicht mitten in einem Lauf umstellen.
- [ ] **1.9 Netz nicht ganz reproduzierbar (beobachtet).** Gleicher Entwurf, gleiche Einstellung: 1.383.517 gegen 1.383.590 Zellen (zwei Starts auf BIC_10). Die STLs sind byte-gleich (geprüft), die Ursache liegt also nach der Geometrie (vermutlich paralleles `snappyHexMesh`, nicht untersucht). Bei Vergleichen mit kleinen Unterschieden bedenken.
- [ ] **1.10 1D-Modell überschätzt ΔP bei Bäumen rund 2-fach (E-Auto-15).** Als Rangmodell brauchbar, als Zahl nicht.
- [ ] **1.11 `PipeBend90` / `BenchmarkPipeBend90` nutzen noch den alten Voxelschnitt an den Ports (E-Auto-11).** Effekt bei großen Durchmessern klein, aber uneinheitlich.

### Betrieb und Einstellungen

- [ ] **1.12 Viel Plattenplatz je Variante (geprüft).** Rund 1,3 GB, davon etwa die Hälfte `processor*`, die nach dem Zusammensetzen doppelt ist. 100 Varianten sind rund 115 bis 130 GB. Zurzeit macht das ein Skript auf dem Server (`tidy.sh` / `compact.py`, E-Auto-31: 2,1 GB werden 0,3 GB je Ring-Lauf samt Programmkopie). Vorschlag: als Option ins Programm übernehmen (verlustfrei komprimierte ParaView-Datei schreiben, prüfen, Netz und Rohfelder löschen).
- [ ] **1.15 `results.csv` rundet die Parameter auf 3 Stellen (geprüft).** Exakt stehen sie nur in `resume/journal.jsonl`; für bitgleiche STLs werden die exakten gebraucht. Vorschlag: volle Genauigkeit in `results.csv`.
- [ ] **1.13 Projekt überschreibt die Voreinstellung des Presets (geprüft).** Preset 10 × 10, `TwoTierRing/simulation.json` 10 × 6 und 8 Kerne; das Startskript setzte noch einmal andere Werte. Vorschlag: beim Start anzeigen, welche Anzahl Varianten wirklich gilt und woher sie kommt, mit Laufzeitschätzung.
- [ ] **1.14 Alte Server-Ordner:** nach dem Bericht ordentlich aufräumen (Nutzer-Notiz 30.11.); vorher abstimmen, was bleibt.

## Eintrag 2 — Bouncer und Drift-Restart aus A10 Seed 2 (01.12.2026)

Herkunft: Log- und Codeprüfung zu A10 Seed 2 auf BIC_12 nach 60 / 100 Varianten ([`phase4_8`](phase4_8_agentenplan_bis_bericht.md)).

- [x] **2.1 Bouncer abschaltbar machen (geprüft, Pflicht — erledigt `2dceee9`).** `SimulationConfig.BouncerEnabled` (Standard `true`) ergänzt; `ChampionValidator.ShouldSkipValidation` skippt bei `!BouncerEnabled || BouncerJitter <= 0 || (1×1)` mit differenzierter Logmeldung.
- [x] **2.2 `AutoRestartOnDrift` greift bei erschöpftem `EndTime` nie (geprüft, zu 1.6 — erledigt `db9dbec`).** Blockweises Weiterrechnen (`ConvergenceCheckInterval = 1000` bis `EndTime = 10000`) getrennt von `MaxConvergenceRestarts` implementiert sowie relatives Mittelungsfenster (`TrailingWindowFraction = 0.20`) in `Internal3D:Turbulent:VerificationFine` eingeführt.
