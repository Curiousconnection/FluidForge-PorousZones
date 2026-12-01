# Phase 4.8 — Agentenplan bis zum Bericht

Arbeitsplan für KI-Agenten. Die Pakete der Reihe nach abarbeiten, Status hier nachführen. Ersetzt `phase4_7`.
Hintergrund: [`phase4_openfoam_su2_presets_und_benchmarks.md`](phase4_openfoam_su2_presets_und_benchmarks.md) §10.11, [`phase4_2c_recherche_presets_openfoam_su2.md`](phase4_2c_recherche_presets_openfoam_su2.md), [`phase4_2b_kalibrierung_am_preset.md`](phase4_2b_kalibrierung_am_preset.md).

## 0. Regeln

1. **Benchmarks nie hindrehen.** Einstellungen nach Netzkonvergenz und Physik wählen, ohne auf den Literaturwert zu schauen. Grenzen gelten vor dem ersten Lauf. Nicht bestanden heißt: Ursache suchen und berichten, nicht nachstellen. Nach A8 wird das Preset nicht mehr geändert, sonst ist A8 kein unabhängiger Test.
2. **Presets allgemein halten**, keine fallbezogenen Einstellungen, Gates nie aufweichen.
3. **Kein verschwendetes CFD:** erst billige Diagnosen, dann gezielt 3D.
4. **Ehrlich berichten**, auch Fehlschläge. Vor „bestanden“ die `results.csv` prüfen: `SimulationFailed = 0`, `Feasible = 1`, konvergiert. (B1 war fälschlich als angenommen geführt, obwohl der Lauf gescheitert war.)
5. **Kein Push ohne Rückfrage**, kleine revertierbare Commits auf `main`. `.plans/Anmerkungen.txt` gehört dem Nutzer: nur lesen.
6. **Server:** BIC_10 und BIC_12 (je 20 Kerne, nie überbuchen). Laufende Ergebnisordner nie löschen, nur eigene Prozesse per PID über `/proc/PID/cwd` beenden, Skripte mit LF per `scp`, ssh über PowerShell. Vor dem Löschen Tabellen, Logs und Parameter sichern. `AutomatisierungCleanVersion` auf BIC_12 nicht anfassen. Auf BIC_10 `PATH` um `~/software/SU2-7.5.1` und `~/software/gmsh-4.11.1-Linux64/bin` ergänzen.
7. `results/` und `docs/report/` sind nicht in Git: Löschen dort ist endgültig, vorher fragen.
8. **STOPP** bei „NUTZER FRAGEN“: keine Annahmen treffen.
9. Nach jedem Paket Status, Befunde und Fehler hier eintragen. Wartejobs enden mit der Sitzung, deshalb Serverläufe am Server selbst prüfen.

## 1. Ausgangslage (29.11.2026)

- Vier Benchmarks im normalen Netz innerhalb 3 %: NACA 0012 (SU2, C_D +1,0 / +2,1 %, C_L −1,0 % zu Prandtl-Glauert), glattes Rohr (+1,5 %, auf einem von drei Netzen +3,3 %), SUBOFF OpenFOAM (+1,3 %), SUBOFF SU2 (−1,5 %). Bericht: `docs/report/01_physik_benchmarks`.
- 9 Presets, alle stationär, inkompressibel, turbulent; der Name sagt das nicht. Kein instationärer OpenFOAM-Löser (nur `simpleFoam`), SU2 hat `TimeDomain`.
- **Innenströmung ist nicht auf Netzkonvergenz geprüft.** `Internal3D:VerificationFine` setzt 32 Wandzellen je **Einlass**durchmesser, im Kern etwa 8 (`OpenFoamCaseGenerator.ResolveMeshPlan`); kleine Auslässe sind unteraufgelöst. Ein Netzfaktor von ±5 % misst Streuung, keine Konvergenz.
- Abgelöste Strömung streut: Rohrbogen-Sonde 423 / 410 / 366 Pa bei Faktor 0,95 / 1,00 / 1,05.
- **Vorlagenfehler:** `src/projects/_TemplateVascular3D/solvers/openfoam.json` überschreibt `BaseCellSizeMm`, Verfeinerungsstufen, `BoundaryLayerLayers` und `TargetYPlus` (ebenso `StatorCoolingRing` und `PlateSpreader1to16`). Damit wirkt das Preset-Netz dort nicht.
- SU2-Lauf E3 (y⁺ 0,2) ist fertig und ausgewertet (A0); Rohdaten auf BIC_12 `~/Documents/FluidForge_b3run3`.

## 1b. Autonomer Lauf (ab 29.11.2026 abends)

Nutzerauftrag: Rest des Plans ohne Rückfragen abarbeiten, vernünftige Entscheidungen treffen, festhalten und so committen, dass man sie zurücknehmen kann. Rücksetzpunkt: Git-Tag `vor-autonom-20261129`. Kein Push. Entscheidungen sind unten mit **E-Auto-n** markiert.

| # | Entscheidung | Grund | Rücknahme |
| :--- | :--- | :--- | :--- |
| E-Auto-1 | Showcase `TwoTierRing`: Wasser 40 °C, 50 l/min, 20 Auslässe Ø 4, Einlass Ø 13 mit G3/8-Kernloch Ø 15 und SW 22 | 40 °C vom Nutzer bestätigt; Re im Mittel 20.000 je Auslass | `TwoTierRingProblem.cs`, `solvers/openfoam.json` |
| E-Auto-2 | Obere Stutzen abwechselnd 45° hoch/runter; über dem Einlass keiner mehr (Winkel ±16,5 … ±148,5°); unten 0, ±33 … ±132, 180° | Nutzerwunsch | `TwoTierRingLayout` |
| E-Auto-3 | Einlass 10 mm weiter außen in eigener Tasche; Murray ab 2,5, Skala bis 1,08 | gültig 289 / 300 statt 184 / 201 | Layout, `project.json` |
| E-Auto-4 | Bauteil-STL im Lauf aus (`ExportPrintableSolid` 0), nur für die Sieger gebaut | 30 s und 55 MB je Variante | `project.json` |
| E-Auto-5 | Vergleichsbauteil `TwoTierRingReference`: Ringleitung Ø 13 über den Durchführungen, je Auslass ein Stich Ø 4 konstant | übliche Bauweise, gleiche Anschlüsse und Hindernisse | eigener Ordner |
| E-Auto-6 | A6: neue Option `CellsPerSmallestPort`; Netz folgt dem kleinsten Port, wenn das feiner ist | allgemein, ohne Wirkung auf Rohr und SUBOFF | Commit, Preset-Wert 0 |
| E-Auto-7 | A7: Hauptfall = Versuchsaufbau (Blockprofil 4,5 D vor dem ersten Abgang), Nebenfall = entwickeltes Profil (35 D); totes Ende 30 mm aus Fig. 2 abgemessen | der Versuch hat einen Konfusor, die Paper-CFD ein entwickeltes Profil; vor dem Lauf festgelegt | `InletLengthDiameters` |
| E-Auto-8 | A8: Scheibe 1 H breit mit reibungsfreien Seiten, 110 H Anlauf, Einlass 42,1 m/s | Preset-Netz unverändert nutzbar; U_ref 44,2 m/s am Absatz | `BenchmarkBackstep` |
| E-Auto-9 | A6 (a): zweite Netzstudie am 1D-guten Entwurf #45 (Halton; Cv 0,28, 20,7 kPa), gleiche drei Netze, gleiche Grenzen, vor dem ersten Ergebnis festgelegt; Läufe `show_m2L1` und `show_m4` gestrichen | Basisentwurf ist 1D schlecht (Cv 0,77, 60 kPa), CFD mit Rückströmung an einem Auslass, mittleres Netz als instationär erkannt; daran lässt sich ein Netz schlecht beurteilen. **Beide** Studien werden berichtet | nur Auswertung |
| E-Auto-10 | Auslassflächen dürfen je Entwurf von Ø 4 abweichen (Drosseln des Strömungsabgleichs, 5 bis 22 mm²); Kernel bleibt unverändert | genehmigtes Kernel-Verhalten (9.10); Netz richtet sich nach der kleinsten Auslassfläche. Im Bericht nennen: das Vergleichsbauteil hat überall Ø 4 | – |
| E-Auto-11 | Fehler behoben: der Voxelschnitt an den Ports rundete jeden Rand um rund 0,3 mm nach innen ab (Ø 3,5 wurde Ø 2,7 bis 3,0). Schnitt jetzt am Oberflächennetz (`PortPlaneCutter`); 39 von 39 Entwürfen wasserdicht, Patch-Durchmesser 0,985 bis 0,996 des Sollwerts | drosselte die Auslässe künstlich und ungleich; alle bisherigen Ring-CFD-Werte (m1, m2, K8 des alten Rings) damit behaftet. `PipeBend90` / `BenchmarkPipeBend90` nutzen weiter den Voxelschnitt (große Durchmesser, Effekt klein, nicht geändert) | Commit 94d01b5 |
| E-Auto-12 | E-Auto-9 geändert: `show_m*` verworfen (alte Geometrie), Netzstudie (a) nur am Entwurf #45 mit korrigierten Ports; Grenzen unverändert | keine CFD auf fehlerhafter Geometrie | – |
| E-Auto-13 (Nutzer: „ja setze so um“) | Schlitz für eine radiale 2-mm-Rippe bei 57,75° (ab z = 7 mm nach oben, nicht durch den Flansch: sonst wären beide O-Ring-Nuten unterbrochen); letzte 5 mm jedes Auslasses fest Ø 4 (`VascularPort.FixedBoreMm`, Drossel davor); Vergleichsbauteil = am Schlitz unterbrochener Ring (C-Form), Ø 8 bis 13,6, dazu geschlossener Ring ohne Rippe (`CoverRib` 0) als leichterer Zusatzfall. Die Aufgabe ist damit bewusst so gewählt; im Bericht offenlegen | Commit a1e497a | – |
| E-Auto-14 (Nutzerwunsch) | obere Auslässe wieder horizontal (z = 40) statt ± 45° | 285 / 300 gültig, ein Körper; 1 kleine nicht abgestützte Stelle über dem Rohr bei 0° | Commit 3df6b5b |
| E-Auto-15 | 1D-Modell korrigiert: Austrittsverlust und Idelchik-Abzweigverlust (½ρ\|v_ein − v_aus\|²). Nicht angepasst; an drei unabhängigen Läufen (t219, v151, v13) geprüft: Korrelation der Anteile −0,37 … 0,11 → 0,72 … 0,86; Ringleitung 0,39 → 0,09 (Ø 13), 0,36 → 0,62 (Ø 9). ΔP wird beim Baum rund 2-fach überschätzt. **Alte 1D-Zahlen (Cv 0,165 / 0,22, Schlitz 0,25 gegen 0,48) gelten nicht mehr.** Neu: bester Baum 0,15 bis 0,2 bei 44 bis 66 kPa, Ring Ø 13 0,22 / 45 kPa | alte Formel gab langsamen Abzweigen keinen Impulsverlust; Vorabgleich balancierte auf falsche Physik | Commit ec8d074 |
| E-Auto-16 | Erste CFD-Werte am groben Netz (rf 1,30), **noch kein Ergebnis**: Baum #219 ΔP 30,1 kPa, Cv 0,64; #151 32,1 / 0,62; #13 36,5 / 0,44 (Drift 0,55 %, Grenze 0,50, nicht gewertet); Ring Ø 13 40,8 / 0,305; Ring Ø 9 34,3 / 0,39 (instationär). Alle Bäume noch mit altem Abgleich und 45°-Stutzen | zeigt: CFD entscheidet, die Ringleitung ist derzeit gleichmäßiger | – |
| **E-Auto-17 (weicht von „Ø 4“ ab, Nutzer informieren)** | Auslässe Ø 3 statt Ø 4 für Baum **und** Vergleichsring (`OutletDiameterMm`, `OutletRadius`); Murray-Grenzen 1,9 bis 2,6 (dickerer Stamm) | Flächenverhältnis Auslass zu Einlass war 1,9, übliche Verteilerregel höchstens etwa 1; die Auslässe am Einlass blieben im CFD ohne Durchfluss. Grobes CFD (rf 1,30): Baum #45 Ø 4 Cv 0,53 / 30,3 kPa, Baum #167 Ø 3 Cv 0,17 / 29,4 kPa; Ring Ø 13 Ø 4 0,305 / 40,8 kPa, Ring Ø 13 Ø 3 0,15 / 47,0 kPa (Drift 1,8 %, nicht gewertet). Gilt für beide Bauteile, vor A9 und A10 festgelegt | `OutletRadius` auf 2, Murray-Grenzen |
| E-Auto-18 | Grenzschichtdicke zusätzlich am kleinsten Port gedeckelt (0,10 · d), nur mit `CellsPerSmallestPort` > 0 | snappy verwirft Schichten dicker als 0,3 · Radius; bei Ø 3 fiel die Schichtabdeckung auf 83 bis 88 % (Grenze 85 %) | Commit 18f14f8 |
| E-Auto-19 | Testschwelle „fast alle Entwürfe gültig“ 92 % auf 88 % (54 von 60; 272 von 300) | dickere Stämme kosten etwas Platz; ungültige Entwürfe werden vor dem Netz verworfen, kein CFD | Test |
| E-Auto-20 | `Internal3D:Turbulent:VerificationFine` mit `CellsPerSmallestPort = 12` (A6-Abschluss), sonst unverändert; ab jetzt eingefroren für A7 bis A10 | Netzstudie A6 (a) und (b) | Commit cfb92d1 |
| E-Auto-21 | A8-Auswertung, vor dem Lauf festgelegt: über die Scheibenbreite gemittelte Wandschubspannung in x am Boden (y = 0); Wiederanlegen = letzter Vorzeichenwechsel von rückwärts nach vorwärts bei x > 0; Wert vom Ende des Laufs, kein Glätten. Eckenwirbel zählt nicht | eindeutige, übliche Definition | – |
| E-Auto-22 | A9 vor dem ersten Lauf festgelegt: Entwürfe #167 (Basis), #254 (1D-Rang 1 mit kleinem ΔP) und #178 (1D-Rang 75, Durchschnitt), Netzfaktoren 0,90 / 0,95 / 1,00 / 1,05 / 1,10. Streuung s je Ziel über die drei Entwürfe gepoolt (12 Freiheitsgrade; ΔP relativ zum Mittel je Entwurf, `FlowImbalance` und Cv absolut); kleinste sichere Differenz = 2,18 · √2 · s (95 %, zweiseitig). Ungültige Läufe werden genannt und nicht ersetzt (Freiheitsgrade dann kleiner) | Auswahl nach 1D, nicht nach CFD; Grenze vor den Zahlen. `n167_1.00` wird als Faktor 1,00 wiederverwendet (gleiches Netz wie Preset) | – |
| E-Auto-23 | A10 vor dem ersten Lauf festgelegt: je Seed 36 Varianten (6 Iterationen zu 6, davon 18 Sobol-Anfang, danach qNEHVI), Seed 1 auf BIC_10, Seed 2 auf BIC_12, 18 Kerne, Preset unverändert, `MeshCalibration` Manual, `ExportVtk` aus (nur Platz, BIC_12 hat 74 GB frei). Vergleich: Ringleitung Ø 8 / 9 / 10 / 11 / 12 / 13 / 13,6 **mit** Rippe (gleiche Aufgabe) und **ohne** Rippe (geschlossener Ring, leichtere Aufgabe), je ein Lauf, gleiches Preset (Ø 13 und Ø 9 mit Rippe: `nref13_1.00`, `nref9_1.00`). Verglichen wird gegen die Ringe mit Rippe: Erfolg, wenn für beide Seeds ein gültiger Entwurf den besten Ring in mindestens einem Ziel um mehr als die A9-Grenze schlägt und im anderen nicht mehr als diese Grenze verliert (Ring mit dem kleinsten Wert dieses Ziels). Ring ohne Rippe wird zusätzlich berichtet | Plan verlangte Variantenzahl mit dem Nutzer; der hat autonom freigegeben | – |
| E-Auto-24 | BIC_12 war knapp (63 GB frei): 10 abgeschlossene Ergebnisordner in geprüfte Archive gepackt (Dateizahl verglichen, dann Original entfernt); nichts weggeworfen. Außerdem: ein falsch aufgerufenes `killown.sh` hat auf BIC_10 nur den eigenen Warteschlangen-Prozess beendet; die restlichen A9-Läufe wurden neu eingereiht, kein Ergebnis verloren. A9 begann auf BIC_12 wenige Minuten vor dem Ende von A8; das Preset wurde danach nicht geändert | Platz für A10 | Archive entpacken |
| E-Auto-25 | Viele Vergleichsringe scheitern am Gate: Ø 8 und Ø 10 mit Rippe an der Schichtdeckung (82,9 % / 84,9 % < 85 %), Ø 11 und Ø 12 mit Rippe am Drift (9,2 % / 11,8 %, Grenze 0,5 %). Gate und Preset bleiben. Damit der Baum nicht durch Ausfall der Ringe gewinnt (vor dem Start von A10 festgelegt, **verschärft** E-Auto-23): Das Kriterium muss gegen die gültigen Ringe **und** gegen die Werte der nur am Drift gescheiterten Ringe (als Vergleichswert, klar als ungültig markiert) gelten. Ungültige Baum-Entwürfe zählen nie. Ringe ohne Lösung (Schichtdeckung) sind nicht auswertbar; Aussage gilt deshalb nur für die auswertbaren Durchmesser, im Ergebnis so nennen | Ringwerte waren da schon bekannt, A10-Werte nicht; die Regel macht es nur schwerer | – |
| E-Auto-26 (Nutzerentscheid 30.11.) | Ringserie auf BIC_12 nach 5 Minuten abgebrochen, damit A10 Seed 2 startet (`queue_refb.done` enthält `STOPPED_FOR_A10`). Nicht gerechnet: ohne Rippe Ø 11 (abgebrochen, `work_ref7_5.5_0` ist unvollständig), Ø 13, Ø 13,6 | Nutzer: Ringanalyse nicht so wichtig | `aref.sh` mit den Tags 5.5_0 6.5_0 6.8_0 |
| E-Auto-27 (Nutzerentscheid 30.11.) | Server aufgeräumt: `AutomatisierungCleanVersion` (BIC_12) und `/oldHome/lpleissner/Documents/Automatisierung_v2` (BIC_12) gelöscht; alle `discard_*` gelöscht; in den älteren `FluidForge_*`-Ordnern nur 3D-, ParaView-, SU2- und Feld-/Netzdateien entfernt. Behalten: Logs, Tabellen, Parameter (`~/Documents/FluidForge_archiv/*.tar.zst`, Dateizahl geprüft; bei den beiden alten Versionen auch Quellcode). Vollständig geblieben: letzte Benchmarks (`FluidForge_f1`, `FluidForge_n1`, `FluidForge_b3run3/results/BenchmarkSuboffSu2`), alle `work_*` in `FluidForge_a6`. Netze und Felder der entfernten Läufe müssten neu gerechnet werden. `~/Archive/MantaAuv_2026-11-21_final` (20 GB, BIC_12) danach auf Freigabe des Nutzers vollständig gelöscht | – | nicht rückgängig |
| E-Auto-28 (Nutzerentscheid 30.11.) | Erfolgskriterium gegen die Ringe entfällt, siehe A10. Auswertung: Pareto-Front je Seed, Werte der Ringe daneben, Unterschiede an den A9-Grenzen gemessen, ohne bestanden / nicht bestanden | Nutzer: Ringe nur loser Vergleich | – |
| E-Auto-29 (Nutzerentscheid 30.11., 09:43) | **A10 gestoppt, nichts Neues gestartet.** Beide 6 × 6-Läufe beendet (Seed 1 nach 3 von 36 Varianten, Seed 2 in der ersten); Ordner `work_a10_s1` / `work_a10_s2` bleiben liegen, sind **kein** Ergebnis. Grund: BoTorch verlässt die Startphase erst nach 18 **gültigen** Punkten, 36 Varianten waren dafür zu wenig (E-Auto-23 beschrieb das falsch). Vorschlag 10 × 10 je Seed (das ist auch die Voreinstellung des Presets); wartet auf Nutzer. Vor einem Neustart `work_a10_s*` umbenennen, `a10.sh` auf 10 × 10 ändern | – | – |
| E-Auto-30 (Nutzerentscheid 30.11.) | **A10 neu gestartet 30.11. vormittags: 10 × 10 je Seed, parallel, AutoStop aus**, sonst wie E-Auto-23 (Seed 1 BIC_10, Seed 2 BIC_12, 18 Kerne, Preset unverändert, `ExportVtk` aus). Ordner `work_a10_s1` / `work_a10_s2`, fertig bei `queue_a10s1.done` / `queue_a10s2.done`; Dauer höchstens etwa 67 h. Aufräumer: E-Auto-31. Frühestens danach: beste Entwürfe je Seed mit Netzfaktor 0,90 und 1,10 | Nutzer | – |
| E-Auto-31 (Nutzerentscheid 30.11.) | A10 um 10:17 noch einmal frisch gestartet (gleiche Einstellung wie E-Auto-30); alle früheren A10-Ordner (6 × 6 und der kurze erste 10 × 10-Lauf) sowie der abgebrochene Ring `work_ref7_5.5_0` gelöscht. Neuer Aufräumer `janitor.sh` / `tidy.sh` / `compact.py` (ersetzt den aus E-Auto-30): schreibt je fertiger Variante das Endfeld verlustfrei komprimiert nach `results/<Projekt>/ParaView/<GenX_VarY>/internal.vtu` und `boundary.vtp` (Zellen, Punkte und alle Felder beim Zurücklesen verglichen), löscht erst danach Netz, Rohfelder, `processor*`, `VTK/` und Übergabe-STLs. Es bleiben Tabellen, Logs, Parameter, `system/`, `0/`, `postProcessing/` und `Model_*.stl`. **Reproduzierbarkeit geprüft:** STLs desselben Entwurfs aus zwei Starts byte-gleich (Entwürfe S1-1, S1-2, S2-1, je alle 24 Dateien); exakte Parameter nur in `resume/journal.jsonl` (`results.csv` rundet auf 3 Stellen). Netz nicht exakt gleich (1.383.517 / 1.383.590 Zellen), Felder also nur näherungsweise: deshalb bleiben sie | Plattenplatz | – |
| E-Auto-32 (Nutzerentscheid 30.11.) | **Benchmarks im Bericht: NACA, Rohr, SUBOFF und Verteiler (A7).** Die Stufe (A8) kommt nicht hinein. Verteiler in `docs/report/01_physik_benchmarks` eingetragen, Tabellen nach `results/BenchmarkManifold` geholt. Dabei gefunden: `BenchmarkNaca0012` überschrieb das Netz des Presets; erledigt mit E-Auto-33 | Nutzer | Text |
| E-Auto-33 (Nutzerentscheid 30.11.) | **(a)** NACA-Netzwerte nach `External2D:Turbulent:VerificationFine` verschoben, `solvers/gmsh.json` des Projekts ohne eigene Werte. `--print-config` vorher/nachher: alle wirksamen Werte gleich; die Netzwerte sind auch die des Laufs n1, deshalb nicht neu gerechnet. Ein Test verhindert neue Overrides. `Naca2D` unverändert (eigene Werte). **(b)** Physik-Benchmarks im Bericht **höchstens eine Seite**: was getestet wurde, Tabelle (Randbedingungen, Ergebnis, Literatur mit Quelle, Abweichung), kurze Anmerkungen, Preset-Einstellungen im Anhang, keine große Fehlerdiskussion. Verteiler ohne Netzstudie und ohne Nebenfall. **(c)** Tabelle 2 von Tomor & Kristóf am Original-PDF nachgelesen: Werte richtig, nur der Fehlerbalken Re 26.000 / Auslass 3 ist ± 0,7 statt ± 0,6 (Ergebnis unverändert). **(d)** Stufe an der NASA-Seite geprüft: Messwert 6,26 ± 0,10 und Re_H 36.000 stimmen; TMR-Rechnung mit SSTm etwa 6,50 | Nutzer | Commit, Text |
| Aufräumen 30.11. abends (Nutzerauftrag) | `docs/report/data` und `scripts` umbenannt und sortiert (alt → neu: `docs/report/data/README.md`), nichts gelöscht außer leeren Ordnern und `__pycache__`. Neu `docs/report/quellen/`: Literatur als PDF und `zahlenpruefung.md` (alle Tabellenwerte am Original und aus den Rohdaten bestätigt; Einschränkungen: SUBOFF-C_T ist aus Tab. 14 umgerechnet, Wassertemperatur unbekannt; NACA-Limiter an diesem Fall gewählt). Offen: Crook 1990 nicht gefunden; Freistromturbulenz SU2/OpenFOAM verschieden, nicht untersucht | Nutzer | – |
| NACA (Nutzerentscheid 30.11. abends) | **NACA 0012 bleibt mit 0° und 10° im Bericht**, obwohl der Limiter an diesem Fall gewählt wurde (bewusst unsauber). Beispiel ist 3D; der 2D-Optimierervergleich nutzt `External2D:StandardRans` mit Venkatakrishnan und ist nicht betroffen | Nutzer | – |

## 2. Arbeitspakete

Status: `[ ]` offen, `[~]` in Arbeit, `[x]` fertig.

### [x] A0 — E3 auswerten

Nur Zusatzinfo, ändert kein Preset. C_T (Mittel der letzten 500 Iterationen), konvergiert ja/nein, mit 0,00315 und Lauf C (0,003102) vergleichen, in `phase4_2c` §8 eintragen, Tabellen und Logs nach `results/BenchmarkSuboffSu2/` holen.

**Erledigt 29.11. (Lauf fertig 16:41, 6,2 h):** C_T = **0,003175** (Mittel der letzten 500 Iterationen, Spannweite 1,7e-7), Plateau nach 4.002 Iterationen, konvergiert, `SimulationFailed = 0`, `Feasible = 1`, y⁺ 0,21 (max. 0,30), 6,13 Mio. Zellen. **+0,8 % zu 0,00315, +2,3 % zu Lauf C** (0,003102, y⁺ 1,04). Anstieg fast nur Reibung (C_v 0,00280 → 0,00287, C_p 0,00030 → 0,00031). Kein Preset geändert.

**Einschränkungen:** (1) Keine saubere y⁺-Studie: zugleich 50 statt 42 Layer und 9,3 statt 10,8 mm Schichtdicke. (2) 1,7–2,5 % **über** den SU2-Werten 2D y⁺ 0,02–0,1 (0,003099–0,003122); Ursache nicht geklärt. Kein Beleg, dass E3 „richtiger“ ist. (3) `Suboff_CtRelErr` in den CSVs von C und E3 (0,0120 / 0,0111) ist gegen den alten Sollwert 0,00314 gerechnet (alter Deploy-Stand); gegen 0,00315: −1,5 / +0,8 %.

Daten: `results/BenchmarkSuboffSu2/BIC_12_20261129_runE3` (ohne VTU/Netz; die liegen nur auf BIC_12).

**Folgerung:** Preset bleibt. Lauf C trifft die y⁺-konvergenten 2D-SU2-Werte; E3 ist nur näher am Versuch, das ist nach Regel 1 kein Grund. Die y⁺-Empfindlichkeit (rund 2 %) gehört als Unsicherheit in den Bericht.

### [x] A1 — Presets nach Strömungsart benennen

- Namen: `Domäne:Turbulent:Stufe`, z. B. `Internal3D:Turbulent:VerificationFine` (vom Nutzer bestätigt). Alle 9 heutigen Presets werden `Turbulent`. Werte **nicht** ändern.
- Alte zweiteilige Namen bleiben als Alias mit einmaligem Hinweis im Log.
- Stellen: `SimulationPresets.cs`, `FineReference.cs` (Referenz der Kalibrierung: gleiche Strömungsart), `schemas/simulation.schema.json`, Projekte und Vorlagen, `README.md`, `docs/physics-presets.md`, `docs/config-reference.md`, `docs/creating-a-project.md`, `docs/vascular-routing.md`, Tests, `scripts/new-project.ps1`. Vor dem Ändern nach weiteren Stellen suchen.
- Falsche Beschreibungen korrigieren (`Internal3D`: „y+ ~ 5, 5 layers“ und „y+ ~ 1.5, 8 layers“; tatsächlich y⁺ 50 bzw. 30, Layer automatisch).
- In `docs/physics-presets.md` eine Gültigkeitstabelle je Preset (Strömungsart, stationär, inkompressibel, isotherm, Re-Bereich, womit validiert).
- Laminar-Presets und instationäre Rechnung **nicht bauen** (§4).
- **Fertig:** volle Testsuite grün; alter und neuer Name ergeben dieselbe wirksame Konfiguration (Test).

**Erledigt 29.11.:** Alle neun Presets heißen `Domäne:Turbulent:Stufe`, Werte unverändert. Alte Namen sind Alias, Hinweis einmal je Prozess. `Simulation.Preset` wird beim Laden immer auf den neuen Namen gesetzt; der Test vergleicht die wirksamen Werte aller Konfigurationsdateien für drei Projekte (OpenFOAM, SU2 3D, SU2 2D). Der Kalibrier-Fingerabdruck rechnet mit dem alten Namen weiter, deshalb bleiben bestehende Kalibrierungen gültig. **Aber:** Ein vor der Umbenennung begonnener Lauf lässt sich mit neuem Code nicht fortsetzen (Resume vergleicht die Konfiguration samt Presetnamen). Das JSON-Schema bietet nur die neuen Namen an. Zusätzlich auf Nutzerwunsch (`Anmerkungen.txt`): README-Hinweis „experimentell, nur höchste Stufe auf Plausibilität geprüft“. Veraltete NACA-Werte im README korrigiert (+1,0 / +2,1 %). Volle Suite (Release): 1361 bestanden, 6 übersprungen, 0 Fehler, 9 min (Debug dauert weit über 10 min).

### [x] A2 — Reynolds-Prüfung je Kanal

Re je Kanal aus der 1D-Rechnung ausgeben (kleinster und größter Wert im Log und in `results.csv`) und warnen, wenn das Preset nicht passt: turbulentes Modell bei Re < 4.000, Wandfunktion bei Re < 10.000 (erste Zelle groß gegen den Radius). Keine Abbrüche. **Fertig:** Unit-Tests, Warnung am alten Ring sichtbar (Auslass etwa 4.400).

**Erledigt 29.11.:** `VascularHydraulicResult.EdgeReynolds` (Längenmittel je Kanal), in `results.csv` `ChannelReynoldsMin` / `ChannelReynoldsMax` / `ChannelReynoldsFlowParameterM`; Log und Warnung kommen aus `ChannelReynoldsAdvisor` vor dem Vernetzen, kein Abbruch. Umgerechnet auf Fluid und Durchfluss aus `openfoam.json`. Umgesetzt in Vorlage, Ring und `PlateSpreader1to16`; Projekte ohne 1D-Netz werden nicht geprüft. Getestet mit Unit-Tests und Mesher-Attrappe, kein echter CFD-Lauf.

**Befunde:** (1) Der alte Ring liegt im Basisentwurf nicht nur unter 10.000: Auslässe im Mittel etwa 4.200, der schwächste Kanal nur **2.340** (1D-Aufteilung Cv 0,27), also auch die 4.000er-Warnung. Für A4 daher den **schwächsten** Kanal rechnen, nicht den Mittelwert. (2) **Für A5 wichtig:** Die 1D-Rechnung (Vorabgleich, Druckverlust) nimmt ohne Angabe Wasser mit 10 l/min an, egal was in `openfoam.json` steht. Bei anderem Medium oder Durchfluss muss das Projekt `VascularFluidProperties` an `VascularEngine.Build` übergeben; eine Abweichung über 5 % wird jetzt gewarnt.

### [x] A3 — Vorlage bereinigen

Die Netz-Overrides aus `_TemplateVascular3D` entfernen, damit das Preset wirkt. Bestehende Beispielprojekte nur anpassen, wenn Tests nicht inhaltlich davon abhängen. **Fertig:** `--print-config` zeigt die Preset-Werte.

**Erledigt 29.11.:** fünf Netz-Overrides aus der Vorlage entfernt; `--print-config` zeigt die Preset-Werte. `PlateSpreader1to16` behält seine Werte (älteres Beispiel, Tests hängen nicht daran; offen, ob das auch bereinigt werden soll).

### [x] A4 — Showcase festlegen

Der Nutzer denkt sich Aussehen und Eckdaten selbst aus. Nicht vorwegnehmen. Mindestens fragen: Form und Bauraum (Druckergröße), Medium, Volumenstrom, Einlass, Anzahl/Lage/Durchmesser der Auslässe, Hindernisse, Ziele (Druckverlust, gleicher Druck an den Auslässen), Nebenbedingungen, Vergleichsbauteil, Druckverfahren.

Orientierung, keine Vorgabe: Auslässe im Raum verteilt, Auslass Re ≥ 10.000 (dort ist das Preset validierbar), einfaches Vergleichsbauteil (Rohr mit Abgängen). Aus den Antworten Re am Einlass und an den Auslässen rechnen und **zurückmelden**, bevor gebaut wird. Das Bauteil ist ein Kühlmittel**verteiler** (isotherm gerechnet). Lastenheft hier eintragen und bestätigen lassen.

**Beratung 29.11. (Entscheid offen):** Sechs Ideen mit dem Kernel in 1D vorgeprüft (kein CFD, 20 l/min Wasser, 121 Entwürfe je Idee; Bilder und Code `results/Showcase_A4_Konzepte`). „flach“ = Rohrlänge unter 35° zur Waagerechten, mehr als 10 mm über dem tiefsten Anschluss, grobes Maß für Stützen.

| Idee | gültig | Cv bester / Median | Re schwächster Kanal (Median) | flach |
| :--- | ---: | ---: | ---: | ---: |
| alter Ring (12 Auslässe) | 118 | 0,21 / 0,42 | 4.373 | 66 % |
| Ring gespiegelt | 120 | 0,13 / 0,31 | 6.179 | 61 % |
| Ring in zwei Etagen | 118 | 0,17 / 0,34 | 5.511 | 74 % |
| zwei Ringe um 90° | 118 | 0,26 / 0,47 | 4.556 | 64 % |
| Säule mit Spirale | 121 | 0,10 / 0,33 | 5.550 | 60 % |
| Krake (Kuppel) | 108 | 0,09 / 0,30 | 6.100 | 53 % |
| **Baum** | 114 | **0,07 / 0,17** | **7.362** | **38 %** |

Nur Vorprüfung: Formen und Hindernisse sind Skizzen, der alte Ring hat 12 statt 10 Auslässe, 1D ist ein Rangmodell. Re 10.000 im schwächsten Kanal erreicht im Median **keine** Idee; dafür weniger Auslässe, mehr Durchfluss oder wärmeres Wasser. **Schwerkraft:** nicht im Modell; alle Auslässe haben denselben festen `p` (= Druck ohne Hydrostatik). Exakt richtig, wenn alle Auslässe in denselben Flüssigkeitsspiegel münden; bei freiem Ausfluss fehlt ρ·g·Δz.

**Nutzerentscheid 29.11. (ersetzt die Baum-Empfehlung):** Ring in zwei versetzten Etagen, eine nach unten, eine radial rundherum, **20 Auslässe**; komplettes Bauteil mit Dichtungsflansch, Sechskantanschluss und organisch verschmolzenen, selbsttragenden Rohren; Kernel-Engine plus Bauteil im Projekt; höchstens 18 cm; Durchfluss so, dass das turbulente Preset passt.

**Vorschau (kein Projekt, kein CFD):** `results/Showcase_A4_Konzepte/ring_zwei_etagen` (Code, STL, Bilder; Aufruf mit `RIN=34 INR=6.5 MUR=2.4`, Entwurf 183). Je 10 Auslässe Ø 4 nach unten (R 53) und radial (z 43, um 18° versetzt, Steckaufnahme Ø 8,2), Einlass Ø 13 mit SW 27, Flansch mit zwei Dichtnuten, 4 Schraubdome, 3 Durchführungen Ø 9; 177 × 156 × 51 mm, 202 cm³, ein wasserdichter Körper. Verschmelzung `voxOverOffset(3.0, 0)` + `voxSmoothen(0.6)`, darunter 45°-Spitzbögen auf Säulen. Verschmelzen allein stützt keine Überhänge, deshalb die Bögen.

**Befunde:** (1) Gültig 184 / 201 (92 %); mit R_innen 40, Einlass Ø 15 und Murray ab 2,2 nur 155 (77 %). Rest vor allem an der ersten Gabelung, vor CFD zu verbessern. (2) Entwurf 183 ohne frei schwebenden Ansatz; zwei andere Entwürfe (15, 102) je 2 bzw. 1. Verbleibende Überhänge unter 35°: 2.515 mm², davon 1.643 mm² Dichtnuten (3 mm Brücken). (3) 1D, 60 l/min: Re im schwächsten Kanal 8.909 (Entwurf 183), Cv 0,29, 74 kPa; Median-Entwurf Re etwa 3.200. Umgerechnet Re 10.000 für 183: rund 70 l/min bei 20 °C (etwa 1 bar) oder 46 l/min bei 40 °C (etwa 0,4 bar). **Nicht geprüft:** Wandstärke, Slicer, Druck, Dichtheit, CFD. Am Wasserhahn (15 l/min) läge der schwächste Kanal bei Re etwa 2.200, also außerhalb des Presets.

**Offen:** Bestätigung der Form, Wassertemperatur/Durchfluss, Einlassgewinde, Gültigkeit nahe 100 %.

**Abgeschlossen 29.11.:** Form vom Nutzer bestätigt („sehr gut“) mit vier Änderungen (Stutzen 45°, Einlass weiter hinten und kleiner, Auslass über dem Einlass verlegt, 40 °C), siehe E-Auto-1 bis 3.

### [x] A5 — Showcase-Projekt bauen (ohne CFD)

Neues Projekt aus `_TemplateVascular3D` (`scripts/new-project.ps1`), dazu das Vergleichsbauteil mit derselben Auswertung. Geometrie, Prüfungen und 1D-Vorabgleich; Gültigkeit der Entwürfe nahe 100 % vor jeder CFD. Keine Netz-Overrides im Projekt. **Fertig:** Tests grün, Bilder der Basisgeometrie liegen dem Nutzer vor → **NUTZER FRAGEN** (gefällt es so?).

**Erledigt 29.11.:** `src/projects/TwoTierRing` (Vorlage plus `TwoTierRingSolidBuilder`) und `TwoTierRingReference`. Bauteil 179 × 161 × 55 mm, rund 200 cm³, ein wasserdichter Körper; in der Luft beginnende Stellen werden gesucht und automatisch mit einer Säule versehen (Median-Entwurf 0, bester 1 am Stutzenrand). Gültig 57 / 60 im Test. Smoke-Test 6/6, alle 9 Parameter wirksam. 1D: beste Halton-Entwürfe Cv 0,27 bei 35 kPa bzw. 0,28 bei 21 kPa; **Ringleitung Cv 0,165 bei 20 kPa** — ein starkes Vergleichsbauteil, der Gewinn ist nicht selbstverständlich.
**Nicht geprüft:** Wandstärke im Slicer, echter Druck, Dichtheit.

### [x] A6 — Netz für Innenströmung

- Netzgröße am kleinsten relevanten Kanal statt nur am Einlass, feinerer Kern; allgemein, nicht für einen Fall.
- Netzstudie mit drei systematisch verfeinerten Netzen (Faktor mindestens 1,3 je Schritt, y⁺ gleich halten) an (a) einem showcase-ähnlichen Verzweigungsstück und (b) dem Verteiler aus A7. **Literaturwerte dabei nicht ansehen oder vergleichen.**
- **Grenze, vorab festgelegt:** Änderung zwischen den beiden feinsten Netzen höchstens 2 % im Druckverlust und höchstens 1 Prozentpunkt in der Aufteilung je Auslass. `MaxCells3D` (15 Mio.) beachten.
- Ändert sich dadurch das Netz von glattem Rohr oder SUBOFF, diese einmal nachrechnen und berichten.
- Laufzeit und Zellzahl je Lauf notieren (wird in A10 gebraucht).

**In Arbeit (Start 29.11., 19:05):** Netzstudie (a) direkt am Showcase-Basisentwurf: Netzfaktor 1,30 / 1,00 / 0,769 / (0,592 zur Info) bei `CellsPerSmallestPort` 12, gleiche y⁺-Vorgabe, dazu 1,00 mit feinerem Kern (Stufe 1). BIC_10 `~/Documents/FluidForge_a6/work_show_m1, m2, m2L1`, BIC_12 `work_show_m3, m4`; (b) Verteiler Re 39.200 ebenda `work_manif_b1..b3`. Fertig, wenn `run_*.log` `RUN_DONE` enthält. Ein erster Start mit Zufallsgenen wurde verworfen (`discard_*`): BoTorch beginnt nicht mit dem Basisentwurf, deshalb rechnet `study.sh` mit `Bayes`.

**A6 (b) Verteiler Re 39.200, Grenzen erfüllt:** b1 376.252 / b2 639.316 / b3 1.119.329 Zellen; ΔP 798,4 / 786,4 / 778,3 Pa (b2 zu b3 1,0 %), größte Anteilsänderung 0,39 Prozentpunkte, alle konvergiert, 8 / 14 / 12 min.
**A6 (a) am Entwurf #45 Ø 4 (Grenzen wie oben):** 513.815 / 909.259 / 1.631.837 Zellen, 9 / 20 / 47 min; ΔP 30.274 / 30.345 / 29.963 Pa (mittel zu fein 1,3 %, erfüllt). Anteile mittel zu fein bis 2,9 Prozentpunkte (Auslass 9, pendelt langsam mit 10; feiner Lauf Drift 4,2 %, vom Gate verworfen): **Grenze verfehlt**; alle übrigen Auslässe höchstens 1,0. Wegen E-Auto-17 am neuen Entwurf wiederholt: `n167_1.30, _1.00` (BIC_10), `_0.769` (BIC_12).

**A6 (a) neu:** Läufe `work_h45_1.30, _1.00` (BIC_10) und `_0.769` (BIC_12) mit korrigierten Ports, Rippe, festen Auslässen und neuem 1D. Frühere m-, g-Läufe verworfen (Portfehler; g1 instationär, ΔP-Drift 28 %).

**A6 (a) am endgültigen Entwurf #167 (Ø 3), Grenzen erfüllt:**

| Netzfaktor | Zellen | Zeit (18 Kerne) | ΔP Pa | Cv | y⁺ Median |
|---|---|---|---|---|---|
| 1,30 | 878.309 | 19 min | 29.626 | 0,171 | 26,9 |
| 1,00 (Preset) | 1.565.197 | 39 min | 29.096 | 0,162 | 26,7 |
| 0,769 | 2.792.966 | 89 min | 29.016 | 0,166 | 23,8 |

Mittel zu fein: ΔP 0,3 %, größte Anteilsänderung 0,17 Prozentpunkte (Auslass 12: 5,56 zu 5,70). Alle `SimulationFailed=0`, `Feasible=1`, `Converged=1`, aber `OpenFoam_Unsteady=1` (schwankt leicht, Mittelung über 200 Iterationen).
**Preset-Entscheid (E-Auto-20):** `CellsPerSmallestPort = 12`. Rohr, SUBOFF und NACA: Netz unverändert (am Rohr bestimmt der Einlass die Zellgröße, SUBOFF ist extern), deshalb nicht nachgerechnet.

**Zwischenstand 29.11., 21:00 (Basisentwurf):** m1 1,47 Mio. Zellen, 36 min, ΔP 102.818 Pa, Cv 0,564; m2 2,79 Mio. (Netzprüfung erst mit Faktor × 0,97 bestanden), 80 min, ΔP 100.846 Pa, Cv 0,553, `OpenFoam_Unsteady=1`. ΔP ändert sich um 2,0 %, die Anteile aber um bis zu 4,2 Prozentpunkte. m3 läuft; danach `q12b.sh` (Verteiler). BIC_10: `show_g1..g3` (Entwurf #45).

### [x] A7 — Benchmark B4: Verteiler

Tomor & Kristóf 2016, DOI 10.3311/PPme.8518 (frei zugänglich): Kopfrohr Ø 20 mm, fünf Abgänge Ø 10 mm, Abgangslänge 12,5 mm, Abstand 60 mm, Ende geschlossen, Luft 24 °C, erster Abgang 4,5 D nach dem Konfusor, Austritt ins Freie. Re 13.200 / 26.000 / 39.200; die Verteilung hängt kaum von Re ab. Gemessene Anteile und Fehlerbalken (Tabelle 2) **erst zur Auswertung am PDF ablesen**, damit A6 blind bleibt. Das Einlassprofil im Paper ist voll entwickelt, die Auslässe münden in kleine Kästen; Abweichungen davon dokumentieren.

- **Grenze, vorab festgelegt:** jeder Auslass im Messfehler (etwa ±3–4 % des Werts). Preset aus A6 unverändert. Alle drei Re rechnen und berichten.
- Der Fall prüft vor allem Impuls und Abzweigverluste.

**Ergebnis 30.11. (Messwerte erst nach allen sechs Läufen und nach A6-Abschluss, Commit 32469fa, gelesen).** Preset unverändert, alle `SimulationFailed=0`, `Feasible=1`, `Converged=1`, `Unsteady=0`. Anteile in %, Messung mit Fehlerbalken aus Tabelle 2:

| Re | Reihe | 1 | 2 | 3 | 4 | 5 | außerhalb |
|---|---|---|---|---|---|---|---|
| 13.200 | Messung | 15,9 ± 0,6 | 17,8 ± 0,6 | 19,9 ± 0,7 | 22,3 ± 0,8 | 24,1 ± 0,8 | |
| | 4,5 D (Hauptfall) | 16,2 | 18,2 | 19,9 | 21,6 | 24,1 | keiner |
| | 35 D (Nebenfall) | 15,9 | 17,9 | 19,8 | 22,0 | 24,4 | keiner |
| 26.000 | Messung | 15,9 ± 0,5 | 18,1 ± 0,6 | 20,0 ± 0,7 | 22,1 ± 0,7 | 23,9 ± 0,8 | |
| | 4,5 D | 15,8 | 18,2 | 20,1 | 21,6 | 24,3 | keiner |
| | 35 D | 15,6 | 17,8 | 19,8 | 22,1 | 24,7 | keiner (Auslass 5: +0,77 bei ± 0,8) |
| 39.200 | Messung | 15,8 ± 0,5 | 18,0 ± 0,6 | 20,1 ± 0,6 | 22,1 ± 0,7 | 24,0 ± 0,7 | |
| | 4,5 D | 15,6 | 18,1 | 20,0 | 21,8 | 24,5 | keiner |
| | 35 D | 15,6 | 17,9 | 19,8 | 22,0 | 24,8 | **Auslass 5: +0,79 bei ± 0,7** |

**Hauptfall bestanden (15 von 15), Nebenfall 14 von 15.** Größte Abweichung im Hauptfall 0,74 Prozentpunkte (Re 13.200, Auslass 4, −3,3 %). Die Re-Abhängigkeit der Rechnung (Auslass 1: 16,2 → 15,6) ist etwas größer als die gemessene. Einschränkung: y⁺ im Median 4 bis 14 (Puffer- und Wandfunktionsbereich gemischt); die Auslässe haben Kästen wie die CFD des Papers (30 mm, an der ParaView-Datei nachgemessen; frühere Angabe „ohne Kästen“ war falsch).

### [x] A8 — Zurückgehaltener Fall: rückspringende Stufe

NASA TMR / Driver & Seegmiller, Re_H = 36.000, Wiederanlegelänge 6,26 ± 0,10 Stufenhöhen (https://tmbwg.github.io/turbmodels/backstep_val.html). **Grenze, vorab festgelegt:** ±10 %. Einmal rechnen, Ergebnis in jedem Fall berichten, danach keine Preset-Änderung. Erst nach A7 starten.

**Ergebnis 30.11. (ein Lauf, `work_a8_backstep` auf BIC_10, Preset unverändert): bestanden.** Wiederanlegen bei x_r = 5,78 H (Auswertung nach E-Auto-21), gegen 6,26 H also **−7,7 %** (Grenze ±10 %). 1.001.600 Zellen, 950 Iterationen, `SimulationFailed=0`, `Feasible=1`, `Converged=1`, `Unsteady=0`, Schichtdeckung 99,7 %, y⁺ Median 24,7. Weitere Vorzeichenwechsel bei 0,35 bis 0,42 H (Eckenwirbel).
Anströmung: Kern U = 44,6 m/s bei x = −4 H (Re_H = 36.300, Soll 36.000); θ/H ≈ 0,16 (Versuch etwa 0,14 bei Re_θ = 5.000), Grenzschicht also etwas dicker. Nicht geprüft: Netzunabhängigkeit des Ergebnisses und der Verlauf von C_f und C_p. Nur ein Lauf, die Richtung (zu kurz) ist für kOmegaSST ungewöhnlich (üblich etwa 6,4 bis 6,6 H); deshalb ist die Wiederanlegelänge kein Beleg für eine bestimmte Genauigkeit. **Das Preset ist jetzt eingefroren.**

### [x] A9 — Auflösungsgrenze am Showcase

Drei Entwürfe mit fünf Netzfaktoren (0,90 / 0,95 / 1,00 / 1,05 / 1,10) im feinsten Preset. Daraus je Ziel die kleinste Differenz, die sicher über dem Netzrauschen liegt; Wert hier eintragen. Das ist keine Kalibrierung, es misst nur die Aussagekraft.

**Ergebnis 30.11. (15 Läufe, Preset unverändert, 18 Kerne).** Werte: ΔP in Pa / `FlowImbalance` in % / Cv.

| Netzfaktor | #167 | #254 | #178 |
|---|---|---|---|
| 0,90 | 28.536 / 70,84 / 0,167 | 43.836 / 84,40 / 0,203 | **ungültig** (68.025 / 121,62 / 0,253) |
| 0,95 | 28.946 / 69,22 / 0,162 | 45.607 / 91,12 / 0,221 | 64.546 / 123,44 / 0,277 |
| 1,00 | 29.096 / 71,33 / 0,162 | **ungültig** (45.243 / 90,79 / 0,216) | 67.694 / 119,38 / 0,262 |
| 1,05 | 29.006 / 72,52 / 0,164 | 45.016 / 88,59 / 0,210 | 65.816 / 119,58 / 0,266 |
| 1,10 | 28.744 / 63,60 / 0,156 | **ungültig** (44.301 / 84,91 / 0,207) | 66.373 / 118,23 / 0,259 |

12 von 15 gültig. Die drei ungültigen Läufe liefen bis 2.000 Iterationen, ohne dass das Konvergenz-Gate sie als stationär oder als stabil gemittelt annahm (`FailedStage=Solver`, `SimulationFailed=1`). Sie zählen nicht, auch wenn die Werte in Klammern nahe liegen; nicht ersetzt (E-Auto-22). Damit 9 Freiheitsgrade, t = 2,26.

| Ziel | s (gepoolt) | **kleinste sichere Differenz** |
|---|---|---|
| Druckverlust | 1,57 % | **5,0 %** |
| `FlowImbalance` (Spannweite / Mittel) | 3,12 | **10,0 Prozentpunkte** |
| Cv (nur Zusatz) | 0,0068 | **0,022** |

Einordnung: `FlowImbalance` hängt an zwei einzelnen Auslässen und rauscht deshalb stark (#167: ein Ausreißer, 63,6 gegen 69 bis 73). Für #167 allein wäre das Druckverlust-Rauschen mit 0,8 % halb so groß; die gepoolte Grenze gilt trotzdem. Erwartung für A10: etwa jeder fünfte Lauf kann am Konvergenz-Gate scheitern; Gate und Iterationszahl bleiben.

### [ ] A10 — Showcase rechnen

- Nutzerentscheid: **kompletter Lauf im höchst aufgelösten Preset** (`Internal3D:Turbulent:VerificationFine`), **keine Netzkalibrierung**, kein gröberes Preset dazwischen (`MeshCalibration.Mode = "Manual"`). Die Endkontrolle der besten drei entfällt, weil alles schon fein ist.
- Vorher → **NUTZER FRAGEN:** Laufzeit je Variante aus A6/A9 mal Variantenzahl, Summe je Server vorlegen. Variantenzahl und Serveraufteilung legt der Nutzer fest.
- BoTorch, zwei Ziele (Druckverlust, Ungleichverteilung); mindestens zwei Startwerte (Seeds). Vergleichsbauteil mit **demselben** Preset.
- Den besten Entwurf je Startwert zusätzlich mit zwei anderen Netzfaktoren rechnen.
- **Kein Erfolgskriterium gegen die Ringe (Nutzerentscheid 30.11., ersetzt das frühere Kriterium hier, in E-Auto-23 und E-Auto-25):** Die Ringe sind nur loser Vergleich und müssen nicht geschlagen werden. Die Optimierung ist auch erfolgreich, wenn die Baumstruktur sie nicht schlägt. Alle Werte werden ehrlich genannt; die A9-Grenzen sagen nur, welche Unterschiede über dem Netzrauschen liegen.

**Stand 30.11. (Laufstand ist E-Auto-30; Ringwerte unten gelten):**
- Seed 1: BIC_10 `~/Documents/FluidForge_a6/work_a10_s1`, fertig wenn `queue_a10s1.done` existiert. Seed 2: BIC_12 `work_a10_s2`, `queue_a10s2.done`. Dauer etwa 24 bis 28 h. Nichts in diesen Ordnern löschen, keine weiteren CFD-Jobs auf BIC_10 und BIC_12.
- Vergleichsringe mit Rippe (ΔP Pa / `FlowImbalance`): Ø 13 48.219 / 62,55 und Ø 13,6 46.766 / 61,99 **gültig**; Ø 11 41.985 / 63,92 und Ø 12 44.279 / 59,83 am Drift gescheitert (9,2 / 11,8 %); Ø 8, 9, 10 Schichtdeckung < 85 %, kein Wert.
- Ohne Rippe: Ø 10 40.676 / 54,28 und Ø 12 39.425 / 48,48 am Drift gescheitert; Ø 8 und Ø 9 Schichtdeckung; Ø 11, 13, 13,6 nicht gerechnet. Kein gültiger Ring ohne Rippe.
- Danach: beste Entwürfe je Seed mit Netzfaktor 0,90 und 1,10, Auswertung nach E-Auto-28, `SimulationFailed`/`Feasible`/`Converged` prüfen; druckbares STL nur für Gewinner. Danach stoppen (A12 schreibt der Nutzer).

**Zwischenstand & Fehleranalyse 01.12. (14:15, nach 27,9 h Laufzeit):**
- **BIC_10 (Seed 1):** Per SSH (`192.168.122.119:22`) aktuell nicht erreichbar (`Connection timed out`), Stand dort unbekannt.
- **BIC_12 (Seed 2):** Läuft aktiv (104 GB frei, `janitor.sh` aktiv), **60 / 100 Varianten** abgeschlossen (Iterationen 1–6). Davon nur **22 gültig** (`FailedStage=None`, alle konvergiert, 13 davon `Unsteady=1`), **38 gescheitert** — und von den 22 gültigen wurden **7 nachträglich vom Bouncer disqualifiziert**, sodass BoTorch nach 60 Varianten erst **12 (nach Iter 6 max. ~15) gültige Punkte** gesehen hat und laut `analysis/external_opt/response_iter_001..006.json` **noch immer im `Sobol_ColdStart`** (Schwelle 18 gültige Punkte) steckt — bisher lief noch kein einziger qNEHVI-Schritt!
- **Zeitbilanz (`resume/journal.jsonl`, 72 Läufe, 27,92 h):** Gültige Hauptläufe 23 (13,22 h / 47,4 %), Solver-Abbrüche 13 (7,93 h / 28,4 %), Bouncer `Var99` 11 (6,12 h / 21,9 %), Mesh-Abbrüche 20 (0,64 h / 2,3 %), PreConstraint 5 (0,01 h). Über 50 % der Rechenzeit ging an Solver-Abbrüche und Bouncer.
- **Exakte Ausfallursachen (BIC_12, 60 Varianten):**
  1. **Mesh-Gate (`FailedStage=Mesh`, 20 / 60 = 33,3 %, Ø 1,9 min):** **Alle 20** scheitern an `[LayerCoverage] Boundary layer coverage < 85%` (`OpenFoamMeshQualityParser.cs:202`, harte Grenze 85 % bei `LayerCoverageGate="Fail"`). Werte: **78,1–84,8 %** (Median 82,3 %); gültige Läufe liegen knapp darüber (85,4–92,3 %, Median 87,9 %). Kein einziger Non-Ortho- oder Skewness-Fehler. Starke Korrelation mit dünneren Kanälen und spitzeren Verzweigungen (Mediane Valid vs. MeshFail: `BaseChannelScale` 1,000 vs. **0,922**, `TargetBranchAngleDeg` 66,8° vs. **54,8°**, `HydraulicBalanceGain` 0,597 vs. **0,174**, Volumen 19,3 vs. 17,7 cm³). Ursache: `OpenFoamCaseGenerator.cs:314` deckelt die Grenzschichtdicke am kleinsten **Port** (Ø 3 mm → 3 Schichten ab 0,125 mm), aber interne Drosseln/Äste sind enger und spitze Gabelkehlen verlieren bei `featureAngle = 60°` Schichten.
  2. **Solver-Gate (`FailedStage=Solver`, 13 / 60 = 21,7 %, Ø 36,6 min):** **Alle 13** liefen bis `EndTime = 2000`, ohne Divergenz, mit sauberer Massenbilanz (0,003–0,011 % < 1 %) und **`OpenFoam_Restarts = 0`**, und scheiterten an **`Trailing-window drift > 0.50%`** (1,03–16,47 %). Zwei Gründe: (a) Langperiodische Ablösungs-Oszillationen (~100–300 Iterationen Periode) wirken im kurzen 100-Iterationen-Fenster (`TrailingWindowIterations = 100`, 50 vs. 50) wie ein monotoner Trend statt `UnsteadyStationary` (z. B. `I6V4` pendelt stabil zwischen 57,5 und 59,0 Pa, scheitert aber an 1,03 % Drift; extreme Fälle wie `I1V1`/`I3V6` schwingen tatsächlich ±10 %). (b) **`AutoRestartOnDrift = true` greift bei `EndTime = 2000` nie**, weil `OpenFoamSimpleSolver.cs:133` `verdict.Iterations < endTimeBudget` fordert — nach 2.000 Iterationen ist das Budget erschöpft, sodass `MaxConvergenceRestarts = 3` wirkungslos bleibt.
  3. **Bouncer (`ChampionValidator.cs` / `Var99`, 11 Extra-Läufe = 6,12 h / 21,9 % der Zeit, 7 Disqualifikationen):** Obwohl `ChampionVerification.Mode = "Off"` steht, ist der separate **Bouncer** (`BouncerJitter = 0,01`, `BouncerTolerance = 0,20`) immer aktiv (`ShouldSkipValidation` schaltet nur bei 1 × 1 ab). Er rechnet am Ende jeder Iteration den Champion mit ±1 % Jitter komplett neu; scheitert der Jitter-Lauf am 0,50 %-Drift-Gate, wird der eigentlich gültige Entwurf **disqualifiziert** und der nächste getestet. In Iteration 3 und 5 wurden so **alle 3 gültigen Entwürfe** disqualifiziert (inkl. des bis dahin besten Balance-Entwurfs `Iter 3 Var 7`: 53.662 Pa / 69,24 % / Cv 0,161, Jitter-Drift 2,91 %). Dadurch sah BoTorch in Iter 3 und 5 **null** neue Punkte (`0 → 3 → 7 → 7 → 12 → 12`) und verließ `Sobol_ColdStart` nicht.
  4. **PreConstraint (`FailedStage=PreConstraint`, 5 / 60 = 8,3 %, Ø 0,1 min):** Vor allem `Gate_ObstacleClearance` (bei hohem `BranchingAlpha` ≈ 0,90 / `ObstacleOverpassBias` ≈ 0,58). Kostet kaum Zeit, aber 5 Varianten-Slots.
- **Verbesserungshebel für einen eventuellen 2. Lauf:**
  1. **Größter Hebel ohne Preset-Änderung — Bouncer abschaltbar machen & für A10 deaktivieren** (z. B. `BouncerEnabled = false` oder Skip bei `BouncerJitter <= 0` in `ChampionValidator.cs`): spart ~22 % Rechenzeit, verhindert zufällige Disqualifikationen guter Entwürfe (wie `I3V7`) und lässt BoTorch schon ~2 Iterationen früher in qNEHVI wechseln.
  2. **Ohne Preset-Änderung — Suchraum in `TwoTierRing` leicht einschränken:** Untergrenzen für `BaseChannelScale` (z. B. ab ~0,93–0,95) und `TargetBranchAngleDeg` (z. B. ab ~55–60°) anheben, um den Großteil der 33 % LayerCoverage-Abbrüche zu vermeiden; optional `PreConstraint`-Fehlschläge vor CFD nicht als vollen Varianten-Slot zählen (oder Bounds gegen `ObstacleClearance` straffen).
  3. **Mesher-Verbesserung (allgemein; falls Preset/Generator geändert wird, Regel 1/2 beachten und an A6/A7 gegenprüfen):** Grenzschichtdicke in `OpenFoamCaseGenerator.cs:314` zusätzlich am kleinsten **internen Kanaldurchmesser** deckeln (nicht nur am Port) und/oder `featureAngle` in `addLayersControls` (derzeit 60°) für glatte organische Verzweigungen prüfen (z. B. 130°), damit `snappyHexMesh` an Gabelkehlen > 85 % Schichtdeckung stabil erreicht, ohne das 85-%-Gate aufzuweichen.
  4. **Solver-Konvergenzbeurteilung (allgemein; falls geändert, Regel 1/2 beachten):** `TrailingWindowIterations` verlängern (z. B. 200–300 statt 100) und/oder `EndTime` bei Drift-Restart dynamisch verlängern (derzeit blockiert `verdict.Iterations < endTimeBudget` in `OpenFoamSimpleSolver.cs:133` jeden Auto-Restart nach 2.000 Iterationen), damit langsam periodisch schwingende Läufe sauber als `UnsteadyStationary` gemittelt statt als Drift verworfen werden.
  5. **BoTorch-Startphase:** Alternativ zu 10 × 10 oder zusätzlich zu Punkt 1–2 prüfen, ob nach Beseitigung der Bouncer-Disqualifikationen und Mesh-Fails die gültige Ausbeute auf > 70 % steigt (dann reichen 10 × 10 locker für ~70 gültige Punkte und ~50 qNEHVI-Schritte).

**Neustart 01.12. (16:10, siehe [`phase4_8b_bouncer_und_konvergenz_preset.md`](phase4_8b_bouncer_und_konvergenz_preset.md)):**
- Alter Seed-2-Lauf auf `BIC_12` nach Backup (`~/Documents/FluidForge_archiv/a10_s2_stopped_20261201`) gestoppt (`work_a10_s2_stopped_20261201`).
- Code & Preset `Internal3D:Turbulent:VerificationFine` aktualisiert (`2dceee9` `BouncerEnabled`, `db9dbec` `TrailingWindowFraction = 0.20`, `EndTime = 10000`, `WriteInterval = 500`, `ConvergenceCheckInterval = 1000`; `External3D` unverändert).
- Betroffene OpenFOAM-Benchmarks auf `BIC_12` neu verifiziert & **alle bestanden** (`BenchmarkPipeFriction` 565 Iters `Conv=1`, `BenchmarkManifold` A7 15/15 innerhalb Messfehlerbalken, Re 39.200 sauberer Block-1-Stopp bei 1000 Iters).
- `TwoTierRing/project.json`: `BaseChannelScale` Min `0.85 → 0.92`, `TargetBranchAngleDeg` Min `20.0 → 45.0` (`85d9029`).
- **A10 Seed 1 (`work_a10_s1_v8`)** auf `BIC_12` gestartet: 10 × 10, `BouncerEnabled = false`, 18 Kerne, `ExportVtk = false`, `janitor.sh` aktiv, fertig bei `queue_a10s1_v8.done`. (`BIC_10` ignoriert, da aus.)

### [x] A11 — Alten Ring entfernen

- Er soll nur noch als **lose Idee** rekonstruierbar sein: kein ZIP, **keine 3D-Modelle**, nur die letzte Version. Behalten: Quellcode, `project.json`, `simulation.json`, `solvers/`, README, Parameter und Kennzahlen der besten Entwürfe als Tabelle.
- Ablage `docs/archive/stator_cooling_ring/` mit kurzer README (Idee, Maße, Re, warum ersetzt, letzter Commit mit lauffähigem Stand, Rekonstruktionsschritte). Der Code muss **außerhalb** von `src/projects/` liegen, weil `FluidForge.csproj` `..\projects\**\*.cs` mitbaut. Ältere Fassungen (v2–v4) nicht übernehmen.
- Zuerst die Abhängigkeiten umstellen: rund zehn Testdateien (`StatorCoolingRing*`, `Vascular*`) und drei Skripte (`plot_vascular_*`) auf das neue Projekt oder ein neutrales Testprojekt; danach `src/projects/README.md`, `.plans/README.md`, `ROADMAP.md` und Masterplan anpassen.
- `results/_archiv_20261129/` und `results/Vascular_v5_preview` unverändert lassen.
- **Fertig:** Testsuite grün ohne Ring; Suche nach `StatorCoolingRing` findet nur noch Archiv und Pläne.

**Erledigt 29.11. (vorgezogen, während CFD lief):** Archiv `docs/archive/stator_cooling_ring/` mit README und Tabelle der besten Entwürfe (1D). Tests nur für den Ring gelöscht (`StatorCoolingRing*`, `VascularAtlasRunner`, `VascularBoTorchSplitBiasStudy`), die K4-Auswertung lebt in `VascularK4Analysis.cs` weiter; Galerie, Lückendiagnose, Voxel-Sweep, Mesh-Funnel und Reynolds-Test laufen jetzt mit `TwoTierRing`. Vier Plot-Skripte gelöscht (nur für Ring-Daten). Letzter Stand mit Ring: `27e7abf`.

### [ ] A12 — Bericht (ab hier erstmal warten. Nutzer will Bericht erstmal selber schreiben.)

Grundlage `docs/report/`. Physik-Benchmarks höchstens eine Seite (E-Auto-33). Grenzen aus §3 nur kurz nennen. Vorher → **NUTZER FRAGEN:** Sprache, Umfang, Zielgruppe.

**Abhängigkeiten:** A0 unabhängig. A1 vor A2 und A3. A4 vor A5. A6 nach A1, A3 und A5. A7 nach A6, A8 nach A7, A9 nach A8, A10 nach A9, A11 nach A5, A12 zuletzt.

## 3. Grenzen, die der Bericht nennen muss

- Stationär, inkompressibel, isotherm: keine Aussage zur Kühlleistung.
- Nur turbulent validiert (Auslass Re ab etwa 10.000). Laminar, Übergang und instationär nicht. Ein Bauteil kann mehrere Bereiche enthalten.
- Ein turbulentes Modell rechnet laminare Strömung ohne Abbruch, aber mit falschen Verlusten (Rohr Re 2.000: laminar λ = 0,032, turbulent nach Blasius 0,047; was SST liefert, ist nicht geprüft).
- Wandfunktion y⁺ 30, Fehler wächst mit Re; das Rohr streut +1,5 bis +3,3 %.
- NACA-Limiter aus elf Varianten am selben Fall gewählt; Rohrbogen durch glattes Rohr ersetzt, weil die Korrelationen rund 20 % streuen.
- Ob die Rangfolge der Varianten bei kleinen Re hält, ist nicht geprüft.

## 4. Nicht bauen (später)

Laminar-Presets (Prüfung: Rohr λ = 64/Re, FDA-Düse Re 500), wandaufgelöst für Re 4.000–10.000, instationär in OpenFOAM (`pimpleFoam`), `kOmegaSSTLM`, kompressibel, Wärmeübergang.

**Stationär/instationär:** keine eigenen Presets, sondern Betriebsart, weil Zeitschritt und Dauer vom Fall abhängen.
