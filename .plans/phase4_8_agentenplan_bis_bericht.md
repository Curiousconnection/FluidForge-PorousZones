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
- **Offen auf dem Server:** SU2-Lauf E3 (y⁺ 0,2), BIC_12 `~/Documents/FluidForge_b3run3`, fertig bei `RUN_DONE` in `run_BenchmarkSuboffSu2_E3.log`.

## 2. Arbeitspakete

Status: `[ ]` offen, `[~]` in Arbeit, `[x]` fertig.

### [~] A0 — E3 auswerten

Nur Zusatzinfo, ändert kein Preset. C_T (Mittel der letzten 500 Iterationen), konvergiert ja/nein, mit 0,00315 und Lauf C (0,003102) vergleichen, in `phase4_2c` §8 eintragen, Tabellen und Logs nach `results/BenchmarkSuboffSu2/` holen.

**Zwischenstand 29.11., 15:49 (läuft noch, BIC_12):** rund 3.300 von höchstens 8.000 Iterationen, C_T = 0,003175 (Momentanwert, **nicht** das Ergebnis). Bei 3.002 Iterationen noch kein Plateau: Drift −4,6e-5 je 1.000 Iterationen, erlaubt 2,56e-5. Etwa 90 min je 1.000 Iterationen. `history.csv` enthält nur den laufenden Block. Auswertung nach `RUN_DONE`.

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

### [ ] A3 — Vorlage bereinigen

Die Netz-Overrides aus `_TemplateVascular3D` entfernen, damit das Preset wirkt. Bestehende Beispielprojekte nur anpassen, wenn Tests nicht inhaltlich davon abhängen. **Fertig:** `--print-config` zeigt die Preset-Werte.

### [ ] A4 — Showcase festlegen → NUTZER FRAGEN

Der Nutzer denkt sich Aussehen und Eckdaten selbst aus. Nicht vorwegnehmen. Mindestens fragen: Form und Bauraum (Druckergröße), Medium, Volumenstrom, Einlass, Anzahl/Lage/Durchmesser der Auslässe, Hindernisse, Ziele (Druckverlust, gleicher Druck an den Auslässen), Nebenbedingungen, Vergleichsbauteil, Druckverfahren.

Orientierung, keine Vorgabe: Auslässe im Raum verteilt, Auslass Re ≥ 10.000 (dort ist das Preset validierbar), einfaches Vergleichsbauteil (Rohr mit Abgängen). Aus den Antworten Re am Einlass und an den Auslässen rechnen und **zurückmelden**, bevor gebaut wird. Das Bauteil ist ein Kühlmittel**verteiler** (isotherm gerechnet). Lastenheft hier eintragen und bestätigen lassen.

### [ ] A5 — Showcase-Projekt bauen (ohne CFD)

Neues Projekt aus `_TemplateVascular3D` (`scripts/new-project.ps1`), dazu das Vergleichsbauteil mit derselben Auswertung. Geometrie, Prüfungen und 1D-Vorabgleich; Gültigkeit der Entwürfe nahe 100 % vor jeder CFD. Keine Netz-Overrides im Projekt. **Fertig:** Tests grün, Bilder der Basisgeometrie liegen dem Nutzer vor → **NUTZER FRAGEN** (gefällt es so?).

### [ ] A6 — Netz für Innenströmung

- Netzgröße am kleinsten relevanten Kanal statt nur am Einlass, feinerer Kern; allgemein, nicht für einen Fall.
- Netzstudie mit drei systematisch verfeinerten Netzen (Faktor mindestens 1,3 je Schritt, y⁺ gleich halten) an (a) einem showcase-ähnlichen Verzweigungsstück und (b) dem Verteiler aus A7. **Literaturwerte dabei nicht ansehen oder vergleichen.**
- **Grenze, vorab festgelegt:** Änderung zwischen den beiden feinsten Netzen höchstens 2 % im Druckverlust und höchstens 1 Prozentpunkt in der Aufteilung je Auslass. `MaxCells3D` (15 Mio.) beachten.
- Ändert sich dadurch das Netz von glattem Rohr oder SUBOFF, diese einmal nachrechnen und berichten.
- Laufzeit und Zellzahl je Lauf notieren (wird in A10 gebraucht).

### [ ] A7 — Benchmark B4: Verteiler

Tomor & Kristóf 2016, DOI 10.3311/PPme.8518 (frei zugänglich): Kopfrohr Ø 20 mm, fünf Abgänge Ø 10 mm, Abgangslänge 12,5 mm, Abstand 60 mm, Ende geschlossen, Luft 24 °C, erster Abgang 4,5 D nach dem Konfusor, Austritt ins Freie. Re 13.200 / 26.000 / 39.200; die Verteilung hängt kaum von Re ab. Gemessene Anteile und Fehlerbalken (Tabelle 2) **erst zur Auswertung am PDF ablesen**, damit A6 blind bleibt. Das Einlassprofil im Paper ist voll entwickelt, die Auslässe münden in kleine Kästen; Abweichungen davon dokumentieren.

- **Grenze, vorab festgelegt:** jeder Auslass im Messfehler (etwa ±3–4 % des Werts). Preset aus A6 unverändert. Alle drei Re rechnen und berichten.
- Der Fall prüft vor allem Impuls und Abzweigverluste.

### [ ] A8 — Zurückgehaltener Fall: rückspringende Stufe

NASA TMR / Driver & Seegmiller, Re_H = 36.000, Wiederanlegelänge 6,26 ± 0,10 Stufenhöhen (https://tmbwg.github.io/turbmodels/backstep_val.html). **Grenze, vorab festgelegt:** ±10 %. Einmal rechnen, Ergebnis in jedem Fall berichten, danach keine Preset-Änderung. Erst nach A7 starten.

### [ ] A9 — Auflösungsgrenze am Showcase

Drei Entwürfe mit fünf Netzfaktoren (0,90 / 0,95 / 1,00 / 1,05 / 1,10) im feinsten Preset. Daraus je Ziel die kleinste Differenz, die sicher über dem Netzrauschen liegt; Wert hier eintragen. Das ist keine Kalibrierung, es misst nur die Aussagekraft.

### [ ] A10 — Showcase rechnen

- Nutzerentscheid: **kompletter Lauf im höchst aufgelösten Preset** (`Internal3D:Turbulent:VerificationFine`), **keine Netzkalibrierung**, kein gröberes Preset dazwischen (`MeshCalibration.Mode = "Manual"`). Die Endkontrolle der besten drei entfällt, weil alles schon fein ist.
- Vorher → **NUTZER FRAGEN:** Laufzeit je Variante aus A6/A9 mal Variantenzahl, Summe je Server vorlegen. Variantenzahl und Serveraufteilung legt der Nutzer fest.
- BoTorch, zwei Ziele (Druckverlust, Ungleichverteilung); mindestens zwei Startwerte (Seeds). Vergleichsbauteil mit **demselben** Preset.
- Den besten Entwurf je Startwert zusätzlich mit zwei anderen Netzfaktoren rechnen.
- **Erfolg:** Gewinn gegenüber dem Vergleichsbauteil größer als die Grenze aus A9, in beiden Startwerten. Andernfalls genau so berichten.

### [ ] A11 — Alten Ring entfernen

- Er soll nur noch als **lose Idee** rekonstruierbar sein: kein ZIP, **keine 3D-Modelle**, nur die letzte Version. Behalten: Quellcode, `project.json`, `simulation.json`, `solvers/`, README, Parameter und Kennzahlen der besten Entwürfe als Tabelle.
- Ablage `docs/archive/stator_cooling_ring/` mit kurzer README (Idee, Maße, Re, warum ersetzt, letzter Commit mit lauffähigem Stand, Rekonstruktionsschritte). Der Code muss **außerhalb** von `src/projects/` liegen, weil `FluidForge.csproj` `..\projects\**\*.cs` mitbaut. Ältere Fassungen (v2–v4) nicht übernehmen.
- Zuerst die Abhängigkeiten umstellen: rund zehn Testdateien (`StatorCoolingRing*`, `Vascular*`) und drei Skripte (`plot_vascular_*`) auf das neue Projekt oder ein neutrales Testprojekt; danach `src/projects/README.md`, `.plans/README.md`, `ROADMAP.md` und Masterplan anpassen.
- `results/_archiv_20261129/` und `results/Vascular_v5_preview` unverändert lassen.
- **Fertig:** Testsuite grün ohne Ring; Suche nach `StatorCoolingRing` findet nur noch Archiv und Pläne.

### [ ] A12 — Bericht

Grundlage `docs/report/`. Grenzen aus §3 nennen. Vorher → **NUTZER FRAGEN:** Sprache, Umfang, Zielgruppe.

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
