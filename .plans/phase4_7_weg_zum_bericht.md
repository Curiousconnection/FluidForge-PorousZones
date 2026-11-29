# Phase 4.7 — Weg zum Bericht (Presets nach Strömungsart, neues Showcase, Innenströmungs-Benchmark)

> **Stand 29.11.2026:** Plan, noch nichts umgesetzt. Entscheidungen des Nutzers: Presets nach Strömungsart trennen (nur umbenennen und sauber beschreiben, neue Strömungsarten jetzt **nicht** bauen oder testen); neues, erfundenes Showcase (Kühlmittelverteiler); alten `StatorCoolingRing` archivieren; erst Benchmarks, dann Showcase; Presets nie an die Literatur „hindrehen".

## 1. Presets: was trennen?

Ist: 9 Presets (3 Domänen × 3 Stufen), alle **stationär, inkompressibel, turbulent** (SA/SST). Namen sagen das nicht. Teils falsche Beschreibungen (`Internal3D:StandardRans` „y+ ~ 5, 5 layers", `VerificationFine` „y+ ~ 1.5, 8 layers"; tatsächlich y⁺ 50/30, Layer automatisch).

| Achse | Eigenes Preset? | Begründung |
| :--- | :--- | :--- |
| turbulent / laminar | **ja** | anderes Modell, andere Wandbehandlung, anderes Netz |
| stationär / instationär | **nein, Betriebsart** | Zeitschritt und Dauer hängen vom Fall ab (Frequenz, Courant-Zahl), nicht sinnvoll vorzugeben. SU2 hat `TimeDomain`, OpenFOAM nur `simpleFoam` (kein instationärer Löser) |
| Übergang (Rohr etwa Re 2.300–4.000) | **nein** | kein verlässliches Modell; nur Warnung |
| kompressibel, Wärmeübergang | nein | nicht vorhanden; Grenze im Bericht nennen |

Turbulentes Modell für laminare Strömung: rechnet durch, meldet aber turbulente Verluste. Rohr Re 2.000: laminar λ = 64/Re = 0,032, turbulent (Blasius) 0,047. Was SST dort genau liefert, ist nicht geprüft.

**Namen (Vorschlag):** `Domäne:Strömungsart:Stufe`, z. B. `Internal3D:Turbulent:VerificationFine`. Alte Namen bleiben als Alias mit Hinweis. Alle 9 heutigen Presets → `Turbulent`. Später 3 × `Internal3D:Laminar:*` (= 12), danach bei Bedarf `External*:Laminar`.

## 2. Arbeitspakete

| # | Paket | Inhalt | Fertig, wenn | Aufwand (grob) |
| :--- | :--- | :--- | :--- | :--- |
| **W1** | Presets umbenennen | Strömungsart im Namen, Alias, Beschreibungen/Doku/Schema richtigstellen, Referenz-Suche der Kalibrierung (`<Domain>:VerificationFine`) anpassen | volle Testsuite grün, alte Configs laufen | ½ Tag, keine CFD |
| **W2** | Re-Prüfung OpenFOAM | Re je Kanal aus der 1D-Rechnung, Warnung wenn das Modell nicht passt | Unit-Tests | ¼ Tag |
| **W3** | Alten Ring archivieren | neues Referenzprojekt für die Tests (10 Testdateien, 3 Skripte hängen am Ring), dann Projekt als ZIP in `results/_archiv_…` und aus dem Baum | Tests grün ohne Ring | ½–1 Tag, **nach W4** |
| **W4** | Showcase festlegen | Lastenheft: Wasser, 1 Einlass, 8 Auslässe in verschiedenen Höhen und Richtungen, Hindernisse, Bauraum, Ziele, Grenzen; Vergleichsbauteil (Rohr mit Abgängen); Re Einlass ≈ 51.000 (60 l/min, Ø 25 mm), Auslass ≈ 18.000 (Ø 8,8 mm) | Nutzer nickt Lastenheft ab | ¼ Tag |
| **W5** | Showcase-Projekt bauen | aus `_TemplateVascular3D`; nur Geometrie und 1D, noch keine CFD | Streuung/Gültigkeit der Entwürfe nahe 100 % | 1–2 Tage |
| **W6** | Netz für Innenströmung | Netzgröße am kleinsten Kanal statt am Einlass, feinerer Kern; Netzstudie mit 3 Netzen an einem showcase-ähnlichen Verzweigungsstück und am Verteiler, **ohne Blick auf die Literatur**; Entscheidung = Netzfehler unter vorab gesetzter Grenze | Änderung zwischen den zwei feinsten Netzen ≤ 2 % (Druckverlust) und ≤ 1 Prozentpunkt (Aufteilung) | 1–2 Tage + Rechenzeit |
| **W7** | Benchmark B4 Verteiler | Tomor & Kristóf 2016 (Ø 20 mm, 5 × Ø 10 mm, Re 26.000), Preset aus W6 unverändert | jeder Auslass im Messfehler (±3–4 % des Werts); Ergebnis wird in jedem Fall berichtet | ½ Tag + Rechenzeit |
| **W8** | Zurückgehaltener Fall | rückspringende Stufe (Wiederanlegelänge 6,26 ± 0,10), einmal, keine Anpassung danach | Grenze ±10 %; Ergebnis wird in jedem Fall berichtet | ½ Tag + Rechenzeit |
| **W9** | Streuung am Showcase | drei Varianten mit fünf Netzfaktoren, Auflösungsgrenze = kleinster sicher unterscheidbarer Unterschied; Kalibrierung auf dem Showcase | Grenze steht im Plan | ½ Tag + Rechenzeit |
| **W10** | Showcase rechnen | BoTorch, zwei Ziele (Druckverlust, Ungleichverteilung), beste drei mit feinem Preset; Vergleichsbauteil mit **demselben** Preset; mindestens zwei Startwerte (Seeds), damit der Gewinn nicht Zufall ist | Gewinn > Auflösungsgrenze aus W9 | 1–3 Tage Rechenzeit |
| **W11** | Bericht | Text, Abbildungen, Reproduktionsanleitung, Grenzen | – | – |

**Reihenfolge:** W1 → W2 → W4 → W5 (parallel W6) → W7 → W8 → W9 → W10 → W11; W3 nach W5 (die Tests brauchen ein Ersatzprojekt).
**Vorab festgelegt:** Grenzen in W6–W8 gelten vor dem ersten Lauf; ein Nichtbestehen führt zu Ursachensuche über Netz/Physik, nie zum Nachstellen am Sollwert. Nach W8 wird das Preset nicht mehr geändert, sonst ist W8 kein unabhängiger Test mehr.

## 3. Grenzen für den Bericht

- Nur stationär, inkompressibel, isotherm: „Kühlmittel**verteiler**", keine Aussage zur Kühlleistung.
- Nur turbulent validiert (Auslass Re ≳ 10.000); laminar/Übergang/instationär nicht.
- Wandfunktion y⁺ 30; Rohr streut +1,5 bis +3,3 %.
- NACA-Limiter aus elf Varianten am selben Fall gewählt; Rohrbogen durch Rohr ersetzt.

## 4. Offen / später (nicht vor dem Bericht)

Laminar-Presets (Rohr λ = 64/Re, FDA-Düse Re 500), wandaufgelöst für Re 4.000–10.000, `pimpleFoam`, `kOmegaSSTLM`, kompressibel, Wärmeübergang.
