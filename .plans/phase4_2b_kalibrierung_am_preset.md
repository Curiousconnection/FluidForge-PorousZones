# Phase 4.2b — Kalibrierungsmodus am `VerificationFine`-Preset ausrichten (Plan, noch nicht umgesetzt)

> **Status (29.11.2026):** nur Analyse. **Erst umsetzen, wenn die `*:VerificationFine`-Presets stehen** (B2/B3 in [`phase4_openfoam_su2_presets_und_benchmarks.md`](phase4_openfoam_su2_presets_und_benchmarks.md) §10.9 ff.).
> **Ziel (Nutzer):** Die feinste Kalibrierungsstufe entspricht exakt dem höchstaufgelösten Preset; von dort wird der Kalibrierer immer gröber und sucht die gröbste Stufe, die noch innerhalb der Toleranz liegt.

## 1. Ist-Stand (Code gelesen: `MeshCalibration.cs`, `CalibrationEvaluator.cs`)

1. Die Leiter ist fest codiert: Stufe 1 = Faktor 2,00 (grob), Stufe 5 = 0,50 (Referenz), Zwischenstufen, danach adaptiv feiner ÷√2 (0,35 … 0,13).
2. Der Entscheider sucht bereits „von fein nach grob" die gröbste zusammenhängende Stufe, deren **gesamter feinerer Anteil** die Toleranz gegenüber der Referenz (feinste gültige Stufe) hält. Diese Logik passt schon zum Ziel und bleibt unverändert.
3. Was fehlt: (a) die Referenzstufe ist nicht der Faktor von `VerificationFine` (External2D 0,5 / External3D 0,8 / Internal3D 1,0); (b) alle Stufen rechnen mit der **Numerik und Wandbehandlung des gewählten Presets** (z. B. StandardRans: Turbulenz 1. Ordnung, y⁺ 1,5, weniger Iterationen), nicht mit der des feinsten Presets — der Vergleich „grob gegen fein" mischt daher Netz- und Schemafehler; (c) nur der Netzfaktor variiert, die Prismen-/Layerparameter skalieren nicht mit.

## 2. Umbau (klein, additiv)

| Schritt | Inhalt | Ort | Aufwand |
| :--- | :--- | :--- | :--- |
| K1 | Referenzfaktor `f_ref` aus `SimulationPresets` (`<Domain>:VerificationFine`, `MeshRefinementFactor`) statt Konstante 0,50; Leiter = `f_ref · {1; √2; 2; 2√2; 4}` (feinste zuerst) | `MeshCalibration.Run`, `RunIntermediateStages`, `EstimateCells` | klein |
| K2 | Referenzstufe rechnet mit den **vollen** Preset-Solver-/Meshereinstellungen von `VerificationFine`; die gröberen Stufen mit denselben Solver-Einstellungen, damit nur das Netz variiert | `CalibrationCommand`, Overlay des Presets für den Kalibrier-Kontext | mittel |
| K3 | `RefineAdaptively` (feiner als Referenz) entfällt als Standardweg: wer feiner als das Preset braucht, hat ein Preset-Problem (Meldung statt stiller Verfeinerung); Schalter zum Beibehalten | `RefineAdaptively` | klein |
| K4 | Gewählte Stufe in `calibration.json` mit Differenz **zum Preset** und eindeutigem Vermerk „Referenz = VerificationFine" | `MeshCalibrationReporter` | klein |
| K5 | Fingerprint (`MesherSchemeVersion`) hochzählen, alte `latest_calibration.json` als veraltet melden; Tests (`AdaptiveCalibrationTests`, `CalibrationAndVerificationTests`) anpassen; Doku `docs/` | Tests/Doku | klein |
| K6 | Validierung: einen Benchmark (B2, Sekunden–Minuten) mit Leiter durchrechnen; feinste Stufe muss bit-gleich zum Preset-Lauf sein | Server | klein |

## 3. Offene Entscheidungen (Nutzer)

- Soll die Kalibrierung bei External3D das feinste Preset (Stunden) jedes Mal voll rechnen, oder gilt ein vorhandenes `VerificationFine`-Ergebnis gleicher Geometrie als Referenz (Cache über Fingerprint)?
- Maximalabstand der Leiter (4× zu grob) ist für SUBOFF-artige Fälle vermutlich sinnlos, Grenze je Domäne?
