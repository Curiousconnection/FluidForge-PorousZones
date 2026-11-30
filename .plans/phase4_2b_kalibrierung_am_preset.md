# Phase 4.2b — Kalibrierung neu ausrichten (umgesetzt)

> **Stand 29.11.2026:** C0–C7 umgesetzt (`0b30170`, `610c4e0`, `b08e0bd`), an zwei Fällen auf BIC_10 erprobt (§7). Presets siehe §10.11 in [`phase4_openfoam_su2_presets_und_benchmarks.md`](phase4_openfoam_su2_presets_und_benchmarks.md), Recherche in [`phase4_2c_recherche_presets_openfoam_su2.md`](phase4_2c_recherche_presets_openfoam_su2.md).

## 1. Ziel (Nutzer, 29.11.2026)

Die Kalibrierung soll für lange Optimierungen **Rechenzeit sparen**. Die Werte müssen nicht absolut genau sein, sondern **unter den Varianten vergleichbar** und **physikalisch plausibel**. Die feinste Stufe entspricht dem Preset `VerificationFine`, von dort wird der Kalibrierer gröber.

Daraus folgt: entscheidend ist nicht „Abweichung zur Referenz ≤ Toleranz", sondern **„das grobe Netz trifft dieselbe Auswahl wie das feine"**. Ein konstanter Fehler von einigen Prozent stört die Rangfolge nicht, ein von Variante zu Variante wechselnder Fehler schon.

## 2. Ist-Stand und Befunde (Code gelesen)

| # | Befund | Folge |
| :--- | :--- | :--- |
| B1 | `ExecuteCalibration` lud für OpenFOAM `su2.json` nach; damit galt die SU2-y⁺-Grenze **4,5** statt 150 (TargetYPlus 50 × 3) | jede OpenFOAM-Stufe mit Wandfunktion wurde verworfen → **behoben** (C0) |
| B2 | Konvergenzflag nur aus `Su2_Converged`; `OpenFoam_Converged` unberücksichtigt (wirksam nur bei `TreatUnconvergedAsFailed = false`) | **behoben** (C0) |
| B3 | Leiter fest 2,00 … 0,50, Referenz 0,50 relativ zum **gewählten** Preset. SU2 External3D: 0,5 ist feiner als `VerificationFine` (0,8) | teure Referenz, die nicht dem geprüften Preset entspricht |
| B4 | Alle Stufen rechnen mit der Numerik des gewählten Presets; SU2-Stufen (Tag `Cal*`) zusätzlich mit dem strengen `ControlRuns`-Profil (bis 20.000 It.) | die Kalibrierung prüft **nicht** das, was die Optimierung später rechnet |
| B5 | Nur eine Geometrie (Basisvariante), Entscheidung über absolute Abweichung | Rangfolge der Varianten wird nie geprüft |
| B6 | y⁺ wird nur nach oben begrenzt, nicht auf die Fehlerzone (OpenFOAM: etwa 0,5–15) geprüft; der automatische Rückfall auf dickere Layer kann je Stufe/Variante verschiedenes y⁺ ergeben | Stufen oder Varianten in verschiedenen Wandregimen wären nicht vergleichbar |
| B7 | `ChampionVerification` verfeinert nur um ÷√2 | die Endkontrolle nutzt nicht das geprüfte feinste Preset |

## 3. Neuer Entwurf

**Referenz** = `<Domain>:VerificationFine` vollständig (Netzfaktor, Numerik, Wandbehandlung), dieselbe Geometrie und Randbedingungen.
**Kandidaten** = das tatsächliche Optimierungs-Preset (`StandardRans`/`FastConcept`) mit gröber werdenden Netzfaktoren (1, √2, 2, …), **ohne** `ControlRuns`-Verschärfung.
**Sonden:** Basisvariante plus zwei weitere Varianten aus den Parametergrenzen (z. B. 25 %/75 %-Punkte, deterministisch), damit Unterschiede zwischen Varianten messbar sind.

Ein Kandidat ist zulässig, wenn **alle** Punkte gelten:
1. **Konvergiert**, Mesh-Gates bestanden (unverändert).
2. **Gleiches Wandregime** in allen Sonden: OpenFOAM-y⁺ (Median) zwischen 20 und 150 und `EffectiveTargetYPlus` innerhalb ±30 % zueinander; keine Zelle im Bereich 0,5–15. SU2 bleibt y⁺ ≤ Grenze wie bisher.
3. **Rangfolge:** Für jedes Sondenpaar stimmt das Vorzeichen des Unterschieds mit der Referenz überein, sofern |Δ_Ref| größer ist als die gemessene Unsicherheit; und |Δ_grob − Δ_Ref| ≤ 25 % · max |Δ_Ref| (Wert einstellbar).
4. **Plausibilität:** Absolutwert der Basisvariante ≤ 10 % von der Referenz entfernt (Wert einstellbar). Ein konstanter Versatz ist erlaubt.

**Auswahl:** der **billigste** (gemessene Laufzeit) zulässige Kandidat; bei keinem zulässigen Kandidaten der feinste mit deutlicher Warnung. Die Meldung nennt den geschätzten Zeitgewinn gegenüber der Referenz.
**Endkontrolle:** Die besten N Varianten der Optimierung werden einmal mit `VerificationFine` nachgerechnet (ersetzt ÷√2).

## 4. Arbeitsschritte

| Schritt | Inhalt | Aufwand |
| :--- | :--- | :--- |
| **C0** (erledigt) | B1, B2 behoben, 4 neue Testfälle (`AdaptiveCalibrationTests`) | – |
| **C1** | Referenz aus `VerificationFine`: Preset-Overlay für den Referenzlauf, Leiter relativ zum gewählten Preset; `ControlRuns` nur noch für die Referenz | mittel |
| **C2** | Sondenvarianten (3) aus den Parametergrenzen; Referenz und Kandidaten je Sonde | mittel |
| **C3** | Entscheider: Regeln 1–4, Auswahl nach Laufzeit; alter Toleranzpfad bleibt als Schalter `Criterion: "Absolute"` für Rückwärtskompatibilität | mittel |
| **C4** | Regimeprüfung OpenFOAM (untere y⁺-Grenze, `EffectiveTargetYPlus` je Stufe und Variante) | klein |
| **C5** | Cache: Referenzergebnis gleicher Geometrie/Fingerprint wird wiederverwendet (teure SU2-3D-Fälle) | klein |
| **C6** | `ChampionVerification` mit `VerificationFine` statt ÷√2 | klein |
| **C7** | Berichte/CSV, Fingerprint hochzählen (`MesherSchemeVersion`), Doku, Tests; Validierung auf zwei Fällen: Rohr (`BenchmarkPipeFriction`, Minuten) und ein optimierbares Projekt (PlateSpreader/PipeBend90) | mittel |

## 5. Kosten und Risiken

- Referenz dreimal statt einmal: bei OpenFOAM Minuten bis Stunden (Rohr ≈ 6–9 min, SUBOFF ≈ 15 min je Lauf), bei SU2-3D mehrere Stunden je Lauf. Deshalb Cache (C5) und für SU2-3D eine Einstellung „nur Basisvariante" (Regel 3 entfällt dann, wird im Bericht ausgewiesen).
- Regel 3 hat bei sehr kleinen Unterschieden wenig Aussagekraft (Rauschen); Grenze ist die gemessene Unsicherheit je Metrik.
- Die Schwellen (25 %, 10 %, y⁺ 20–150) sind begründete Startwerte, nicht kalibriert; in C7 an zwei Projekten prüfen.

## 6. Entscheidungen (Nutzer, 29.11.2026)

1. Kriterium „Rangfolge + Plausibilität", Grenzen frei einstellbar: `MeshCalibration.MaxAbsoluteDeviation` (0,10) und `MaxRankingDeviation` (0,25). Altes Verfahren: `Criterion: "Absolute"`.
2. Sonden umschaltbar: `Probes: "ThreeVariants"` (Standard) oder `"BaseOnly"`.
3. Endkontrolle: die besten drei (`ChampionVerification.TopN = 3`) mit `VerificationFine` (`Reference: "Auto"`).

## 7. Erprobung (BIC_10 `~/Documents/FluidForge_c1`, Daten `docs/report/data/vorstudien_nicht_im_bericht/netzkalibrierung_erprobung/`)

| Fall | Referenz | Streuung der Referenz | Ergebnis |
| :--- | :--- | :--- | :--- |
| PipeBend90 (4 Parameter, 3 Entwürfe) | 75 s je Variante | ±0,8 / 1,5 / 1,6 % | Faktor 1,0 knapp verworfen (29,6 % > 25 %), 0,71 durch Vernetzungsfehler, **0,50 angenommen**: 1,5 % absolut, 1,9 % Rangfolge, **5,3× schneller**; Endkontrolle: Rangfolge der drei besten stabil (1,5–2,3 %) |
| BenchmarkPipeFriction (20 D) | 82 s je Variante | ±0,1 % | **Faktor 1,0 angenommen**: 3,4 % absolut, 8,5 % Rangfolge, **12,9× schneller**; 1,41 als Scheinvergröberung erkannt |

**In der Erprobung gefunden und behoben:** (1) `d27e556` Wiederverwendeter Fallordner lieferte still alte Ergebnisse (OpenFOAM legt `surfaceFieldValue_0.dat` daneben). In vorhandenen Fallordnern alter Pipeline-Läufe keine Spur davon. (2) `fec304c` Vernetzung knapp über dem Qualitäts-Gate: zweiter Versuch mit 3 % anderem Faktor (Gate unverändert; nur Unit-Test). (3) Referenz streut selbst: `VerificationFine`, Bogen-Sonde 1: 423 / 410 / 366 Pa bei Faktor 0,95 / 1,00 / 1,05 (erste Messreihe), in der Kalibrierung ±1,5 %. Die Streuung selbst schwankt also. (4) y⁺-Klassengrenzen nur noch mit Faktor-2-Abstand (13,4 gegen 17,1 war kein Regimewechsel). (5) Scheinvergröberung: bei Innenströmung begrenzt „mindestens 5 Hintergrundzellen je D_h" das Vergröbern.

**Grenzen:** Schwellen 10 %/25 % an zwei Fällen geprüft, nicht allgemein kalibriert. SU2-Kalibrierung nicht real erprobt (nur Tests). Die Laufzeitprognose rechnet die Endkontrolle noch mit √2-Schritten. Für abgelöste Strömungen kann auch das feinste Preset mehrere Prozent streuen; dort ist die Rangfolge nur so gut wie die Referenz.
