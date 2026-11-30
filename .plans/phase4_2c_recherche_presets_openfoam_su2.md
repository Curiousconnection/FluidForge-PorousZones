# Phase 4.2c — Recherche: Einstellungen für robuste und genaue Presets (OpenFOAM, SU2)

> **Stand 29.11.2026.** Auftrag: einen Schritt zurück, Literatur und Dokumentation lesen, Nützliches auswählen, Presets damit neu testen. Ergänzt [`phase4_openfoam_su2_presets_und_benchmarks.md`](phase4_openfoam_su2_presets_und_benchmarks.md) §10.
> **Kennzeichnung:** **[Q]** = in der Quelle gelesen · **[S]** = nur Suchtreffer/Zusammenfassung gelesen · **[M]** = selbst gemessen (Skripte `docs/report/scripts/vorstudie_wandbehandlung/`, Server `~/Documents/FluidForge_y1`).

## 1. Kurzfassung

1. **Zwei gute Bereiche für y⁺, dazwischen die Fehlerzone.** Wandfunktion ab y⁺ ≈ 20–30 oder sehr fein aufgelöst. Darin sind sich Literatur, Nutzernotiz und Messung einig.
2. **y⁺ ≈ 0,5–2 ist mit k-ω SST in OpenFOAM nicht genau.** Offizieller Plattenfall: −3,7 % (0,5), −5,8 % (1), −7,6 % (2). Erst y⁺ ≲ 0,1 liefert ~1 %.
3. **Wandfunktionen mit `binomial` + Spalding sind überraschend gut:** Platte −1,6 % (y⁺ 30), −2,4 % (50), −1,3 % (100); Rohr −1,4 bis −3,6 % (y⁺ 30).
4. **Wenige, dickere Layer sind auf verzweigter Geometrie robust** (94–98 %), viele dünne nicht (6–54 %).
5. **Folgerung:** Standard = Wandfunktion, y⁺ 30 (fein) / 50 (Optimierer). Sehr kleines y⁺ bleibt eine Option für glatte Körper, nicht der Standard. Das Mesh-Gate muss dafür **nicht** geändert werden.

## 2. Wandbehandlung und y⁺

| Aussage | Quelle |
| :--- | :--- |
| Wandaufgelöst y⁺ ≤ 1, Wachstum 1,2, 20 Punkte in der Grenzschicht; Wandfunktion 30 < y⁺ < 100, Wachstum 1,2, 15 Punkte | ITTC 7.5-03-02-03 (2024), Tab. 1 [Q] |
| y⁺ ≈ 1 führt zu extrem gestreckten Zellen, großen Netzen und numerischer Instabilität; Wandfunktionen verlieren bei Druckanstieg an Gültigkeit und sollten möglichst vermieden werden | ITTC, §3.2 [Q] |
| Unterschicht y⁺ ≲ 5, Puffer 5–30 („weder rein viskos noch log genau"), log 30–300; Empfehlung für automatische Behandlung: `omegaWallFunction blending binomial` | OpenFOAM-Doku „Wall functions" (v2606) [Q] |
| Standard im Code ist `binomial2` (= `binomial`, n = 2), die Doku sagt teils `stepwise` | OpenFOAM-Issues/Quelltext [S] |
| Fluent-SST: Widerstandsfehler gegen ein Referenznetz mit **y⁺ ~ 0,001**: 0,47 % bei y⁺ 0,1, **5,86 % bei y⁺ 22** (Standard „correlation"); „tabulated" 0,05 % / 0,02 % | Ansys Fluent Theory Guide, Tab. 4.3 [Q] |
| Wichtiger als ein bestimmtes y⁺ ist die Auflösung der ganzen Grenzschicht (≥ 10–20 Prismenlagen, ≥ 15 Punkte); Prismenschicht dicker als die Grenzschicht | Ansys Fluent Theory Guide 4.18 [S] |
| ω ist an der Wand singulär; die analytische Vorgabe soll auf Wilcox' Rat mit 7–10 Punkten unter y⁺ 2,5 arbeiten, oft wird sie nur in der ersten Zelle gesetzt | Hunsaker et al. (arXiv 1907.13045) [S]; Eça 2004: C_D-Unsicherheit bei k-ω eine Größenordnung höher als bei anderen Modellen [S] |
| Widerstandsfehler am größten bei erster Zelle in y⁺ 5–30; SST etwas empfindlicher als SA | Flow360-Wandmodellstudie [S] |
| Offizieller Fall `turbulentFlatPlate` untersucht y⁺ 0,05–100 ausdrücklich als Empfindlichkeit | OpenFOAM v2506 [Q] |

**Nutzernotiz (Anmerkungen.txt, 29.11.) im Vergleich:**

| Notiz | Befund |
| :--- | :--- |
| Zwei Bereiche, Puffer meiden | **bestätigt** (Literatur, [M]) |
| Ziel fein: y⁺ 0,5 | **nicht bestätigt** für SST in OpenFOAM: Platte −3,7 %, Rohr −3,5/−4,7 %. Für 1 % braucht es ≲ 0,1. Die „≈ 1"-Regel gilt als Standard, ist aber mit diesem Modell/Solver ungenau |
| Sonst > 30, etwa 50; schnelle Studien 50–150 | **bestätigt** mit Abstrichen: 30 ist etwas genauer als 50–120 (Rohr bei Re 10⁵ bis 10⁶: −1,4 … −3,6 % gegen −3 … −7 %) |
| y⁺ 4–10 schlecht | **bestätigt** (Platte +0,7 % bei 5, +3,5 % bei 10; Rohr +5,6/+3,0 % mit `binomial`) |
| Wachstum 1,1–1,2, Faktor-2-Falle, ganze Grenzschicht abdecken, 2. Ordnung | **bestätigt**; der Code rechnet die erste Zellhöhe bereits als 2·y_P |
| 25 % am Schnittpunkt y⁺ 11,5; Salim & Cheah 2009 | Aussage plausibel; das Original konnte ich nicht öffnen (Zertifikatsfehler), nur Sekundärquellen |

**Eigene Messungen dazu [M]** (Fehler zum Sollwert, OpenFOAM v2506, kOmegaSST, `nutUSpaldingWallFunction`):

| y⁺ | Platte (TMR, `turbulentFlatPlate`, Cf(0,97) gegen CFL3D-SST 0,00271) | Rohr Re 10⁵ (gegen Superpipe 0,01811) | Rohr Re 3·10⁵ | Rohr Re 10⁶ |
| ---: | ---: | ---: | ---: | ---: |
| 0,02–0,05 | −0,7 % | +1,2…+1,5 % (Grenzwert) | +0,3 % | −0,6 % |
| 0,1 | −1,1 % | −0,4 % (Wachstum 1,2) | – | −2,3 % |
| 0,3–0,5 | −3,7 % (0,5) | −2,9 / −4,7 % | – | – |
| 1 | −5,8 % | −7,6 % | – | – |
| 2 | −7,6 % | −9,1 % | – | – |
| 5 | +0,7 % | +5,6 % (`binomial`) | – | – |
| 10 | +3,5 % | +3,0 % (`binomial`) | – | – |
| 20 | – | +0,9 % | −0,6 % | −1,6 % |
| 30 | −1,6 % | −1,4 % | −2,7 % | −3,6 % |
| 40–60 | −2,4 % (50) | −2,5 / −3,5 % | −3,8 / −4,8 % | −4,6 / −5,6 % |
| 100–120 | −1,3 % | −4,2 % | −5,6 % | −6,5 % |

Der SST-Modellgrenzwert (y⁺ → 0) liegt im Rohr bei +1,5 % (Re 10⁵), +0,3 % (3·10⁵), −0,6 % (10⁶) zu den Messwerten. Bei 30 ist ein Teil der Nähe zu 10⁵ also Fehlerausgleich, der mit Re wächst.
Andere Kombinationen im Rohr, Re 10⁵ (y⁺ 20–80): `tanh` −6…−7 %, `nutUBlended` −5…−7 %, `nutk` −5…−13 %; `SpalartAllmaras` mit Spalding +12…+15 %, mit `nutUBlended` +6…+8 %, aufgelöst (≲ 0,3) +2…+3 %; `kEpsilon` nur ab y⁺ 20 brauchbar (+3…+6 %), `realizableKE` −2…−4 % (Spalding, y⁺ 20–30), −9…−11 % (`nutk`). **SST + Spalding + `binomial` ist die beste getestete Kombination.**
2D-SUBOFF: alt (Standard-Überblendung) 0,00315–0,0032 (y⁺ 35–20), `tanh` 0,00300; Versuch 0,00315, SST-Grenzwert ≈ 0,0031.

## 3. Korrektur eigener Fehler

- **`blending tanh` (`faa8819`) war falsch** und ist zurückgenommen (`d7c10b0`, `binomial` ausdrücklich gesetzt). Die Begründung stützte sich auf einen „Wandgrenzwert" (λ = 0,01745; C_T = 0,00300), der bei y⁺ 0,5 gewonnen und selbst nicht y⁺-konvergent war.
- **SST-Grenzwert SUBOFF 0,00303 → ≈ 0,0031:** 2D-OpenFOAM 0,003100 / 0,003129 und SU2 0,003099 / 0,003122 (y⁺ 0,1 / 0,02), feines SU2-Netz 0,003110 (y⁺ ~0,1). Versuch 0,00315.

## 4. Vernetzung (snappyHexMesh, cfMesh)

| Aussage | Quelle |
| :--- | :--- |
| Layer fallen wegen der Qualitätsgrenzen aus; ein `relaxed`-Block und `nRelaxedIter` sind dafür vorgesehen | OpenFOAM-Doku „Layer addition" [Q] |
| `displacementMotionSolver` als alternativer Layer-Löser für grobe Netze | OpenFOAM-Doku [Q] |
| `featureAngle` groß, `nSmoothSurfaceNormals` 3–10 besser; `minThickness` sehr klein schlechter; `nSmoothThickness` klein | B. Malin (Blog) [Q], eine Geometrie |
| snappyHexMesh hat schwache Layer; cfMesh oft robuster, aber schlechtere Qualität/Größensprünge; Hybrid (dicke Layer, dann `refineWallLayer`) möglich | Foren/Blogs [S] |
| Streckung, Determinante usw. sind in `checkMesh` pauschale Schwellen; y⁺ ≈ 1 erzeugt sie zwangsläufig | ITTC [Q]; eigene Beobachtung [M] |

**Eigener Vernetzungstest [M]** (Anteil der gebauten Layer-Zellen; Kühlring 2 Varianten, Box 1:6, Platte 1:16, Rohrbogen):

| Erste Zelle : Oberflächenzelle | Kühlring | Box 1:6 | Platte 1:16 | Bogen |
| :--- | :---: | :---: | :---: | :---: |
| 1:4, 3 Layer | 98 % | 97 % | 97 % | 99 % |
| 1:10, 6 Layer | 95 % | 93 % | 93 % | – |
| 1:30, 11 Layer | 90–91 % | 87 % | 84 % | – |
| 1:500, 32 Layer (streng / gelockert) | 7–9 / 49–54 % | 12 / 41 % | 13 / 27 % | 1 / 93 % |

Die „Literatur"-Einstellungen (`lit`) brachten nur +0,2…+0,5 Punkte, `displacementMotionSolver` bis zu +1,3 Punkte, aber teils verletzte Prüfungen. cfMesh lieferte auf allen vier verzweigten Fällen `checkMesh`-saubere Netze (Nicht-Orthogonalität 67–78°, über unserem Gate von 65°).
→ **Entscheidend ist die Dicke der ersten Layer**, nicht das Feintuning. Umgesetzt: bei Layer-Deckung unter dem Gate vernetzt der Mesher automatisch neu mit ≥ 1:10, dann ≥ 1:4 der Oberflächenzelle (Gate unverändert).

## 5. Diskretisierung, Lösung, Anströmung

| Thema | Literatur | Unser Stand / Folgerung |
| :--- | :--- | :--- |
| Schemata | 2. Ordnung, auch Turbulenz sinnvoll; Plattenfall nutzt `linearUpwind grad(U)`, `limitedLinear 1` für Turbulenz | `linearUpwind(V)` + `linearUpwind` mit `cellLimited` ist vorhanden, unverändert |
| SIMPLEC | `consistent yes`, U-Relaxation 0,7–0,9 | vorhanden, unverändert |
| Konvergenz | ITTC: Residuen ≥ 3 Größenordnungen, zusätzlich Integralwerte beobachten | Plateau-/Drift-Gate ist strenger, unverändert |
| Freistrom | TMR: Tu/ν_t im sinnvollen Bereich ändert Cf < 0,1 % | Tu 0,2 %, ν_t/ν 1 (`8c81534`) passt; wichtig war nur, nicht die Kanalformel zu nehmen |
| SUBOFF in OpenFOAM-Umgebung | BARAM: realizable k-ε, zweilagig, 0,46 Mio. Zellen, 4 Layer, 0–1,3 % | zeigt, dass einfache Wandfunktionsnetze reichen; kein Modellwechsel nötig |
| Rohr als OpenFOAM-Fall | SimScale: k-ω SST mit Wandfunktion (y⁺ 32) und voll aufgelöst (y⁺ 0,017!), beide „gut" | gleiches Bild wie [M] |
| SU2-SST | V&V-Plattenfall stimmt mit CFL3D/FUN3D überein; Limiter/MUSCL dort nicht dokumentiert | `VAN_ALBADA_EDGE` (2D-Beleg) und `VolumeGrowthRate` bleiben; Wandauflösung bei SST ebenfalls y⁺-abhängig (2D: 0,00303 → 0,00312) |

## 6. Referenzen für die Benchmarks

- **Rohr:** Superpipe-Messung McKeon et al. 2004 (Tab. 1 in Joseph & Yang [Q]: Re 9,846·10⁴ → 0,01815; 3,085·10⁵ → 0,01461; 1,024·10⁶ → 0,01183), Formel 1/√λ = 1,930·log₁₀(Re√λ) − 0,537 [Q, sekundär]. Streuung Formel/Messung ≤ 1,25 %.
- **SUBOFF:** C_T = 0,00315 (Liu & Huang 1998, Tab. 14).
- **Platte:** CFL3D-SST Cf(0,97) ≈ 0,00271 (TMR; auf dem 273×193-Gitter 0,002683 [Q]). Nur zur Absicherung der y⁺-Aussage, kein neuer Benchmark.
- **Rohrbogen:** zwei Korrelationen liegen ~20 % auseinander (Reibungsanteil im Bogen) → ungeeignet, bleibt als Beispielprojekt.

## 7. Entscheidungen und Änderungen

| # | Änderung | Commit | Status |
| :--- | :--- | :--- | :--- |
| E1 | `omegaWallFunction blending binomial` statt `tanh` | `d7c10b0` | umgesetzt |
| E2 | y⁺ 30 (fein), 50 (Fast/Standard) für OpenFOAM-Presets | `017d1de` | Pipeline bestanden (§8) |
| E3 | Wiederholung mit dickeren Layern bei zu geringer Deckung (Gate unverändert) | `c87bbf9` | umgesetzt, Unit-Test; im Pipeline-Lauf bisher nicht ausgelöst |
| E4 | Oberfläche bei `Internal3D:VerificationFine` voll auf 32 Zellen/D_h (bisher praktisch 16: ca. 0,4 % zu kleiner Querschnitt ≈ 1 % in λ) | `017d1de` | Pipeline bestanden (§8) |
| E5 | Volumenstrom = U × Nennfläche des Ports | `8f9e841` | umgesetzt |
| E6 | neuer B2: gerades Rohr (`BenchmarkPipeFriction`) | `296d12a` | Pipeline bestanden (§8) |
| E7 | Mesh-Gate (Streckung) bleibt unverändert | – | Vorschlag; Nutzerentscheid offen, mit y⁺ 30 aber nicht mehr nötig |

**Verworfen (mit Grund):** y⁺ 0,5 als Ziel (zu ungenau, reißt die Streckungsgrenze), y⁺ 0,1 als Standard (auf verzweigter Geometrie nicht vernetzbar), SA und k-ε (im Rohr schlechter), cfMesh (Gate Nicht-Orthogonalität, Größensprünge).

## 8. Ergebnisse der neuen Presets

Pipeline-Läufe (BIC_10 `~/Documents/FluidForge_f1`, Preset `VerificationFine` unverändert, je 18 Kerne):

| Lauf | Zellen | Layer | y⁺ (Median) | Ergebnis | zur Literatur |
| :--- | ---: | :---: | ---: | :--- | :---: |
| Rohr 40 D / 60 D | 0,84 / 1,25 Mio. | 100 % | 29 | ζ 0,7449 / 1,1125 → **λ = 0,01838** (Superpipe 0,0181) | **+1,5 %** |
| B3a SUBOFF, OpenFOAM | 1,39 Mio. | 100 % (11 Layer) | 31 | **C_T = 0,003190**, 361 It., konvergiert | **+1,3 %** zu 0,00315, +2,2 % zum SST-Grenzwert 0,00312 |
| B3b SUBOFF, SU2 (Lauf C, y⁺ 1) | 5,47 Mio. | – | 1,04 | **C_T = 0,003102**, konvergiert, Gate bestanden | −1,5 % |
| B3b SUBOFF, SU2 (Lauf E3, y⁺ 0,2; nur Zusatzinfo) | 6,13 Mio. | 50 | 0,21 | C_T = 0,003175, 4.002 It., konvergiert | +0,8 % (+2,3 % zu Lauf C) |

**Netzstreuung (29.11., BIC_10 `FluidForge_s1`, Netzfaktor × 0,95 / 1,00 / 1,05, Daten `docs/report/data/im_bericht_verwendet/netzstreuung_rohr_und_suboff`):** Rohr λ 0,01844 / 0,01838 / 0,01870 = +1,9 / +1,5 / **+3,3 %**; SUBOFF OpenFOAM C_T 0,003188 / 0,003190 / 0,003199 = +1,2 / +1,3 / +1,6 %. λ ist eine Differenz zweier Läufe (60 D − 40 D) und verstärkt Netzrauschen; zwei der vier neuen Rohrnetze (40 D × 0,95, 60 D × 1,05) hatten erhöhte Schiefe (2,5 / 2,9 statt 0,36) und y⁺-Spitzen um 73. **Die 3 % hält das Rohr also nicht auf jedem Netz.**

**Einschränkungen, ehrlich:** (1) Das Rohr liegt in 1D bei y⁺ 30 −1,4 %, in 3D +1,5 %. Die rund 3 Punkte Unterschied kommen vermutlich aus der eckigen Rohrkontur (nur Vermutung, nicht getrennt); das Ergebnis enthält also Fehlerausgleich. (2) Der Fehler der Wandfunktion wächst mit Re (−3,6 % bei 10⁶). (3) Das 3D-Rohr mit y⁺ ≈ 0,04 liegt bei +0,3 % (λ = 0,01816, Re 10⁵), SUBOFF-3D mit y⁺ 0,1 bei +0,1 % (C_T 0,003152); das gilt nur für glatte Körper und bräuchte die Gate-Änderung. (4) Auf verzweigten Geometrien wurde nur die Vernetzung, nicht die Strömungsgenauigkeit geprüft. (5) B3b Lauf E3 (y⁺ 0,2) liegt 2,3 % über Lauf C, aber auch 1,7–2,5 % über den 2D-SU2-Werten (y⁺ 0,02–0,1); Schichtdicke und Layerzahl änderten sich mit, Ursache ungeklärt (Details `phase4_8` A0).

**Zwischenfehler:** Beim ersten B3a-Lauf mit y⁺ 30 plante der Code 16 statt 11 Layer (Deckung 88 %, Warnung). Behoben: ab `TargetYPlus ≥ 15` gilt die Planung für Wandfunktionen (wenige, dicke Layer); danach 100 %.

**Offiziellen Plattenfall auch mit `tanh`:** y⁺ 30/50/100: −6,1 / −5,5 / −3,0 % (Standard/`binomial`: −1,6 / −2,4 / −1,3 %).
