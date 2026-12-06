# Fork-Anpassungen gegenüber FluidForge

Diese Datei listet alles, was dieser Fork gegenüber dem Original verändert, jeweils mit Absicht, Umfang, Benutzung und Grenzen. Jede weitere Anpassung bekommt hier einen eigenen Abschnitt.

| | |
|---|---|
| **Original (Upstream)** | [github.com/Lionheart005/FluidForge](https://github.com/Lionheart005/FluidForge), Basis: `main` @ `b3925d8` „ReviewReady“ (04.12.2026). Ursprünglich auf `0cb6b8c` aufgebaut. Upstream hat danach seine Historie neu geschrieben, die Fork-Commits wurden am 06.12.2026 auf den neuen Stand umgesetzt (einziger Konflikt: neue Signatur von `PopulateMetrics`). |
| **Fork** | [github.com/Curiousconnection/FluidForge-PorousZones](https://github.com/Curiousconnection/FluidForge-PorousZones) |
| **Fork-Branch** | `feature/porous-zones` |
| **Unterschiede anzeigen** | `git diff main...feature/porous-zones` bzw. `git log main..feature/porous-zones` |

## Übersicht

| Nr. | Anpassung | Art | Stand |
|---|---|---|---|
| 1 | [Poröse Zonen (Darcy-Forchheimer) für OpenFOAM](#1-poröse-zonen-darcy-forchheimer-für-openfoam) | Framework-Erweiterung, abwärtskompatibel | Unit-Tests grün, mit OpenFOAM v2506 getestet (06.12.2026) |
| 2 | [Projekt `WtAdapter`](#2-projekt-wtadapter) (Übergangsstück Fenster → Wärmetauscher) | projektspezifisch, eigener Ordner | Endgeometrie: Platz 1 mit Zapfen (1 mm Wand) und 2 Leitblechen, in beiden Strömungsrichtungen geprüft (06.12.2026) |

---

## 1. Poröse Zonen (Darcy-Forchheimer) für OpenFOAM

### Absicht

Anlass ist ein Übergangsstück zwischen einem Fensterauslass (60 × 60 mm) und einem keramischen Wabenwärmetauscher (Ø 145 mm, 80 mm lang) eines Pendellüfters. Optimiert wird, wie gleichmäßig der Wärmetauscher durchströmt wird. Diese Verteilung hängt stark vom Widerstand der Waben ab: Der Wabenwiderstand gleicht die Strömung aus, und weil die Kanäle gerade sind, gibt es darin keine Querströmung. Ohne diesen Widerstand übertreibt die CFD die Ungleichverteilung deutlich.

Die etwa 1.560 Wabenkanäle (3 mm Schlüsselweite, 0,5 mm Wand) einzeln zu vernetzen, würde zig Millionen Zellen und Stunden pro Variante kosten. Stattdessen ersetzt eine **poröse Zone** den Wabenkörper:
- längs der Achse den gemessenen bzw. berechneten Wabenwiderstand,
- quer dazu einen sehr hohen Widerstand, der wie echte Waben die Querströmung sperrt.

Die Erweiterung ist allgemein gehalten und taugt auch für Filter, Siebe, Gleichrichter oder Katalysatorträger.

**Warum eine Code-Änderung nötig ist:** `CustomTemplateDirectory` und `CustomDictionaryOverrides` können nur Dateien ersetzen, die FluidForge selbst schreibt. Eine poröse Zone braucht aber eine neue Datei (`constant/fvOptions`), eine `cellZone` im Netz und dafür einen zusätzlichen Schritt (`topoSet`) nach dem Vernetzen.

### Umfang

Neue Dateien:

| Datei | Inhalt |
|---|---|
| `src/FluidForge/Solvers/OpenFoam/PorousZoneOptions.cs` | Einstellungen einer Zone (JSON-Schlüssel) |
| `src/FluidForge/Solvers/OpenFoam/OpenFoamPorousZones.cs` | Prüfung, Erzeugung von `topoSetDict`/`fvOptions`, `topoSet`-Aufruf, Auswertung |
| `tests/FluidForge.Tests/PorousZoneTests.cs` | 22 Testfälle (Konfiguration, erzeugte Dateien, Ablauf im Mesher) |
| `README_FORK.md` | diese Datei |

Geänderte Dateien. Jede Stelle im Code ist mit dem Kommentar `Fork extension` markiert:

| Datei | Änderung |
|---|---|
| `src/FluidForge/Solvers/OpenFoam/OpenFoamOptions.cs` | neue Eigenschaft `PorousZones`, tiefe Kopie in `Clone()` |
| `src/FluidForge/Solvers/OpenFoam/OpenFoamCaseGenerator.cs` | ein Aufruf am Ende von `Generate` (`WriteCaseFiles`), `AppendFoamHeader`/`AppendFoamFooter` von `private` auf `internal` |
| `src/FluidForge/Solvers/OpenFoam/OpenFoamSnappyMesher.cs` | Prüfung der Zonen im Konstruktor, `topoSet` nach bestandener Netzprüfung, `FirstErrorLine` von `private` auf `internal` |
| `schemas/openfoam.schema.json` | neu erzeugt mit `--export-schemas` |
| `docs/config-reference.md` | Tabellenzeile `PorousZones` und Abschnitt 6.1 (englisch, wie die übrige Doku) |
| `tests/FluidForge.Tests/HandbookCoverageTests.cs` | Doku-Prüfung deckt auch `PorousZoneOptions` ab |

Nicht verändert wurden die Presets, der Solver-Aufruf (`simpleFoam` liest `fvOptions` von selbst), die Auswertung und alle anderen Projekte. **Ohne `PorousZones` verhält sich FluidForge exakt wie das Original:** kein `topoSet`, keine zusätzlichen Dateien.

### Ablauf in der Pipeline

1. **Start:** Der Konstruktor von `OpenFoamSnappyMesher` prüft alle Zonen. Ein Fehler bricht sofort mit `[CONFIG]` ab und nennt die Einstellung, z. B. `PorousZones[0].RadiusMm`.
2. **Case erzeugen:** `system/topoSetDict` sammelt per `cylinderToCell` alle Zellen, deren Mittelpunkt im Zylinder liegt, in die `cellZone` `<Name>`. `constant/fvOptions` erhält dafür eine `explicitPorositySource` vom Typ `DarcyForchheimer`, deren lokale Achse `e1` die Zylinderachse ist. Ohne Zonen werden alte Exemplare beider Dateien gelöscht.
3. **Nach dem Vernetzen:** Sobald das Netz die Qualitätsprüfung bestanden hat, läuft `topoSet` seriell auf dem fertigen Netz. Die Zellzahl je Zone landet als Kennzahl `PorousZoneCells_<Name>` in den Ergebnissen. Hat eine Zone 0 Zellen, scheitert die Variante, denn dann liegt die Zone außerhalb des Strömungsgebiets.
4. **Rechnen:** `decomposePar` übernimmt die `cellZone`, und `simpleFoam` wendet `fvOptions` an.

### Benutzung

In `src/projects/<Name>/solvers/openfoam.json`. Koordinaten sind mm im unskalierten Koordinatensystem der erzeugten Geometrie:

```jsonc
"PorousZones": [
  {
    "Name": "regenerator",       // wird cellZone und fvOptions-Eintrag
    "Point1Mm": [0, 0, 0],       // Mitte der einen Stirnfläche
    "Point2Mm": [0, 0, 80],      // Mitte der anderen Stirnfläche
    "RadiusMm": 72.5,
    "DarcyAxial": 5.7e6          // 1/m², quer automatisch 1000-fach
  }
]
```

Weitere Schlüssel: `DarcyTransverse`, `ForchheimerAxial`, `ForchheimerTransverse` und `Shape` (nur `"Cylinder"`). Alle Schlüssel sind in `docs/config-reference.md`, Abschnitt 6.1, beschrieben. Ein Projekt kann Zonen alternativ im Code setzen, indem es `ConfigureOpenFoamOptions` in seiner `…Project`-Klasse überschreibt, z. B. um `DarcyAxial` direkt aus den Wabendaten zu berechnen.

**Physik:** Quellterm $S = -(\mu d + \tfrac{1}{2}\rho |U| f)\,U$ mit der Leerrohrgeschwindigkeit $U$. Der Darcy-Anteil ergibt $\Delta p / L = \mu\, d\, U$.

**Wabenkörper abschätzen:** Laminare Strömung in geraden Kanälen ergibt $d = (f\,Re) / (2\,\varepsilon\,D_h^2)$. Dabei ist $f\,Re$ die Reibungskonstante nach Darcy (Sechseck ≈ 60,2, Kreis 64, Quadrat 56,9) und $\varepsilon$ der offene Flächenanteil. Für kurze Kanäle kommen wegen der Einlaufstrecke etwa 20 bis 30 % hinzu.

Werte für den Wärmetauscher des Pendellüfters:

| Größe | Wert |
|---|---|
| Schlüsselweite, Wand, Teilung | 3,0 mm, 0,5 mm, 3,5 mm |
| $\varepsilon$ | $(3{,}0/3{,}5)^2 \approx 0{,}735$ |
| $D_h$ | 3 mm |
| $d$ | ≈ 4,55·10⁶ 1/m², mit +25 % ≈ **5,7·10⁶ 1/m²** |
| erwarteter Δp über 80 mm | ≈ 4 / 9 / 14 Pa bei 30 / 60 / 90 m³/h |

Die Querrichtung bekommt den 1000-fachen Wert. Das entspricht der Konvention `-1000` in den OpenFOAM-Tutorials.

Erzeugte Dateien für dieses Beispiel (gekürzt):

```
// system/topoSetDict
{ name regeneratorCells; type cellSet; action new; source cylinderToCell;
  point1 (0 0 0); point2 (0 0 0.08); radius 0.0725; }
{ name regenerator; type cellZoneSet; action new; source setToCellZone; set regeneratorCells; }

// constant/fvOptions
regenerator
{
    type explicitPorositySource;
    explicitPorositySourceCoeffs
    {
        selectionMode cellZone;  cellZone regenerator;
        type DarcyForchheimer;
        d (5700000 5.7E+09 5.7E+09);  f (0 0 0);
        coordinateSystem { origin (0 0 0); e1 (0 0 1); e2 (1 0 0); }
    }
}
```

### Grenzen und offene Punkte

- **Mit OpenFOAM v2506 getestet (06.12.2026, Projekt `WtAdapter`, Preset `FastConcept`, grobes Netz mit ~11.000 Zellen):**
  - `topoSet` nimmt `point1`/`point2` an, die Zone hatte 5.562 Zellen.
  - `simpleFoam` konvergierte in 500 Iterationen, Massenbilanzfehler 0 %.
  - Gesamtdruckverlust 14,7 Pa bei 60 m³/h. Allein der Wabenkörper kostet bei gleichmäßiger Durchströmung rechnerisch 8,3 Pa (μ·d·U·L), ohne aktive Zone wären es nur etwa 6 Pa gewesen. Die Zone wirkt also.
  - Noch offen: Konvergenz und Netzunabhängigkeit auf feineren Netzen (`StandardRans`, `VerificationFine`).
- Nur Zylinder. Die Zone ist ortsfest und wird nicht je Variante verschoben. Das Projekt muss den porösen Körper deshalb an diese Stelle legen.
- Die Zellen werden über ihren Mittelpunkt ausgewählt, der Zonenrand ist also so fein wie das Netz.
- Das Turbulenzmodell rechnet in der Zone weiter. Die laminare Strömung in den Waben steckt nur im Widerstand.
- `PressureDrop` enthält den Druckverlust der Zone. Den Anteil des Adapters allein muss die Auswertung des Projekts herausrechnen.

### Original-Stand einarbeiten

```powershell
git fetch origin
git switch feature/porous-zones
git merge origin/main      # Konflikte höchstens an den mit "Fork extension" markierten Stellen
dotnet build FluidForge.sln
dotnet test FluidForge.sln --filter "Category!=Integration"
```

---

## 2. Projekt `WtAdapter`

Projektspezifisch, berührt das Framework nicht (außer dass es die Erweiterung aus Abschnitt 1 nutzt). Anforderungen: `src/projects/WtAdapter/Anforderungen.md`.

### Dateien

| Datei | Inhalt |
|---|---|
| `src/projects/WtAdapter/WtAdapterSurface.cs` | Strömungsoberfläche direkt als Dreiecksnetz (keine Voxel): Vorlaufstück 60 × 60, Loft, Wärmetauscher-Zylinder, Stirnfläche in 19 flächengleiche Felder geteilt |
| `src/projects/WtAdapter/WtAdapterGeometryGenerator.cs` | schreibt die STLs je Patch, meldet Kennzahlen (`AdapterWallArea`, exakte `PortArea_*` usw.) |
| `src/projects/WtAdapter/WtAdapterFitnessCalculator.cs` | Ziele `Uniformity` (γ, maximieren) und `PressureDrop` (minimieren), Grenze `MaxPressureDropPa` |
| `src/projects/WtAdapter/WtAdapterProject.cs` | Verdrahtung, Kernel ohne PicoGK, poröse Zone des Wärmetauschers aus den Wabendaten |
| `src/projects/WtAdapter/*.json` | Parameter, Preset, Luft und Volumenstrom 60 m³/h |
| `tests/FluidForge.Tests/WtAdapterTests.cs` | Dichtheit, Laibungsebene, gleich große Felder, γ, Zonenlage |
| `tests/FluidForge.Tests/ProjectRegistryTests.cs` | erwartete Projektliste um `WtAdapter` ergänzt (einzige Änderung an einer Upstream-Datei durch dieses Projekt) |
| `src/projects/WtAdapter/scripts/` | Gegenrichtung und Auswertung beider Richtungen (siehe unten) |

### Koordinaten und Parameter

x = Strömungsrichtung, y = weg von der Laibung (Laibung bei y = 0), z = entlang der Laibung. Der Wärmetauscher liegt bei 0 ≤ x ≤ 80 mm, der Übergang davor. Jeder Querschnitt ist eine Superellipse, die die Laibungsebene berührt.

| Parameter | Bereich | Wirkung |
|---|---|---|
| `LengthMm` | 50–90 | Länge des Übergangs |
| `ExpansionExponentY` | 0,4–3 | Aufweitung weg von der Laibung: < 1 früh, > 1 spät |
| `ExpansionExponentZ` | 0,4–3 | Aufweitung entlang der Laibung |
| `CornerExponent` | 0,3–3 | wie früh das Quadrat rund wird |

Startform (Referenz): 90 mm, alle Exponenten 1, also ein linearer Übergang.

### Erster Serverlauf (06.12.2026, Referenzform, nur Pipeline-Test)

`simulation.json` steht dafür auf `FastConcept` mit 1 Iteration × 1 Variante. Das Netz war mit ~11.000 Zellen sehr grob, die Zahlen sind daher nur ein Plausibilitätstest:

| Kennzahl | Wert |
|---|---|
| Gleichförmigkeit γ | 0,897 |
| Gesamtdruckverlust | 14,7 Pa (davon Waben ≈ 8,3 Pa) |
| Felder mit dem meisten Durchsatz | äußerer Ring auf der Laibungsseite (`outlet_13`, `outlet_14`: 6,8–6,9 %) |
| Feld mit dem wenigsten Durchsatz | Mitte (`outlet_01`: 3,1 %, Mittelwert 5,3 %) |

Das passt zur Geometrie: Der Strahl aus dem 6 × 6-Einlass liegt an der Laibung, also außermittig vor dem Wärmetauscher.

### Erste Optimierung (06.12.2026, BoTorch qNEHVI, ohne Leitbleche)

Einstellungen: `StandardRans`, automatische Netzkalibrierung, 10 × 6 Varianten geplant, AutoStop nach 5 Runden (30 Varianten, ~1 h 20 min inkl. Kalibrierung). Die Kalibrierung fand kein gröberes Netz, das die Referenz gut genug wiedergibt (`FlowImbalance` schwankt schon zwischen fast gleichen Netzen um ±15 %), und nahm das feinste geprüfte Kandidatennetz (Faktor 0,50, ~78.000 Zellen). Die besten drei wurden auf dem feinen Netz (`VerificationFine`, ~139.000 Zellen) nachgerechnet:

| Form | Länge | Exp. Y | Exp. Z | Ecken | γ (fein) | Δp (fein) |
|---|---|---|---|---|---|---|
| Referenz (linear) | 90 | 1,00 | 1,00 | 1,00 | 0,937 / 0,943 (zwei Netze) | 15,1 / 15,4 Pa |
| **I2 V3** | 88,0 | 1,62 | 2,65 | 1,10 | **0,959** | 15,2 Pa |
| I4 V3 | 88,1 | 1,72 | 2,36 | 1,48 | 0,958 | 15,1 Pa |
| I5 V1 | 88,3 | 1,73 | 2,71 | 1,54 | 0,956 | 15,2 Pa |

Ergebnis: Bei gleichem Druckverlust sinkt die Ungleichverteilung (1 − γ) von etwa 0,060 auf 0,041, also um rund 30 %. Das Muster: fast volle Länge, spät aufweiten (vor allem entlang der Laibung, Exponent Z ≈ 2,4–2,7, eine Runde lag am Rand 3,0). Die Rangfolge der drei Sieger untereinander ist auf dem feinen Netz nicht stabil, sie sind praktisch gleichwertig.

Offene Ideen: Grenze `ExpansionExponentZ` anheben, Leitbleche als zweite Stufe, Nachrechnung bei 30 und 90 m³/h und in Gegenrichtung.

### Zweite Optimierung (06.12.2026, feines Netz, `ExpansionExponentZ` bis 5)

Direkt auf `VerificationFine` (~140.000 Zellen), BoTorch qNEHVI, AutoStop nach 5 Runden (30 Varianten, ~45 min). Bester Entwurf I2 V4: L = 86,0 mm, Exponenten 1,55 / 2,87 / 1,00, γ = 0,956, Δp = 15,3 Pa. Der Lauf bestätigt das Optimum aus Lauf 1 unabhängig. Die erweiterte Grenze bringt nichts: bei Exponent Z = 5 steigt der Druckverlust auf 15,7 Pa. Ergebnisse auf dem Server unter `results/WtAdapter_run2_20261206`, Lauf 1 unter `results/WtAdapter_run1_20261206`.

### Druckteil (`WtAdapterPrintable.cs`)

Analytisch gebauter, geschlossener Körper um den optimierten Luftraum, aktivierbar mit `"ExportPrintableSolid": 1` in `OptimizationTargets` (schreibt `*_printable.stl` je Variante). Einstellungen (alle optional, `OptimizationTargets`): `WallThicknessMm` (1,6), `SpigotLengthMm` (15), `SpigotClearanceMm` (0,5), `SleeveLengthMm` (10), `SleeveClearanceMm` (0,3), `StopLedgeMm` (1,5). Aufbau: Zapfen, der in den 60 × 60-Kanal gesteckt wird, Absatz am Kanalende, Wand mit konstanter Dicke entlang der Flächennormalen, Anschlag und Hülse für den Wärmetauscher. Offener Punkt: Der Zapfen verengt den Einlass innen auf 55,8 mm, das ist in der CFD noch nicht enthalten.

### Gegenprobe (06.12.2026, feines Netz, Zapfen-Einlass 55,8 mm)

Einzelrechnungen (`results/WtAdapter_check_*` auf dem Server, Skript `~/wt_check.sh`), Option `InletStubWidthMm` in `OptimizationTargets` (Einlassstück schmaler als die 60 mm, Stufe am Beginn des Übergangs):

| Volumenstrom | Platz 1 γ | Referenz γ | Platz 1 Δp | Referenz Δp |
|---|---|---|---|---|
| 30 m³/h | 0,961 | 0,949 | 7,0 Pa | 6,9 Pa |
| 60 m³/h | 0,931 | 0,914 | 19,1 Pa | 19,0 Pa |
| 90 m³/h | 0,900 | 0,882 | 36,0 Pa | 36,2 Pa |

Platz 1 bleibt bei allen Volumenströmen besser (Vorsprung wächst mit dem Volumenstrom), bei gleichem Druckverlust. Der Zapfen selbst kostet bei 60 m³/h rund +4 Pa (+25 %) und −0,026 γ gegenüber dem vollen 60-mm-Einlass. Empfehlung: Anschluss als Kragen außen über den Kanal.

### Leitbleche (`WtAdapterVanes.cs`, Stufe 2)

`OptimizationTargets.VaneCount` (0–2) und `VaneThicknessMm` (2,0). Jedes Leitblech ist ein eigener geschlossener, dünner Körper quer zur Laibung (lenkt in y), über die ganze Kanalhöhe, 0,8 mm in die Wand hineinreichend, endet 1 mm vor dem Wärmetauscher. Im Luftraum-STL gehört es zum Patch `wall`, `snappyHexMesh` schneidet es aus (Inneres nicht mit dem Startpunkt verbunden). Im Druckteil überlappt es die Schale, der Slicer vereinigt beides. Parameter: `VaneStart` (Anteil der Länge), `VaneIn`, `VaneOut` (Lage als Anteil der lokalen Breite, 0 = Laibung), `VaneCamber` (Wölbung), für ein zweites Blech `Vane2InGap`, `Vane2OutGap`. `LayerCoverageGate` steht im Projekt auf `Warn`, weil an dünnen Blechen nicht immer volle Wandschichten entstehen.

### Leitblech-Optimierung (06.12.2026, feines Netz, voller 60-mm-Einlass)

- **2a** (8 Parameter: Kanal + Blech mit `VaneIn`/`VaneOut`): suchte zu breit, viele „Klappen“-Stellungen (γ bis 0,52, Δp bis 31 Pa), nach 2 Runden gestoppt (`results/WtAdapter_vane8d_partial_20261206`).
- **2b** (Kanal auf Platz 1 eingefroren über Min = Max, Blech über `VaneStart`, `VaneMid`, `VaneTilt`, `VaneCamber`): bestes Blech γ 0,966 bei 14,6 Pa, aber `VaneMid` und `VaneStart` an der Obergrenze 0,7 (`results/WtAdapter_vane4d_20261206`).
- **2c** (Grenzen auf 0,9 erweitert, Ein-/Austrittslage im Code auf 8–92 % begrenzt): AutoStop nach 6 Runden (36 Varianten). Sieger I3 V1: Beginn 0,71, Lage 0,71, Neigung +0,014, Wölbung −0,002, **γ = 0,966, Δp = 14,5 Pa** (`results/WtAdapter_vane4d_wide_20261206`).

Ergebnis: Ein kurzes, gerades Blech in der laibungsfernen Hälfte direkt vor dem Wärmetauscher verbessert Platz 1 auf beiden Zielen (γ 0,958 → 0,966, Δp 15,2 → 14,5 Pa). Gegenüber der linearen Referenz halbiert sich die Ungleichverteilung (1 − γ von 0,063 auf 0,034).

### Stufe 3 (06.12.2026): Zapfen mit 1 mm Wand, zwei Leitbleche, Ziel CV

Änderungen: Ziel `FlowCv` (Standardabweichung / Mittelwert der 19 Feldströme) statt `Uniformity` (γ wird weiter ausgegeben). Der Verlust an Wärmerückgewinnung eines Regenerators wächst ungefähr mit der Varianz, ein einzelner starker Ausreißer zählt deshalb mehr als eine breite kleine Streuung. Neue Druckteil-Einstellung `SpigotWallMm` (Zapfenwand, hier 1,0 mm, Bohrung in der CFD `InletStubWidthMm` 57,0). Zweites Leitblech über `Vane2Start`, `Vane2Mid`, `Vane2Tilt`, `Vane2Camber`, im Code immer mindestens 10 % der Breite auf der Laibungsseite von Blech 1. `MaxPressureDropPa` 22.

| Variante (Zapfen 57 mm) | CV | γ | Δp |
|---|---|---|---|
| ohne Leitblech | 13,7 % | 0,942 | 17,2 Pa |
| 1 Leitblech (aus Stufe 2c) | 12,0 % | 0,951 | 15,7 Pa |
| 2 Leitbleche (I2 V4) | 8,4 % | 0,967 | 16,3 Pa |

2 Leitbleche: Blech 1 Beginn 0,647, Lage 0,598, Neigung −0,001, Wölbung −0,057; Blech 2 Beginn 0,444, Lage 0,168, Neigung +0,052, Wölbung −0,034. AutoStop nach 5 Runden. Manche Varianten mit zwei Blechen konvergieren erst nach mehr als 1.000 Iterationen. Ergebnisse auf dem Server: `results/WtAdapter_s3check_*`, `results/WtAdapter_2vanes_spigot57_20261206`, Skript `~/wt_stage3.sh`.

### Gegenrichtung und beide Pendelphasen (06.12.2026)

Der Pendellüfter fördert abwechselnd außen → innen (Auslegungsrichtung) und innen → außen. Für die Gegenrichtung braucht es keine Framework-Änderung: `src/projects/WtAdapter/scripts/wt_reverse.sh` kopiert einen fertigen Fall (Netz + Wabenzone) und tauscht nur die Randbedingungen. Die 19 Felder der Stirnfläche werden zum Einlass (`totalPressure` p0 = 0, `pressureInletOutletVelocity`, also ruhige Raumluft), der Zapfen (`inlet`-Patch) zum Auslass (`flowRateOutletVelocity`). Mit `fwd` wird nur der Volumenstrom geändert. `wt_dp.py` wertet beide Richtungen gleich aus: massenstromgewichteter Gesamtdruck, Mittel der letzten 100 Iterationen. Es reproduziert den `PressureDrop` des Frameworks auf 0,01 Pa genau. Etwa 100 s pro Fall auf 16 Kernen. Ergebnisse auf dem Server: `results/WtAdapter_reverse_20261206`.

| Variante (Zapfen 57 mm) | Δp vorwärts 30/60/90 m³/h | Δp rückwärts 30/60/90 m³/h | CV vorw./rückw. (60) | CV Mittel beider Phasen | Fehlanpassung je Feld |
|---|---|---|---|---|---|
| ohne Leitblech | 6,6 / 17,2 / 30,8 Pa | 5,1 / 11,4 / 18,9 Pa | 14,2 / 13,8 % | 13,7 % | 5,9 % |
| 1 Leitblech | 6,2 / 15,7 / 28,4 Pa | 5,1 / 11,6 / 19,3 Pa | 12,5 / 14,8 % | 11,8 % | 15,2 % |
| 2 Leitbleche | 6,5 / 16,3 / 29,3 Pa | 5,5 / 12,9 / 22,0 Pa | 8,8 / 11,9 % | 9,8 % | 6,9 % |

Fehlanpassung = CV des Verhältnisses der Feldanteile vorwärts / rückwärts. Ein Regenerator-Kanal arbeitet nur gut, wenn er in beiden Phasen ähnlich viel Luft bekommt. Das einzelne Blech verschiebt die Strömung nur vorwärts (Korrelation der Feldverteilungen 0,50). Zwei Bleche bleiben fast so stimmig wie der Kanal ohne Blech (0,80 statt 0,92) und sind in beiden Richtungen am gleichmäßigsten. Rückwärts kosten die Bleche +1,5 Pa (60 m³/h) bzw. +3 Pa (90 m³/h), über beide Phasen gemittelt bleibt der Unterschied unter etwa 0,5 dB. Ergebnis: 2 Leitbleche bleiben der Favorit.
