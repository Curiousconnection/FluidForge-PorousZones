# [ARCHIVIERT] Phase 4.3a-Abschluss: Robuster Vaskulärer Algorithmus (`v4.2` — Gültig per Konstruktion, ≥ 99 % Machbarkeit, ehrliche Nachweise)

> **ARCHIV-HINWEIS (27.11.2026):** **Abgelöst durch [`../phase4_3a_vascular_v5_general_3d_engine.md`](../phase4_3a_vascular_v5_general_3d_engine.md) (`v5`).** Grund: `StatorCoolingRingFilletRouter.cs` reduzierte die Strukturen auf starre Ring-Spuren (Vielfalt −85 %, nicht auf andere 3D-Bauräume übertragbar, Teardrop-Regression auf 0,05 %). Der vollständige Code-Stand liegt konserviert auf Git-Branch `archive/vascular-v4_2-snapshot` (`d2624ae`).

> **Status (27.11.2026):** **In Umsetzung — Kern umgesetzt (R.0–R.7 weitgehend, R.9 teilweise), Zielquoten G0/G1 noch nicht erreicht, G2 = 0 erreicht.** Details und ehrliche Zahlen: Abschnitt 9.3/9.4. Ursprünglicher Status (26.11.2026): Geplant / aktiv — löst die beiden Vorgänger-Pläne ab, die nach [`.old/`](.old/) verschoben wurden:
> [`.old/phase4_3a_vascular_algorithm_v4_bot_tree_redesign.md`](.old/phase4_3a_vascular_algorithm_v4_bot_tree_redesign.md) (`v4`, BOT/GCO-Baum) und
> [`.old/phase4_3a_vascular_v4_1_verbesserungsplan.md`](.old/phase4_3a_vascular_v4_1_verbesserungsplan.md) (`v4.1`, Fix.1–.5 umgesetzt, Fix.6 offen).
> Die Diagnosen und Lernpunkte dieser Pläne bleiben gültig und werden hier **nicht** wiederholt, nur referenziert.
>
> **Ziel in einem Satz:** Der vaskuläre Algorithmus erzeugt für **jeden** Punkt des 11D-Suchraums deterministisch eine **fehlerfreie, druckbare, strömungsgünstige und interessante** Geometrie — ohne Nachbesserung von Hand, ohne aufgeweichte Prüfungen — und die gesamte Kette Geometrie → Mesh → CFD läuft im 100-Modelle-Lauf mit **≥ 96 % Ende-zu-Ende-Ausbeute** und **0 ungeklärten Fehlern**.
>
> **Architektur-Leitplanke:** Weiterhin Core-Feature-Freeze (`src/FluidForge/Core/`, `src/FluidForge/Solvers/` unverändert). Änderungen nur in `src/projects/StatorCoolingRing/`, `tests/FluidForge.Tests/`, `scripts/` (Plots/Server-Skripte) und `.plans/`. Alles problemunabhängig formulieren (Ports, Keep-In/Keep-Out-SDFs), damit `AP 4.4` ([`phase4_5_vascular_routing_core_engine.md`](phase4_5_vascular_routing_core_engine.md)) den Kern 1:1 übernehmen kann.
>
> **Lesereihenfolge für ausführende KI:** Abschnitt 2 (Zielwerte) → 3 (Prinzipien) → 5 (Arbeitspakete, in Reihenfolge) → bei jedem Paket den zugehörigen Baustein in Abschnitt 4 lesen. Abschnitt 9 nach jedem Paket fortschreiben.

---

## 1. Ausgangslage (Stand `v4.1`, 26.11.2026)

### 1.1 Was gut ist und erhalten bleibt
- Expliziter BOT-Baum (Graph statt loser Polylinien), Murray-Radien, Wasserscheide, A* + String-Pulling, PBD-Relaxation.
- Korrekter $C^1$-Querschnitt (Äquator-Bug behoben, Scheitel-Fillet `0.28·r`), analytischer RMF-Sweeper mit geschlossenen Endkappen, `voxSmoothen(0.45)`.
- $G^1$-tangentiale Peel-Off-Gabelungen ohne Kugel-Gelenke, SmoothStep-Taper mit $|dr/ds| \le 0.335$.
- 11D-DNA ohne künstliche Z-Parameter, Stützen entfernt, Rippen per Default aus.
- 17 stetige Pre-CFD-Margins in `StatorCoolingRingGeometryConstraints`.
- Optik: Der Nutzer bewertet die Pfade als „richtig richtig schön“ — **die Formensprache darf durch die Robustheitsarbeit nicht verloren gehen** (siehe Diversitäts-Kriterium in Abschnitt 6).

### 1.2 Offene Probleme (vollständige Liste)

| # | Problem | Beleg im Code / Test | Wirkung |
| :--- | :--- | :--- | :--- |
| **O1** | **Machbarkeit 1,5 %:** nur 3/200 Zufallsdesigns bestehen alle harten Prüfungen gleichzeitig | Stress-Test-Ausgabe `STRESS-200` | **Hauptblocker.** Der GP-Optimierer hungert aus; das Versprechen „gültig per Konstruktion“ ist in den Ecken des Suchraums nicht eingelöst |
| **O2** | **Stress-Test prüft die Gesamtquote nicht** — nur Einzelquoten (Taper, SelfInt, Bolt) | `StatorCoolingRingTests.cs:333–407` (`feasibleCount` wird gezählt, aber nie geprüft) | Abnahmekriterium 5 aus `v4.1` wurde fälschlich als erfüllt abgehakt |
| **O3** | **Test-Schwellen ≠ Gate-Schwellen:** Showcase-Test prüft `Bend ≥ 1.15` und `Y ≤ 72°`, das Gate `≥ 1.25` und `≤ 75°` | `StatorCoolingRingTests.cs:323–326` vs. `StatorCoolingRingGeometryConstraints.cs:94–107` | Grenzwerte sind an drei Stellen dupliziert und widersprüchlich |
| **O4** | **`Mid` (6/6) rot:** Einlass-Split öffnet `95,6°` (> 75°), `Bend = 0,61` (< 1,25). Verschieben nach außen (`X = −88`) verletzt SW-24-Freifläche | Split-Knoten fest auf `X ∈ [−87.2, −84.8]`, `Y ∈ ±0.45`, `Z = 20` geklemmt: `StatorCoolingRingVascularEngine.cs:345–353` | Der Einlass-Split ist **nicht adaptiv** — bei symmetrischer Aufteilung fehlt radialer Platz zum sanften Aufspreizen |
| **O5** | **`HighBundling_Asym4_8` rot:** Knick auf Kante `e21` (`Bend = 1,02`, `JTurn = 63,5°`), `ExTurn = 238°` > 150° | Kaskade von Nach-Reparaturen in `EvaluateFinalC2Splines` (`:3643`), `ApplyTargetedArcCurvatureFinish` (`:4003`), Cosinus-Glocken (`:4439–4703`) | Jede Reparatur kann eine andere Prüfung wieder brechen („Whack-a-Mole“) |
| **O6** | **Kreisprofil nicht einschaltbar:** `CrossSectionProfile.Circular` existiert, wird aber nirgends übergeben; alle **21 Aufrufe** von `EvaluateTeardropCrossSectionRadius` nutzen den Default; `BuildDirection` fest `+Z` | `StatorCoolingRingTypes.cs:354`, `StatorCoolingRingVascularEngine.cs:208–276`, `StatorCoolingRingTopologyBuilder.cs:346` | Nutzerwunsch („Dachkante ausschaltbar“) unerfüllt |
| **O7** | **1D-Hydraulik rechnet mit Kreisfläche** ($A = \pi D^2/4$), Teardrop-Fläche ist ca. 6 % größer; kein hydraulischer Durchmesser | `ComputeTreeHydraulicsCore`, `:4843–4940` | Δp systematisch zu hoch, Balancierung leicht verzerrt |
| **O8** | **Abzweigverlust nutzt Startrichtung:** `tChild = EstimateInitialEdgeDirection(...)` ist seit dem tangentialen Peel-Off ≈ `tParent` → Winkel ≈ 0° → ζ_Y ≈ 0,10 immer | `ComputeTreeHydraulicsCore`, Y-Junction-Block | Gabelungsverluste werden unterschätzt; Gabelungswinkel hat in der 1D-Bewertung praktisch keinen Einfluss |
| **O9** | **Querschnitts-Nachweis nicht aussagekräftig:** `cross_section_c1_proof.png` schneidet bei fester Ebene `X = 0` schräg durch die Rohre (Ellipsen-Streckung bis Faktor 1,41 bei 45°), Mitte vermutlich am Gabelungsanfang (zwei überlagerte Profile) | `results/StatorCoolingRing_v4_1_preview/cross_section_c1_proof.png` | Die Aussage „100 % runde Unterseite“ ist durch diesen Plot **nicht** belegt |
| **O10** | **Messfenster weicht vom Plan ab:** Plan `v4.1` nennt `Δs = max(2.5·r_p, 8 mm)`, Code nutzt `max(2·r_p, 6 mm)` | `EvaluateAnalyticalPackaging`, `:617–650` | Unklare Definition, was eigentlich geprüft wird |
| **O11** | **Kein Mesh-/CFD-Ausbeutenachweis:** Es ist unbekannt, wie viele *gültige* Geometrien in `snappyHexMesh`/`checkMesh` und im Solver durchkommen | — | Fehlerquoten multiplizieren sich (siehe Abschnitt 2) |
| **O12** | **Offen:** `BIC_12`-CFD-Kurzcheck und visuelle Nutzer-Freigabe | `v4.1` Fix.5 | Vor `AP 4.3b` zwingend |

### 1.3 Korrigierte Plan-Unstimmigkeiten aus `v4.1`
- Zielquote: `v4.1` nannte „80–88 %“ (Fix.6) und „≥ 88 %“ (Abnahme 5). **Neu und verbindlich: Abschnitt 2.**
- Schlangen-Umweg: Plan nannte `≤ 210°` (Pfadsumme), Code prüft `≤ 150°` **pro Kante** (tiefeninvariant). **Verbindlich: `≤ 150°` pro Kante.**
- Kapitelreihenfolge (5 vor 4) — in diesem Plan sauber.
- Fix.4 „Stress-200 PASS“ und Fix.5 „100 % runde Unterseite“ waren Überinterpretationen → werden durch R.1 und R.8 ehrlich nachgewiesen.

---

## 2. Zielwerte: Ausbeute-Kette statt Einzelquote

Der Nutzer hat recht: `88 %` ist zu wenig. Die Ausbeuten der Stufen multiplizieren sich:

$$Y_{\text{E2E}} = Y_{\text{Geometrie}} \cdot Y_{\text{Mesh}} \cdot Y_{\text{CFD}} \qquad (0{,}88 \cdot 0{,}90 \cdot 0{,}90 = 0{,}71 \;\Rightarrow\; \text{fast jedes dritte Modell verloren})$$

Ziel ist deshalb, **jede Stufe für sich nahe 100 %** zu bringen und jeden verbleibenden Fehler mit einem Grund-Code (`ReasonCode`) zu erfassen.

| Stufe | Kennzahl | Verbindlicher Zielwert | Messung |
| :--- | :--- | :--- | :--- |
| **G0 Roh-Machbarkeit** | Anteil Designs, die **ohne** Reparatur-Leiter alle harten Gates bestehen | **≥ 97 %** (Halton-2000), **≥ 99 %** (Zufall-200, Seed 42) | `R.9` Stress-Suite |
| **G1 Nach Reparatur-Leiter** (Stufen 1–3, ohne Homotopie) | Anteil gültiger Designs | **≥ 99,5 %** (Halton-2000), **≥ 98 %** (alle 2.048 Ecken des 11D-Würfels) | `R.9` |
| **G2 Ausgelieferte Geometrie** | Anteil Designs, die **mit Defekt** an Mesh/CFD weitergegeben werden | **0 %** — ein Defekt wird nie ausgeliefert; Rest wird als `GeometryInfeasible` mit stetiger Margin gemeldet (kostet 0,1 s, keine CFD-Zeit) | Gate in `IGeometryConstraintEvaluator` |
| **M Mesh** | `snappyHexMesh` + `checkMesh` ohne Fehler beim ersten Versuch / nach Mesh-Retry | **≥ 98,5 %** / **100 %** (60 Halton-Designs auf `BIC_12`) | `R.10` |
| **C CFD** | Konvergiert laut Konvergenzrichter im Budget | **≥ 97 %**, Rest automatisch klassifiziert | `R.11` |
| **E2E** | Ende-zu-Ende verwertbare Modelle | **≥ 96 %**, **0 Fehler ohne `ReasonCode`** | `R.11` |
| **Leistung** | Laufzeit Engine + Bewertung (Release) | Mittel **< 100 ms**, p95 **< 250 ms**, p99,9 **< 800 ms** (inkl. Leiter) | `R.9` |
| **Vielfalt** | Formenvielfalt darf durch Robustheit nicht kollabieren | Diversitäts-Kennzahlen (Abschnitt 6, K8) **≥ 85 %** des `v4.1`-Werts | `R.9` |

> **Wichtig zur Einordnung:** Ein vom Pre-CFD-Gate *abgelehntes* Design ist kein Pipeline-Fehler im Sinne des Nutzers — es kostet 0,1 s und keine CFD-Stunden. Teuer und gefährlich sind (a) defekte Geometrien, die ins Meshing laufen, und (b) Ablehnungsquoten so hoch, dass der Optimierer nur noch Unzulässiges sieht. Beides schließen G1/G2 aus.

---

## 3. Leitprinzipien (verbindlich für jede Änderung)

1. **Gültig per Konstruktion statt Reparatur hinterher.** Winkel, Krümmungsradien und Verjüngung werden durch die *Bauart* der Geometrie garantiert (Gabelungs-Vorlage, Bogen-Gerade-Ketten), nicht durch nachgeschaltete Korrektur-Pässe. Jeder neue Nach-Pass braucht eine Begründung, warum er keine andere Prüfung brechen kann.
2. **Ein Prüfer, eine Wahrheit.** Alle Grenzwerte stehen genau einmal in `VascularQualityLimits`. Engine-Zielkorridore, Gate, Packaging-Report und Tests lesen von dort. Gate und STL arbeiten auf **derselben** Kurve.
3. **Prüfungen werden nie aufgeweicht.** Erlaubt sind nur: (a) physikalisch präzisere Messdefinitionen mit dokumentiertem Beleg (Abschnitt 4, B2), (b) Verengung der Suchraum-Grenzen **mit Nachweis aus dem Machbarkeitsatlas**, dass der Bereich physikalisch unerreichbar ist.
4. **Parameter sind Absichten, keine Befehle.** Jeder DNA-Parameter wird auf einen zulässigen Wirkbereich abgebildet (B6). Ein Extremwert bedeutet „so weit wie möglich in diese Richtung“, nie „verletze eine Grenze“.
5. **Deterministisch und stetig.** Keine Zufallszahlen, feste Iterationszahlen, kleine Parameteränderungen → kleine Geometrieänderungen (wichtig für den GP von `BoTorch qNEHVI`).
6. **Erst messen, dann bauen.** Vor jeder größeren Änderung den Machbarkeitsatlas (R.0) laufen lassen; nach jeder Änderung erneut. Entscheidungen nach Daten, nicht nach Vermutung.
7. **Jeder Fehler hat einen Grund-Code.** `ReasonCode` (z. B. `JunctionOpening`, `BendRadius`, `HexClearance`, `MeshGap`, `SolverDiverged`) wird in `PassiveParameters`/Logs/CSV geschrieben.

---

## 4. Lösungsbausteine (mit Empfehlung, welche Lösung am wahrscheinlichsten funktioniert)

Jeder Baustein: **Empfohlen** = zuerst umsetzen; **Alternative** = falls Empfohlenes nachweislich nicht reicht; **Nicht tun** = bekannte Sackgassen.

### B0 — Machbarkeitsatlas (Diagnose-Werkzeug, Grundlage für alles)

**Problem:** Wir wissen nicht, *welche* Prüfung *wie oft* und *in welcher Ecke des Suchraums* scheitert.

**Empfohlen:**
- Test/Werkzeug `FeasibilityAtlas` (xUnit-Trait `Category=Atlas`, nicht im Standardlauf) bewertet **Halton-2000** (deterministisch, gleichmäßiger als Zufall; Halton-Folge mit den ersten 11 Primzahlen selbst implementieren, ~20 Zeilen) plus **alle 2.048 Würfelecken** plus Base/Mid.
- Schreibt `results/StatorCoolingRing_v4_2_atlas/atlas.csv`: 11 Parameter, alle 17 Margins (normiert: `margin / limit`, positiv = ok), `IsFeasible`, **erste** und **schlimmste** verletzte Prüfung, Knoten-/Kanten-ID der schlimmsten Stelle, Laufzeit, `UpperCount/LowerCount`, Leiterstufe (ab R.7).
- Python-Auswertung `scripts/plot_vascular_atlas.py`: (1) Balken „Fehler je Gate“, (2) Heatmap Gate × Parameter-Dezil (welcher Parameterbereich verursacht welches Gate), (3) Ort der schlimmsten Verletzung (Einlass-Split / innere Gabelung / Kante / Landebogen), (4) Top-20-schlechteste Designs als CSV zur Einzelanalyse.

**Erwartete Haupterkenntnisse (Hypothesen, im Atlas prüfen):**
- `MaxBifurcationAngleDeg` scheitert fast nur am **Einlass-Split** (Knoten 1) bei kleinem `|UpperLowerSplitBias|` (symmetrische Aufteilung) und hohem `TargetBranchAngleDeg` → B3.
- `MinBendRadiusRatio` scheitert an Kanten mit Nach-Reparatur-Pässen und bei hohem `BaseChannelScale` + hohem `MinBendRadiusRatio` (Platzmangel im 48-mm-Ring) → B5, B6.
- `ExTurn`-Verletzungen hängen an `PathBalanceWeight > 0.6` (Ausgleichsbögen als Zickzack statt als ein Bogen) → B5.4.

### B1 — Einheitliche Grenzwerte & ehrliche Tests

**Empfohlen:**
- Neue Klasse `VascularQualityLimits` (record, in `StatorCoolingRingTypes.cs`, später `AP 4.4`-Kern): `MinBendRadiusRatio = 1.25`, `MaxJunctionTurnDeg = 60`, `MinBifurcationDeg = 22`, `MaxBifurcationDeg = 75`, `MaxTaperSlope = 0.35`, `MaxNormalizedTortuosity = 1.0`, `MaxExcessTurnPerEdgeDeg = 150`, `MinUnbundledGapMm = 1.5`, … plus die **Engine-Zielkorridore** (je Gate ein Sicherheitsabstand, z. B. Bend-Ziel `1.35`, Öffnung `≤ 70°`, Turn `≤ 52°`).
- `StatorCoolingRingGeometryConstraints`, `EvaluateAnalyticalPackaging` (`IsFeasible`) und **alle** Tests lesen ausschließlich daraus. Showcase-Test prüft exakt die Gate-Grenzen (nicht 1.15/72).
- Stress-Test prüft **`IsFeasible`-Gesamtquote** (Zielwerte aus Abschnitt 2), gibt bei Fehlschlag die Fehlerhistogramm-Zeile aus.
- Ein Test `Limits_Are_Single_Source_Of_Truth` sucht per Reflection/Grep, dass in Engine/Constraints/Tests keine Literal-Grenzwerte (`1.25f`, `75.0f`, `60.0f`, …) mehr für diese Gates vorkommen.

**Nicht tun:** Grenzen im Test lockern, damit er grün wird.

### B2 — Präzise Messdefinition an Gabelungen (nur mit Beleg)

**Problem:** Die Öffnung wird bei einer festen Bogenlänge `Δs = min(0.45·L, max(2·r_p, 6 mm))` gemessen. Nach dem tangentialen Peel-Off biegen die Äste aber *weiter* — eine saubere schmale Y-Gabelung mit anschließendem weiten Bogen kann so als „95°-Gabelung“ gemessen werden, obwohl die Strömung lokal nur 60° sieht und der Rest ein normaler Bogen ist (der vom Bend-Gate geprüft wird).

**Empfohlen (nach Atlas-Beleg):**
- Messpunkt = **Trennpunkt** $s_{\text{sep}}$: erste Bogenlänge, an der der Wand-zu-Wand-Abstand der beiden Kindrohre ≥ `0` ist (Rohre berühren sich nicht mehr), plus `1·D_child`. Obergrenze bleibt das bisherige Fenster. Öffnung und Eltern→Kind-Umlenkung werden dort gemessen.
- Zusätzlich neues Gate **`MaxJunctionRegionTurnDeg`**: Gesamtumlenkung je Kindast vom Knoten bis `s_sep + 2·D_child` ≤ `90°` — damit kann die präzisere Definition nie zu T-Stücken führen.
- Dokumentation in `VascularQualityLimits` (Docstring) und hier im Plan, inklusive Vorher/Nachher-Werten aus dem Atlas und einem Schnittbild der betroffenen Gabelungen.

**Regel:** B2 nur umsetzen, wenn der Atlas zeigt, dass ≥ 1 % der Designs an Gabelungen scheitern, die visuell und nach `R_c/D` sauber sind. Sonst die bisherige Definition beibehalten und O10 nur dokumentieren (Code-Wert `max(2·r_p, 6 mm)` ist verbindlich).

### B3 — Adaptiver Einlass-Verteiler (löst `Mid` 6/6, O4)

**Problem:** Der Einlass kommt radial (`+X`), die Äste müssen tangential (`±Y`) weiter. Der Split-Knoten ist fest bei `X ≈ −86` geklemmt — direkt hinter der SW-24-Ebene (`X ≥ −93,5`). Bei 6/6-Aufteilung bleibt kein radialer Weg zum sanften Aufspreizen.

**Empfohlen (adaptive Split-Position nach innen):**
- Split-Knoten auf der Einlassachse **nach innen** verschiebbar machen: `X_split ∈ [−88, −72]` (nicht nach außen — dort liegt die Hex-Freifläche). Zwischen Rotor-Freiraum und Teilkreis ist bei `Y = 0` genug Platz (Teilkreis bei `R = 65`, nächste Auslässe bei ca. `(−63, ±17)`).
- Position **analytisch** bestimmen (kleine 1D-Suche, 16 Kandidaten, < 1 ms): wähle das kleinste `|X_split − X_default|`, bei dem für beide Kindäste gilt: Öffnung `≤ 70°` (Zielkorridor), Kindast kann mit $R \ge \lambda D_{\text{child}}$ auf seine Zielrichtung einschwenken, Hex-/Rotor-/Bolzen-Clearance mit Reserve. Für die Prüfung genügt die Bogen-Gerade-Vorlage aus B4 (geschlossene Formel).
- Der Wurzelast (Einlass → Split) wird dadurch länger und gerade — strömungstechnisch günstig (Einlaufstrecke vor der Gabelung).

**Alternative (falls innen kein Platz):** Zweistufiger Verteiler: 12 → (6 + 6) nicht in einem Knoten, sondern als kurzer **Verteiler-Sattel**: Wurzelast teilt sich in zwei Äste mit je `±30°`, die sofort mit Mindestradius tangential einschwenken (die „Hosenrohr“-Form aus dem Rohrleitungsbau).

**Nicht tun:** Split weiter nach außen schieben (kollidiert mit SW-24); die Öffnungsgrenze nur am Knoten 1 lockern.

### B4 — Gabelungs-Vorlage (analytisch exakte Y-Gabelung, Kern der Robustheit)

**Problem:** Gabelungswinkel, Umlenkung und Krümmung entstehen bisher *emergent* aus PBD + mehreren Nach-Pässen (`ApplyBifurcationAngleProjection`, `ApplySmoothPeelOffArc`, `ApplyFineBifurcationTangentClamp`, `SteerFinePeelOffWindow`, `EnforceControlPolygonBifurcationCone`) — jeder Pass kann den anderen stören.

**Empfohlen:** Jede Gabelung ist ein **parametrisches Bauteil** mit garantierten Eigenschaften:
- Eingang: Knotenposition $v$, Elterntangente $\mathbf{T}_{\text{in}}$, Spreizrichtung $\mathbf{s}$ (⊥ $\mathbf{T}_{\text{in}}$, aus Teilbaum-Schwerpunkten wie in `v4.1`), Radien $r_p, r_1, r_2$, Ziel-Halbwinkel $\theta_1, \theta_2$ (asymmetrisch nach BOT-Formel / Flussverhältnis, Summe = effektive Öffnung aus B6).
- Geometrie je Kindast $i$: **Kreisbogen** in der Ebene $(\mathbf{T}_{\text{in}}, \pm\mathbf{s})$ mit Radius $R_i = \lambda_{\text{target}} \cdot D_{\text{local}}$ über den Winkel $\theta_i$, danach **gerades Austrittsstück** der Länge $\ell_{\text{exit}} = \max(1{,}0\,D_{\text{child}}, s_{\text{sep}})$. Tangentenstetig ($G^1$), Krümmung exakt bekannt.
- Garantien per Formel (vor jeder Optimierung prüfbar): Öffnung $= \theta_1 + \theta_2$, Umlenkung $= \theta_i$, $R_c/D = \lambda_{\text{target}} \ge 1{,}35$, Trennpunkt $s_{\text{sep}}$ analytisch aus $r_1 + r_2$ und $R_i$.
- Die Vorlage ist **starr** im PBD: PBD darf Knoten $v$ und die Spreizrichtung $\mathbf{s}$ (Drehung um $\mathbf{T}_{\text{in}}$) verschieben, nicht die Form. Die freie Kante beginnt erst am Ende des Austrittsstücks.
- Die vielen Gabelungs-Nach-Pässe entfallen (alte Funktionen erst deaktivieren, nach grünem Atlas löschen).

**Warum das am wahrscheinlichsten funktioniert:** Die beiden größten Fehlerklassen (Öffnung > 75°, Knick an Gabelung) werden damit unmöglich gemacht, statt nachträglich bekämpft. Das ist dieselbe Logik wie Formstücke im Rohrleitungsbau: ein Y-Stück hat einen festen Winkel und Radius, verlegt wird zwischen den Formstücken.

**Alternative:** Behalten des PBD, aber Gabelungsbereich als harte Nebenbedingung in *einem* gemeinsamen Projektionsschritt (statt fünf Pässen). Deutlich schwächer — nur nehmen, wenn B4 wegen Platzmangel in > 2 % der Designs keinen Knotenort findet.

### B5 — Kanten als krümmungsbegrenzte Bogen-Gerade-Ketten (löst `e21`, `ExTurn`, `Bend`, O5)

**Problem:** Die finale Kurve entsteht aus PBD-Kontrollpolygon → $C^2$-Spline → mehrere Nach-Pässe (Cosinus-Glocken für SDF, Gap, Krümmung, „Targeted Arc Curvature Finish“). Spline-Überschwinger und Nach-Pässe erzeugen Knicke (`Bend 1.02`) und Zickzack (`ExTurn 238°`).

**Empfohlen („Fillet-Routing“ wie im Straßenbau/CNC-Bahnplanung):**
1. **Kürzester Korridor:** A* + String-Pulling (vorhanden) gegen Hindernisse, die um `r + t + clearance + δ_fillet` aufgeblasen sind (δ_fillet = Pfeilhöhe des späteren Bogens, iterativ, Start `0.15·R_min`). Ergebnis: Polylinie mit **wenigen** Ecken (typisch 2–6 je Kante).
2. **Ecken ausrunden:** Jede Ecke mit Umlenkwinkel $\varphi$ wird durch einen Kreisbogen mit $R = \lambda_{\text{target}} D$ ersetzt; Tangentenlänge $t = R \tan(\varphi/2)$. Passen zwei benachbarte Bögen nicht auf das Segment ($t_k + t_{k+1} > \ell_k$), werden die beiden Ecken zu einer zusammengefasst (Schnittpunkt der Nachbarsegmente) — das entfernt automatisch Zickzack.
3. **Kollision prüfen:** Bogen gegen SDF prüfen; bei Verletzung die Ecke vom Hindernis weg versetzen (entlang der Winkelhalbierenden nach außen) und Schritt 2 lokal wiederholen (max. 4 Runden).
4. **Ausgleichsbögen (`PathBalanceWeight > 0`):** Verlängerung eines zu kurzen Asts **nur** als **ein** geplanter Umweg-Lappen (zwei zusätzliche Ecken, symmetrisch, im freien Raum), Länge aus dem 1D-Defizit. Kein emergenter Zickzack → `ExTurn` bleibt klein.
5. **Optional $G^2$:** Für noch glattere Übergänge Gerade→Bogen per kurzer Klothoide (Euler-Spirale) verbinden. Nur falls der Nutzer sichtbare Krümmungssprünge bemängelt; strömungstechnisch genügt $G^1$.
6. **PBD danach nur noch schwach:** PBD verschiebt **Knoten und Ecken der Kette** (wenige Freiheitsgrade), nicht hunderte Spline-Punkte; nach jeder PBD-Runde wird die Kette neu ausgerundet → $R_c/D$ bleibt per Konstruktion erfüllt.
7. **Sweep auf der Kette:** RMF-Sweeper (vorhanden) läuft auf der fein abgetasteten Kette (`ds ≤ min(0.5 mm, R_min/8)`); Gate misst exakt diese Abtastung.

**Warum das am wahrscheinlichsten funktioniert:** Mindestradius und geringe Gesamtumlenkung sind Eigenschaften der Bauart, nicht das Ergebnis eines Kräftegleichgewichts. Es bleibt trotzdem kreativ: Topologie, Höhe, Umfahrungsseite, Bündelung und Ausgleichsbögen werden weiter von der DNA gesteuert.

**Alternative:** Bestehenden $C^2$-Spline behalten, aber **alle** Nach-Pässe durch *einen* gemeinsamen Projektionsschritt auf den Kontrollpunkten ersetzen (Krümmung + SDF + Gap gleichzeitig, Gauss-Seidel bis Konvergenz) und danach **keine** Änderung mehr. Nur, falls B5 an zu vielen Ecken mit kurzen Segmenten scheitert.

**Nicht tun:** weitere lokale Glocken-/Clamp-Pässe hinzufügen; punktweises SDF-Verschieben auf feiner Abtastung (bekannter Knick-Erzeuger, siehe `v4.1`-Lernpunkt 4).

### B6 — Absichts-Abbildung der Parameter & Bauraum-Kapazität

**Problem:** Extremwerte wie `TargetBranchAngleDeg = 62°` + Asymmetrie verlangen Gabelungen nahe/über 75°; `BaseChannelScale = 1.22` + `MinBendRadiusRatio = 2.6` + Teardrop-Dach verlangen mehr Platz, als der 48-mm-Ring hat.

**Empfohlen:**
- **Wirkbereich statt Rohwert:** Jeder winkel-/radiusbezogene Parameter wird in den Zielkorridor abgebildet, bevor er die Geometrie steuert, z. B.
  - effektive Öffnung $\theta_{\text{eff}} = \text{clamp}(\theta_{\text{target}} \cdot f_{\text{BOT}}(Q_1, Q_2),\; 26^\circ,\; 70^\circ)$,
  - effektiver Biegefaktor $\lambda_{\text{eff}} = \min(\lambda_{\text{DNA}},\; \lambda_{\max}(\text{lokaler Platz}))$ mit Untergrenze `1.35` — d. h. großzügige Bögen dort, wo Platz ist, nie unter die harte Grenze.
  - Glatte Sättigung (`softclamp` per tanh oder SmoothStep), damit der GP stetige Antworten sieht.
- **Bauraum-Kapazität:** Vor der Knotenoptimierung je Ring-Sektor prüfen, ob die Summe der Rohrbreiten (inkl. Teardrop-Höhe, Wand, Gap) in den lokalen Querschnitt passt (`2·φ_keepIn`). Wenn nicht: Gabelung **vor** den Engpass verlegen (zwei schlanke statt einem dicken Rohr) oder Rohre übereinander staffeln (Z-Versatz). Das ist die vorhandene Idee aus `v4.1` Baustein 4.2, jetzt aber mit harter Kapazitätsbilanz.
- **Erst danach Suchraum-Grenzen prüfen:** Nur wenn der Atlas nach B3–B5 zeigt, dass eine Parameterecke physikalisch unerreichbar ist (z. B. `BaseChannelScale > 1.15` mit `MinBendRadiusRatio > 2.3`), werden die Grenzen in `project.json` verengt. Jede Verengung mit Atlas-Zahlen in Abschnitt 9 begründen. Kandidaten (nur Hypothesen!): `TargetBranchAngleDeg` max `62 → 55`, `BaseChannelScale` max `1.22 → 1.15`.
- Effektive Werte (`Effective_BranchAngleDeg`, `Effective_BendRatio`, `SplitXMm`) als `PassiveParameters` ausgeben (Transparenz, Auswertung).

**Nicht tun:** Parameter-Kopplungen verstecken, die eine DNA-Achse wirkungslos machen — der Test `All_11_Parameters_Induce_NonZero_Geometry_Sensitivity_Around_Mid` muss grün bleiben.

### B7 — Deterministische Reparatur-Leiter + Sicherheitsnetz + Grund-Codes

**Problem:** Auch mit B3–B6 bleiben seltene Fälle. Die Engine darf dann weder defekte Geometrie ausliefern noch „einfach durchfallen“.

**Empfohlen (Leiter, jede Stufe nur bei Gate-Verletzung, alles deterministisch):**

| Stufe | Maßnahme (interne Stellgrößen, **keine** Gate-Änderung) | Erwarteter Anteil |
| :--- | :--- | :--- |
| 0 | Normaler Lauf | ≥ 97 % |
| 1 | Lokale Reparatur an der schlimmsten Stelle (ReasonCode-spezifisch): Gabelung → `θ_eff −8°` und Knoten entlang `T_in` verschieben; Bend → Ecke zusammenfassen/λ lokal erhöhen; Gap → Spreizrichtung drehen; Clearance → Ecke versetzen | +1,5 % |
| 2 | Globale Entspannung: Knotenabstände `+25 %`, Kapazitätsreserve `+15 %`, alle Zielkorridore um eine Sicherheitsstufe enger | +0,8 % |
| 3 | Topologie-Alternative: benachbarte Baumtopologie (NNI-Tausch an der schlimmsten Gabelung) bzw. Wasserscheide um ±1 Auslass verschieben | +0,2 % |
| 4 | **Sicherheitsnetz Homotopie:** im normierten Parameterraum $x_t = x_{\text{Base}} + t\,(x - x_{\text{Base}})$, größtes gültiges $t$ per 6-Schritt-Bisektion | ≤ 0,5 % |

- **Umgang mit Stufe 4 im Optimierer: entschieden, siehe Abschnitt 10 Punkt 2** (gültige, sinnvoll neue Projektionen werden gerechnet; Fast-Base-Fälle und Duplikate nicht). Base muss dafür an **allen** Gates ≥ 10 % Reserve haben (eigener Test).
- Jede Stufe schreibt `RepairStage` und `ReasonCode` in `PassiveParameters`; Atlas-CSV zählt sie mit.
- Laufzeitbudget: Leiterstufen nutzen das bereits gebaute Gitter/SDF-Cache (kein Neuaufbau), Ziel p95 < 250 ms.

**Nicht tun:** Zufällige Neustarts (Seed-Variation) — macht die Engine nichtdeterministisch und den GP unruhig.

### B8 — Querschnittsprofil einschaltbar (Kreis / Teardrop / Ellipse) + Baurichtung (O6)

**Empfohlen:**
- `OptimizationTargets` in `project.json` (sind Float-Werte):
  - `CrossSectionProfile`: `0 = SmoothTeardrop45`, **`1 = Circular` (Default, Nutzerentscheidung Abschnitt 10)**, `2 = Elliptical` (Ellipse ohne Dach, nutzt `CrossSectionAspect`). Der Code-Default in `StatorCoolingRingTargets` (fehlender Key) ist ebenfalls `Circular`.
  - `BuildDirectionX/Y/Z` (Default `0/0/1`), normiert; bei Länge 0 → `+Z`.
- `StatorCoolingRingTargets.FromProject` liest beides; ein **einziges** `CrossSectionSpec`-Objekt (Profil, Baurichtung, Aspect) wird durch **alle 21 Aufrufe** gereicht: Engine (A*-Clearance-Radius, PBD-Hülle, Gap-Prüfung, SDF-Projektion, Packaging-Report), `TopologyBuilder` (Sweeper, `:346`), `SolidBuilder` (Wandstärken-Offset), Hydraulik (B9).
- Bei `Circular`: `CrossSectionAspect` wird ignoriert (Aspect = 1). Der Sensitivitätstest überspringt diese Achse dann bewusst, und `effective-config.json` vermerkt „CrossSectionAspect inactive (Circular)“. Für den Optimierer: Parameter bei `Circular` aus `ParameterBounds` entfernen (10D) — Hinweis in `docs/` bzw. README des Projekts.
- Tests: (1) Kreisprofil liefert über 360° exakt `r` (Abweichung < 1e-5), (2) Engine-Hüllen schrumpfen bei `Circular` nachweislich (Teardrop-Höhe 1,30·r → 1,0·r), (3) Atlas läuft für **beide** Profile — Zielwerte aus Abschnitt 2 gelten für beide.
- Kurz in der Projekt-README erklären, wann welches Profil sinnvoll ist (FDM/PLA wie beim Nutzer: Kreis, Decke wird überbrückt — **Default**; SLS/MJF: Kreis ideal; SLA: meist Kreis; LPBF/SLM ab ca. 6–8 mm Ø: Teardrop).

### B9 — 1D-Hydraulik mit echter Querschnittsfläche und echtem Abzweigwinkel (O7, O8)

**Empfohlen:**
- **Fläche und hydraulischer Durchmesser je Profil:** $A = \tfrac{1}{2}\oint r(\theta)^2\,d\theta$, $P = \oint \sqrt{r^2 + (dr/d\theta)^2}\,d\theta$, $D_h = 4A/P$, numerisch mit 72 Stützstellen aus `EvaluateTeardropCrossSectionRadius`. Ergebnis als Faktoren $A/(\pi r^2)$ und $D_h/(2r)$ in einer kleinen Tabelle über (`aspect`, `horizWeight`) cachen (z. B. 9 × 11 Stützstellen, bilinear) — Laufzeit vernachlässigbar.
- Geschwindigkeit $v = Q/A$, Reynolds- und Reibungsterme mit $D_h$; Krümmerverlust mit $R_c/D_h$.
- **Abzweigverlust mit dem gemessenen Umlenkwinkel** $\delta_i$ (gleiche Definition wie das Gate, Tangente am Austritt der Gabelungs-Vorlage) statt Starttangente. Empfohlene Form (Trennstrom, Idelchik Kap. 7, vereinfacht):
  $$\zeta_i = A_\zeta\left[1 + \left(\frac{v_i}{v_0}\right)^2 - 2\,\frac{v_i}{v_0}\cos\delta_i\right]$$
  mit $A_\zeta \approx 0{,}6\text{–}1{,}0$ für gerundete Gabelungen (Startwert `0.8`, später mit CFD aus R.11 kalibrieren). Bezug auf den Staudruck im Kindast.
- Test: Teardrop-Flächenfaktor liegt bei Aspect 1 im erwarteten Bereich (`≈ 1,05–1,08`), Kreis exakt `1,0`; Abzweigverlust steigt monoton mit $\delta$; Base-Δp ändert sich gegenüber `v4.1` plausibel (Größenordnung einige Prozent, dokumentieren).

### B10 — Ehrlicher Querschnitts-Nachweis senkrecht zur Mittellinie (O9)

**Empfohlen:**
- Test `FluidVoxel_CrossSections_Match_Analytic_Profile` (Trait `Category=Voxel`, braucht PicoGK): Für `Base`, `Mid` und je Profil (Teardrop, Kreis):
  - Je Kante Stationen alle `3 mm`, **ausgenommen** Gabelungszonen (bis Trennpunkt + `1·D`) und End-Fades an Ports.
  - An jeder Station RMF-Frame $(\mathbf{T}, \mathbf{N}, \mathbf{B})$ der Kante; in der Ebene ⊥ $\mathbf{T}$ 72 Strahlen vom Mittelpunkt nach außen, Wandabstand per `Voxels.bRayCastToSurface` (falls in PicoGK verfügbar, sonst Bisektion über `bClosestPointOnSurface`/Inside-Abfrage).
  - Vergleich mit $r_{\text{soll}}(\theta)$ aus `EvaluateTeardropCrossSectionRadius`.
- Kennzahlen und Grenzen (Voxel `0,4 mm`): RMS-Abweichung ≤ `0,6 · Voxelgröße`, Maximum ≤ `1,5 · Voxelgröße`; bei Kreisprofil zusätzlich Rundheit (max − min Radius) ≤ `2 · Voxelgröße`. Grenzen relativ zur Voxelgröße formulieren (bei `0,3 mm` automatisch strenger).
- Plot `scripts/plot_cross_section_proof.py` (oder C#-Export → Python): 6 repräsentative senkrechte Schnitte (gerade Strecke, enger Bogen, steigender Abschnitt, kurz vor/nach Trennpunkt, Landebogen) mit Soll-Kontur überlagert + Histogramm der Abweichungen. Ersetzt `cross_section_c1_proof.png`; im alten Plot vermerken, dass es ein schräger Schnitt war.
- Zusätzlich ein Schnitt **genau am Gabelungsanfang** zur Bestätigung der Vermutung „zwei überlagerte Profile“ (für den Nutzer).

### B11 — Mesh-Tauglichkeit vor dem Meshing & Mesh-Ausbeute auf `BIC_12` (O11)

**Problem:** Eine geometrisch gültige Geometrie kann trotzdem in `snappyHexMesh` scheitern (zu enge Spalte relativ zur Zellgröße, dünne Wände, Port-Flächen, `locationInMesh` an falscher Stelle).

**Empfohlen:**
- **Mesh-Readiness-Gate (pre-CFD, aus `effective-config.json` abgeleitet):** Zellgröße am Rohr $h$ aus dem aktiven Preset; Prüfungen: kleinster Kanaldurchmesser ≥ `8·h`, kleinster Gap zwischen Rohren ≥ `3·h` (sonst verschmilzt snappy die Rohre), Port-Flächen planar und vollständig (`Area ≥ 85 %`, vorhanden), `FixedFluidSeedPoint` liegt mit ≥ `2·h` Abstand innerhalb des Fluids (pro Design prüfen, nicht nur für Base).
- **Mesh-Funnel-Lauf auf `BIC_12`:** 60 Halton-Designs (aus dem Atlas, gültig nach G1) nur bis `checkMesh` (kein Solver). Ergebnis-CSV mit `ReasonCode` je Fehler (`SnappyFailed`, `checkMeshFailed: <Fehlerart>`, `MultipleRegions`, `PortPatchMissing`).
- **Mesh-Retry-Leiter (nur in `src/projects/StatorCoolingRing/` bzw. projektspezifischer Konfiguration, Core unverändert):** Retry 1 = Oberflächen-Refinement-Level `+1` im Gap-Bereich bzw. global; Retry 2 = alternativer `locationInMesh` (Einlassachse, `X = −100` und `X = −80`); Retry 3 = gröbere `featureAngle`. Falls die Retry-Logik einen Core-Eingriff bräuchte: **nicht** umsetzen, sondern als Punkt für `AP 4.4` im Plan notieren und die Retry-Variante über Projektkonfiguration lösen.
- Ziel: ≥ 98,5 % beim ersten Versuch, 100 % nach Retry (Abschnitt 2).

### B12 — CFD-Kurzcheck & Abgleich 1D ↔ CFD auf `BIC_12` (O12)

**Empfohlen:**
- 5 Designs: `Base`, `Mid`, `HighBundling_Asym4_8`, `DirectShortPaths_AlphaHigh`, `BalancedLongShort_BetaHigh`; Preset `Internal3D/StandardRans`; Kreisprofil (Pflicht, Default), zusätzlich Teardrop nur für Base (Vergleich).
- Kennzahlen: Konvergenz laut Konvergenzrichter, Massenbilanz, Auslass-Volumenstrom-Ungleichverteilung (CV), Gesamt-Δp.
- Abgleich: Rangkorrelation (Spearman) der 12 Pfad-Widerstände aus 1D gegen CFD-Auslassströme; Ziel ρ ≥ 0,7. Ergebnis kalibriert $A_\zeta$ aus B9 (ein Faktor, kein Overfitting).
- Danach **visuelle Nutzer-Freigabe** mit Paket: Übersicht 4–6 Morphologien, Nahaufnahmen Gabelungen/Landebögen, senkrechte Querschnitte (B10), Atlas-Zusammenfassung.

### B13 — Stetigkeit und Vielfalt für den Optimierer

**Empfohlen:**
- Test `Parameter_Sweeps_Are_Continuous` (Trait `Stress`): je Parameter 41 Punkte durch Base und Mid; je Metrik Sprünge zählen (Sprung = Änderung > 25 % der Spannweite zwischen Nachbarpunkten). Zulässig sind Sprünge nur bei Topologiewechsel (`UpperCount` ändert sich, NNI-Tausch, Leiterstufe ≥ 3) — diese werden gezählt und ausgegeben, Ziel: ≤ 3 Topologiewechsel je Sweep.
- Diversitäts-Kennzahlen über Halton-200 (vor/nach `v4.2` vergleichen): Anzahl verschiedener Baumtopologien, Streuung von Gesamtlänge, max. Höhe, mittlerem Gabelungsort (Abstand zum Einlass), `MeanPairwiseCenterlineSpreadMm`. Ziel ≥ 85 % des `v4.1`-Werts (K8).

---

## 5. Arbeitspakete (`AP 4.3a-R`) — in dieser Reihenfolge

Ausführung bevorzugt im `/delegate`-Modus. Worker-Empfehlung je Paket in Klammern (`H` = haiku-worker, `S` = sonnet-worker, `SV` = Supervisor selbst). Nach jedem Paket: Build, Tests, Abschnitt 9 fortschreiben.

- [x] **R.0 — Plan-Hygiene & Machbarkeitsatlas (B0)** *(erledigt 27.11.: `StatorCoolingRingAtlas(Tests).cs`, `scripts/plot_vascular_atlas.py`, Baseline unter `results/StatorCoolingRing_v4_2_atlas/v4_1_baseline/`)* *(S für Code, SV für Auswertung)*
  - `FeasibilityAtlas` + Halton-Generator + CSV + `scripts/plot_vascular_atlas.py`.
  - Atlas für `v4.1`-Stand laufen lassen (Teardrop). **Ergebnis hier in Abschnitt 9 eintragen**: Fehler je Gate, Top-Parameter-Korrelationen, Ort der schlimmsten Verletzung. Hypothesen aus B0 bestätigen oder verwerfen.
  - *Abnahme:* CSV + 3 Plots unter `results/StatorCoolingRing_v4_2_atlas/v4_1_baseline/`.
- [x] **R.1 — Einheitliche Grenzwerte & ehrliche Tests (B1)** *(erledigt: `VascularQualityLimits`, `VascularGateEvaluator`, Constraints aus derselben Liste, Single-Source-Test, Stress-Test mit Gesamtquote — Rohziel ≥ 99 % als `Skip` markiert, nicht abgesenkt)* *(H für Literal-Ersatz, S für Teststruktur)*
  - `VascularQualityLimits`; Constraints/Report/Tests umstellen; Stress-Test mit Gesamtquote; Single-Source-Test.
  - *Abnahme:* Tests kompilieren; Stress-Test ist **erwartungsgemäß rot** (1,5 %) — das ist jetzt ehrlich. Für die Zwischenzeit mit `Skip = "v4.2 R.9 target"` markieren, **nicht** Grenze senken.
- [x] **R.2 — Querschnittsprofil-Schalter + Baurichtung + Hydraulik-Fläche (B8, B9)** *(erledigt: `CrossSectionSpec`, Profile 0/1/2, `BuildDirectionX/Y/Z`, Kreis-Default, 10D-DNA; Hydraulik mit A/D_h-Faktoren und Abzweigverlust mit gemessenem Austrittswinkel)* *(S)*
  - `CrossSectionSpec` durch alle 21 Aufrufe; `project.json`-Keys; Hydraulik mit $A$, $D_h$ und Abzweigwinkel am Austritt.
  - `project.json` auf **Kreis-Default + 10D-DNA** umstellen (Abschnitt 10), betroffene Tests auf „alle aktiven Parameter“ anpassen.
  - *Abnahme:* neue Tests grün; Atlas für **Kreisprofil** laufen lassen (zeigt, wie viel Machbarkeit allein der Platzgewinn bringt) — ab hier ist das Kreisprofil die Referenz aller weiteren Atlas-Läufe.
- [x] **R.3 — Adaptiver Einlass-Verteiler (B3)** *(erledigt: X_split-Suche in [−87,5; −72], Verteilergerade zielt auf den ersten Auslass, Front-Fenster aus exakter Gegenseiten-Separation; `Mid` 6/6 roh grün, Öffnung 62,1° ≤ 70°)* *(S, Design-Vorgabe SV)*
  - *Abnahme:* `Mid` 6/6 grün mit Öffnung ≤ 70° und Bend ≥ 1,35 am Knoten 1; Hex-Clearance ≥ 2,0 mm; Atlas: Anteil `JunctionOpening@Node1` → 0.
- [x] **R.4 — Gabelungs-Vorlage (B4)** *(umgesetzt als Teil des konstruktiven Kerns `StatorCoolingRingFilletRouter.cs`; alte Gabelungs-Pässe gelöscht. Abnahme „alle Gabelungen im Korridor“ noch nicht erreicht, s. 9.4)* *(S, in zwei Teilen: R.4a Vorlage + Unit-Tests der Formeln, R.4b Einbau in PBD und Deaktivieren der alten Gabelungs-Pässe)*
  - *Abnahme:* an **allen** Gabelungen aller Atlas-Designs: Öffnung, Umlenkung, $R_c/D$ innerhalb der Zielkorridore; `dot(T_in, T_child(0)) = 1.000`; keine Regression bei Gap/SelfInt.
- [x] **R.5 — Fillet-Routing der Kanten (B5)** *(umgesetzt: Eck-Polylinien mit exakten Ausrundungen + Eckzusammenfassung, Spuren mit Constraint-Relaxation; 31 alte PBD/Spline/Nach-Pass-Methoden gelöscht; `HighBundling_Asym4_8` grün)* *(S, in Teilen: R.5a Ausrundung + Eckenzusammenfassung, R.5b Kollisions-Versatz + Ausgleichslappen, R.5c PBD auf Ketten-Freiheitsgraden + Entfernen der Nach-Pässe)*
  - *Abnahme:* `HighBundling_Asym4_8` grün (e21 ohne Knick, `ExTurn ≤ 150°`); Atlas: `BendRadius`- und `ExTurn`-Fehler < 0,5 %.
- [ ] **R.6 — Absichts-Abbildung & Kapazitätsbilanz, dann ggf. Grenzen verengen (B6)** *(teilweise: Intent-Mappings für Öffnung, λ, α, Split-Bias, Überführung; keine Suchraum-Verengung vorgenommen — Atlas-Beleg steht aus)* *(SV entscheidet, S setzt um)*
  - Atlas neu; nur bei nachgewiesener physikalischer Unerreichbarkeit `ParameterBounds` verengen, mit Zahlen in Abschnitt 9.
  - *Abnahme:* G0 ≥ 97 % (Halton-2000) für das Kreisprofil (verbindlich); Teardrop-Wert dokumentiert.
- [x] **R.7 — Reparatur-Leiter, Homotopie-Netz, Grund-Codes (B7)** *(umgesetzt: 7 deterministische Varianten Stufe 1–2, NNI-Normalisierung als Stufe 3 per Konstruktion, Homotopie Stufe 4 mit 6-Schritt-Bisektion; `RepairStage`/`ReasonCode`/`HomotopyT`/`Effective_*` als PassiveParameters; Annahme t ≥ 0,5 als Pre-CFD-Constraint. Abnahme G1 ≥ 99,5 % und p95 < 250 ms nicht erreicht)* *(S)*
  - *Abnahme:* G1 ≥ 99,5 % (Halton-2000), ≥ 98 % (2.048 Ecken), G2 = 0 Defekte ausgeliefert; Base-Reserve ≥ 10 % an allen Gates; p95 < 250 ms.
- [ ] **R.8 — Senkrechter Querschnitts-Nachweis & visuelles Prüfpaket (B10)** *(S für Test/Export, SV prüft Plots)*
  - *Abnahme:* Abweichungsgrenzen aus B10 erfüllt; neue Plots unter `results/StatorCoolingRing_v4_2_preview/`; Nutzer-Frage zum Mittelschnitt beantwortet.
- [ ] **R.9 — Stress-, Stetigkeits- & Vielfalts-Suite (B13, Abschnitt 7)** *(teilweise: Atlas Halton/Ecken/Zufall + Diversitätskennzahlen; Stetigkeits-Sweeps fehlen)* *(S)*
  - Stress-Test (Zufall-200) wieder aktiv mit Gesamtquote ≥ 99 % (≤ 2 Fehler); Halton-2000/Ecken/Sweeps/Diversität als `Category=Stress`.
  - *Abnahme:* alle Zielwerte G0/G1/G2/Leistung/Vielfalt aus Abschnitt 2; **alle** Unit-Tests grün (bisher 21/23 → vollständig grün, inkl. neuer Tests).
- [ ] **R.10 — Mesh-Readiness-Gate & Mesh-Funnel auf `BIC_12` (B11)** *(S für Gate/Skript, SV für Serverlauf-Auswertung)*
  - *Abnahme:* Mesh ≥ 98,5 % erster Versuch, 100 % nach Retry; jeder Fehler mit `ReasonCode`.
- [ ] **R.11 — CFD-Kurzcheck, 1D-Kalibrierung & Nutzer-Freigabe (B12)** *(SV)*
  - *Abnahme:* CFD ≥ 97 % konvergiert (bei 5–6 Läufen: alle), ρ ≥ 0,7, E2E-Schätzung ≥ 96 %, **visuelle Freigabe des Nutzers dokumentiert**. Danach: Freigabe für `AP 4.3b` (Großlauf) und `AP 4.4`.

**Iterationsregel:** Nach R.3, R.4, R.5 jeweils Atlas laufen lassen und das Fehlerhistogramm in Abschnitt 9 eintragen. Wenn ein Baustein die erwartete Fehlerklasse nicht um ≥ 80 % reduziert: anhalten, Ursache mit den Top-20-Designs analysieren, erst dann weiter (nicht blind den nächsten Baustein stapeln).

**Abbruch-/Eskalationsregel:** Wenn nach R.7 G1 < 99,5 % bleibt, entscheidet der Nutzer zwischen (a) Suchraum weiter verengen (mit Atlas-Beleg), (b) Kreisprofil als Default, (c) zusätzlicher Topologie-Freiheitsgrad (z. B. Verteiler-Sattel aus B3-Alternative). Kein stilles Lockern von Gates.

---

## 6. Harte Abnahmekriterien `v4.2` (alle gleichzeitig)

1. **K1 Geometrie-Gültigkeit:** G0 ≥ 97 % / G1 ≥ 99,5 % auf Halton-2000, G1 ≥ 98 % auf allen Ecken des aktiven Suchraums (10D bei Kreis: 1.024; 11D bei Teardrop/Ellipse: 2.048), Zufall-200 (Seed 42) ≥ 99 % roh; G2: **0** ausgelieferte Defekte. **Verbindlich für das Kreisprofil (Default)**; Teardrop gemessen und dokumentiert, nicht blockierend.
2. **K2 Strömungsgüte überall:** `MinBendRadiusRatio ≥ 1.25`, `MaxJunctionTurnAngleDeg ≤ 60°`, Öffnung `[22°, 75°]`, `MaxTaperSlope ≤ 0.35`, `MaxExcessTurnAngleDeg ≤ 150°` je Kante, `MaxNormalizedTortuosity ≤ 1.0`, Gap ≥ 1,5 mm, SelfInt/Cross/Sliver = 0 — gemessen auf genau der Kurve, die gesweept wird.
3. **K3 Grenzwerte an genau einer Stelle** (`VascularQualityLimits`), Single-Source-Test grün; keine Testschwelle weicher als das Gate.
4. **K4 Alle Unit-Tests grün**, inkl. `Mid` 6/6 und `HighBundling_Asym4_8`; `--smoke-test` PASS (wasserdicht, `11/11 EFFECTIVE`).
5. **K5 Profil-Schalter:** `CrossSectionProfile` (0/1/2, **Default 1 = Kreis**) und `BuildDirection` aus `project.json` wirken in Engine, Sweeper, Solid, Hydraulik; Kreisprofil über 360° exakt rund; Standard-DNA 10D (ohne `CrossSectionAspect`).
6. **K6 Ehrliche Nachweise:** Senkrechte Querschnitte erfüllen B10-Grenzen; Hydraulik nutzt echte Fläche/D_h und Austritts-Umlenkwinkel.
7. **K7 Pipeline-Ausbeute:** Mesh ≥ 98,5 % / 100 % nach Retry; CFD-Kurzcheck konvergiert; E2E-Schätzung ≥ 96 %; jeder Fehler mit `ReasonCode`.
8. **K8 Vielfalt & Stetigkeit:** Diversitäts-Kennzahlen ≥ 85 % von `v4.1`; Parameter-Sweeps stetig (≤ 3 Topologiewechsel je Sweep); alle 11 (bzw. 10 bei Kreis) Parameter wirksam.
9. **K9 Leistung:** Mittel < 100 ms, p95 < 250 ms, p99,9 < 800 ms (Release, inkl. Leiter).
10. **K10 Nutzer-Freigabe** (visuell) dokumentiert in Abschnitt 9.

---

## 7. Testmatrix

| Test | Kategorie | Dauer (ca.) | Inhalt |
| :--- | :--- | :--- | :--- |
| Bestehende 23 Tests | Standard | < 1 min | unverändert, Grenzwerte aus `VascularQualityLimits` |
| `Limits_Are_Single_Source_Of_Truth` | Standard | s | keine Grenzwert-Literale außerhalb `VascularQualityLimits` |
| `DesignSpace11D_Random200Sample_StressTest` | Standard | ~20 s | **Gesamtquote** `IsFeasible` ≥ 99 % roh, Laufzeit |
| `JunctionTemplate_*` | Standard | ms | Formel-Garantien Öffnung/Umlenkung/R_c/Trennpunkt |
| `FilletRouting_*` | Standard | ms | Ausrundung, Eckenzusammenfassung, Kollisionsversatz |
| `InletManifold_Mid_Symmetric_Split` | Standard | ms | Knoten 1 bei 6/6 |
| `CrossSection_Profile_Switch_*` | Standard | ms | Kreis exakt, Teardrop-Flächenfaktor, Hüllen |
| `Hydraulics_Uses_Real_Area_And_Exit_Angle` | Standard | ms | B9 |
| `Base_Has_10pct_Margin_On_All_Gates` | Standard | ms | Voraussetzung Homotopie |
| `FluidVoxel_CrossSections_Match_Analytic_Profile` | Voxel | ~1 min | B10 |
| `FeasibilityAtlas_Halton2000` | Stress/Atlas | ~4 min | G0/G1, CSV |
| `FeasibilityAtlas_AllCorners2048` | Stress/Atlas | ~4 min | G1 Ecken |
| `Parameter_Sweeps_Are_Continuous` | Stress | ~1 min | B13 |
| `Diversity_Not_Collapsed` | Stress | ~30 s | K8 |
| Mesh-Funnel (60) | Server `BIC_12` | Stunden | B11 |
| CFD-Kurzcheck (5–6) | Server `BIC_12` | Stunden | B12 |

Aufruf lokal z. B. `dotnet test --filter "Category=Stress"`; Standardlauf schließt `Stress`, `Atlas`, `Voxel` aus. Im Repo existieren bereits `[Trait("Category", "Integration")]`, `"OpenFoam"` und `"PythonOpt"` — die neuen Kategorien nach demselben Muster anlegen und im CI-/Standard-Filter (`Category!=...`) ergänzen.

---

## 8. Risiken & Gegenmaßnahmen

| Risiko | Gegenmaßnahme |
| :--- | :--- |
| Gabelungs-Vorlage + Fillet-Routing verändern die Optik, die der Nutzer gut findet | Vorher/Nachher-Plots nach R.4 und R.5 dem Nutzer zeigen; Diversitäts-Kennzahl K8; λ_target großzügig (Bögen eher weiter) |
| Bogen-Gerade-Ketten wirken „technischer“ als Splines | Optional Klothoiden-Übergänge (B5.5); `voxSmoothen` bleibt; Entscheidung nach Sichtprüfung |
| Leiter erzeugt Sprünge in der GP-Antwort | Stufe 0 ≥ 97 % anstreben; Stetigkeitstest B13; Leiterstufe als Passive-Parameter sichtbar |
| Laufzeit steigt durch Leiter/Atlas | Cache für Gitter/SDF wiederverwenden; Leiter nur bei Verletzung; Budget K9 |
| Ring-spezifische Lösungen (Einlass-Verteiler) verhindern `AP 4.4` | Verteiler generisch als „Wurzel-Gabelung mit verschiebbarer Position entlang Port-Tangente“ formulieren |
| Mesh-Retry braucht Core-Änderung | Nicht umsetzen, als `AP 4.4`-Punkt notieren; projektspezifische Konfiguration nutzen |
| Kreis-Default verdeckt Schwächen, die bei Teardrop (späteres LPBF) auftreten | Atlas misst Teardrop bei jedem Lauf mit und dokumentiert G0/G1; Regressionen dort im Protokoll vermerken |
| Nach-Pässe werden „sicherheitshalber“ behalten und stören weiter | Regel aus Prinzip 1: jeder verbleibende Nach-Pass braucht einen Atlas-Beleg, dass er nötig ist und nichts bricht |

---

## 9. Übergabe- & Erfahrungsprotokoll (nach jedem Paket fortschreiben)

### 9.1 Übernommene Lernpunkte aus `v4.1` (gelten weiter)
1. SmoothStep-Taper: $L_{\text{taper}} \ge 4{,}5\,|r_p - r_i|$ garantiert $|dr/ds| \le 0{,}335$.
2. Sehne halbiert den Tangentenwinkel — Winkel immer an echter lokaler Tangente messen.
3. Umweg-Maß `ExTurn` pro Kante (tiefeninvariant), nicht über den Pfad summiert.
4. Punktweises SDF-/Gap-Verschieben auf feinen Splines erzeugt Knicke — Freiheitsgrade grob halten (→ B5).
5. Core-Feature-Freeze einhalten.

### 9.2 Code-Anker (Stand 26.11.2026, Zeilen können wandern)
- Pipeline: `BuildVascularNetwork` `StatorCoolingRingVascularEngine.cs:292`; Einlass-Split-Klemmung `:345–353`.
- Gabelungsmessung im Report: `EvaluateAnalyticalPackaging` `:462`, Gabelungsblock `:617–660`.
- Gabelungs-Pässe: `ApplyBifurcationAngleProjection` `:2767`, `ApplySmoothPeelOffArc` `:2922`, `ApplyFineBifurcationTangentClamp` `:4204`, `SteerFinePeelOffWindow` `:4286`, `EnforceControlPolygonBifurcationCone` `:4329`.
- Spline & Nach-Pässe: `EvaluateFinalC2Splines` `:3643`, `ApplyTargetedArcCurvatureFinish` `:4003`, `ApplyCosineBellCurvaturePass` `:4439`, `ApplyFineEdgeGapGuard` `:4504`, `ApplyCosineBellSdfProjection` `:4653`.
- String-Pulling: `StringPullPolyline` `:5161`, `IsChordClear` `:5189`; A*: `RunMultiRadiusAStar` `:2208`.
- Hydraulik: `ComputeTreeHydraulicsAndBalance` `:4773`, `ComputeTreeHydraulicsCore` `:4843`.
- Querschnitt: `EvaluateTeardropCrossSectionRadius` `:208`; Sweeper `StatorCoolingRingTopologyBuilder.cs:346`; Enum `StatorCoolingRingTypes.cs:354`.
- Gates: `StatorCoolingRingGeometryConstraints.cs:84–107`.
- Tests: Base/Mid `StatorCoolingRingTests.cs:105`, Showcase `:251`, Stress `:333`.

### 9.3 Fortschritt
- *(26.11.2026)* Plan erstellt; Vorgänger-Pläne nach `.old/` verschoben. Nächster Schritt: **R.0**.
- *(26.11.2026)* Nutzerentscheidungen eingetragen (Abschnitt 10): Kreisprofil als Default (FDM/PLA), 10D-Standard-DNA; Sicherheitsnetz-Fälle werden gerechnet, wenn gültig und sinnvoll neu ($t \ge 0{,}5$, kein Duplikat, Mesh-Readiness ok).
- *(27.11.2026)* **Umsetzung R.0–R.7 (Kern), Teile von R.8/R.9.** Was gebaut wurde (Code-Anker in 9.2 sind veraltet, neu: 9.6):
  1. **R.0 Atlas**: `tests/FluidForge.Tests/StatorCoolingRingAtlas.cs` (Halton/Ecken/Zufall, parallele Auswertung, CSV mit Werten, normierten Margins, erster/schlimmster Fehler, Ort, Laufzeit, Leiterstufe, Grund-Code, Topologie-Signatur), `StatorCoolingRingAtlasTests.cs` (`Category=Atlas`, Env `FF_ATLAS_LABEL`, `FF_ATLAS_PROFILE`), `scripts/plot_vascular_atlas.py` (Gate-Balken, Gate×Parameter-Dezil-Heatmap, Ort, Top-20). Baseline `v4_1_baseline/` (Teardrop): **G0 = 2,05 %** (Halton-2000), 1,5 % (Zufall-200), **0 %** (2.048 Ecken). Hypothesen aus B0 bestätigt (Öffnung am Split, Bend an Junction-Übergängen) — aber die Fehler waren breit verteilt (Bend 97,5 %, Öffnung 53 %, Sliver 43 %, ExTurn 38 %, Turn 34 %, Cross 28 %) → Entscheidung: Phase 3 komplett ersetzen statt reparieren.
  2. **R.1**: `VascularQualityLimits` (Gates + Zielkorridore), `VascularGateEvaluator` (17 Gates, eine Definitionsliste für Report-`IsFeasible`, Constraints, Atlas, Tests), `VascularReasonCodes`, `VascularDefectLocations` im Report. Tests prüfen exakt die Gate-Grenzen; Single-Source-Test.
  3. **R.2/B8/B9**: `CrossSectionSpec` (Profil 0/1/2, Baurichtung, Aspect=1 bei Kreis) durch Evaluator, Clearance-Helfer und Sweeper; `project.json` Kreis-Default, **10D-DNA** (`CrossSectionAspect` aus Bounds **und** BaseParameters entfernt — Framework-Regel „jeder BaseParameter hat Bounds“, Code-Default 1,0). Hydraulik: Fläche/D_h-Faktoren je Profil (72-Punkt-Quadratur, Teardrop A/(πr²) im erwarteten Bereich 1,03–1,12), Abzweigverlust $\zeta=A_\zeta[1+(v_0/v_i)^2-2(v_0/v_i)\cos\delta]$ mit gemessenem Austrittswinkel (Gate-Fenster), $A_\zeta=0{,}8$ (CFD-Kalibrierung in R.11 offen).
  4. **R.3–R.5 als ein neuer Kern** `src/projects/StatorCoolingRing/StatorCoolingRingFilletRouter.cs` (Phase 1/2 = Gitter, BOT-Topologie, Murray bleiben): Ausrundungs-Engine (exakte Kreisbögen, Eckzusammenfassung, nie abschneiden), Spuren als Tangentenpolygone, Spurhöhen per **monotoner Constraint-Relaxation** (Fern über Nah, kleinster gemeinsamer Vorfahr), Junction-Vorlage (Ablösung *am Knoten*, Winkel aus Crotch-Geometrie des Gates abgeleitet), Blätter tauchen direkt in die Landeecke oder per S-Abstieg auf eine Landespur, adaptiver Verteiler (X_split-Suche, Richtung auf ersten Auslass), deterministische **NNI-Normalisierung** (erster Auslass hängt am Seitenkopf; Nah-Teilbäume ≥ 3 Auslässe werden rotiert — keine langen Überholungen). 31 alte PBD/Spline/Nach-Pass-Methoden gelöscht (Engine 5.850 → 3.600 Zeilen).
  5. **R.7 Leiter**: Stufe 0 roh; Stufe 1–2: 7 deterministische Varianten nur interner Stellgrößen (Gap-Reserve, Knotenabstand, λ-Deckel, stapelfreie Platzierung); Stufe 3 per Konstruktion (NNI); Stufe 4 Homotopie zur Base (6-Schritt-Bisektion). Generator nutzt `BuildValidatedNetwork` und schreibt `RepairStage`, `ReasonCode`, `HomotopyT`, `Effective_*`; Constraint `HomotopyT ≥ 0,5` für Stufe-4-Ergebnisse (Duplikat-Prüfung braucht Optimierer-Historie → **AP 4.4-Punkt**, Core-Freeze).
  6. **Tests**: alle 1.115 Unit-Tests grün, 1 bewusst übersprungen (`DesignSpace_Random200_RawFeasibility_Meets_V42_Target`, Ziel ≥ 99 % roh — nicht abgesenkt). Neu: `StatorCoolingRingV42Tests` (Single-Source, Profilschalter, Hydraulik B9, Base-Reserve ≥ 10 %, Verteiler 6/6, G1-Junctions/Abtastung), Stress-Test „0 Defekte ausgeliefert“.
  7. **Server-Smoke-Test `bic_09`** (separates Verzeichnis, nur Geometrie): `--smoke-test` **PASS**, 6/6 Proben wasserdicht (Open=0, NonManifold=0), **10/10 Parameter EFFECTIVE**; Min-Ecke korrekt per Homotopie t≈0,37 < 0,5 als `GeometryInfeasible` gemeldet.
- **Ehrliche Bilanz (27.11.2026):** G0/G1-Ziele (97 %/99,5 %) **nicht erreicht** (Kreis: G0 ≈ 48 %, G1 ≈ 63 %, s. 9.4); **G2 = 0 erreicht** (jede Geometrie besteht alle Gates oder wird mit Grund-Code gemeldet). Laufzeit mit Leiter über Ziel (Mittel ≈ 0,4 s unter 8-facher Parallellast, p95 ≈ 1,3 s; roh ≈ 50–70 ms). Vielfalt gesunken (s. 9.4). R.8 (Voxel-Querschnitte), R.10 (Mesh-Funnel), R.11 (CFD-Kurzcheck, Kalibrierung, Nutzer-Freigabe) **nicht begonnen** — R.10/R.11 brauchen lange Serverläufe (auf Wunsch des Nutzers nicht gestartet).
- **Nächste Schritte (Priorität):** (a) verbleibende Roh-Fehler analysieren — dominant: Geschwister-Gap knapp hinter der Crotch-Zone, Knoten-/Auslass-Raum bei großen Radien (BaseChannelScale > 1,1, MurrayExponent < 2,3), Front-Blatt seitlich bei großer Wurzel; (b) R.6: Atlas-belegte Suchraum-Verengung prüfen (Kandidaten: BaseChannelScale max, MinBendRadiusRatio max); (c) Leiter-Laufzeit (Gitter/Topologie zwischen Varianten wiederverwenden); (d) R.8 Voxel-Test; (e) Nutzer-Sichtprüfung `results/StatorCoolingRing_v4_2_preview/`.

### 9.3a Neue Lernpunkte
1. **Erst messen**: Der Baseline-Atlas zeigte breite Fehlerverteilung statt einer dominanten Klasse → Reparieren der PBD-Kette war aussichtslos; Neubau des Kerns war richtig (2 % → ~50 % roh).
2. **Aggregierte Junction-Diagnose** (Fehlerklasse × Knotentyp × Blattmodus über 40 Fehl-Designs) war das wirksamste Werkzeug; Einzelfall-Debugging allein führt im Kreis.
3. **Die Crotch-Regel des Gates erzwingt eine Mindestöffnung** abhängig von den Radien — der Öffnungswinkel ist daher eine abgeleitete Größe (B6), nicht frei aus der DNA.
4. **Knoten nicht beim Bauen schieben**: jeder Schub kaskadiert und frisst Blattraum; Platzierung und Layout iterativ (3 Runden) mit echten Höhen.
5. **Nie fixierte Ecken mit Mindestradius über Absicht (λ_DNA) abschneiden lassen** — Landeecken dürfen lokal bis zum Zielkorridor schrumpfen; Spur-Berührpunkte sind verschmelzbar.
6. **G1 am Knoten über die echte Endrichtung der Elternkante** (nicht über die ideale Spurtangente) beseitigt Junction-Übergangsknicke.
7. Die 10-%-Base-Reserve verlangt engere Zielkorridore (Bend 1,42·D, Taper 0,31) und kostet einige Prozent Roh-Machbarkeit — bewusst akzeptiert (Homotopie-Anker).
8. `OuterRadiusMm` startet am festen Schraubendom (92,2 mm) — keine Design-Größe, aus der Reserve-Regel ausgenommen.

### 9.4 Atlas-Ergebnisse (nach R.0, R.2, R.3, R.4, R.5, R.6, R.7 eintragen)
| Stand | Profil | G0 roh | G1 Leiter | Top-3 Fehler-Gates (Anteil) | Bemerkung |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `v4.1` (R.0) | Teardrop | **2,05 %** (Halton-2000); 1,5 % Zufall-200; 0 % Ecken-2048 | – (keine Leiter) | Bend 97,5 %, Öffnung > 75° 52,8 %, Sliver 43,3 % | breit verteilt; Bend vor allem an Junction-Übergängen (33,5 %) |
| `v4.2` Kern, Zwischenstände | Kreis | 8,2 → 13,9 → 27,1 → 36,9 → 44,0 → **52,7 %** | – | wechselnd (s. 9.3a) | iterativ, Atlas nach jedem Schritt (`dev_core_v1…v14`) |
| `v4.2` final (27.11.) | **Kreis** | **48,05 %** Halton-2000 · **50,0 %** Zufall-200 · **6,45 %** Ecken-1024 | **63,1 %** · **67,5 %** · **17,5 %** (Stufen 1–3); **100 % gültig ausgeliefert** (G2 = 0) inkl. Homotopie (Halton 36,9 %, Ecken 82,5 % per Stufe 4) | Rest-Rohfehler: Geschwister-Gap hinter der Crotch-Zone, Bend an Junction-Austritten, Öffnung/Turn bei engem Knoten-Auslass-Raum | Zielkorridore für 10 %-Base-Reserve verengt (Bend 1,42, Taper 0,31) kostet ~4 Pp.; Laufzeit roh ≈ 50–70 ms, mit Leiter Mittel ≈ 0,46 s / p95 ≈ 1,3 s (8-fach parallel) |
| `v4.2` final | Teardrop (11D, nicht blockierend) | **0,05 %** Halton-2000 · 0 % Zufall-200 · **Base/Mid roh infeasible** | 0,10 % (Homotopie wirkungslos, da Base selbst infeasible) | roh: Sliver-Gap 51 %, Turn 19 %, Bend 12 %, Öffnung 5 %, Höhe 2 % | **Regression ggü. v4.1 (2 %)**: Kern ist auf das Kreisprofil kalibriert (Crotch-/Spurabstände, Tauchgeometrie). Vor einem LPBF-Einsatz zwingend nachziehen (Abschnitt 10 Punkt 1: nicht blockierend, Ziel bleibt G1 ≥ 99,5 %). |

**Roh-Fehlerklassen Kreis (Halton-2000, Anteil aller Designs, aus `ReasonCode|raw:` der Leiter):** Sliver-Gap 34,2 %, Bend 12,8 %, Öffnung zu schmal 3,0 %, Turn 1,2 %, Hindernis 0,6 %. → nächster Hebel: Geschwister-/Nachbar-Abstand hinter der Crotch-Zone (B4-Vorlage mit zweiter Divergenz-Ecke) und Junction-Austritts-Bend.

**Vielfalt (K8), Halton-200, `v4.1` → `v4.2` (Kreis):** Topologien 7 → 7 (100 %), std(Gesamtlänge) 220,7 → 32,5 mm (15 %), std(max. Höhe) 5,47 → 3,64 mm (67 %), std(mittlerer Gabelungsabstand) 12,86 → 1,49 mm (12 %), Spread 11,94 ± 2,35 → 12,45 ± 0,73 mm (std 31 %). **K8 nicht erfüllt.** Einordnung: Ein Teil der v4.1-Streuung stammte aus pathologischen Schleifen/Zickzack (genau das, was die Gates verwerfen); der Rest ist echter Verlust an Formenvielfalt durch die regelmäßige Spur-Konstruktion (Knotenwinkel sind durch Platzbedarf fast festgelegt). Offener Punkt: kontrolliertes Stapel-Budget für „direkte“ Designs (hohes α), radiale Spurvariation, Ausgleichsbögen mit Platz (β wirkt an den kürzesten Front-Pfaden kaum).

### 9.5 Begründete Suchraum-Verengungen (nur mit Atlas-Beleg)
*(leer)*

### 9.6 Code-Anker v4.2 (Stand 27.11.2026)
- Grenzwerte/Gates: `VascularQualityLimits`, `VascularGateEvaluator`, `VascularReasonCodes`, `VascularBuildResult`, `CrossSectionSpec` in `StatorCoolingRingTypes.cs`.
- Pipeline: `BuildVascularNetworkCore` (Engine) → `NormalizeFrontTopology` → `ConstructValidByConstructionGeometry` (`StatorCoolingRingFilletRouter.cs`): `InitializeRoutePlan` → `ComputeLandingFloors` → `PlaceLaneNodeAngles`/`LayoutLaneHeights` (3 Runden) → `BuildAllEdgeGeometry` (`ChooseManifoldAndBuildFront`, `BuildChildrenOfNode` mit `ScoreJunction`, `BuildLeaf`, `BuildFrontFarChild`, `BuildLaneChild`) → `FilletAndSample`.
- Leiter: `BuildValidatedNetwork` + `RepairLadderVariants` (Engine); Generator schreibt `RepairStage`, `ReasonCode`, `HomotopyT`, `Effective_*`; Constraint `HomotopyT ≥ 0,5`.
- Hydraulik B9: `EvaluateSectionFactors`, `EvaluateBranchLossCoefficient`, `ComputeTreeHydraulicsCore`.
- Diagnose: `StatorCoolingRingVascularEngine.SetRouterDebug/GetRouterDebug` (Junction-Scores, PUSH, CLIP), Probe `tests/FluidForge.Tests/StatorCoolingRingDevProbe.cs` (Env `FF_PROBE_HALTON`, `FF_PROBE_PLAN`, `FF_PROBE_GAPS`, `FF_PROBE_RAW`), Plots `scripts/plot_vascular_preview.py`, `scripts/plot_vascular_atlas.py`.

### 9.7 Antworten auf die Nutzerfragen (`Anmerkungen.txt`, 26.11.)
1. **Warum die Dachkante?** Das 45°-Teardrop-Dach ist eine Konstruktionsregel für *Metall*-LPBF, wo Überhänge ohne Stützen absacken. Für FDM/PLA (Nutzerfall) überbrückt der Drucker die wenigen Millimeter Kanal-Decke zuverlässig → **Kreis ist jetzt Default** (`CrossSectionProfile = 1`), Teardrop (`0`) und Ellipse (`2`) per Schalter.
2. **Was ist in AP 4.3 offen?** Siehe 9.3 „Ehrliche Bilanz“ und die offenen Pakete R.6, R.8–R.11.
3. **Warum waren die Schnitte in `cross_section_c1_proof.png` deformiert?** Der Plot schnitt mit einer festen Ebene `X = 0` *schräg* durch die Rohre (Ellipsen-Streckung bis Faktor 1,41 bei 45°), teils am Gabelungsanfang, wo zwei Profile überlagert sind — er belegte die Rundheit nicht. Mit dem Kreisprofil ist der Querschnitt analytisch exakt rund (Test `CrossSection_Profile_Switch_Circular_Is_Exact_And_Default`, 360°, Abweichung < 1e-5 mm); der Voxel-Nachweis senkrecht zur Mittellinie (R.8/B10) steht noch aus.

---

## 10. Entscheidungen des Nutzers (26.11.2026) & offene Punkte

1. **✔ Default-Querschnittsprofil = Kreis (`Circular`).** Begründung des Nutzers: Gedruckt wird mit **PLA (FDM)**; horizontale Decken von mehreren Millimetern Spannweite überbrückt FDM zuverlässig. Industrielle Fertigung (z. B. Metall-LPBF, wo das Teardrop-Dach nötig wäre) ist noch weit entfernt. Konsequenzen:
   - `project.json`: `CrossSectionProfile = 1` (Circular). Teardrop (`0`) und Ellipse (`2`) bleiben per Schalter verfügbar.
   - `CrossSectionAspect` ist beim Kreisprofil wirkungslos → **Standard-DNA wird 10D** (Parameter aus `ParameterBounds` entfernen, `BaseParameters` darf ihn behalten, wird aber ignoriert). Tests, die „11 Parameter“ voraussetzen (`All_11_Parameters_Induce_NonZero_Geometry_Sensitivity_Around_Mid`, `ConfigFiles_And_ProjectWiring_Match_V4_Specification`, `--smoke-test` „11/11 EFFECTIVE“), auf „alle *aktiven* Parameter“ umstellen.
   - **Verbindliche Zielwerte (Abschnitte 2 und 6) gelten für das Kreisprofil.** Für Teardrop werden dieselben Kennzahlen im Atlas gemessen und dokumentiert, sind aber **nicht blockierend** (Ziel ebenfalls G1 ≥ 99,5 %, damit ein späterer Wechsel auf LPBF ohne Neuentwicklung möglich ist).
   - Der Atlas-Ausgangswert (R.0) wird trotzdem mit Teardrop gemessen (aktueller Code-Stand), ab R.2 zusätzlich und danach primär mit Kreisprofil.
2. **✔ Umgang mit Sicherheitsnetz-Fällen (B7 Stufe 4) — Regel nach Nutzerwunsch „gültige Varianten rechnen, aber keine Rechenzeit für Unsinniges“:**
   - Die per Homotopie gefundene Geometrie $x_t$ ist **gültig** (besteht alle Gates) und wird **gerechnet**, wenn sie **sinnvoll neu** ist:
     (a) $t \ge 0{,}5$ (deutlich mehr als „fast Base“), **und**
     (b) normierter Abstand von $x_t$ zu allen bereits bewerteten Designs ≥ `0.05` (keine Doppelrechnung), **und**
     (c) Mesh-Readiness-Gate (B11) bestanden.
   - Sonst: `GeometryInfeasible` mit stetiger Margin `1 − t` → 0,1 s Kosten, keine CFD-Zeit.
   - Die tatsächlich gerechneten Parameter werden als `Effective_<Name>` in `PassiveParameters` geschrieben. In R.7 prüfen, ob die Optimierer-Bridge (Ask/Tell) den Punkt $x_t$ statt $x$ melden kann, **ohne** Core-Änderung; falls nicht, als Punkt für `AP 4.4` notieren (Auswirkung gering, da Stufe 4 ≤ 0,5 % der Fälle).
3. **Offen — $G^2$-Klothoiden (B5.5):** nur bei sichtbarem Bedarf nach der Sichtprüfung von R.5.
