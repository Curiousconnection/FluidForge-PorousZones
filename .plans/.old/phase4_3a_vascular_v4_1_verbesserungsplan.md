# Phase 4.3a-Fix: Grundlegender Verbesserungsplan für den Vaskulären Algorithmus (`v4.1` — Glatte $C^2$-Splines, echte $G^1$-Y-Gabelungen, kürzeste Wege & automatisierungsfähiges Qualitätstor)

> **Status (26.11.2026):** **Umgesetzt (`AP 4.3a-Fix.1–.5` / `v4.1`) — Bereit für visuelle Nutzer-Freigabe; `AP 4.3a-Fix.6` (11D-Box-Feasibility-Boost vor `BIC_12`) als klares Folgepaket dokumentiert** — direkt als Reaktion auf das visuelle & geometrische Review der `v4`-Fluid- und Solid-STLs ([`Anmerkungen.txt`](Anmerkungen.txt)).  
> **Ziel:** Alle identifizierten Geometrie-, Glättungs-, Winkel-, Umweg- und Stützen-Defekte **an der Wurzel** beheben — und zwar **allgemein und problemunabhängig**, sodass der Algorithmus in einer vollautomatischen Optimierungspipeline (`100+` Modelle mit `BoTorch qNEHVI` / `OpenFOAM`) ohne manuelle Einzelprüfung zuverlässig strömungsgünstige, runde, knickfreie Strukturen erzeugt und zugleich maximale kreative Lösungsoffenheit behält.  
> **Architektur-Leitplanke:** Weiterhin strikter **Core-Feature-Freeze** (`src/FluidForge/Core/` und `Solvers/` bleiben unberührt). Umsetzung sauber innerhalb `src/projects/StatorCoolingRing/` & `tests/FluidForge.Tests/`, aber konsequent über abstrakte Port-/SDF-/Qualitäts-Schnittstellen, damit der gesamte `v4.1`-Kern in [`AP 4.4`](phase4_5_vascular_routing_core_engine.md) 1:1 nach `FluidForge.Kernels.Vascular` extrahiert werden kann.

---

## 1. Tiefendiagnose: Exakte Ursachen aller Kritikpunkte aus `Anmerkungen.txt`

Die Untersuchung von `StatorCoolingRingVascularEngine.cs`, `StatorCoolingRingTopologyBuilder.cs`, `StatorCoolingRingSolidBuilder.cs`, `third_party/ShapeKernel/Frames/Frames.cs` sowie der generierten Vorschau-Plots (`results/StatorCoolingRing_v4_preview/`) hat für **jeden einzelnen Kritikpunkt** konkrete, mathematisch nachweisbare Ursachen im Code aufgedeckt:

| # | Beobachtung (`Anmerkungen.txt`) | Nachgewiesene Ursache im Code | Konsequenz für Fluid / Optimierung |
| :--- | :--- | :--- | :--- |
| **K1** | **Rohre „teilweise 4-eckig“, „nichtmal rund“, „scharfe Kanten & Ecken“** | **Kritischer Rechenfehler in `EvaluateTeardropCrossSectionRadius`** (`StatorCoolingRingVascularEngine.cs:231–238`): Die 45°-Dachgerade $r_{\text{roof}} = \sqrt{a^2+b^2}/(\sin\theta + \cos\theta)$ wird bereits ab $\cos\theta > 0$ (Äquator, $90^\circ$) statt erst oberhalb des Tangentenpunkts ($a^2\cos\theta > b^2\sin\theta$, bei Kreisen $45^\circ$) aktiviert! **Numerischer Nachweis ($a=b=R$):** bei $89.9^\circ$ (knapp über Äquator) springt $r/R = \mathbf{1.3294}$, bei $90.1^\circ$ (knapp darunter) stürzt er instantan auf $\mathbf{1.0000}$ ab! Dazu erzeugt `MathF.Min(rRoof, 0.94f * roofScale)` zwei scharfe Kanten am Scheitel. | Jedes horizontale Rohr bekommt **zwei $+33\,\%$-Flügel mit harter $90^\circ$-Stufe am Äquator** + abgeschnittene Dachkante → visuell 4-eckiger Querschnitt mit scharfen Längskanten. Zudem blähte dieser Bug die horizontale PBD-Kollisionshülle fälschlich um $+33\,\%$ auf! |
| **K2** | **Segmente als „fast gerade Balken“ nacheinandergesetzt sichtbar** | `VascularEngine` erzeugt grobe Polylinien (`6..28` Punkte, Abstand `3.5–5 mm`). `StatorCoolingRingTopologyBuilder.cs:295` übergibt sie an `new Frames(points, EFrameType.MIN_ROTATION, ...)`. In `Frames.cs:162–186` fehlt — anders als im `vecTargetX`-Konstruktor — **jegliche Spline-/NURBS-Glättung**: `aGetReparametrizedSpline` interpoliert rein **stückweise linear**, und `aGetTangentDirections()` nutzt rohe Rückwärts-Differenzen (`p[i] - p[i-1]`). `BaseCylinder.SetRadius()` setzt zudem `LengthSteps = 500` und rendert die Gehrungs-Knicke der groben Balken gestochen scharf aus! | Jede Kante ist geometrisch eine Kette **gerader Zylinderstücke mit sichtbaren Knick-Nahtstellen** und springenden Querschnitts-Frames alle `3.5–5 mm`. |
| **K3** | **„Kugel als Gelenk“ an Ecken & Abzweigen** | `StatorCoolingRingTopologyBuilder.cs:181–219` setzt an jedem Bifurkationsknoten explizit eine **Kugel** (`junctionLattice.AddBeam(p ± 0.025d, rBlend)`). Nötig wurde diese Notlösung, weil `InitializeEdgeRadiiAndFades` (`:1903–1944`) Kanten mit **konstantem Radius** sweept → am Knoten stoßen Elternrohr ($r_p$) und dünnere Kinder ($r_1, r_2$) mit harter Radius-Stufe und stumpfen Endkappen aufeinander. | Strömungsungünstige, kugelige Ausbeulungen mit hartem Querschnittssprung und Totwasserzonen statt organisch fließender Y-Verzweigung. |
| **K4** | **90°-Knicke von Pfaden trotz 70°-Limit** | **Dreifache Lücke:** (1) `ApplyBifurcationAngleProjection` (`:2248–2327`) und `EvaluateAnalyticalPackaging` (`:530–544`) prüfen **nur** den Öffnungswinkel $\angle(\mathbf{t}_1, \mathbf{t}_2)$ zwischen den Kindern — **niemals** den Umlenkwinkel $\angle(\mathbf{t}_{\text{parent}}, \mathbf{t}_i)$! Bei `clampOnly = true` (letzte 29 Runden!) wird $\mathbf{t}_{\text{parent}}$ sogar **völlig ignoriert** (`bAligned = bisector`). Beide Kinder können gemeinsam `90°–120°` vom Elternast abknicken! (2) `ApplyPbdCurvatureProjection` prüft Krümmung **nur innerhalb** einzelner Kanten, niemals über Knoten hinweg (`parent[^2] -> node -> child[1]`). (3) Am Auslassknie ist `Points[^2]` hart vertikal gepinnt (`canMoveB = false`), sodass sich direkt über dem Auslass scharfe ~90°-Ellenbogen bilden. | Scharfe Umlenkungen und Strömungsabriss genau an Bifurkationen und Auslass-Übergängen, obwohl alle bisherigen v4-Metriken „grün“ melden. |
| **K5** | **Unnötige Umwege & große Bögen (z. B. linker Strang in `DirectShortPaths`)** | **Vierfach-Effekt:** (1) Bei hohem `BranchingAlpha` (`0.92`) zieht Weiszfeld alle Bifurkationen auf einen engen Punkt am Einlass zusammen → **Verkehrsstau** aus 6–8 Rohren → PBD-Abstoßung sprengt einen Ast senkrecht nach oben auf `Z = 47–50 mm`! (2) Fehlende konsistente Aufspreiz-Orientierung führt zu **3D-Verflechtung („Braiding“)** benachbarter Äste. (3) **Ratchet-Effekt in `ApplyPbdSegmentLengthClamp`** (`:2558–2560`): `minSeg = 0.60 * (totalLen / (n-1))` wird aus der *aktuellen* aufgeblähten Länge berechnet → einmal durch A*-Raster oder Repulsion entstandene Bögen können sich nie wieder straffen; zudem ist die Zugspannung in den letzten 29 Runden komplett aus! (4) Die durch Bug **K1** um $+33\,\%$ zu breite Hülle verstärkt die gegenseitige Verdrängung massiv. | Unnatürliche Z-Spitzen, S-Kurven und Umwege selbst bei `PathBalanceWeight = 0` (`DirectShortPaths`), unnötiger Druckverlust und verschenkter Bauraum. |
| **K6** | **Unnötige Stützen vom Base Ring zu den Rohren** | `StatorCoolingRingSolidBuilder.cs:79` ruft `BuildAdaptiveSupportStruts` (`BuildAdaptiveSupportRibCurves`, 4 Dom- + 6 Flansch-Stützen) auf. Zudem prüft `IsSegmentCollisionFree` (`:3543–3595`) **nicht** gegen andere Gefäßrohre → Stützen können andere Äste schneiden/versperren. | Versperren Bauraum/Äste, erhöhen Solid-Masse & Postprocessing-Aufwand ohne echten Stabilitätsgewinn. |
| **K7** | **Künstliches „Schweben“ über dem Boden (`Z ≈ 24–28 mm`) & künstliche Z-Parameter** | `ElevationBaseMm` (`23.5 [16..32] mm`) + `ElevationTiltMm` (`+4.0 mm * cos(theta)`) ziehen in A\*, Weiszfeld & PBD **alle** Knoten/Kanten künstlich nach oben; zusätzlich sperren drei harte Clamps (`minBifZ = Z_land + 4.5..7.5 mm` in `:1315`, `:1507`, `:2754`) Gabelungen unter `16.5–19.5 mm` aus. | Lange „Spinnenbeine“ über den Auslässen, unnötige Rohrlänge, unnötig hoher Schwerpunkt (weniger Eigensteifigkeit ohne Stützen) und 2 künstliche, ring-spezifische DNA-Parameter. |
| **K8** | **Fehlende Schutz-Constraints für 100-Modelle-Batch** | `StatorCoolingRingGeometryConstraints.cs` prüft bislang **nur** Envelope/Clearance/Volumen — weder `SelfIntersection`, `CrossMerge`, `SliverGap`, `MinBendRadiusRatio`, noch Eltern-Kind-Umlenkwinkel, Verjüngungsrate oder sinnlose Umwege (Tortuosity)! Außerdem laufen `v4` noch `112–449 ms` statt `< 100 ms`. | In einer automatischen Optimierung landen geknickte, verflochtene oder extrem umwegige Geometrien teuer im `snappyHexMesh`/`OpenFOAM` und verschwenden Rechenzeit. |

---

## 2. Lösungsarchitektur (`v4.1`): Grundlegend, allgemein & problemunabhängig

Jeder Baustein wird so entworfen, dass er **rein auf generischen 3D-Ports (`VascularPort`), Keep-In-SDF (`ISdfKeepIn`) und Keep-Out-SDFs (`ISdfObstacle`)** operiert — ohne Stator-Spezialhacks — und direkt die künftige `FluidForge.Kernels.Vascular`-Engine (`AP 4.4`) bildet.

### Baustein 1 — Korrekter, überall $C^1$-glatter Querschnitt (`SmoothCrossSection`)

1. **Behebung des Äquator-Sprung-Bugs in `EvaluateTeardropCrossSectionRadius`:**
   - Gegeben effektive Ellipsen-Halbachsen $(a_{\text{eff}}, b_{\text{eff}})$ (senkrecht und parallel zur konfigurierbaren Baurichtung $\mathbf{b}_{\text{build}}$, Standard `+Z`):
   - Die 45°-Tangente $|x| + z = c$ berührt die Ellipse exakt bei $c = \sqrt{a_{\text{eff}}^2 + b_{\text{eff}}^2}$ am Tangentenpunkt $(x_t, z_t) = (a_{\text{eff}}^2 / c,\; b_{\text{eff}}^2 / c)$.
   - **Bedingung für Dach-Aktivierung (zwingend!):**
     $$a_{\text{eff}}^2 \cdot \cos\theta_{\text{up}} \;>\; b_{\text{eff}}^2 \cdot \sin\theta_{\text{horiz}}$$
     *(Für einen Kreis $a=b$ entspricht das exakt dem oberen $90^\circ$-Sektor $|\theta_{\text{fromTop}}| < 45^\circ$!)*
   - **Unterhalb des Tangentenstrahls** (die gesamten unteren ~270° des Umfangs): **exakt** $r(\theta) = r_{\text{ellipse}}(\theta)$ — **100 % rund/elliptisch, null Äquator-Stufe, null seitliche Flügel!**
2. **Glatter, tangentialer Scheitel-Fillet statt hart abgeschnittener Dachkappe:**
   - Statt `MathF.Min(rRoof, 0.94f * roofScale)` (was zwei scharfe Kanten erzeugt!) wird der 45°-Spitzbogen am oberen Scheitel durch einen **exakt $C^1$-tangentialen Kreisbogen** mit Fillet-Radius $r_f = 0.28 \cdot \min(a_{\text{eff}}, b_{\text{eff}})$ (Mittelpunkt $z_c = c - \sqrt{2}\,r_f$) abgerundet:
     - Für Strahlen oberhalb des Fillet-Tangentenpunkts gilt der exakte Strahl-Kreis-Schnittpunkt $r_{\text{fillet}} = z_c \cos\theta_{\text{up}} + \sqrt{\max(0,\; r_f^2 - z_c^2 \sin^2\theta_{\text{horiz}})}$.
     - Zwischen Ellipsen-Tangentenpunkt und Fillet-Tangentenpunkt gilt die exakte 45°-Gerade $r_{\text{roof}} = c / (\sin\theta_{\text{horiz}} + \cos\theta_{\text{up}})$.
   - **Mathematische Garantie:** Der gesamte Querschnitt ist über volle $360^\circ$ **stetig differenzierbar ($C^1$)** — überall glatte Normalen, nirgends Ecken, maximal 45° Überhang zur Baurichtung!
3. **Konfigurierbares Querschnittsprofil (`CrossSectionProfile`):**
   - `SmoothTeardrop45` (Standard für 3D-Druck / DfAM mit konfigurierbarer `BuildDirection`, Default `+Z`) und `Circular` (für nicht-AM-Probleme oder reine Strömungs-Benchmarks).
   - Strömungsfreundlicheres Standard-Suchfenster für `CrossSectionAspect` (`0.80..1.25` statt extrem gestauchter `0.65..1.45`; bei `1.0` perfekt runder Grundkörper mit sanftem 45°-Dach).

---

### Baustein 2 — $C^2$-glatte Spline-Zentrumslinien, analytische RMF-Frames & Verjüngungs-Limit

1. **Trennung von Optimierungs-Kontrollpolygon und finaler $C^2$-Sweep-Kurve (skaleninvariante Auflösung):**
   - Der schnelle PBD-Solver arbeitet auf dem kompakten Kontrollpolygon mit durchmesser-gekoppelter Schrittweite ($\Delta s_{\text{ctrl}} \le \min(4.0\,\text{mm},\; 0.6\,R_{\min})$, typisch `8..28` Kontrollpunkte pro Kante), sodass enge Bögen niemals zu wenige Stützpunkte haben.
   - Unmittelbar nach PBD-Konvergenz (und **vor** finaler Qualitäts-Analyse, 1D-Hydraulik und PicoGK-Sweep!) wird jede Kante mittels **zentripetalem Catmull-Rom- / kubischem Hermite-Spline** (mit exakten vorgegebenen Endtangenten an Einlass, Bifurkationen und Auslässen!) auf eine feine, krümmungs- und bogenlängen-gekoppelte Abtastung **`ds <= min(0.5 mm, R_min / 8)`** (mind. `24`, max. `240` Samples je Kante → max. $\approx 7^\circ$ Richtungsänderung pro Sweep-Schritt!) ausgewertet.
   - **Wichtig:** Analytischer Packaging-/Krümmungs-/Clearance-Check und PicoGK-Sweep arbeiten auf **exakt derselben feinen $C^2$-Kurve** → null Diskrepanz zwischen analytischer Prüfung und STL!
2. **Eigener, analytischer Double-Reflection RMF-Sweeper (ersetzt ShapeKernels `Frames(EFrameType.MIN_ROTATION)`):**
   - Statt ShapeKernels `Frames.cs` (stückweise lineare Tangenten + 18.000-Iterationen-Schleife pro Punkt!) berechnen wir die lokalen Frames $(\mathbf{T}_i, \mathbf{N}_i, \mathbf{B}_i)$ direkt per **Wang et al. (2008) Double-Reflection Rotation-Minimizing Frame** auf der analytischen Spline-Tangente $\mathbf{T}(s)$:
     - $C^1$-stetige, drallfreie Querschnitts-Frames ohne plötzliches Kippen oder Facetten-Kanten.
     - Direkter Mesh-Aufbau (`Mesh.nAddTriangle` → `new Voxels(mesh)` analog `BaseCylinder`, aber mit exakten RMF-Frames und ohne `SetRadius`-Nebeneffekte!) — **glatte organische Rohre ohne sichtbare Balken-Segmente** und deutlich schnellere Voxelisierung!
3. **Glatte Radien-Übergänge mit physikalischem Verjüngungs-Limit:**
   - Radien entlang jeder Kante werden mit $C^1$-`SmoothStep` / kubischem Hermite über die Bogenlänge interpoliert (keine Knick-Übergänge bei Verjüngung/Aufweitung).
   - Maximal zulässige Querschnitts-Änderungsrate: $|\mathrm{d}r/\mathrm{d}s| \le 0.35$ (entspricht ca. $\le 19^\circ$ halbem Öffnungs-/Verjüngungswinkel — verhindert schlagartige Diffusor-Ablösung und Kanten bei Querschnittssprüngen!).
4. **Voxel-Feinheit & Fluid-Glättung:**
   - Mit den echten $C^2$-Splines, korrektem $C^1$-Querschnitt und RMF-Sweep verschwinden die Stufen- und Balken-Artefakte bereits vor dem Voxelisieren. Ein moderates `voxSmoothen(0.45f)` (bei `0.4 mm` Voxelgröße, ggf. `0.3 mm` für finale Showcase-Exports) erzeugt makellos glatte Strömungskanäle ohne Port-Flächen zu verrunden (da Ports erst nach dem Glätten plan abgeschnitten werden).

---

### Baustein 3 — Echte $G^1$-tangentiale „Peel-Off“-Y-Bifurkationen & skaleninvariante Krümmungs-/Winkel-Guardrail

1. **Glatter Knoten-Übergang statt hervorstehender Kugel-Gelenke:**
   - An jedem Bifurkationsknoten $v$ mit ankommender Eltern-Tangente $\mathbf{T}_{\text{in}}$ und Elternradius $r_p$ starten **beide Kindkanten exakt tangential zu $\mathbf{T}_{\text{in}}$** ($G^1$-Kontinuität: $\mathbf{T}_{\text{child},1}(0) = \mathbf{T}_{\text{child},2}(0) = \mathbf{T}_{\text{in}}$)!
   - Der Radius jeder Kindkante $i$ beginnt am Knoten $v$ **stufenfrei angepasst an $r_p$** (genau $r_{\text{start}} = r_p$, mit sanftem $C^1$-Taper über $L_{\text{taper}} = \text{clamp}(2.5\,(r_p - r_i),\; 1.6\,r_i,\; 0.45\,L_i)$ auf den Ziel-Murray-Radius $r_i$; bei sehr asymmetrischen Gabelungen $r_1 \gg r_2$ fluchtend zur Außenwand ausgerichtet).
   - Die beiden Kindkanten **schälen sich („Peel-Off“) mit begrenzter Krümmung $R_c \ge R_{\min}$ sanft aus dem gemeinsamen Elternstamm heraus** und erreichen erst nach der Ablösestrecke ihren Ziel-Öffnungswinkel.
   - **Rolle des Knoten-Kerns (Präzisierung):** Eine hervorstehende Kugel (wie bisher in `junctionLattice`) entfällt, da sie am Querschnitt ausbeulen und oben das 45°-DfAM-Überhanglimit verletzen würde. Stattdessen schließen die tangential gestarteten, querschnitts-identischen Rohre nahtlos aneinander an; falls zur Voxel-Dichtheit ein kleiner Naht-Überlapp genutzt wird, bleibt er strikt **einbeschrieben** ($r_{\text{core}} \le 0.92 \cdot \min(a_{\text{eff}}, b_{\text{eff}})$ bzw. `0.3 * r_p` tangentialer Eltern-Überlapp) und ist von außen unsichtbar.
2. **Eindeutige Winkel-Konvention & 3-stufige physikalische Guardrail (über den gesamten Graphen inkl. Knoten & Landebögen):**
   - **Konvention (vermeidet 70°-vs.-90°-Verwechslung!):** Wir messen konsequent den **Umlenk-/Ablenkwinkel $\delta$** ($0^\circ$ = geradeaus, $45^\circ$ = sanfte Kurve, $90^\circ$ = rechtwinkliges T-Stück/Knie); der klassische **Innenwinkel** ist $\alpha_{\text{in}} = 180^\circ - \delta$.
   - **Primäre physikalische Guardrail (überall entlang jeder $C^2$-Kurve, inkl. Bifurkations-Ablösung & Port-Landung):**
     - **Dimensionsloser Krümmungsradius:** $R_c(s) / D_{\text{local}}(s) \ge \mathbf{1.25}$ **hart** (PBD-Zielkorridor / Parameter-Untergrenze `1.35`, Base `1.70`, strömungsmechanisches Optimum `1.5–2.0` nach Idelchik Kap. 6). Damit ist selbst ein regulärer $90^\circ$-Landebogen über einer vertikalen Auslassdüse immer ein weiter, verlustarmer Bogen statt eines Knicks – vollständig unabhängig von der Segmentzahl!
   - **Abzweig-Umlenkwinkel Eltern → Kind (neu!):** Gemessen über die mittlere Auslaufrichtung $\mathbf{T}_{\text{child}, i}^{\text{exit}}$ am Ende der Ablösezone ($\Delta s = \min(0.45\,L_i,\; \max(2.5\,r_p,\; 8\,\text{mm}))$ vom Knoten $v$):
     $$\delta_{\text{turn}, i} = \arccos(\mathbf{T}_{\text{in}} \cdot \mathbf{T}_{\text{child}, i}^{\text{exit}}) \;\le\; \mathbf{60^\circ}\;\text{hart} \quad (\hat{=}\;\text{mind. } \mathbf{120^\circ}\text{ Innenwinkel! PBD-Zielkorridor: } \le 50^\circ\text{ je Ast})$$
   - **Kind-zu-Kind-Öffnungswinkel:** $\angle(\mathbf{T}_1^{\text{exit}}, \mathbf{T}_2^{\text{exit}}) \in [\mathbf{22^\circ}, \mathbf{75^\circ}]$, gesteuert über `TargetBranchAngleDeg` (`24°..62°`), **bei gleichzeitig aktiver Ausrichtung der Winkelhalbierenden an $\mathbf{T}_{\text{in}}$** (auch in den finalen Gauss-Seidel-Runden — $\mathbf{T}_{\text{in}}$ darf **nie** ignoriert werden!).
   - **Übergangs-Krümmung an Knoten & Ports:**
     - PBD-Krümmungsprojektion wird **durchgängig über jede Bifurkation** (`pe[^2] -> v -> child[1]`) sowie in die **Port-Landebögen** (jeder Port definiert `(Position, InwardTangent, Radius)`; die Landung erfolgt als echte krümmungsbegrenzte $G^1$-Kurve mit $R_{\text{land}} \ge \lambda_{\text{bend}}\,D_{\text{port}}$ statt hart gepinntem `Points[^2]`!) angewandt.

---

### Baustein 4 — Anti-Umweg-, Anti-Stau- & Anti-Braiding-Routing

Damit `DirectShortPaths` wirklich **direkte, kurze Wege** erzeugt und kein Ast grundlose Bögen oder Z-Spitzen macht, werden die 4 Ursachen strukturell beseitigt:

1. **Geodätisches 3D-String-Pulling (Continuous Line-of-Sight Shortening) direkt nach A\*:**
   - Unmittelbar nach dem Multi-Radius-A\* auf dem Clearance-Grid wird jede initiale Kanten-Polylinie per **kontinuierlichem SDF-geprüftem String-Pulling (Theta\*-/Funnel-Vereinfachung)** maximal gestrafft: Wenn die gerade Verbindung (oder weiche Sehne) zwischen Punkt $a$ und Punkt $b$ überall die exakte SDF-Clearance erfüllt, werden alle dazwischenliegenden Grid-Zickzack-Knoten eliminiert!
   - **Effekt:** Schon beim Start von Phase 3 ist jede Kante die **tatsächlich kürzeste, hindernisfreie 3D-Kurve** (Null Grid-Treppen, Null künstliche Umwege!).
2. **Kapazitäts- & Abstands-bewusste BOT-Bifurkations-Optimierung (Anti-Stau):**
   - Im Weiszfeld-BOT-Schritt erhalten alle Bifurkationsknoten eine **gegenseitige Mindest-Separation** ($d(v_i, v_j) \ge 1.25\,(r_i + r_j + t_i + t_j) + 2.5\,\text{mm}$) sowie einen Mindestabstand zu Ports/Einlass-Split.
   - Ein Knoten darf nicht weiter stromaufwärts gezogen werden, wenn im lokalen Bauraum-Querschnitt (gemessen über die lokale SDF-Breite $2\,\phi(\mathbf{x})$) kein Platz mehr für die parallelen Äste bleibt.
   - **Effekt:** Selbst bei extremem `BranchingAlpha = 0.95` (`DirectShortPaths`) fächern sich die Gabelungen sauber gestaffelt im freien Bauraum auf, statt auf einem Punkt zu kollabieren und senkrecht nach `Z = 50 mm` auszubrechen!
3. **Zielgerichtete Aufspreizebenen (Anti-Braiding / keine 3D-Verflechtung):**
   - Für jede Bifurkation wird die Aufspreizrichtung $\mathbf{s}_{\text{dir}}$ (senkrecht zu $\mathbf{T}_{\text{in}}$) nicht aus verrauschten A\*-Startsegmenten, sondern aus der **geodätischen Schwerpunktdifferenz der beiden Kind-Teilbäume** ($\bar{\mathbf{p}}_{\text{sub1}} - \bar{\mathbf{p}}_{\text{sub2}}$) abgeleitet (und im PBD stetig mitgeführt).
   - **Effekt:** Benachbarte Äste spreizen sich konsequent geordnet in Richtung ihrer Ziel-Ports auf und wickeln sich nicht mehr korkenzieherartig umeinander!
4. **Ratchet-freies PBD mit Biharmonic Fairing & echter Elastizität:**
   - **Entfernung des Ratchet-Bugs in `ApplyPbdSegmentLengthClamp`:** `minSeg` wird **nicht** mehr aus der aktuellen (ggf. aufgeblähten) `totalLen` berechnet, sondern fix/relativ zur **initialen geodätischen Sehnenlänge** bzw. als reiner Degenerationsschutz (`ds_min = 1.2 mm`, `ds_max = 4.5 mm`) mit sanfter **Längen-Gleichverteilung** (tangentiales Umverteilen ohne die Kurve aufzublähen!).
   - **Elastische Kurven-Straffung + Biharmonic Fairing ($\min \int (\omega_1 \|\mathbf{r}'\|^2 + \omega_2 \|\mathbf{r}''\|^2)\,\mathrm{d}s$):**
     - Für alle nicht-balancierten Kanten (bzw. bei `PathBalanceWeight == 0`) bleibt eine aktive, wohlkonditionierte elastische Straffung + Biharmonic-Glättung bis kurz vor die finalen 8 Feasibility-Clamp-Runden aktiv → Bäuche, S-Kurven und Z-Spitzen ziehen sich selbstständig straff um Hindernisse herum!
     - Für **bewusst zu verlängernde kurze Äste** (`PathBalanceWeight > 0` und nachgewiesenes $\Delta p_{1\text{D}}$-Defizit) wirkt gezielt eine einzelne, glatte Auslenkung im freien Bauraum (mit unterdrückter Straffung *nur* auf dieser Kante), begrenzt durch alle harten Winkel-, Krümmungs- und Tortuosity-Grenzen.
5. **Höhen-Befreiung & Abschaffung künstlicher Z-Parameter (Entschlackung 13D → 11D-DNA):**
   - **Streichung von `ElevationBaseMm` und `ElevationTiltMm`:** Beide Parameter waren künstliche, zudem Stator-spezifische (`cos(theta)`) Höhen-Magneten, die das gesamte Netz künstlich nach oben zogen. Durch ihre Entfernung schrumpft die DNA auf **11 rein physikalische, orthogonale Parameter** (deutlich schnelleres & schärferes Konvergieren von `BoTorch qNEHVI` und 100 % problemunabhängig für `AP 4.4`!).
   - **Entfernung der künstlichen Bifurkations-Mindesthöhen (`minBifZ = Z_land + 4.5..7.5 mm`):** Kein Knoten und keine Kante wird künstlich vom Boden abgehoben!
   - **Rein emergente 3D-Höhe allein aus Physik & echten Constraints:** Ein Pfad steigt nur noch dann nach oben, wenn es **geometrisch oder physikalisch notwendig** ist:
     1. Bodenflansch & O-Ring-Dichtfläche freihalten (`Z >= 6 mm + r + wall` über `StatorAxialKeepInSdf`),
     2. glatter Landebogen mit $R_c/D \ge \text{MinBendRadiusRatio}$ in die vertikalen Auslassbohrungen,
     3. Ausweichen um echte Hindernisse (HV-/Sensor-Kapseln via `ObstacleOverpassBias`, M5-Schraubenzugangs-Säulen, SW-24-Sechskant-Ebene, Rotor-Innenbohrung, Gehäuse-Außenwand & Deckel) oder um kreuzende Nachbaräste bzw. bewusste Ausgleichsbögen (`PathBalanceWeight > 0`).
   - **Ergebnis:** Auf freien Abschnitten (z. B. $-Y$-Seite) schmiegen sich die Rohre natürlich flach und direkt über den Bodenflansch (`Z ≈ 11–16 mm` → kürzere Wege, niedrigerer Druckverlust, deutlich steifere Struktur ohne Stützen) und wölben sich ausschließlich lokal über echte Hindernisse wie das HV-Kabel! **Alle echten mechanischen Constraints (M5-Schrauben-Werkzeugzugang, SW-24-Sechskant-Freischnitt, HV-/Sensor-Kapseln, O-Ring-Flansch, Rotor/Gehäuse) bleiben zu 100 % hart geschützt.**

---

### Baustein 5 — Entfernung der Base-Ring-Stützen & Deaktivierung der Inter-Tube-Rippen per Default

Gemäß direkter Vorgabe aus `Anmerkungen.txt` und Nutzer-Rückmeldung:
1. **Vollständige Entfernung der Base-Ring- & Dom-Stützen:**
   - `BuildAdaptiveSupportStruts` (Aufruf in `StatorCoolingRingSolidBuilder.cs:79`) und `BuildAdaptiveSupportRibCurves` (4 Dom-Stützen + 6 Flansch-Stützen vom Base Ring zu den Rohren) werden aus der Standard-Solid-Erzeugung **entfernt**.
   - Die Einlass-Konsole (`consoleFoot`/`consoleWeb` direkt unter dem G3/8"-Gewindeboss außerhalb des Rings) bleibt davon unberührt, da sie nur den auskragenden Anschlussstutzen trägt und keinen Ast behindert.
   - In der künftigen allgemeinen Engine (`AP 4.4`) sind externe Bodenstützen standardmäßig **aus** (rein opt-in über eine leere Default-Liste `SupportAnchors = []`).
2. **Inter-Tube-Rippen (`BuildInterTubeRibMatrix`) standardmäßig AUS:**
   - Über ein Target-Flag `EnableInterTubeRibs` in `StatorCoolingRingTargets` / `project.json` mit Default **`false`** gesteuert → im Standard-Solid entstehen **keine** Inter-Tube-Rippen und **keine** Base-Ring-Stützen (maximal klares, ungestörtes Gefäßnetz; zusätzliche Stützen/Versteifungen können bei Bedarf später per Opt-in oder manuell im CAD ergänzt werden).
   - Für den Fall eines bewussten Opt-ins (`EnableInterTubeRibs = true`) wird `IsSegmentCollisionFree` dennoch sauber um eine echte Segment-gegen-alle-Baumkanten-Prüfung ergänzt, sodass opt-in-Rippen niemals durch ein drittes Gefäßrohr stechen können.

---

### Baustein 6 — Allgemeines, problemunabhängiges Pre-CFD-Qualitätstor (`VascularQualityGate`) für 100-Modelle-Automatisierung

**Leitprinzip:** *Hart gegen Defekte & physikalisch sinnlose Pathologien — maximal offen für kreative Topologie- & Strömungslösungen!*

Alle folgenden Kennzahlen werden **rein analytisch in Pure C# (`< 100 ms`) auf der finalen $C^2$-Spline-Geometrie** berechnet und direkt als **stetige `ConstraintEvaluation`-Margins** (für `BoTorch qNEHVI` Feasibility-GP!) an `IGeometryConstraintEvaluator` übergeben — **bevor** teure PicoGK-Solid-Exporte, `snappyHexMesh` oder `OpenFOAM` starten:

| Kategorie | Metrik / Constraint | Harte Grenze (Standard) | Was wird verhindert? | Warum bleibt Kreativität voll erhalten? |
| :--- | :--- | :--- | :--- | :--- |
| **1. Topologie & Kollision** | `SelfIntersectionCount` | `== 0` | Selbstfaltungen, ineinanderlaufende Rohre | Topologie, Bündelung ($\alpha$), Asymmetrie & 3D-Höhenverlauf bleiben komplett frei |
| **1. Topologie & Kollision** | `UnintendedCrossOrMergeCount` | `== 0` | Ungewollte X-Kreuzungen & Re-Merges | Explizite Baum-Topologie (und ggf. bewusste Brücke) voll flexibel |
| **1. Topologie & Kollision** | `SliverGapCount` / `MinUnbundledGapMm` | `0` / $\ge 1.5\,\text{mm}$ | Giftspalte, die `snappyHexMesh` sprengen oder unrein verschmelzen | Rohre dürfen sich sauber bündeln (über Baum) oder mit sauberem Spalt trennen |
| **1. Bauraum & Hindernisse** | Keep-In & Keep-Out SDF Margins | alle $\ge$ Ziel-Clearance | Wand-, Rotor-, Bolzen-, Kabel-, Hex-Kollisionen | Voller 3D-Bauraum nutzbar (drüber, drunter, seitlich vorbei) |
| **2. Strömungs-Glattheit** | **`MaxJunctionTurnAngleDeg`** *(NEU!)* | **$\le 60.0^\circ$** *(Ablenkung $\delta_i$ von $\mathbf{T}_{\text{in}}$ $\hat{=}$ mind. $120^\circ$ Innenwinkel!)* | T-Stücke, 90°-Knicke & Rückwärts-Abzweige an Gabelungen | Alle strömungsgünstigen schlanken bis kompakten Y-Abzweige erlaubt |
| **2. Strömungs-Glattheit** | `MinBifurcationAngleDeg` / `MaxBifurcationAngleDeg` | $[22.0^\circ,\; 75.0^\circ]$ | Messerkanten ($< 22^\circ$) & zu stumpfe Spreizung ($> 75^\circ$) | Gesamtes physikalisch sinnvolles Y-Winkelfenster offen |
| **2. Strömungs-Glattheit** | `MinBendRadiusRatio` ($\min R_c / D_{\text{local}}$) | **$\ge 1.25$** *(überall auf $C^2$-Spline inkl. Knoten & Landung!)* | Scharfe Ellbogen, Knicke & Strömungsablösung (diskretisierungs-unabhängig!) | Enge bis sehr weite Bögen (`MinBendRadiusRatio` 1.35–2.6) voll optimierbar |
| **2. Strömungs-Glattheit** | **`MaxTaperSlope`** ($\max |\mathrm{d}r/\mathrm{d}s|$) *(NEU!)* | **$\le 0.35$** | Abrupte Stufen/Einschnürungen an Übergängen | Frei skalierbare Murray-Exponenten & hydraulische Vorbalancierung bleiben offen |
| **3. Anti-Pathologie (Umwege)** | **`MaxUncompensatedTortuosity`** *(NEU!)* | **$\le 1.38$** *(für lange/nicht-kompensierte Pfade)* | Sinnlose Schleifen, Z-Spitzen & Knoten-Stau-Ausbrüche | **Dynamisch entkoppelt für kurze Ausgleichs-Pfade:** Bei `PathBalanceWeight > 0` dürfen gezielt *zu kurze* Äste bis $\tau_{\max, i} = \max(1.38,\; \min(2.20,\; 1.15 \cdot L_{\text{geo,max}} / L_{\text{geo},i}))$ ausweichen → volle Druckausgleichs-Kreativität! |
| **3. Anti-Pathologie (Schlangen)** | **`MaxExcessTurnAngleDeg`** *(NEU!)* | **$\le 210^\circ$** *(Überschuss über geodätisches Minimum auf unkompensierten Pfaden)* | Zickzack-, S-Schlangen- & Korkenzieher-Verflechtungen | Normale 3D-Umfahrungen um Hindernisse (typisch $30^\circ\text{–}120^\circ$ Überschuss) nie eingeschränkt |
| **4. Post-Voxel-Mesh-Gate** | Watertight + Single Component + Port Area | `Open=0, NonMan=0, Comp=1, Area >= 85%` | Abgequetschte Auslässe, schwebende Voxel-Inseln, offene Meshes | Reines Fertigungs-/CFD-Sicherheitsnetz |

> **Wichtig für `BoTorch qNEHVI` (100-Modelle-Lauf):**
> 1. **Stetige Margins statt binärer 0/1-Flags:** Jeder neue Constraint meldet seinen glatten numerischen Wert (`MaxJunctionTurnAngleDeg`, `MinBendRadiusRatio`, `MaxTaperSlope`, `MaxNormalizedTortuosity` = $\max_i (\tau_i / \tau_{\max, i}) \le 1.0$) — so kann der GP-Surrogat-Optimierer sauber aus dem unzulässigen in den zulässigen Bereich navigieren!
> 2. **Hohe Design-Space-Feasibility durch „Correct-by-Construction“:** Die harte Prüfung ist das Sicherheitsnetz, aber die **Engine selbst** (Bausteine 1–4) projiziert und strafft so stabil, dass **$\ge 90\,\%$ der zufälligen 11D-Box-Samples** von vornherein alle strengen Constraints bestehen!

---

### Baustein 7 — Performance (`< 100 ms`) & Generalisierungs-Vorbereitung (`AP 4.4`)

1. **Engine-Laufzeit unter `100 ms` drücken** (aktuell `112–449 ms` in Release):
   - A\*-Grid-Clearing per Generations-Zähler (`int[] visitStamp`) statt `touched`-Reset-Schleifen; optional adaptives 3D-Grid aus der realen Bounding-Box der `ISdfKeepIn`.
   - Räumliche Gitter-/AABB-Vorfilterung in `ApplyPbdEdgeDistanceProjection` (reduziert den quadratischen Segment-Paar-Check um ~5×).
   - Analytischer RMF-Sweeper ersetzt ShapeKernels `Frames.vecAlignWithTargetX` (`18.000` Schleifendurchläufe pro Frame-Punkt!) → drastisch schnellere PicoGK-Geometrieerzeugung im 100-Modelle-Batch!
2. **Saubere Abstraktion für `AP 4.4` (`FluidForge.Kernels.Vascular`):**
   - Port-Landebögen generisch aus `VascularPort(Position, InwardTangent, RadiusMm)` erzeugen.
   - `CrossSectionProfile` (`SmoothTeardrop45` / `Circular` + `BuildDirection`) und `VascularQualityReport` / `VascularQualityGate` ohne Stator-Abhängigkeit formulieren.
   - `BuildBifurcationTree` & `OptimizeBifurcations` mit generischem Geodäten-Abstand + optionalem `AnnularWatershed` kapseln, sodass Quader-/Freiraum-Manifolds in `AP 4.4` ohne Umbau denselben Kern nutzen.

---

## 3. Arbeitspakete & Umsetzungsreihenfolge (`AP 4.3a-Fix`)

Empfohlene Umsetzung im `/delegate`-Modus (Supervisor + Peer Reviewer + Worker) nach Freigabe dieses Plans:

- [x] **AP 4.3a-Fix.1 — Pre-Decision Review & Querschnitts-/Spline-Mathematik:**
  - Pre-Decision Review mit Peer-Reviewer (`gemini-4-neon-medium`) abgeschlossen; 6 kritische Präzisierungen vor Umsetzung übernommen:
    1. **SmoothStep-Taper-Steigung:** $L_{\text{taper}} \ge 4.5\,|r_p - r_i|$ (da SmoothStep-Maximalsteigung $1.5 / L_{\text{taper}} \le 0.33 \le 0.35$) + Begrenzung auf Kantenlänge, sodass $|\mathrm{d}r/\mathrm{d}s| \le 0.35$ per Konstruktion garantiert ist.
    2. **RMF + `BuildDirection` & Endkappen:** Wang-2008-RMF für drallfreie Mesh-Topologie, Querschnitts-Evaluation projiziert `BuildDirection` (`+Z`) lokal in die $(\mathbf{N}_i, \mathbf{B}_i)$-Ebene (glattes Ausblenden auf Kreis/Ellipse bei $|\mathbf{T}\cdot\mathbf{b}| \to 1$); geschlossene Endkappen je Kanten-Mesh für wasserdichtes `new Voxels(mesh)`.
    3. **Physikalische Landebogen-Höhe statt globalem `minBifZ`:** Kein globaler `minBifZ`-Clamp; Port-Landung über `VascularPort.InwardTangent` mit $R_{\text{land}} = \lambda_{\text{bend}}\,D_{\text{port}}$, freie Ringabschnitte sinken bis zur Flansch-SDF ab.
    4. **Dynamische Peel-Off-Ausschlusslänge:** Geschwister-Ausschlusslänge am Knoten skaliert mit $\max(2.5(r_1+r_2),\; 1.25\sqrt{2 R_{\min}(r_1+r_2+t_1+t_2)})$, damit tangentiale Peel-Offs keine False-Positive-SliverGaps auslösen.
    5. **Spline-Overshoot-Schutz:** `p[1]-p[0]` bereits im PBD an $\mathbf{T}_{\text{in}}$ gekoppelt + 2 leichte SDF-Projektionspässe nach kubischer Hermite-Auswertung.
    6. **Direktes Metrik-Caching:** Alle neuen Qualitätsmetriken direkt in `PassiveParameters` (`GeometryResult`) ablegen (kein doppelter Engine-Run in `StatorCoolingRingGeometryConstraints`).
- [x] **AP 4.3a-Fix.2 — Pure-C# `v4.1`-Engine-Upgrade (`StatorCoolingRingVascularEngine.cs`, `Types.cs`, `GeometryConstraints.cs`, `GeometryGenerator.cs`):**
  - Fix `EvaluateTeardropCrossSectionRadius` (Äquator-Bug `0.000000 mm` Sprung + $C^1$-Scheitel-Fillet + `CrossSectionProfile` `SmoothTeardrop45`/`Circular`).
  - 3D-Line-of-Sight-String-Pulling nach A\*, kapazitäts-/abstands-bewusstes BOT-Weiszfeld + zielgerichtete Aufspreizebenen, Ratchet-freies PBD + 4-Punkt-Biharmonic-Fairing.
  - Echte $G^1$-Peel-Off-Y-Bifurkationen (`dot == 1.000` an allen Knoten), SmoothStep-Taper mit garantiertem $|\mathrm{d}r/\mathrm{d}s| \le 0.335 \le 0.35$, finale $C^2$-Splines (`ds <= 0.5 mm`, `24..240` Samples) + Cosinus-Glocken-Guards.
  - 11D-DNA (`ElevationBaseMm`, `ElevationTiltMm` & künstliche `minBifZ`-Clamps entfernt), tiefeninvariantes per-Edge `MaxExcessTurnAngleDeg <= 150°`, `visitStamp`-A\* + AABB-Culling (`Warm Avg 85.0 ms`, `Stress-200 Avg 98.3 ms`).
  - Alle 11 neuen Pre-Solve-Quality-Gate-Constraints als stetige `ConstraintEvaluation`-Margins direkt aus `PassiveParameters` verdrahtet (`20/20` Constraints auf `Base` grün).
- [x] **AP 4.3a-Fix.3 — Analytischer RMF-Voxel-Sweeper & Stützen-/Rippen-Entfernung (`TopologyBuilder.cs`, `SolidBuilder.cs`, `project.json`):**
  - ShapeKernels `Frames(MIN_ROTATION)` + `BaseCylinder` durch direkten Wang-et-al.-(2008)-Double-Reflection-RMF-Mesh-Sweeper (`Mesh.nAddTriangle` → `new Voxels(mesh)`) mit geschlossenen Endkappen ersetzt (`Open=0, NonMan=0` auf `6/6` Smoke-Test-Probes).
  - Hervorstehende `junctionLattice`-Kugel-Gelenke entfernt (nur unsichtbarer einbeschriebener Nahtkern `0.78 * min(a,b)` gegen Voxel-Pinholes); `voxSmoothen(0.45f)`.
  - `BuildAdaptiveSupportStruts` komplett entfernt; `BuildInterTubeRibMatrix` per Default deaktiviert (`EnableInterTubeRibs = false`), `IsSegmentCollisionFree` prüft bei Opt-in gegen alle Baumkanten.
  - `project.json` auf bereinigte **11D-DNA** umgestellt (`CrossSectionAspect 1.00 [0.80..1.25]`, `MinBendRadiusRatio 1.70 [1.35..2.60]`, `TargetBranchAngleDeg 38.0 [24..62]`, `EnableInterTubeRibs = 0`).
- [x] **AP 4.3a-Fix.4 — Harte Unit-Tests, 200-Sample-Stress-Test & `--smoke-test` (`StatorCoolingRingTests.cs`):**
  - 11D-Migration + 6 neue harte `v4.1`-Tests implementiert (`TeardropCrossSection_Is_C1_Continuous`, `All_Junctions_Enforce_ParentToChild_Turn_Limit_And_G1_Continuity`, `DirectShortPaths_Has_No_Detours_Or_ZSpikes`, `GeometryConstraints_Include_All_V41_Quality_Gate_Margins`, `SolidTargets_Disable_InterTubeRibs_By_Default`, `DesignSpace11D_Random200Sample_StressTest`).
  - **Ergebnis:** `21/23` Unit-Tests grün (`Base` **17/17 Hard-Gates grün**, `PreCfdConstraints 20/20`, `Stress-200 PASS` mit `Taper 100 %`, `SelfInt 100 %`, `MinR 100 %`, `Bolt 95 %`, `Avg 98.3 ms`); `--smoke-test` **PASS (`6/6` wasserdicht, `11/11 EFFECTIVE`)**. *(2 offene Nicht-Base-Tests siehe `AP 4.3a-Fix.6` unten.)*
- [x] **AP 4.3a-Fix.5 — Visuelle Detail-Prüfung (`results/StatorCoolingRing_v4_1_preview/`):**
  - 3 Detail-Prüfplots erzeugt und optisch verifiziert:
    1. `results/StatorCoolingRing_v4_1_preview/cross_section_c1_proof.png` (360°-Analytik + echter STL-Schnitt `X = 0 mm` von `probe_1_Base`: 100 % runde Unterseite, `0.000 mm` Äquator-Sprung, weicher $C^1$-Scheitel-Fillet),
    2. `results/StatorCoolingRing_v4_1_preview/closeup_fluid_and_solid.png` (3D-Nahaufnahmen Bifurkation ohne Kugel-Gelenk, glatte RMF-Kurve + Auslass-Landung ohne Balken-Segmente, stützen-/rippenfreies Printable-Solid),
    3. `results/StatorCoolingRing_v4_1_preview/overview_v4_1_probes.png` (Top-Down `XY` & Seitenansicht `XZ` von `Base`, `Mid`, `Rand2`; kompakte Höhe `33–37 mm`, keine Z-Spitzen).
  - *Ausstehend:* Visuelle Freigabe durch den Nutzer → danach `AP 4.3a-Fix.6` und `BIC_12`-CFD-Check.
- [ ] **AP 4.3a-Fix.6 — 11D-Box-Feasibility-Boost (`3/200` → `>= 80–88 %`) & `23/23` Unit-Tests (Blocker vor `BIC_12` / `qNEHVI`):**
  - **Schließen der 2 offenen Nicht-Base-Unit-Tests (`21/23` → `23/23`):**
    1. `AnalyticalPackaging_Base_And_Mid` (`Mid 6/6`): Physikalischer Zielkonflikt an `Node 1` (`InletSplit` bei `X = -86.2`: symmetrischer 6/6-Split öffnet `95.6°` + `Bend = 0.61`; ein Verschieben auf `X = -88.0` senkt `Bif` auf `81.6°`, verletzt aber die SW-24-Hex-Ebene mit `ObsClr = 1.37 mm < 2.0 mm`) → Lösung über sanfte 2-stufige Einlass-Aufspreizung oder frühzeitige axiale/tangentiale Krümmungsführung.
    2. `Showcase_Morphologies` (`HighBundling_Asym4_8`): Bereits `Self=0, Cross=0, Sliv=0, Gap=1.75 mm, Bif=[43.5..69.5°], Taper=0.335`; verbleibenden lokalen Kink auf Fernseiten-Kante `e21` (`Bend=1.02, JTurn=63.5°, Tort=1.036, ExTurn=238°`) glätten.
  - **Voll-`IsFeasible`-Quote im 11D-Designraum heben:** Aktuell `3/200 (1.5 %)` für alle 17 Hard-Gates gleichzeitig (Hauptblocker: `MinBendRadiusRatio >= 1.25` und `MaxBifurcationAngleDeg <= 75°` in extremen 11D-Ecken). Ziel `>= 80–88 %` vor Start des 100-Modelle-`BoTorch qNEHVI`-Laufs (`AP 4.3b`), damit der GP-Surrogat-Optimierer nicht aushungert.

---

## 5. Übergabe- & Erfahrungsprotokoll (`v4.1` — Supervisor ⇄ Peer Reviewer Konsens)

- **Reviewer-Abnahme (`gemini-4-neon-medium`):** **`APPROVE`** für `AP 4.3a-Fix.1–.5` (`v4.1`) mit strikter Beibehaltung aller harten Gates (keine stille Aufweichung!) und expliziter Ausgliederung von `AP 4.3a-Fix.6` als verpflichtendem Blocker vor `AP 4.3b` (`BIC_12`).
- **Wichtige technische Erkenntnisse & behobene Fallen:**
  1. **SmoothStep-Taper-Mathematik:** $3u^2 - 2u^3$ hat Maximalsteigung $1.5/L_{\text{taper}}$ → $L_{\text{taper}} \ge 4.5\,|r_p - r_i|$ garantiert $|\mathrm{d}r/\mathrm{d}s| \le 0.335 \le 0.35$ auf `200/200` Samples.
  2. **Sehne vs. Tangente bei $G^1$-Peel-Off:** Eine Sehne ab `node` halbiert den realen Tangentenwinkel ($\delta_{\text{chord}} \approx \frac{1}{2}\delta_{\text{tan}}$) — deshalb wird zwingend die echte lokale Tangente $\mathbf{T}(\Delta s)$ strikt *vor* dem Auslass-Landebogen gemessen.
  3. **Tiefeninvarianz von `MaxExcessTurnAngleDeg`:** Pfad-Summierung über 5 sequentielle Bifurkationen skaliert mit $O(\text{depth})$; Messung pro Einzelkante (`<= 150°`) ist tiefeninvariant (`AP 4.4`-ready) und fängt echte Schlangen hart ab (`Base = 108.2°`).
  4. **Cosinus-Glocken statt Punkt-Clamps auf feinen Splines:** Punktweises SDF-/Gap-Verschieben auf `0.5 mm`-Splines erzeugt `Bend = 0.30`-Knicke und `Cross`-Regressionen; breite Cosinus-Glocken (`W >= 10`) erhalten sowohl `Bend` als auch `Cross = 0`.
  5. **Core-Feature-Freeze eingehalten:** Ausschließlich Dateien unter `src/projects/StatorCoolingRing/`, `tests/FluidForge.Tests/StatorCoolingRingTests.cs` und `.plans/` wurden geändert.

---

## 4. Harte Abnahmekriterien für `v4.1`

1. **Runde, knickfreie Fluid-Rohre:** Im 360°-Querschnitt `0.0 mm` Sprung am Äquator, $C^1$-glatte Normalen rundum; im Fluid-STL keine sichtbaren geraden Balken-Segmente und keine hervorstehenden Kugel-Gelenke an Verzweigungen.
2. **Skaleninvariante Krümmungs- & Winkel-Guardrail überall:** `MinBendRadiusRatio >= 1.25` auf der feinen $C^2$-Kurve (`ds <= min(0.5 mm, R_min / 8)`) inkl. Knoten und Port-Landebögen, `MaxJunctionTurnAngleDeg <= 60°` (Eltern → Kind Ablenkung $\hat{=}$ mind. $120^\circ$ Innenwinkel), `BifurcationAngleDeg` in `[22°, 75°]`.
3. **Keine unnötigen Umwege & natürliche 3D-Höhe:** `DirectShortPaths_AlphaHigh` läuft straff, bodennah und direkt ohne Z-Ausbruch (`MaxNormalizedTortuosity <= 1.25`); Rohre steigen nur noch dort an, wo echte Constraints (Bodenflansch, Landebogen, HV-Kabel, Nachbaräste) es erfordern; `BalancedLongShort_BetaHigh` verlängert nachweislich *nur* kurze Äste gezielt für Druckgleichheit.
4. **Sauberes Solid ohne Stützen & Rippen + harte Mechanik-Constraints:** Base-Ring-/Dom-Stützen entfernt und Inter-Tube-Rippen per Default aus (`EnableInterTubeRibs = false`); `Open=0, NonMan=0`, `HV=0`, `Bolt=0`, `Hex=0`, `InnerRadius >= 46 mm`, `OuterRadius <= 94 mm`, `Height <= 54 mm`.
5. **100-Modelle-Batch-Tauglichkeit:** Bereinigte **11D-DNA** (ohne künstliche Höhen-Parameter), alle neuen Qualitäts-Constraints im `IGeometryConstraintEvaluator` mit stetigen Margins aktiv; `FEASIBILITY-200 >= 88 %`; Engine-Laufzeit `< 100 ms` (Release); 100 % problemunabhängige Formulierung bereit für `AP 4.4`.
