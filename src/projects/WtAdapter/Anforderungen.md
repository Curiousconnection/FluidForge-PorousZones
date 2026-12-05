# WtAdapter – Anforderungen

Übergangsstück zwischen dem Fensterauslass (60 × 60 mm) und dem keramischen Wabenwärmetauscher (WT) eines Pendellüfters. Stand: 04.12.2026.

## 1. Feste Geometrie

| Größe | Wert |
|---|---|
| Fensterseite („Engpass“) | Quadrat 60 × 60 mm |
| WT-Seite | Kreis Ø 145 mm |
| Lage | beide Flächen parallel, Achse waagerecht, Flächen senkrecht zur Laibung |
| Abstand zur Laibung | beide 2–3 mm (Dichtung) |
| Versatz der Mittelpunkte | 42,5 mm (weg von der Laibung) |
| laibungsseitige Wand | flach, darf die Ebene „Laibung + 2 mm“ nicht überschreiten |
| Länge (Ebenenabstand) | Parameter, **höchstens 90 mm** |

## 2. Wärmetauscher

| Größe | Wert |
|---|---|
| Abmessungen | Ø 145 mm, 80 mm lang |
| Waben | sechseckig, 3 mm Schlüsselweite, 0,5 mm Wand |
| Modell | poröse Zone (Fork-Erweiterung `PorousZones`), längs d ≈ 5,7·10⁶ 1/m², quer 1000-fach |
| Druckverlust (Schätzung) | ≈ 4 / 9 / 14 Pa bei 30 / 60 / 90 m³/h |

## 3. Betrieb

| Größe | Wert |
|---|---|
| Medium | Luft, ca. 20 °C |
| Auslegungspunkt | 60 m³/h, Nachrechnung der besten Entwürfe bei 30 und 90 m³/h |
| Richtung | außen → innen (Strahl aus dem Engpass auf den WT), Gegenrichtung nur zur Kontrolle |
| Lüfter | NF-A14 raumseitig (max. ≈ 20 Pa), evtl. zusätzliches 80-mm-Modul |
| Filter | im Fensterkanal (≈ 6 × 70 cm), wird vernachlässigt |

## 4. Optimierungsziele

1. **Gleichmäßigkeit maximieren:** Gleichförmigkeitsindex γ aus 19 flächengleichen Feldern der WT-Stirnfläche (γ = 1 ideal).
2. **Gesamtdruckverlust minimieren:** Adapter + Waben (das, was der Lüfter sieht).

Ergebnis ist eine Pareto-Front, der Kompromiss wird danach gewählt. Die Innenoberfläche wird je Entwurf als Kennzahl ausgegeben, ist aber kein Ziel.

## 5. Harte Grenzen

- Länge ≤ 90 mm, keine Geometrie hinter der Laibungsebene.
- Druckverlust des Adapters nicht schlechter als eine plötzliche Erweiterung (≈ 8 Pa bei 60 m³/h).
- Der Gewinner muss eine einfache Referenzform (gerader Übergang wie der erste CAD-Prototyp) bei beiden Zielen schlagen.

## 6. Fertigung

- PLA auf Bambu A1 (Bauraum 256 × 256 × 256 mm).
- Druck mit der WT-Seite auf dem Bett.
- **Kein Überhang-Limit:** Stützen erzeugt der Slicer. Bedingung ist nur, dass sie von der WT-Seite aus mit einer Zange erreichbar und entfernbar sind (keine geschlossenen Taschen).
- Einbauten (Leitbleche, Prallscheibe o. Ä.) erlaubt, wenn sie nützen.
- Wandstärke und Mindestdicke von Einbauten werden beim Geometrieaufbau festgelegt.

## 7. Später

- Dämmung (Daunenjacke oder Gyroid-Doppelwand) und Werkstoffe: erst nach der Strukturoptimierung.
- Anschlussdetails (Dichtung am 6 × 6, Aufnahme des WT).
