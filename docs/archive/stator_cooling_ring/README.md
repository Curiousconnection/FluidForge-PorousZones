# Alter Kühlring (`StatorCoolingRing`) — nur noch als Idee archiviert

Ersetzt durch `src/projects/TwoTierRing` (29.11.2026). Nicht im Build, keine 3D-Modelle, nur die letzte Fassung.

- **Idee:** ein Einlass, zwölf Auslässe Ø 4 mm auf einem Teilkreis R 65 mm, alle nach unten; Ring R 46 bis 94 mm, Höhe 54 mm, Wasser 20 °C, 10 l/min.
- **Warum ersetzt:** alle Auslässe liegen in einer Ebene und Richtung, wenig Hindernisse. Re in den Auslässen im Mittel etwa 4.200, schwächster Kanal etwa 2.340; dafür ist kein Preset validiert.
- **Letzter lauffähiger Stand:** Commit `27e7abf` (dort liegt der Ordner noch unter `src/projects/StatorCoolingRing`).
- **Rekonstruieren:** diesen Ordner nach `src/projects/StatorCoolingRing` kopieren (README ersetzen), `dotnet build`, `--smoke-test`. Die zugehörigen Tests stehen im genannten Commit.

## Beste Entwürfe (1D-Vorabrechnung, 1975 gültige von 2.000 Halton-Entwürfen u. a.)

| Auswahl | BranchingAlpha | TargetBranchAngleDeg | MinBendRadiusRatio | PathBalanceWeight | MurrayExponent | BaseChannelScale | UpperLowerSplitBias | ObstacleOverpassBias | HydraulicBalanceGain | ResidualThroatTilt | ΔP 1D [Pa] | Cv 1D |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| gleichmäßig 1 | 0.586 | 78.971 | 1.965 | 0.623 | 2.943 | 0.939 | -0.105 | 0.869 | 0.864 | -0.283 | 3394 | 0.098 |
| gleichmäßig 2 | 0.537 | 81.152 | 2.152 | 0.351 | 3.116 | 0.978 | 0.185 | 0.857 | 0.974 | -0.199 | 3129 | 0.103 |
| gleichmäßig 3 | 0.878 | 72.634 | 1.842 | 0.540 | 2.244 | 0.855 | -0.396 | 0.807 | 0.896 | -0.279 | 6305 | 0.108 |
| gleichmäßig 4 | 0.525 | 44.280 | 2.101 | 0.337 | 2.926 | 1.025 | -0.001 | 0.792 | 0.675 | 0.160 | 2319 | 0.109 |
| gleichmäßig 5 | 0.524 | 76.214 | 1.791 | 0.284 | 2.248 | 0.882 | -0.157 | 0.908 | 0.416 | -0.225 | 2285 | 0.112 |
| ΔP klein 1 | 0.291 | 25.597 | 2.012 | 0.170 | 2.065 | 1.210 | 0.195 | 0.570 | 0.456 | -0.095 | 483 | 0.345 |
| ΔP klein 2 | 0.265 | 102.305 | 1.555 | 0.153 | 2.279 | 1.219 | -0.110 | -0.384 | 0.125 | -0.035 | 501 | 0.474 |
| ΔP klein 3 | 0.392 | 32.675 | 1.835 | 0.095 | 2.131 | 1.147 | 0.617 | -0.368 | 0.392 | -0.261 | 502 | 0.444 |
| ΔP klein 4 | 0.492 | 86.914 | 1.658 | 0.336 | 2.023 | 1.218 | 0.460 | 0.512 | 0.042 | -0.019 | 507 | 0.488 |
| ΔP klein 5 | 0.474 | 59.259 | 2.362 | 0.029 | 2.031 | 1.187 | -0.615 | -0.222 | 0.707 | -0.110 | 510 | 0.491 |

Die Werte sind 1D-Rangwerte, keine CFD-Ergebnisse. CFD-Vergleich weniger Entwürfe: `docs/report/04_vascular_abschluss/data/k8_cfd.csv` (nur lokal).

## Frühere README

StatorCoolingRing models an additively manufactured 12-path vascular liquid-cooling distributor manifold (`v4.2`) for an electric vehicle hairpin stator end-winding. Coolant enters through a fixed radial G3/8" inlet port at `X = -108 mm` (`Ø 13.0 mm`, `10 L/min` water at `20 °C`) and is distributed through an explicit binary branching tree (BOT topology, Murray's-law radii) to twelve axial `Ø 4.0 mm` outlets on the `R = 65.0 mm` pitch circle. The geometry is valid by construction: every channel is a corner polyline whose corners are rounded with exact circular fillets of at least `1.42·D`, children leave each junction tangentially through an explicit junction template, channels follow the ring on stacked lanes so that a far branch always passes over the near subtree, the HV harness is crossed by an overpass, and a deterministic repair ladder with a homotopy safety net guarantees that no defective geometry is ever handed to meshing (designs that are only reachable by projection with `t < 0.5` are reported as geometry-infeasible).

Ten continuous design parameters (`BranchingAlpha`, `TargetBranchAngleDeg`, `MinBendRadiusRatio`, `PathBalanceWeight`, `MurrayExponent`, `BaseChannelScale`, `UpperLowerSplitBias`, `ObstacleOverpassBias`, `HydraulicBalanceGain`, `ResidualThroatTilt`) are mapped as intents into admissible ranges and drive the 1D-pre-balanced tree, which is gated by seventeen pre-CFD flow-quality and packaging limits held in one place (`VascularQualityLimits`) before multi-objective `BoTorch` `qNEHVI` OpenFOAM optimization minimizes pressure drop and outlet flow imbalance. The channel cross-section is switchable through `OptimizationTargets.CrossSectionProfile`: the default `1` (circle) suits FDM/PLA, SLS/MJF and SLA printing where horizontal ceilings of a few millimetres bridge reliably, `0` selects the self-supporting 45-degree teardrop for metal LPBF from about 6 to 8 mm diameter (add `CrossSectionAspect` with bounds to the DNA to re-enable the eleventh parameter), `2` selects a roof-less ellipse, and `BuildDirectionX/Y/Z` set the print direction. The solid keeps the four M5 counterbored mounting domes, dual O-ring grooves, dowel bores, the SW-24 hex boss clearance and a matching `*_context_environment.stl` reference mesh.
