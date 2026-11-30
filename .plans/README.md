# Projektpläne — Übersicht (Einstiegspunkt für jede KI-Session)

> **Stand: 28.11.2026 abends.** Phasen 1–3.5 sind abgeschlossen (`.old/`). Phase 4 läuft.
> **Sprachregel:** Pläne in `.plans/` auf **Deutsch**; Produktcode, Logs, CSVs, Tests und Nutzer-Doku auf **Englisch**.
> **Arbeitsweise:** Seit 28.11.2026 spätabends wird nur noch auf **`main`** gearbeitet (Vascular-v5 und AP 6 gemergt, keine offenen Feature-Branches/Worktrees).
> **Messdaten:** `results/` und `docs/report/` sind per `.gitignore` lokal (nicht im Repo); Pläne nennen die Ordner als Beleg.

## 1. Was ist gerade aktiv?

| Plan | Thema | Status | Nächster Schritt | Branch / Server |
| :--- | :--- | :--- | :--- | :--- |
| [`phase4_3a_vascular_v5_general_3d_engine.md`](phase4_3a_vascular_v5_general_3d_engine.md) | Allgemeine 3D-Gefäßnetz-Engine `v5` (Weg A) inkl. Template `_TemplateVascular3D` (V.14) | **Abgeschlossen und nach `main` gemergt** (28.11., §9.10.7; enthält den ap6-Stand) | Showcase neu planen (siehe unten) | `main` · Vascular-Rechnungen auf **`BIC_10`** |
| [`phase4_openfoam_su2_presets_und_benchmarks.md`](phase4_openfoam_su2_presets_und_benchmarks.md) | OpenFOAM-/SU2-Preset-Reife, Physik-Benchmarks B1–B3 (AP 6) | **Aktiv** (Presets fertig; B2/B3 ≤ 3 % im Nominalnetz, Rohr streut bis +3,3 %; B1 in der Pipeline bestanden, §10.11) | §10.11: Lauf E3 auswerten, Netzstudie/Laminar/Verteiler für Innenströmung (Nutzerentscheid) | `main` (ap6-Branch am 28.11. vollständig gemergt, Worktree entfernt) · **`BIC_12`** |
| [`phase4_8_agentenplan_bis_bericht.md`](phase4_8_agentenplan_bis_bericht.md) | **Alles bis zum Bericht, für KI-Agenten:** Presets nach Strömungsart, Innenströmungs-Benchmark, neues Showcase | **Aktiv, hier anfangen** | A6 (A0 bis A5 und A11 fertig, autonomer Lauf siehe §1b); früher: bei A4 den Nutzer fragen | `main` · BIC_10/BIC_12 |
| [`phase4_validierung_benchmarks_und_release.md`](phase4_validierung_benchmarks_und_release.md) | Masterplan Phase 4 (4.1–4.6) | Aktiv (Steuerung) | nach Merge: Showcase neu planen (siehe unten), dann 4.5 Auswertung/Release | — |
| [`ROADMAP.md`](ROADMAP.md) | Gesamt-Roadmap v2 (Phasen 0–5, Grundsatzentscheidungen E1–E7) | Aktiv (Überblick) | — | — |

**Reihenfolge laut Nutzer-Notizen ([`Anmerkungen.txt`](Anmerkungen.txt)):** (1) Vascular-Branch mergen und wieder auf `main` arbeiten → (2) Physik-Presets/Benchmarks fertigstellen → (3) **Showcase neu überdenken:** ein neues, realistisches Bauteil mit wirklich räumlich verteilten Auslässen (echtes Vorbild oder plausibles Problem) plus ein einfaches konventionelles Vergleichsbauteil, gegen das der Optimierungsgewinner verglichen wird. Der bisherige `StatorCoolingRing`-Showcase-Plan (v3) liegt deshalb im Archiv; das Projekt `StatorCoolingRing` wird archiviert, sobald die Tests ein Ersatzprojekt haben (Nutzer, 29.11., [`phase4_8`](phase4_8_agentenplan_bis_bericht.md) A11).

## 2. Geplante Folgepläne (noch nicht begonnen)

| Plan | Thema | Wann |
| :--- | :--- | :--- |
| [`phase4_2b_kalibrierung_am_preset.md`](phase4_2b_kalibrierung_am_preset.md) | Kalibrierung nach Rangfolge gegen `VerificationFine` (umgesetzt, erprobt) | erledigt, Referenz |
| [`phase4_2c_recherche_presets_openfoam_su2.md`](phase4_2c_recherche_presets_openfoam_su2.md) | Literaturrecherche zu y⁺, Wandbehandlung, Vernetzung und Schemata mit Preset-Entscheidungen | erledigt, Referenz |
| [`phase4_6_vascular_physarum_weg_b.md`](phase4_6_vascular_physarum_weg_b.md) | Weg B: biologisches Fluss-Netzwerk (`PhysarumTopologySynthesizer`, Schleifen/Anastomosen) über `IVascularTopologySynthesizer` | nach dem neuen Showcase |
| [`kleinere_verbesserungen.md`](kleinere_verbesserungen.md) | Sammelplan für gefundene Probleme und kleine Verbesserungen, unabhängig von den Phasen | jederzeit auf Nutzerwunsch |
| [`phase5_llm_code_evolution_ausblick.md`](phase5_llm_code_evolution_ausblick.md) | Phase 5: LLM-gestützte Topologie-/Code-Evolution | nach Phase 4 und Community-Feedback |
| [`phase5_docker_container.md`](phase5_docker_container.md) | Phase 5 (AP 5.5): optionales Docker-/Apptainer-Image | nach Phase 4 |

## 3. Server-Zuordnung (Nutzerentscheidung 28.11.2026 nachts, gilt weiter)

| Server | Zweck | Verzeichnisse / Hinweise |
| :--- | :--- | :--- |
| **`BIC_12`** | Physik-Benchmarks (OpenFOAM/SU2, Phase 4.2/AP 6) | `~/Documents/FluidForge_ap6*` |
| **`BIC_10`** | Vascular-Kern (Atlas, Galerie, Voxel-Sweeps, Smoke, Mesh-Funnel, BoTorch-Studien) | frisches Deploy-Verzeichnis je Lauf (`~/Documents/FluidForge_<tag>`), OpenFOAM v2506, `~/miniconda/envs/opt-py` (BoTorch) |
| `BIC_09` | **keine neuen Jobs** | — |

Zugang nur per PowerShell-`ssh`/`scp` (Git-Bash-ssh scheitert am BOM in `~/.ssh/config`); Archive mit `tar --no-same-permissions --delay-directory-restore` entpacken; Skripte mit LF übertragen; PicoGK-Läufe unter `xvfb-run` mit `LD_LIBRARY_PATH=$HOME/miniconda/lib`.

## 4. Persönliche Notizen

- [`Anmerkungen.txt`](Anmerkungen.txt) — freie Notizen des Nutzers (nie automatisch überschreiben).

## 5. Archiv `.old/` (abgeschlossen oder abgelöst — für neue Sessions nicht nötig)

- **Phasen 1–3.5 & Strategie:** `phase1_entschlackung_und_kern.md`, `phase2_bedienung_physik_und_ziele.md`, `phase3_plan_a_openfoam_shapekernel_hybrid.md`, `phase3_5_korrekturplan_defaults_und_multifidelity.md`, `strategie_und_projektbewertung.md` (privat, nur lokal unter `.plans/`)
- **Vascular-Vorgänger:** `phase4_3a_vascular_algorithm_v4_bot_tree_redesign.md` (v4), `phase4_3a_vascular_v4_1_verbesserungsplan.md`, `phase4_3a_vascular_v4_2_robustheit_und_abschluss.md` (Code-Snapshot Branch `archive/vascular-v4_2-snapshot`), **neu archiviert 28.11.:** `phase4_stator_cooling_ring_v3_emergent_vascular.md` (v3-Showcase-Spezifikation; Showcase wird neu geplant), `phase4_5_vascular_routing_core_engine.md` (AP 4.4 — in v5 und V.14 erledigt)
- **Phase-4-Zwischenschritte:** `phase4_projektvorbereitung.md`, `phase4_ap41_und_b1_naca0012.md`, `phase4_stator_cooling_ring_v2.md`, `phase4_b1_2d_fix_und_naca2d_benchmark.md`, `phase4_presets_benchmarks_und_calibration_fix.md`
- **Alte v1-Pläne (vor 21.11.2026):** `ROADMAP_v1_2026-11-08.md`, `fem_ausblick.md` u. a.
