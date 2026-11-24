# Controle: state-space control for the Crazyflie, with the pneumatic levitator as study bench

Internship project (IFMA / LCP-UFMA). The workflow is **daily reports → article**.

**The repository is governed by `documentos/trajetoria`** (trajectory control of the Crazyflie micro-UAV). Code that this document does not use does not stay in the repository. The exceptions are `relatorios/` and `caderno/`, which are kept whole.

## Scope

- **Official work:** the signed internship plan. Cooperative formation control with Crazyflie 2.X and the Lighthouse system at LCP/UFMA, 2026-10-22 to 2026-12-18.
- **Core of the current fortnight (due 2026-11-20):** the supervisor's handwritten sheet.
  1. State-space control: pole placement, DLQT, on-line DLQT, applied to the levitator and to the drone.
  2. Nonlinear model of the drone, to evaluate controller designs.
  3. Linear model of the drone, for the DLQT design.
  4. Courses: Digital Control, Nonlinear Systems, PDA-CM.
- **Study material only:** the pneumatic levitator and its Phase 1 to 3 documents. The levitator is the bench where each method is rehearsed before the drone. Fixing the Phase documents and PID tuning are not deliverables.
- **Acronyms (all control theory):** DLQR = Discrete Linear Quadratic Regulator. DLQT = Discrete Linear Quadratic Tracker. On-line = the controller is computed during operation. PDA = Programação Dinâmica Aproximada (approximate dynamic programming). The "CM" in PDA-CM is not confirmed.
- Tie every piece of work to an item of the sheet, and keep the documentation free of anything outside this scope.

| Path | What it is |
|---|---|
| `relatorios/` | Knowledge bundle in Open Knowledge Format (OKF) v0.2. Daily reports and the indexes. |
| `artigo/` | The LaTeX article. Written only from reports. Does not exist until the first report is `stable`. |
| `caderno/` | Next.js study notebook. It has its own `caderno/AGENTS.md`; read it before touching code there. |
| `PLANO_Q2_Levitador_Crazyflie.md`, `TODO_caderno.md` | Planning documents. Reference only. |
| `documentos/trajetoria/` | The governing LaTeX document, with its compiled PDF: trajectory tracking, discretization, MuJoCo, firmware and CrazySim (Bitcraze frame). |
| `simulador/` | All the code of the document, as modules with a GUI (`uv run python -m simulador`): `modelo.py`, `analises.py` (phases 1 to 6), `planta_mujoco.py` (MuJoCo tests, Menagerie model in `modelos/`), `firmware.py` (outer loop, emulated firmware), `crazysim.py` (CrazySim used as a library, no patches), `app.py`. Document figures are saved straight to `documentos/trajetoria/figures/`; flight logs go to `out/` (ignored). |
| `voo/` | Real Crazyflie flight with Lighthouse (`uv run python -m voo verificar \| hover`): pre-flight and hand-held sign checks, hover at 0.5 m with the outer loop from `simulador/firmware.py`, safety envelope and landing. See `voo/README.md`. Logs go to `out/voo_real/`. |
| `prompts/` | Specification for a coding agent (LQI, mixer, validation). |

Files removed in the 2026-11-23 reorganization (levitator scripts and bench data, the old item 1 and 2 scripts, the original CrazySim logs) are on the `backup-antes-da-limpeza-2026-11-23` branch. A report source that points at one of them links to that branch on GitHub. The modelling document, its script, the CrazySim Docker setup and the loose scripts (`scripts/`, `crazysim/`, `dados/`), replaced by `simulador/`, were removed the same day; they are in commit `1482a06` on `master`.

## OKF bundle (`relatorios/`)

Spec: <https://github.com/GoogleCloudPlatform/open-knowledge-format/blob/main/SPEC.md>

```
relatorios/
  index.md                    root index, carries okf_version
  log.md                      update log, newest first
  diario/
    index.md                  index of daily reports
    AAAA-MM-DD.md             one report per working day
  references/
    index.md                  index of the per-type indexes
    notebooks/index.md        notebook sections and narration scripts
    plans/index.md            planning documents
    scripts/index.md          verification scripts
```

### Daily report

File: `relatorios/diario/AAAA-MM-DD.md`. Body in Portuguese, with these four headings in this order: `# Feito`, `# Resultados`, `# Pendências e dúvidas`, `# Próximo dia`.

Frontmatter:

```yaml
type: Relatório Diário
title: Relatório de DD/MM/AAAA
description: <one sentence>
tags: [<tag>, ...]
status: draft
date: AAAA-MM-DD                     # the day the report covers; never changes
last_updated: AAAA-MM-DDTHH:MM:SSZ   # set on every edit
generated: { by: <actor>, at: AAAA-MM-DDTHH:MM:SSZ }
sources:
  - id: <stable-key>
    resource: <relative path or URL>
    title: <label>
```

Rules:

- Every claim taken from a source carries a footnote whose label is that source's `id` (`[^plano-q2]`), with the footnote definition at the end of the file.
- `generated.by` uses the OKF actor convention: `<tool>/<model>` for an agent (`claude-code/claude-fable-5`, `agy/gemini-3.8-flash`), `human:rynalde` for Rynalde.
- A report written by an agent starts `status: draft` with no `verified` key. Agents never add `verified` and never set `stable`. Only Rynalde does, after reading: `verified: { by: human:rynalde, at: ... }`.
- If an agent changes the content of a `stable` report, it sets `status: draft` again and removes nothing from `verified`; Rynalde re-confirms.

### Dates

- All timestamps are ISO 8601 in UTC (`2026-11-09T19:56:38Z`). Get the value with `date -u +%Y-%m-%dT%H:%M:%SZ`; do not guess it.
- Concept files (anything that is not `index.md` or `log.md`): `date` and `last_updated` in the frontmatter. On every edit, set `last_updated` and `generated.at` to the same instant.
- `index.md` and `log.md` have no frontmatter in OKF, so their dates go in the last line of the file: `_Created: AAAA-MM-DD · Last updated: AAAA-MM-DDTHH:MM:SSZ_`. Update the second value on every edit.
- The root `relatorios/index.md` is the exception: it keeps `okf_version`, `date` and `last_updated` in its frontmatter.

### Indexes

- Indexes are written in English, one bullet per file: `* [Title](relative-path) - one-line description`.
- There is one index per type of file. When you add a file of an existing type, add its bullet to that type's index. When you add a new type of file, create `relatorios/references/<type>/index.md` and link it from both `relatorios/index.md` and `relatorios/references/index.md`.
- A new notebook section also needs its line in `caderno/content/cadernos.ts`; keep the index title equal to the section's heading.

### Checklist after writing or editing a report

1. Frontmatter complete; `last_updated` and `generated.at` refreshed.
2. Bullet added or updated in `relatorios/diario/index.md`, and that index's last-updated line refreshed.
3. Entry added at the top of today's heading in `relatorios/log.md` (`* **Creation**: ...` or `* **Update**: ...`), and its last-updated line refreshed.
4. Every footnote label matches a `sources[].id`.

## Article (`artigo/`)

- LaTeX, main file `artigo/main.tex`, compiled with `latexmk -pdf`.
- Use only content from reports whose `status` is `stable`. If the needed report is still `draft`, stop and say so.
- In Claude Code Desktop, `/latex artigo/main.tex` shows the PDF in a pane beside the chat.

## Numbers

- A numerical value enters a report or the article only after it is recomputed with code in `simulador/` (or a script indexed in `relatorios/references/scripts/`).
- A parameter that was not measured on the bench is labelled as a course example value, never as data. `K = 1` and `τ = 1 s` are example values.

## Do not

- Do not delete or move `caderno/`, the plan or the backlog; reports cite them as sources.
- Do not write LaTeX build files into the project; use `-outdir` outside it.
