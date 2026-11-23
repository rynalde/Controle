# CLAUDE.md

## Documentation format: OKF v0.2

`relatory/` and `plano-de-trabalho/` are bundles in Google's Open Knowledge Format v0.2
(spec: https://github.com/GoogleCloudPlatform/knowledge-catalog/blob/main/okf/SPEC.md).
Any new documentation bundle follows the same rules.

- One concept = one `.md` file with a YAML frontmatter block. `type` is required, and every file
  here also has `title`, `description` (one sentence), `tags`, `generated`, and `status`.
- `index.md` and `log.md` are reserved names, never concepts.
  - `index.md` has no frontmatter, except the bundle root, which has only `okf_version: "0.2"`.
    The body is `# Heading` sections with `* [Title](path) - description` lines. Copy the
    concept's `description` into its line.
  - `log.md` holds dated entries, newest first: `## YYYY-MM-DD`, then `* **Creation|Update|Deprecation**: ...`.
- `generated: { by: <actor>, at: <ISO 8601 with offset> }`. Actors: `claude-code/<model-id>` for you,
  `human:rynalde` for the user. Get the time with `date -Iseconds`.
- Never add `verified` yourself. Only the user marks content as reviewed, with
  `verified: { by: human:rynalde, at: ... }`.
- `status`: `draft` (not reviewed), `stable`, `deprecated`.
- Provenance goes in `sources` (`id`, `resource`, `title`, optional `author`/`last_modified`). Cite it in
  the body with a footnote keyed by the id (`[^id]`), not a "Citations" list.
- Links between concepts use bundle-root paths: `[Etapa 2](/etapas/etapa-2.md)`.
- After adding or renaming a concept, update the directory's `index.md` and `log.md`.

### relatory/ (daily logs, English)

- One file per day, `YYYY-MM-DD.md`, `type: Daily Log`, `status: draft`. Copy the last day's file
  for the frontmatter shape.
- Add one line to `relatory/index.md`, newest first.

### plano-de-trabalho/ (signed internship plan, Portuguese)

- A transcription of the signed PDF
  `~/Downloads/Plano_de_Trabalho_Estagio_Rynalde_Lighthouse_LCP_UFMA_assinado_assinado.pdf`
  (source id `plano-assinado`). Keep the wording as signed. Never rewrite the plan's content.
- One concept per section of the plan. One concept per phase in `etapas/`, with `start`/`end` dates.
- When work in the repo relates to a phase (`etapas/etapa-N.md`), say which one in the daily log.
