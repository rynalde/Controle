---
type: Instruções
title: "AGENTS.md"
description: Regras do Next.js para agentes que editam o caderno
---

<!-- BEGIN:nextjs-agent-rules -->

## This is NOT the Next.js you know

This version has breaking changes — APIs, conventions, and file structure may all differ from your training data. Read the relevant guide in `node_modules/next/dist/docs/` (resolved from this file's directory; in monorepos the `next` package may not be visible from the repo root) before writing any code. Heed deprecation notices.

This block is written and re-added by `next dev` — verify at `node_modules/next/dist/server/lib/generate-agent-files.js`. Removing it from a diff only re-creates the uncommitted change; committing it with your work keeps the tree clean.

<!-- END:nextjs-agent-rules -->

## Notas do caderno

- Comandos a partir da raiz do repositório: `npm --prefix knowledge/notebook install`, `npm --prefix knowledge/notebook run dev`, `npm --prefix knowledge/notebook run build`.
- Conteúdo em `knowledge/notebook/content/formation/`; aulas em `lib/lessons/`; figuras em `public/figures/`; áudio em `public/audio/`.
