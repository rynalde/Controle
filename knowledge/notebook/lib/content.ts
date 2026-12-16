import { readFile } from "node:fs/promises";
import path from "node:path";
import { renderMath, type MathError } from "./math";

const ROOT = path.join(process.cwd(), "content");

/** Lê um fragmento HTML de content/ (só no servidor) e já renderiza as fórmulas. */
export async function readFragment(...parts: string[]) {
  const raw = await readFile(path.join(ROOT, ...parts), "utf8");
  const errors: MathError[] = [];
  const html = renderMath(raw, errors);
  for (const e of errors) console.warn(`[caderno] fórmula com erro em ${parts.join("/")}: ${e.tex}\n  ${e.message}`);
  return html;
}
