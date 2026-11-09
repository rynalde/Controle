import katex from "katex";

/**
 * Renderiza as fórmulas \( … \) e \[ … \] de um fragmento HTML no servidor (KaTeX),
 * para que apareçam prontas no navegador, sem depender de script.
 * Não mexe dentro de <svg>, <code>, <pre>, <script>, <style> e <textarea>.
 */
const SKIP = /<(svg|code|pre|script|style|textarea)\b[\s\S]*?<\/\1>/gi;
const decode = (s: string) =>
  s.replace(/&lt;/g, "<").replace(/&gt;/g, ">").replace(/&nbsp;/g, " ").replace(/&quot;/g, '"').replace(/&#39;/g, "'").replace(/&amp;/g, "&");

export type MathError = { tex: string; message: string };

function render(tex: string, displayMode: boolean, errors: MathError[]) {
  const src = decode(tex.trim());
  try {
    return katex.renderToString(src, { displayMode, throwOnError: true, strict: false, output: "htmlAndMathml" });
  } catch (e) {
    errors.push({ tex: src, message: (e as Error).message });
    return katex.renderToString(src, { displayMode, throwOnError: false, strict: false });
  }
}

function renderText(html: string, errors: MathError[]) {
  return html
    .replace(/\\\[([\s\S]+?)\\\]/g, (_, t) => render(t, true, errors))
    .replace(/\\\(([\s\S]+?)\\\)/g, (_, t) => render(t, false, errors));
}

export function renderMath(html: string, errors: MathError[] = []) {
  let out = "", last = 0;
  for (const m of html.matchAll(SKIP)) {
    out += renderText(html.slice(last, m.index), errors) + m[0];
    last = (m.index ?? 0) + m[0].length;
  }
  return out + renderText(html.slice(last), errors);
}
