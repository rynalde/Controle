"use client";

import { useEffect } from "react";

/** Liga os widgets interativos e as aulas animadas de um caderno depois que a página aparece. */
export default function Widgets({ kind }: { kind?: "formacao" | "levitador" }) {
  useEffect(() => {
    const ctrl = new AbortController();
    const { signal } = ctrl;
    (async () => {
      if (kind) {
        const init = kind === "formacao"
          ? (await import("@/lib/widgets/formacao.js")).initFormacao
          : (await import("@/lib/widgets/levitador.js")).initLevitador;
        if (!signal.aborted) init(signal);
      }
      const slots = Array.from(document.querySelectorAll<HTMLElement>("[data-aula]"));
      if (!slots.length || signal.aborted) return;
      const [{ aulas }, { mountAula }] = await Promise.all([
        import("@/lib/aulas/index.js"),
        import("@/lib/aulas/player.js"),
      ]);
      for (const el of slots) {
        const load = (aulas as Record<string, () => Promise<{ default: unknown }>>)[el.dataset.aula ?? ""];
        if (!load || signal.aborted) continue;
        const lesson = (await load()).default;
        mountAula(el, lesson, signal).catch((e: unknown) => console.error("[aula]", e));
      }
    })();
    return () => ctrl.abort();
  }, [kind]);
  return null;
}
