"use client";

import { useEffect } from "react";

/** Liga os widgets interativos e as aulas animadas de um caderno depois que a página aparece. */
export default function Widgets({ kind }: { kind?: "formacao" }) {
  useEffect(() => {
    const ctrl = new AbortController();
    const { signal } = ctrl;
    (async () => {
      if (kind === "formacao") {
        const { initFormacao } = await import("@/lib/widgets/formacao.js");
        if (!signal.aborted) initFormacao(signal);
      }
      const slots = Array.from(document.querySelectorAll<HTMLElement>("[data-aula]"));
      if (!slots.length || signal.aborted) return;
      const [{ aulas }, { mountAula }] = await Promise.all([
        import("@/lib/lessons/index.js"),
        import("@/lib/lessons/player.js"),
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
