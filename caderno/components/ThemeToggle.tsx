"use client";

import { useEffect, useState } from "react";

const ORDER = ["auto", "light", "dark"] as const;
type Mode = (typeof ORDER)[number];
const LABEL: Record<Mode, string> = { auto: "tema: automático", light: "tema: claro", dark: "tema: escuro" };

function apply(mode: Mode) {
  const el = document.documentElement;
  if (mode === "auto") el.removeAttribute("data-theme");
  else el.setAttribute("data-theme", mode);
}

export default function ThemeToggle() {
  const [mode, setMode] = useState<Mode>("auto");
  useEffect(() => {
    let saved: Mode = "auto";
    try { saved = (localStorage.getItem("caderno-tema") as Mode) || "auto"; } catch {}
    if (!ORDER.includes(saved)) saved = "auto";
    setMode(saved);
    apply(saved);
  }, []);
  const next = () => {
    const m = ORDER[(ORDER.indexOf(mode) + 1) % ORDER.length];
    setMode(m);
    apply(m);
    try { localStorage.setItem("caderno-tema", m); } catch {}
  };
  return <button type="button" className="theme-btn" onClick={next}>{LABEL[mode]}</button>;
}
