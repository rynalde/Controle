/* Player de aulas animadas (estilo 3Blue1Brown) com manim-web.
 * Uma aula é { id, title, steps: [{ caption, run(scene, ctx, M) }] }.
 * - caption: narração do passo (aparece como legenda; se existir
 *   /audio/<id>/<NN>.mp3, o áudio toca junto).
 * - run: anima o passo; ctx guarda objetos entre passos; M é o módulo manim-web.
 * Modos: "passo a passo" (espera o clique em Próximo) ou "contínuo". */

import katex from 'katex';

const BG = '#1A1A1A';

/** Renderiza \( … \) dentro da legenda. */
const capHtml = (s) =>
  s.replace(/\\\((.+?)\\\)/g, (_, t) => katex.renderToString(t, { throwOnError: false }));

async function audioExists(url) {
  try { const r = await fetch(url, { method: 'HEAD' }); return r.ok; } catch { return false; }
}

/** @param {HTMLElement} root @param {any} lesson @param {AbortSignal} signal */
export async function mountAula(root, lesson, signal) {
  const M = await import('manim-web');
  root.innerHTML = `
    <div class="aula-head"><span class="tag">Aula animada</span><b>${lesson.title}</b></div>
    <div class="aula-stage"><div class="aula-canvas"></div>
      <button type="button" class="aula-start">▶ Assistir aula</button></div>
    <p class="aula-cap" aria-live="polite"></p>
    <div class="aula-ctrl">
      <button type="button" class="btn primary" data-a="next">Próximo ▶</button>
      <button type="button" class="btn" data-a="restart">⟲ Recomeçar</button>
      <label class="check"><input type="checkbox" data-a="auto"> contínuo</label>
      <label class="check"><input type="checkbox" data-a="sound" checked> áudio</label>
      <span class="aula-dots"></span>
    </div>`;
  const $ = (s) => root.querySelector(s);
  const cap = $('.aula-cap'), dots = $('.aula-dots'), next = $('[data-a="next"]');
  const auto = $('[data-a="auto"]'), sound = $('[data-a="sound"]');
  const n = lesson.steps.length;
  dots.innerHTML = lesson.steps.map(() => '<i></i>').join('');
  const audio = new Audio();
  signal.addEventListener('abort', () => audio.pause());

  let scene = null, run = 0, gate = null;
  const waitClick = () => new Promise((res) => { gate = res; });
  const markDot = (i) => dots.querySelectorAll('i').forEach((d, j) => d.className = j < i ? 'done' : j === i ? 'now' : '');

  function newScene() {
    if (scene) { try { scene.dispose(); } catch {} }
    const box = $('.aula-canvas');
    box.innerHTML = '';
    const w = box.clientWidth || 720;
    scene = new M.Scene(box, { width: w, height: Math.round((w * 9) / 16), backgroundColor: BG, autoResize: true });
    return scene;
  }

  async function playAudio(id, i) {
    if (!sound.checked) return;
    const url = `/audio/${id}/${String(i + 1).padStart(2, '0')}.mp3`;
    if (!(await audioExists(url))) return;
    audio.src = url;
    try { await audio.play(); } catch { return; }
    await new Promise((res) => { audio.onended = res; audio.onerror = res; signal.addEventListener('abort', res); });
  }

  async function start() {
    const my = ++run;
    audio.pause();
    $('.aula-start').hidden = true;
    let s;
    try { s = newScene(); } catch (err) {
      console.error('[aula] sem WebGL', err);
      cap.textContent = 'Este navegador não liberou WebGL, que as aulas animadas precisam. Abra o caderno no Chrome, Firefox ou Edge com aceleração de hardware ativada.';
      $('.aula-start').hidden = false;
      return;
    }
    const ctx = {};
    for (let i = 0; i < n; i++) {
      if (my !== run || signal.aborted) return;
      const step = lesson.steps[i];
      markDot(i);
      cap.innerHTML = capHtml(step.caption);
      next.disabled = true;
      try {
        await Promise.all([step.run(s, ctx, M), playAudio(lesson.id, i)]);
      } catch (err) { console.error('[aula] passo', i + 1, err); }
      if (my !== run || signal.aborted) return;
      next.disabled = false;
      if (i === n - 1) break;
      if (auto.checked) await s.wait(0.8); else await waitClick();
    }
    markDot(n);
    next.textContent = 'Fim ✓';
    next.disabled = true;
  }

  next.addEventListener('click', () => { const g = gate; gate = null; g && g(); }, { signal });
  $('.aula-start').addEventListener('click', start, { signal });
  $('[data-a="restart"]').addEventListener('click', () => { next.textContent = 'Próximo ▶'; gate = null; start(); }, { signal });
  signal.addEventListener('abort', () => { run++; try { scene && scene.dispose(); } catch {} });
  cap.textContent = `${n} passos · clique em “Assistir aula”.`;
}
