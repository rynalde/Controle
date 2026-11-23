/* Widgets interativos do Caderno de Controle de Formação.
 * Migrados do HTML original. Cada init* procura seus elementos pelo id;
 * se a seção não estiver na página, o widget é ignorado.
 * `signal` (AbortController) remove os listeners e para as animações. */

/** @param {AbortSignal} signal */
export function initFormacao(signal) {
  const on = (el, type, fn) => el.addEventListener(type, fn, { signal });
  const $ = s => document.querySelector(s);
  const $$ = s => Array.from(document.querySelectorAll(s));
  const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
  const fmt = (x, d = 2) => x.toFixed(d).replace('.', ',');
  const NS = 'http://www.w3.org/2000/svg';
  const DRONES = [{ id: 'cf1', color: '--d1' }, { id: 'cf2', color: '--d2' }, { id: 'cf3', color: '--d3' }];
  const PAIRS = [[0, 1], [0, 2], [1, 2]];

  /* ---------- Grafo compartilhado (§07, §08, laboratório) ---------- */
  const graph = { adj: [[0, 1, 1], [1, 0, 1], [1, 1, 0]], subs: [] };
  const notifyGraph = () => graph.subs.forEach(f => f());
  const laplacian = a => a.map((row, i) => row.map((v, j) => (i === j ? row.reduce((s, x) => s + x, 0) : -v)));
  // L sempre tem autovalor 0, então os outros dois saem de λ² − tr·λ + c2 = 0 (c2 = soma dos menores principais 2×2).
  function lapEig(L) {
    const tr = L[0][0] + L[1][1] + L[2][2];
    const c2 = L[0][0] * L[1][1] - L[0][1] ** 2 + L[0][0] * L[2][2] - L[0][2] ** 2 + L[1][1] * L[2][2] - L[1][2] ** 2;
    const d = Math.sqrt(Math.max(0, tr * tr - 4 * c2));
    return [0, (tr - d) / 2, (tr + d) / 2];
  }
  const graphName = () => {
    const n = PAIRS.filter(([i, j]) => graph.adj[i][j]).length;
    return n === 3 ? 'completo' : n === 2 ? 'linha' : n === 1 ? 'desconexo' : 'sem arestas';
  };

  /* ---------- §01a massa-mola-amortecedor ---------- */
  function initSS() {
    const sm = $('#ss-m'), sc = $('#ss-c'), sk = $('#ss-k'), svg = $('#ss-plot');
    const W = 640, H = 240, ml = 46, mr = 14, mt = 12, mb = 32, TMAX = 10, DT = 0.01;
    const sg = (v, d = 2) => (v < -5e-9 ? '−' : '') + fmt(Math.abs(v), d);
    function sim(m, c, k) {
      const f = (a, b) => [b, -(k / m) * a - (c / m) * b];
      const out = [];
      let x1 = 1, x2 = 0;
      for (let i = 0; i <= Math.round(TMAX / DT); i++) {
        out.push([i * DT, x1, x2]);
        const k1 = f(x1, x2);
        const k2 = f(x1 + DT / 2 * k1[0], x2 + DT / 2 * k1[1]);
        const k3 = f(x1 + DT / 2 * k2[0], x2 + DT / 2 * k2[1]);
        const k4 = f(x1 + DT * k3[0], x2 + DT * k3[1]);
        x1 += DT / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]);
        x2 += DT / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]);
      }
      return out;
    }
    function draw() {
      const m = +sm.value, c = +sc.value, k = +sk.value;
      $('#ss-m-out').textContent = `${fmt(m, 1)} kg`;
      $('#ss-c-out').textContent = `${fmt(c, 1)} N·s/m`;
      $('#ss-k-out').textContent = `${fmt(k, 1)} N/m`;
      const d = sim(m, c, k);
      let amp = 0;
      d.forEach(r => { amp = Math.max(amp, Math.abs(r[1]), Math.abs(r[2])); });
      const ymax = Math.max(1.2, amp * 1.08);
      const step = [0.5, 1, 2, 5].find(s => ymax / s <= 4) || 10;
      const X = t => ml + (t / TMAX) * (W - ml - mr);
      const Y = v => mt + (1 - (v + ymax) / (2 * ymax)) * (H - mt - mb);
      let g = '';
      for (let t = 0; t <= TMAX; t += 2) g += `<line x1="${X(t)}" y1="${mt}" x2="${X(t)}" y2="${H - mb}" class="s-grid"/><text x="${X(t)}" y="${H - 12}" class="s-s" text-anchor="middle">${t} s</text>`;
      for (let v = -Math.floor(ymax / step) * step; v <= ymax + 1e-9; v += step) {
        const zero = Math.abs(v) < 1e-9;
        g += `<line x1="${ml}" y1="${Y(v)}" x2="${W - mr}" y2="${Y(v)}" class="${zero ? 's-ln' : 's-grid'}"/><text x="${ml - 6}" y="${Y(v) + 4}" class="s-s" text-anchor="end">${sg(v, 1)}</text>`;
      }
      let p1 = '', p2 = '';
      d.forEach((r, i) => {
        if (i % 4) return;
        p1 += `${p1 ? 'L' : 'M'}${X(r[0]).toFixed(1)},${Y(r[1]).toFixed(1)}`;
        p2 += `${p2 ? 'L' : 'M'}${X(r[0]).toFixed(1)},${Y(r[2]).toFixed(1)}`;
      });
      g += `<path d="${p2}" class="s-ln" style="stroke:var(--d1);stroke-width:1.8"/><path d="${p1}" class="s-ln-acc" style="stroke-width:2.4"/>`;
      svg.innerHTML = g;

      const cell = v => `<span class="${Math.abs(v) < 1e-9 ? 'zero' : ''}">${sg(v)}</span>`;
      $('#ss-mats').innerHTML =
        `<div class="mat-wrap">A =<div class="mat" style="grid-template-columns:repeat(2,4.6em)">${[0, 1, -k / m, -c / m].map(cell).join('')}</div></div>` +
        `<div class="mat-wrap">B =<div class="mat" style="grid-template-columns:4.6em">${[0, 1 / m].map(cell).join('')}</div></div>`;

      const disc = c * c - 4 * m * k, zeta = c / (2 * Math.sqrt(k * m)), wn = Math.sqrt(k / m);
      let poles, sigma, kind, cls, txt;
      if (disc < -1e-6) {
        const re = -c / (2 * m), im = Math.sqrt(-disc) / (2 * m);
        poles = `${sg(re)} ± ${fmt(im)} j`;
        sigma = -re;
        if (c < 0.05) {
          kind = 'sem amortecimento'; cls = 'bad';
          txt = 'Sem amortecedor, nada tira energia do bloco. Ele balança para sempre, e os polos ficam sobre o eixo imaginário.';
        } else {
          kind = 'subamortecido'; cls = '';
          txt = `A parte real do polo (${sg(re)}) faz o balanço morrer. A parte imaginária (${fmt(im)} rad/s) faz o bloco oscilar.`;
        }
      } else {
        const r = Math.sqrt(Math.max(0, disc)), s1 = (-c + r) / (2 * m), s2 = (-c - r) / (2 * m);
        sigma = -s1;
        if (Math.abs(disc) <= 1e-6) {
          poles = `${sg(s1)} (duplo)`; kind = 'criticamente amortecido'; cls = 'good';
          txt = 'Os dois polos são iguais e reais. É o ponto em que o bloco volta ao repouso mais rápido sem passar dele.';
        } else {
          poles = `${sg(s1)} ; ${sg(s2)}`; kind = 'superamortecido'; cls = 'good';
          txt = 'Os polos são reais. O bloco volta sem oscilar, mas devagar, porque o amortecedor segura demais. O polo mais perto de zero é quem manda no tempo.';
        }
      }
      $('#ss-poles').textContent = poles;
      $('#ss-wn').textContent = `${fmt(wn)} rad/s`;
      $('#ss-z').textContent = fmt(zeta);
      $('#ss-ts').textContent = sigma > 1e-9 ? `${fmt(4 / sigma, 1)} s` : 'nunca';
      $('#ss-note').innerHTML = `<span class="chip ${cls}">${kind}</span> ${txt}`;
    }
    [sm, sc, sk].forEach(el => on(el, 'input', draw));
    draw();
  }

  /* ---------- §02 seno e ângulo pequeno ---------- */
  function initTilt() {
    const s = $('#t-ang'), svg = $('#t-plot');
    const W = 640, H = 220, ml = 46, mr = 14, mt = 12, mb = 30, XM = 45, YM = 0.8, G = 9.81;
    const X = a => ml + (a / XM) * (W - ml - mr), Y = v => mt + (1 - v / YM) * (H - mt - mb);
    function draw() {
      const a = +s.value, th = a * Math.PI / 180;
      $('#t-ang-out').textContent = `${a}°`;
      let g = '';
      for (let d = 0; d <= XM; d += 15) g += `<line x1="${X(d)}" y1="${mt}" x2="${X(d)}" y2="${H - mb}" class="s-grid"/><text x="${X(d)}" y="${H - 10}" class="s-s" text-anchor="middle">${d}°</text>`;
      for (let v = 0; v <= YM + 1e-9; v += 0.2) g += `<line x1="${ml}" y1="${Y(v)}" x2="${W - mr}" y2="${Y(v)}" class="s-grid"/><text x="${ml - 6}" y="${Y(v) + 4}" class="s-s" text-anchor="end">${fmt(v, 1)}</text>`;
      let p1 = '', p2 = '';
      for (let d = 0; d <= XM; d += 1) {
        const r = d * Math.PI / 180;
        p1 += `${d ? 'L' : 'M'}${X(d).toFixed(1)},${Y(r).toFixed(1)}`;
        p2 += `${d ? 'L' : 'M'}${X(d).toFixed(1)},${Y(Math.sin(r)).toFixed(1)}`;
      }
      g += `<path d="${p1}" class="s-ln-acc" style="stroke-width:2.2"/><path d="${p2}" class="s-ln-alert" style="stroke-width:2.2"/>`;
      g += `<line x1="${X(a)}" y1="${mt}" x2="${X(a)}" y2="${H - mb}" class="s-ln-mut"/><circle cx="${X(a)}" cy="${Y(th)}" r="4" class="s-fill-acc"/><circle cx="${X(a)}" cy="${Y(Math.sin(th))}" r="4" style="fill:var(--alert)"/>`;
      svg.innerHTML = g;
      $('#t-rad').textContent = fmt(th, 3);
      $('#t-sin').textContent = fmt(Math.sin(th), 3);
      $('#t-ap').textContent = `${fmt(G * th)} m/s²`;
      $('#t-ex').textContent = `${fmt(G * Math.tan(th))} m/s²`;
      const err = a === 0 ? 0 : 100 * (Math.tan(th) - th) / Math.tan(th);
      const oe = $('#t-err');
      oe.textContent = `${fmt(err, 1)} %`;
      oe.className = err < 2 ? 'good' : err > 5 ? 'bad' : '';
    }
    on(s, 'input', draw);
    draw();
  }

  /* ---------- §08 um polo só ---------- */
  function initPole1() {
    const sl = $('#e-s'), svg = $('#e-plot');
    const W = 640, H = 220, ml = 46, mr = 14, mt = 12, mb = 30, TM = 4, YM = 2;
    const sg = (v, d = 1) => (v < -5e-9 ? '−' : v > 5e-9 ? '+' : '') + fmt(Math.abs(v), d);
    const X = t => ml + (t / TM) * (W - ml - mr), Y = v => mt + (1 - v / YM) * (H - mt - mb);
    function draw() {
      const s = Math.round(+sl.value * 10) / 10;
      $('#e-s-out').textContent = sg(s);
      let g = '';
      for (let t = 0; t <= TM; t += 1) g += `<line x1="${X(t)}" y1="${mt}" x2="${X(t)}" y2="${H - mb}" class="s-grid"/><text x="${X(t)}" y="${H - 10}" class="s-s" text-anchor="middle">${t} s</text>`;
      for (let v = 0; v <= YM + 1e-9; v += 0.5) g += `<line x1="${ml}" y1="${Y(v)}" x2="${W - mr}" y2="${Y(v)}" class="s-grid"/><text x="${ml - 6}" y="${Y(v) + 4}" class="s-s" text-anchor="end">${fmt(v, 1)}</text>`;
      g += `<line x1="${ml}" y1="${Y(0.05)}" x2="${W - mr}" y2="${Y(0.05)}" class="s-ln-mut"/>`;
      let p = '', out = false;
      for (let i = 0; i <= 200; i++) {
        const t = (i / 200) * TM, v = Math.exp(s * t);
        if (v > YM) { out = true; p += `L${X(Math.log(YM) / s).toFixed(1)},${Y(YM).toFixed(1)}`; break; }
        p += `${i ? 'L' : 'M'}${X(t).toFixed(1)},${Y(v).toFixed(1)}`;
      }
      g += `<path d="${p}" class="s-ln-acc" style="stroke-width:2.4"/>`;
      if (out) g += `<text x="${Math.min(W - 150, X(Math.log(YM) / s) + 8)}" y="${mt + 14}" class="s-s" style="fill:var(--alert)">sai do gráfico e continua subindo</text>`;
      svg.innerHTML = g;
      $('#e-tc').textContent = s < 0 ? `${fmt(1 / -s, 2)} s` : '—';
      $('#e-1s').textContent = `${fmt(100 * Math.exp(s), 1)} %`;
      $('#e-t5').textContent = s < 0 ? `${fmt(Math.log(20) / -s, 1)} s` : 'nunca';
      const v = $('#e-v');
      if (s < 0) { v.textContent = 'estável'; v.className = 'good'; }
      else if (s === 0) { v.textContent = 'no limite'; v.className = ''; }
      else { v.textContent = 'instável'; v.className = 'bad'; }
    }
    on(sl, 'input', draw);
    draw();
  }

  /* ---------- §01a animação do massa-mola ---------- */
  function initMSD() {
    const M = 1, K = 5, X0 = 330, S = 80, YV = 1.35, FPUSH = 3, WIN = 8, DT = 1 / 240;
    const sg = (v, d = 2) => (v < -0.005 ? '−' : '') + fmt(Math.abs(v), d);
    const svg = $('#msd-svg'), mass = $('#msd-mass'), trace = $('#msd-trace');
    const st = { y: 1, v: 0, F: 0, t: 0, pushUntil: -1, run: true, auto: true, drag: false, still: 0, hist: [], speed: 1 };
    let c = 2;
    const acc = (y, v) => (-K * y - c * v + st.F) / M;
    function step() {
      st.F = st.t < st.pushUntil ? FPUSH : 0;
      if (!st.drag) {
        const { y, v } = st;
        const k1 = [v, acc(y, v)];
        const k2 = [v + DT / 2 * k1[1], acc(y + DT / 2 * k1[0], v + DT / 2 * k1[1])];
        const k3 = [v + DT / 2 * k2[1], acc(y + DT / 2 * k2[0], v + DT / 2 * k2[1])];
        const k4 = [v + DT * k3[1], acc(y + DT * k3[0], v + DT * k3[1])];
        st.y += DT / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]);
        st.v += DT / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]);
      }
      st.t += DT;
      st.hist.push([st.t, st.y, st.v]);
      while (st.hist.length && st.hist[0][0] < st.t - WIN) st.hist.shift();
      // demonstração automática: enquanto ninguém mexer, puxa de novo depois que o bloco para
      if (Math.abs(st.y) < 0.01 && Math.abs(st.v) < 0.01 && st.F === 0) st.still += DT; else st.still = 0;
      if (st.auto && st.still > 2) { st.y = 1; st.v = 0; st.still = 0; }
    }
    const setLine = (el, x1, y1, x2, y2) => { el.setAttribute('x1', x1); el.setAttribute('y1', y1); el.setAttribute('x2', x2); el.setAttribute('y2', y2); };
    function render() {
      const yd = Math.max(-YV, Math.min(YV, st.y));
      const cx = X0 + S * yd, left = cx - 40;
      mass.setAttribute('transform', `translate(${cx.toFixed(1)},0)`);
      // mola em zigue-zague entre a parede e o bloco
      const a = 46, b = left - 16, n = 12;
      let d = `M30,128 L${a},128`;
      for (let i = 1; i < n; i++) d += ` L${(a + (b - a) * i / n).toFixed(1)},${i % 2 ? 115 : 141}`;
      d += ` L${b.toFixed(1)},128 L${left.toFixed(1)},128`;
      $('#msd-spring').setAttribute('d', d);
      // pistão do amortecedor
      const plate = left - 120;
      setLine($('#msd-rod'), plate, 166, left, 166);
      setLine($('#msd-plate'), plate, 159, plate, 173);
      // setas de força (24 px por newton)
      const fk = -K * st.y, fc = -c * st.v;
      const arrow = (el, lab, f, yy) => {
        const L = Math.max(-160, Math.min(160, f * 24));
        el.style.opacity = Math.abs(L) < 10 ? 0 : 1;
        setLine(el, cx, yy, cx + L, yy);
        lab.textContent = `${sg(f, 1)} N`;
      };
      arrow($('#msd-fk'), $('#msd-fk-v'), fk, 50);
      arrow($('#msd-fc'), $('#msd-fc-v'), fc, 72);
      // deslocamento y
      const ya = $('#msd-yarr'), yl = $('#msd-ylab');
      ya.style.opacity = Math.abs(cx - X0) < 4 ? 0 : 1;
      setLine(ya, X0, 96, cx, 96);
      yl.textContent = `y = ${sg(st.y)} m`;
      if (cx >= X0) { yl.setAttribute('x', Math.max(cx, X0) + 8); yl.setAttribute('text-anchor', 'start'); }
      else { yl.setAttribute('x', cx - 8); yl.setAttribute('text-anchor', 'end'); }
      // entrada F
      const fa = $('#msd-farr'), fl = $('#msd-flab');
      fa.style.opacity = fl.style.opacity = st.F > 0 ? 1 : 0;
      setLine(fa, cx + 40, 148, cx + 40 + st.F * 20, 148);
      fl.setAttribute('x', cx + 46); fl.textContent = `F = ${fmt(st.F, 0)} N`;
      // painel
      const d2 = acc(st.y, st.v);
      $('#msd-x1').textContent = `${sg(st.y)} m`;
      $('#msd-x2').textContent = `${sg(st.v)} m/s`;
      $('#msd-f').textContent = `${fmt(st.F, 2)} N`;
      $('#msd-d1').textContent = `${sg(st.v)} m/s`;
      $('#msd-eq').textContent = `ẋ₂ = −5·x₁ − ${fmt(c, 0)}·x₂ + F`;
      $('#msd-d2').textContent = `−5·(${sg(st.y)}) − ${fmt(c, 0)}·(${sg(st.v)}) + ${fmt(st.F, 2)} = ${sg(d2)} m/s²`;
      // traço dos últimos segundos
      const W = 640, H = 120, ml = 34, mr = 8, mt = 8, mb = 8, YR = 2.5;
      const t1 = Math.max(WIN, st.t), t0 = t1 - WIN;
      const X = t => ml + ((t - t0) / WIN) * (W - ml - mr), Y = v => mt + (1 - (v + YR) / (2 * YR)) * (H - mt - mb);
      let g = '';
      for (const v of [-2, -1, 0, 1, 2]) g += `<line x1="${ml}" y1="${Y(v)}" x2="${W - mr}" y2="${Y(v)}" class="${v ? 's-grid' : 's-ln'}" style="${v ? '' : 'stroke-width:1'}"/><text x="${ml - 5}" y="${Y(v) + 4}" class="s-s" text-anchor="end">${v < 0 ? '−' + -v : v}</text>`;
      let p1 = '', p2 = '';
      st.hist.forEach((r, i) => {
        if (i % 6) return;
        const x = X(r[0]).toFixed(1);
        p1 += `${p1 ? 'L' : 'M'}${x},${Y(Math.max(-YR, Math.min(YR, r[1]))).toFixed(1)}`;
        p2 += `${p2 ? 'L' : 'M'}${x},${Y(Math.max(-YR, Math.min(YR, r[2]))).toFixed(1)}`;
      });
      g += `<path d="${p2}" class="s-ln" style="stroke:var(--d1);stroke-width:1.6"/><path d="${p1}" class="s-ln-acc" style="stroke-width:2.2"/>`;
      trace.innerHTML = g;
    }

    /* Controles */
    const play = $('#msd-play');
    const setRun = v => { st.run = v; play.textContent = v ? 'Pausar' : 'Continuar'; };
    const touched = () => { st.auto = false; };
    on(play, 'click', () => { touched(); setRun(!st.run); });
    on($('#msd-pull'), 'click', () => { touched(); st.y = 1; st.v = 0; st.pushUntil = -1; setRun(true); });
    on($('#msd-push'), 'click', () => { touched(); st.pushUntil = st.t + 1; setRun(true); });
    on($('#msd-noc'), 'change', e => { touched(); c = e.target.checked ? 0 : 2; render(); });
    on($('#msd-speed'), 'change', e => { st.speed = +e.target.value; });
    const toSvgX = ev => { const pt = svg.createSVGPoint(); pt.x = ev.clientX; pt.y = ev.clientY; return pt.matrixTransform(svg.getScreenCTM().inverse()).x; };
    on(mass, 'pointerdown', ev => { touched(); st.drag = true; st.v = 0; mass.setPointerCapture(ev.pointerId); mass.style.cursor = 'grabbing'; ev.preventDefault(); });
    on(mass, 'pointermove', ev => { if (!st.drag) return; st.y = Math.max(-1.2, Math.min(1.2, (toSvgX(ev) - X0) / S)); st.v = 0; render(); });
    const release = () => { if (!st.drag) return; st.drag = false; st.v = 0; mass.style.cursor = 'grab'; setRun(true); };
    on(mass, 'pointerup', release);
    on(mass, 'pointercancel', release);

    if (window.matchMedia('(prefers-reduced-motion: reduce)').matches) setRun(false);
    let last = null, accT = 0;
    function loop(now) {
      if (last !== null && st.run) {
        accT += Math.min(0.1, (now - last) / 1000) * st.speed;
        let n = 0;
        while (accT >= DT && n < 200) { step(); accT -= DT; n++; }
      }
      last = now;
      render();
      if (!signal.aborted) requestAnimationFrame(loop);
    }
    render();
    if (!signal.aborted) requestAnimationFrame(loop);
  }

  /* ---------- §03 resposta de primeira ordem ---------- */
  function initResponse() {
    const k = $('#r-k'), svg = $('#r-plot');
    const E0 = 0.6, VMAX = 0.3, TMAX = 8, W = 640, H = 240, ml = 46, mr = 14, mt = 12, mb = 32;
    const X = t => ml + (t / TMAX) * (W - ml - mr), Y = e => mt + (1 - e / 0.65) * (H - mt - mb);
    const sat = (t, kk) => {
      if (kk * E0 <= VMAX) return E0 * Math.exp(-kk * t);
      const t1 = (E0 - VMAX / kk) / VMAX;
      return t < t1 ? E0 - VMAX * t : (VMAX / kk) * Math.exp(-kk * (t - t1));
    };
    const t5sat = kk => {
      if (kk * E0 <= VMAX) return Math.log(E0 / 0.05) / kk;
      const t1 = (E0 - VMAX / kk) / VMAX;
      return VMAX / kk > 0.05 ? t1 + Math.log((VMAX / kk) / 0.05) / kk : (E0 - 0.05) / VMAX;
    };
    function draw() {
      const kk = +k.value;
      let g = '';
      for (let t = 0; t <= TMAX; t += 1) g += `<line x1="${X(t)}" y1="${mt}" x2="${X(t)}" y2="${H - mb}" class="s-grid"/><text x="${X(t)}" y="${H - 12}" class="s-s" text-anchor="middle">${t} s</text>`;
      for (let e = 0; e <= 0.6001; e += 0.2) g += `<line x1="${ml}" y1="${Y(e)}" x2="${W - mr}" y2="${Y(e)}" class="s-grid"/><text x="${ml - 6}" y="${Y(e) + 4}" class="s-s" text-anchor="end">${fmt(e, 1)} m</text>`;
      g += `<line x1="${ml}" y1="${Y(0.05)}" x2="${W - mr}" y2="${Y(0.05)}" class="s-ln-mut"/>`;
      let p1 = '', p2 = '';
      for (let i = 0; i <= 200; i++) {
        const t = (i / 200) * TMAX;
        p1 += `${i ? 'L' : 'M'}${X(t).toFixed(1)},${Y(E0 * Math.exp(-kk * t)).toFixed(1)}`;
        p2 += `${i ? 'L' : 'M'}${X(t).toFixed(1)},${Y(sat(t, kk)).toFixed(1)}`;
      }
      g += `<path d="${p1}" class="s-ln-acc" style="stroke-width:2.2"/><path d="${p2}" class="s-ln-alert" style="stroke-width:2.2"/>`;
      const tc = 1 / kk;
      if (tc <= TMAX) g += `<line x1="${X(tc)}" y1="${Y(E0 * Math.exp(-1))}" x2="${X(tc)}" y2="${H - mb}" class="s-ln-mut"/><circle cx="${X(tc)}" cy="${Y(E0 * Math.exp(-1))}" r="4" class="s-fill-acc"/><text x="${X(tc) + 6}" y="${Y(E0 * Math.exp(-1)) - 6}" class="s-s">T_c = 1/k (37%)</text>`;
      svg.innerHTML = g;
      $('#r-k-out').textContent = `${fmt(kk, 1)} s⁻¹`;
      $('#r-pole').textContent = `s = −${fmt(kk, 1)}`;
      $('#r-tc').textContent = `${fmt(tc, 2)} s`;
      $('#r-t5').textContent = `${fmt(Math.log(E0 / 0.05) / kk, 1)} s`;
      $('#r-t5s').textContent = `${fmt(t5sat(kk), 1)} s`;
    }
    on(k, 'input', draw);
    draw();
  }

  /* ---------- §03a degrau de velocidade: contínuo, ZOH exato e Euler ---------- */
  function initZOH() {
    const tauEl = $('#z-tau'), tsEl = $('#z-ts'), svg = $('#z-plot');
    const TMAX = 2, W = 640, H = 240, ml = 46, mr = 14, mt = 12, mb = 32, YMIN = -0.5, YMAX = 1.5;
    const X = t => ml + (t / TMAX) * (W - ml - mr);
    const Y = v => mt + (1 - (Math.min(YMAX, Math.max(YMIN, v)) - YMIN) / (YMAX - YMIN)) * (H - mt - mb);
    const sg = (v, d) => (v < -5e-9 ? '−' : '') + fmt(Math.abs(v), d);
    function draw() {
      const tau = +tauEl.value, ts = +tsEl.value;
      const a = Math.exp(-ts / tau), e = 1 - ts / tau;
      let g = '';
      for (let t = 0; t <= TMAX + 1e-9; t += 0.5) g += `<line x1="${X(t)}" y1="${mt}" x2="${X(t)}" y2="${H - mb}" class="s-grid"/><text x="${X(t)}" y="${H - 12}" class="s-s" text-anchor="middle">${fmt(t, 1)} s</text>`;
      for (let v = -0.5; v <= 1.5001; v += 0.5) g += `<line x1="${ml}" y1="${Y(v)}" x2="${W - mr}" y2="${Y(v)}" class="s-grid"/><text x="${ml - 6}" y="${Y(v) + 4}" class="s-s" text-anchor="end">${sg(v, 1)}</text>`;
      // comando: degrau unitário em t = 0, segurado em cada passo (escadinha)
      g += `<path d="M${X(0)},${Y(0)} L${X(0)},${Y(1)} L${X(TMAX)},${Y(1)}" class="s-ln-mut"/>`;
      let pc = '';
      for (let i = 0; i <= 300; i++) {
        const t = (i / 300) * TMAX;
        pc += `${i ? 'L' : 'M'}${X(t).toFixed(1)},${Y(1 - Math.exp(-t / tau)).toFixed(1)}`;
      }
      g += `<path d="${pc}" class="s-ln-acc" style="stroke-width:2.2"/>`;
      let vz = 0, ve = 0, err = 0, pe = '';
      const n = Math.round(TMAX / ts);
      for (let k = 0; k <= n; k++) {
        const t = k * ts;
        g += `<circle cx="${X(t).toFixed(1)}" cy="${Y(vz).toFixed(1)}" r="3.6" class="s-fill-acc"/>`;
        pe += `${k ? 'L' : 'M'}${X(t).toFixed(1)},${Y(ve).toFixed(1)}`;
        err = Math.max(err, Math.abs(ve - vz));
        vz = a * vz + (1 - a);   // ZOH exato
        ve = e * ve + ts / tau;  // Euler
      }
      g += `<path d="${pe}" class="s-ln" style="stroke:var(--d1);stroke-width:1.8;stroke-dasharray:5 3"/>`;
      svg.innerHTML = g;
      $('#z-tau-out').textContent = `${fmt(tau, 2)} s`;
      $('#z-a').textContent = fmt(a, 4);
      $('#z-e').textContent = `${sg(e, 4)}${Math.abs(e) >= 1 ? ' (instável)' : ''}`;
      $('#z-err').textContent = Math.abs(e) >= 1 ? 'cresce a cada passo' : `${fmt(100 * err, 1)} % do degrau`;
    }
    on(tauEl, 'input', draw);
    on(tsEl, 'change', draw);
    draw();
  }

  /* ---------- §07 explorador de grafos ---------- */
  function initGraph() {
    const svg = $('#g-svg');
    const P = [[150, 44], [52, 206], [248, 206]];
    function draw() {
      let g = '';
      PAIRS.forEach(([i, j]) => {
        const on = graph.adj[i][j];
        g += `<line x1="${P[i][0]}" y1="${P[i][1]}" x2="${P[j][0]}" y2="${P[j][1]}" class="${on ? 'edge-on' : 'edge-off'}"/>`;
        g += `<line x1="${P[i][0]}" y1="${P[i][1]}" x2="${P[j][0]}" y2="${P[j][1]}" class="edge-hit" data-e="${i}${j}" role="button" tabindex="0" aria-pressed="${!!on}" aria-label="Aresta ${DRONES[i].id}–${DRONES[j].id}"/>`;
      });
      P.forEach((p, i) => {
        g += `<circle cx="${p[0]}" cy="${p[1]}" r="17" style="fill:var(${DRONES[i].color})"/><text x="${p[0]}" y="${p[1] + 4}" text-anchor="middle" class="s-s" style="fill:var(--surface);font-weight:500">${DRONES[i].id}</text>`;
      });
      svg.innerHTML = g;
      svg.querySelectorAll('.edge-hit').forEach(el => {
        const toggle = () => { const [i, j] = el.dataset.e.split('').map(Number); graph.adj[i][j] = graph.adj[j][i] = 1 - graph.adj[i][j]; notifyGraph(); };
        on(el, 'click', toggle);
        on(el, 'keydown', ev => { if (ev.key === 'Enter' || ev.key === ' ') { ev.preventDefault(); toggle(); } });
      });
      const A = graph.adj, L = laplacian(A), D = L.map((r, i) => r.map((v, j) => (i === j ? v : 0)));
      const mat = (name, M) => `<div class="mat-wrap">${name} =<div class="mat">${M.flat().map(v => `<span class="${v === 0 ? 'zero' : ''}">${v < 0 ? '−' + -v : v}</span>`).join('')}</div></div>`;
      $('#g-mats').innerHTML = mat('A', A) + mat('D', D) + mat('L', L);
      const ev = lapEig(L), l2 = ev[1];
      const conn = l2 > 1e-9;
      $('#g-eig').innerHTML = `autovalores de L: 0 · <b>λ₂ = ${fmt(l2, 2)}</b> · λ₃ = ${fmt(ev[2], 2)} &nbsp;<span class="chip ${conn ? 'good' : 'bad'}">${conn ? 'conexo' : 'desconexo'}</span>`;
      $('#g-note').textContent = conn
        ? (l2 >= 2.99 ? 'Grafo completo: todos falam com todos. λ₂ = 3 é o máximo possível para três nós.' : 'Grafo em linha: a informação de uma ponta passa pelo nó do meio até chegar à outra. λ₂ menor, acordo mais lento.')
        : 'Com λ₂ = 0 há um grupo isolado. O termo de consenso não consegue alinhar os dois grupos, e só k_ref segura a formação.';
    }
    $$('[data-preset]').forEach(b => on(b, 'click', () => {
      const p = b.dataset.preset;
      const on = p === 'complete' ? [1, 1, 1] : p === 'line' ? [1, 1, 0] : [1, 0, 0];
      PAIRS.forEach(([i, j], n) => { graph.adj[i][j] = graph.adj[j][i] = on[n]; });
      notifyGraph();
    }));
    graph.subs.push(draw);
    draw();
  }

  /* ---------- §08 mapa de polos ---------- */
  function initPoles() {
    const ks = $('#p-k'), krs = $('#p-kr'), hz = $('#p-hz'), sS = $('#p-s'), sZ = $('#p-z');
    const ROWS = [['Estrutura virtual', 'vs'], ['Líder-seguidor', 'lf'], ['Consenso', 'cons']];
    function poles(k, kr) {
      const ev = lapEig(laplacian(graph.adj));
      return { vs: [-k, -k, -k], lf: [-k, -k, -k], cons: ev.map(l => -(k * l + kr)) };
    }
    function draw() {
      const k = +ks.value, kr = +krs.value, dt = 1 / +hz.value;
      $('#p-k-out').textContent = fmt(k, 1);
      $('#p-kr-out').textContent = fmt(kr, 1);
      const P = poles(k, kr);
      const all = [].concat(P.vs, P.cons);
      const xmin = -Math.max(4, Math.ceil(-Math.min(...all) * 1.12)), W = 640, ml = 130, mr = 24;
      const X = s => ml + ((s - xmin) / (1 - xmin)) * (W - ml - mr);
      const step = [1, 2, 5, 10, 20, 50].find(s => -xmin / s <= 10);
      let g = `<text x="${ml}" y="16" class="s-s">plano s (eixo real) · polo mais à esquerda = modo mais rápido</text>`;
      for (let s = 0; s >= xmin; s -= step) g += `<line x1="${X(s)}" y1="26" x2="${X(s)}" y2="146" class="s-grid"/><text x="${X(s)}" y="162" class="s-s" text-anchor="middle">${s === 0 ? '0' : '−' + -s}</text>`;
      g += `<line x1="${X(0)}" y1="26" x2="${X(0)}" y2="146" class="s-ln"/>`;
      ROWS.forEach(([name, key], r) => {
        const y = 48 + r * 40;
        g += `<text x="10" y="${y + 4}" class="s-t" style="font-size:13px">${name}</text><line x1="${ml}" y1="${y}" x2="${W - mr}" y2="${y}" class="s-grid"/>`;
        const seen = {};
        P[key].forEach(s => { const kk = s.toFixed(3); seen[kk] = (seen[kk] || 0) + 1; });
        Object.entries(seen).forEach(([s, n]) => {
          const x = X(+s);
          g += `<path d="M${x - 6},${y - 6} L${x + 6},${y + 6} M${x - 6},${y + 6} L${x + 6},${y - 6}" class="s-ln-acc" style="stroke-width:2.4"/>`;
          g += `<text x="${x}" y="${y - 10}" class="s-s" text-anchor="middle">${fmt(+s, 1)}${n > 1 ? ' ×' + n : ''}</text>`;
        });
      });
      sS.innerHTML = g;

      // Plano z: z = 1 + Δt·s
      const cx = 400, cy = 115, R = 80;
      const zs = Object.fromEntries(ROWS.map(([, key]) => [key, P[key].map(s => 1 + dt * s)]));
      const zmin = Math.min(-1.2, ...[].concat(...Object.values(zs)));
      const Zs = R * Math.min(1, 1.9 / -zmin);
      let h = `<text x="10" y="18" class="s-s">plano z (Δt = ${fmt(dt, 2)} s): estável se |z| &lt; 1</text>`;
      h += `<circle cx="${cx}" cy="${cy}" r="${Zs}" class="s-ln" style="fill:var(--accent-soft)"/>`;
      h += `<line x1="${cx - 2.1 * Zs}" y1="${cy}" x2="${cx + 1.4 * Zs}" y2="${cy}" class="s-grid"/><line x1="${cx}" y1="${cy - 1.3 * Zs}" x2="${cx}" y2="${cy + 1.3 * Zs}" class="s-grid"/>`;
      h += `<text x="${cx + Zs + 4}" y="${cy + 16}" class="s-s">1</text><text x="${cx - Zs - 14}" y="${cy + 16}" class="s-s">−1</text>`;
      const notes = [];
      ROWS.forEach(([name, key], r) => {
        const dy = (r - 1) * 14;
        let bad = false;
        zs[key].forEach(z => {
          const x = Math.max(8, cx + z * Zs), unstable = Math.abs(z) > 1 + 1e-9;
          bad = bad || unstable;
          h += `<path d="M${x - 5},${cy + dy - 5} L${x + 5},${cy + dy + 5} M${x - 5},${cy + dy + 5} L${x + 5},${cy + dy - 5}" class="${unstable ? 's-ln-alert' : 's-ln-acc'}" style="stroke-width:2.2"/>`;
        });
        h += `<text x="10" y="${60 + r * 22}" class="s-s" style="fill:var(${bad ? '--alert' : '--ink'})">${name}: ${bad ? 'instável' : 'estável'}</text>`;
        if (bad) notes.push(name);
      });
      sZ.innerHTML = h;
      const lmax = lapEig(laplacian(graph.adj))[2];
      $('#p-note').innerHTML = `Com Δt = ${fmt(dt, 2)} s, a estrutura virtual e o líder-seguidor ficam estáveis até k &lt; ${fmt(2 / dt, 0)}. O consenso, com o grafo ${graphName()}, fica até k &lt; ${fmt(Math.max(0, (2 / dt - kr) / Math.max(lmax, 1e-9)), 1)}. ` + (notes.length ? `<b style="color:var(--alert)">Instável agora: ${notes.join(', ')}.</b>` : 'Todas estáveis com estes ganhos.');
    }
    [ks, krs, hz].forEach(el => on(el, 'input', draw));
    graph.subs.push(draw);
    draw();
  }

  /* ---------- §11 laboratório ---------- */
  function initLab() {
    const DT = 0.05, VMAX = 0.3, GAMMA = 2, SIDE = 0.6, PUSH = 0.35, WINDOW = 30;
    const SPAWN = [[0, 0.693], [-0.6, -0.346], [0.6, -0.346]];
    const r0 = SIDE / (2 * Math.sin(Math.PI / 3));
    const OFF = [0, 1, 2].map(i => { const a = Math.PI / 2 + 2 * Math.PI * i / 3; return [r0 * Math.cos(a), r0 * Math.sin(a)]; });
    const rot = (v, th) => [Math.cos(th) * v[0] - Math.sin(th) * v[1], Math.sin(th) * v[0] + Math.cos(th) * v[1]];
    const sat = u => { const n = Math.hypot(u[0], u[1]); return n > VMAX ? [u[0] * VMAX / n, u[1] * VMAX / n] : u; };
    const C = [0, 0];
    const S = { law: 'vs', k: 1, kr: 0.5, ff: false, cbf: false, ds: 0.3, speed: 2, running: true };
    let st;

    function reset() {
      st = { t: 0, p: SPAWN.map(p => p.slice()), theta: 0, rot: null, hist: [], trails: [[], [], []], ev: 0, lastAbove: 0 };
    }
    const thetaAt = t => {
      if (!st.rot) return st.theta;
      const s = Math.min(1, (t - st.rot.t0) / st.rot.T);
      return st.rot.from + st.rot.delta * (1 - Math.cos(Math.PI * s)) / 2;
    };
    const thetaDot = t => {
      if (!st.rot) return 0;
      const s = (t - st.rot.t0) / st.rot.T;
      return s < 0 || s >= 1 ? 0 : st.rot.delta * Math.PI * Math.sin(Math.PI * s) / (2 * st.rot.T);
    };
    const targets = th => OFF.map(d => { const r = rot(d, th); return [C[0] + r[0], C[1] + r[1]]; });

    // Projeções sucessivas nos semiplanos 2 p_ijᵀ(u_i − u_j) ≥ −γ h_ij.
    // shortcut: aproxima o QP da CBF; para mais drones ou restrições ativas ao mesmo tempo, usar um solver de QP de verdade.
    function cbf(p, u) {
      const ds2 = S.ds * S.ds;
      for (let it = 0; it < 30; it++) {
        let ok = true;
        for (const [i, j] of PAIRS) {
          const a = [2 * (p[i][0] - p[j][0]), 2 * (p[i][1] - p[j][1])];
          const na = a[0] ** 2 + a[1] ** 2;
          if (na < 1e-12) continue;
          const b = -GAMMA * (na / 4 - ds2);
          const lhs = a[0] * (u[i][0] - u[j][0]) + a[1] * (u[i][1] - u[j][1]);
          if (lhs < b) {
            ok = false;
            const del = (b - lhs) / (2 * na);
            u[i][0] += del * a[0]; u[i][1] += del * a[1];
            u[j][0] -= del * a[0]; u[j][1] -= del * a[1];
          }
        }
        if (ok) break;
      }
      return u;
    }

    function step() {
      const th = thetaAt(st.t), w = S.ff ? thetaDot(st.t) : 0;
      const D = OFF.map(d => rot(d, th));
      const Dd = D.map(d => [-w * d[1], w * d[0]]);
      const p = st.p, k = S.k;
      let u;
      if (S.law === 'vs') {
        u = D.map((d, i) => sat([Dd[i][0] + k * (C[0] + d[0] - p[i][0]), Dd[i][1] + k * (C[1] + d[1] - p[i][1])]));
      } else if (S.law === 'lf') {
        const uL = sat([Dd[0][0] + k * (C[0] + D[0][0] - p[0][0]), Dd[0][1] + k * (C[1] + D[0][1] - p[0][1])]);
        u = [uL];
        for (let i = 1; i < 3; i++) {
          const goal = [p[0][0] + D[i][0] - D[0][0], p[0][1] + D[i][1] - D[0][1]];
          const ff = S.ff ? [uL[0] + Dd[i][0] - Dd[0][0], uL[1] + Dd[i][1] - Dd[0][1]] : [0, 0];
          u.push(sat([ff[0] + k * (goal[0] - p[i][0]), ff[1] + k * (goal[1] - p[i][1])]));
        }
      } else {
        const xi = p.map((pi, i) => [pi[0] - D[i][0], pi[1] - D[i][1]]);
        u = xi.map((x, i) => {
          let cx = 0, cy = 0;
          for (let j = 0; j < 3; j++) if (graph.adj[i][j]) { cx += x[0] - xi[j][0]; cy += x[1] - xi[j][1]; }
          return sat([Dd[i][0] - k * cx + S.kr * (C[0] - x[0]), Dd[i][1] - k * cy + S.kr * (C[1] - x[1])]);
        });
      }
      if (S.cbf) u = cbf(p, u.map(v => v.slice()));
      st.p = p.map((pi, i) => [pi[0] + DT * u[i][0], pi[1] + DT * u[i][1]]);
      st.t += DT;
      if (st.rot && st.t >= st.rot.t0 + st.rot.T) { st.theta = st.rot.from + st.rot.delta; st.rot = null; }
      const tg = targets(thetaAt(st.t));
      const E = st.p.reduce((s, pi, i) => s + Math.hypot(pi[0] - tg[i][0], pi[1] - tg[i][1]), 0) / 3;
      const dmin = Math.min(...PAIRS.map(([i, j]) => Math.hypot(st.p[i][0] - st.p[j][0], st.p[i][1] - st.p[j][1])));
      if (E >= 0.05) st.lastAbove = st.t;
      st.hist.push([st.t, E, dmin]);
      while (st.hist.length && st.hist[0][0] < st.t - WINDOW) st.hist.shift();
      st.p.forEach((pi, i) => { st.trails[i].push(pi.slice()); if (st.trails[i].length > 100) st.trails[i].shift(); });
    }

    const markEvent = () => { st.ev = st.t; st.lastAbove = st.t; };
    const settleRot = () => { if (st.rot) { st.theta = thetaAt(st.t); st.rot = null; } };

    /* Desenho */
    const cv = $('#lab-canvas'), pe = $('#plot-e'), pd = $('#plot-d');
    function fit(c, hFn) {
      const dpr = window.devicePixelRatio || 1, w = c.clientWidth;
      const h = hFn(w);
      c.style.height = h + 'px';
      if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); }
      const g = c.getContext('2d');
      g.setTransform(dpr, 0, 0, dpr, 0, 0);
      return [g, w, h];
    }
    function drawField() {
      const [g, w, h] = fit(cv, w => Math.min(520, Math.max(300, w * 0.66)));
      const col = { bg: css('--surface'), ink: css('--ink'), mut: css('--muted'), rule: css('--rule'), acc: css('--accent'), alert: css('--alert'), d: DRONES.map(d => css(d.color)) };
      const sc = Math.min(w / 2.8, h / 2.3), ox = w / 2, oy = h / 2;
      const P = q => [ox + q[0] * sc, oy - q[1] * sc];
      g.fillStyle = col.bg; g.fillRect(0, 0, w, h);
      g.lineWidth = 1;
      for (let v = -2; v <= 2; v += 0.25) {
        const major = Math.abs(v * 2 - Math.round(v * 2)) < 1e-6;
        g.strokeStyle = col.rule; g.globalAlpha = major ? 1 : 0.45;
        const [x] = P([v, 0]), [, y] = P([0, v]);
        g.beginPath(); g.moveTo(x, 0); g.lineTo(x, h); g.moveTo(0, y); g.lineTo(w, y); g.stroke();
      }
      g.globalAlpha = 1;
      g.fillStyle = col.mut; g.font = '11px "JetBrains Mono", monospace';
      for (let v = -1; v <= 1; v += 0.5) { const [x] = P([v, 0]); if (x > 20 && x < w - 20) g.fillText(`${fmt(v, 1)} m`, x + 3, h - 6); }

      const th = thetaAt(st.t), tg = targets(th);
      // estrutura virtual (forma desejada)
      g.setLineDash([5, 4]); g.strokeStyle = col.mut; g.lineWidth = 1.2;
      g.beginPath(); tg.forEach((q, i) => { const [x, y] = P(q); i ? g.lineTo(x, y) : g.moveTo(x, y); }); g.closePath(); g.stroke();
      g.setLineDash([]);
      // quem olha para quem
      g.strokeStyle = col.acc; g.lineWidth = 1.4; g.globalAlpha = 0.55;
      const links = S.law === 'cons' ? PAIRS.filter(([i, j]) => graph.adj[i][j]) : S.law === 'lf' ? [[1, 0], [2, 0]] : [];
      links.forEach(([i, j]) => { const [x1, y1] = P(st.p[i]), [x2, y2] = P(st.p[j]); g.beginPath(); g.moveTo(x1, y1); g.lineTo(x2, y2); g.stroke(); });
      g.globalAlpha = 1;
      // centro
      const [cx, cy] = P(C); g.strokeStyle = col.ink; g.lineWidth = 1.2;
      g.beginPath(); g.moveTo(cx - 6, cy); g.lineTo(cx + 6, cy); g.moveTo(cx, cy - 6); g.lineTo(cx, cy + 6); g.stroke();
      st.p.forEach((q, i) => {
        const c = col.d[i];
        // rastro
        g.strokeStyle = c; g.globalAlpha = 0.35; g.lineWidth = 2; g.beginPath();
        st.trails[i].forEach((t, n) => { const [x, y] = P(t); n ? g.lineTo(x, y) : g.moveTo(x, y); }); g.stroke();
        g.globalAlpha = 1;
        // alvo e erro
        const [tx, ty] = P(tg[i]), [x, y] = P(q);
        g.strokeStyle = c; g.lineWidth = 1.6; g.strokeRect(tx - 5, ty - 5, 10, 10);
        g.setLineDash([3, 3]); g.beginPath(); g.moveTo(x, y); g.lineTo(tx, ty); g.stroke(); g.setLineDash([]);
        if (S.cbf) { g.strokeStyle = col.alert; g.globalAlpha = 0.5; g.lineWidth = 1; g.beginPath(); g.arc(x, y, (S.ds / 2) * sc, 0, Math.PI * 2); g.stroke(); g.globalAlpha = 1; }
        g.fillStyle = c; g.beginPath(); g.arc(x, y, 8, 0, Math.PI * 2); g.fill();
        g.fillStyle = col.ink; g.font = '600 13px Inter, sans-serif';
        g.fillText(DRONES[i].id + (S.law === 'lf' && i === 0 ? ' · líder' : ''), x + 11, y - 9);
      });
      g.fillStyle = col.mut; g.font = '12px "JetBrains Mono", monospace';
      g.fillText(`θ = ${fmt(th * 180 / Math.PI, 0)}°`, 10, 18);
    }
    function drawPlot(c, idx, ymaxMin, refY, refCol) {
      const [g, w, h] = fit(c, () => 150);
      const col = { bg: css('--surface'), mut: css('--muted'), rule: css('--rule'), line: css(idx === 1 ? '--accent' : '--ink'), ref: css(refCol) };
      g.fillStyle = col.bg; g.fillRect(0, 0, w, h);
      const ml = 40, mb = 18, mt = 8, mr = 8;
      const ymax = Math.max(ymaxMin, ...st.hist.map(r => r[idx])) * 1.08;
      const t1 = Math.max(WINDOW, st.t), t0 = t1 - WINDOW;
      const X = t => ml + ((t - t0) / WINDOW) * (w - ml - mr), Y = v => mt + (1 - v / ymax) * (h - mt - mb);
      g.strokeStyle = col.rule; g.lineWidth = 1; g.fillStyle = col.mut; g.font = '10px "JetBrains Mono", monospace';
      const ystep = ymax > 1.2 ? 0.5 : ymax > 0.5 ? 0.2 : 0.1;
      for (let v = 0; v <= ymax; v += ystep) { g.beginPath(); g.moveTo(ml, Y(v)); g.lineTo(w - mr, Y(v)); g.stroke(); g.fillText(fmt(v, 1), 6, Y(v) + 3); }
      for (let t = Math.ceil(t0 / 10) * 10; t <= t1; t += 10) g.fillText(`${t}s`, X(t) - 8, h - 4);
      g.setLineDash([4, 4]); g.strokeStyle = col.ref; g.beginPath(); g.moveTo(ml, Y(refY)); g.lineTo(w - mr, Y(refY)); g.stroke(); g.setLineDash([]);
      if (st.hist.length > 1) {
        g.strokeStyle = col.line; g.lineWidth = 2; g.beginPath();
        st.hist.forEach((r, n) => { const x = X(r[0]), y = Y(r[idx]); n ? g.lineTo(x, y) : g.moveTo(x, y); });
        g.stroke();
        const last = st.hist[st.hist.length - 1];
        g.fillStyle = col.line; g.beginPath(); g.arc(X(last[0]), Y(last[idx]), 3, 0, Math.PI * 2); g.fill();
      }
    }
    function readout() {
      const last = st.hist[st.hist.length - 1] || [0, NaN, NaN];
      $('#o-t').textContent = `${fmt(st.t, 1)} s`;
      const oe = $('#o-e'); oe.textContent = isNaN(last[1]) ? '–' : `${fmt(last[1] * 100, 1)} cm`;
      oe.className = last[1] < 0.05 ? 'good' : '';
      const od = $('#o-d'); od.textContent = isNaN(last[2]) ? '–' : `${fmt(last[2], 2)} m`;
      od.className = last[2] < S.ds ? 'bad' : '';
      const oc = $('#o-c');
      if (last[1] < 0.05) { oc.textContent = `${fmt(st.lastAbove - st.ev, 1)} s`; oc.className = 'good'; }
      else { oc.textContent = 'fora da faixa'; oc.className = ''; }
    }
    function render() { drawField(); drawPlot(pe, 1, 0.2, 0.05, '--alert'); drawPlot(pd, 2, 1.2, S.ds, '--alert'); readout(); }

    /* Controles */
    const bindRange = (id, key, f) => { const el = $(id), out = $(id + '-out'); const up = () => { S[key] = +el.value; out.textContent = f(S[key]); }; on(el, 'input', () => { up(); render(); }); up(); };
    bindRange('#lab-k', 'k', v => fmt(v, 1));
    bindRange('#lab-kr', 'kr', v => fmt(v, 1));
    bindRange('#lab-ds', 'ds', v => `${fmt(v, 2)} m`);
    $$('input[name="law"]').forEach(r => on(r, 'change', () => { S.law = r.value; markEvent(); render(); }));
    on($('#lab-ff'), 'change', e => { S.ff = e.target.checked; });
    on($('#lab-cbf'), 'change', e => { S.cbf = e.target.checked; render(); });
    on($('#lab-speed'), 'change', e => { S.speed = +e.target.value; });
    $$('[data-push]').forEach(b => on(b, 'click', () => {
      const i = +b.dataset.push, q = st.p[i];
      let dx = q[0] - C[0], dy = q[1] - C[1];
      const n = Math.hypot(dx, dy) || 1;
      st.p[i] = [q[0] + PUSH * dx / n, q[1] + PUSH * dy / n];
      markEvent(); render();
    }));
    on($('#lab-rot'), 'click', () => { settleRot(); st.rot = { t0: st.t, T: 8, from: st.theta, delta: Math.PI / 2 }; markEvent(); });
    on($('#lab-inv'), 'click', () => { settleRot(); st.theta += Math.PI; markEvent(); render(); });
    const play = $('#lab-play');
    const setRunning = v => { S.running = v; play.textContent = v ? 'Pausar' : 'Continuar'; };
    on(play, 'click', () => setRunning(!S.running));
    on($('#lab-reset'), 'click', () => { reset(); render(); });
    const setGraphChip = () => {
      const l2 = lapEig(laplacian(graph.adj))[1];
      $('#lab-graph').textContent = `grafo do consenso: ${graphName()} · λ₂ = ${fmt(l2, 0)}`;
    };
    graph.subs.push(() => { setGraphChip(); render(); });
    setGraphChip();

    reset();
    if (window.matchMedia('(prefers-reduced-motion: reduce)').matches) setRunning(false);
    let lastT = null, acc = 0;
    function loop(now) {
      if (lastT !== null && S.running) {
        acc += Math.min(0.25, (now - lastT) / 1000) * S.speed;
        let n = 0;
        while (acc >= DT && n < 40) { step(); acc -= DT; n++; }
      }
      lastT = now;
      render();
      if (!signal.aborted) requestAnimationFrame(loop);
    }
    render();
    if (!signal.aborted) requestAnimationFrame(loop);
  }

  const inits = { initMSD, initSS, initPole1, initTilt, initResponse, initZOH, initGraph, initPoles, initLab };
  const need = { initMSD: '#msd-svg', initSS: '#ss-plot', initPole1: '#e-plot', initTilt: '#t-plot', initResponse: '#r-plot', initZOH: '#z-plot', initGraph: '#g-svg', initPoles: '#p-s', initLab: '#lab-canvas' };
  for (const [name, fn] of Object.entries(inits)) {
    if (!document.querySelector(need[name])) continue;
    try { fn(); } catch (err) { console.error(`[caderno] falha em ${name}`, err); }
  }
}
