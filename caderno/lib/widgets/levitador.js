/* Widgets interativos do Caderno do Levitador Pneumático.
 * Modelo de exemplo do curso (Fase 2): G(s) = βK / (s(s+β)(τs+1)), β = 4,842, K = τ = 1.
 * Estados x = [z, ż, v_w] (desvios em relação ao equilíbrio). Dados SIMULADOS. */

const BETA = 4.842, K = 1, TAU = 1;
const KU = BETA + 1; // ganho crítico com realimentação unitária (Routh), = 5,842 quando τ = 1
const fmt = (x, d = 2) => x.toFixed(d).replace('.', ',');

/** @param {AbortSignal} signal */
export function initLevitador(signal) {
  const on = (el, type, fn) => el && el.addEventListener(type, fn, { signal });
  const $ = (s) => document.querySelector(s);
  if ($('#loop-plot')) initLoop($, on);
  if ($('#mo-plot')) initMotor($, on);
  if ($('#ty-plot')) initTaylor($, on);
  if ($('#bo-plot')) initBode($, on);
  if ($('#es-plot')) initEstados($, on);
  if ($('#dg-plot')) initDegrau($, on);
  if ($('#lgr-plot')) initLgr($, on);
}

/* ---------- §04 motor CC: degrau de tensão ---------- */
function motorParams(V, R, k, J, b) {
  const den = b * R + k * k; // b·R_a + K_t·K_e, com K_t = K_e = k
  return { K: k / den, tau: (J * R) / den, V };
}
const nice = (x, list) => list.find((v) => v >= x) || list[list.length - 1];

function initMotor($, on) {
  const ids = ['v', 'r', 'k', 'j', 'b'];
  const el = Object.fromEntries(ids.map((i) => [i, $('#mo-' + i)]));
  const svg = $('#mo-plot');
  const W = 640, H = 240, ml = 56, mr = 14, mt = 12, mb = 32;
  const read = () => ({ V: +el.v.value, R: +el.r.value, k: +el.k.value, J: +el.j.value * 1e-5, b: +el.b.value * 1e-5 });
  const REF = motorParams(12, 2, 0.02, 5e-5, 1e-5); // valores iniciais, para comparação
  const sci = (x) => fmt(x * 1e5, 0) + '×10⁻⁵';
  function draw() {
    const q = read();
    $('#mo-v-out').textContent = `${fmt(q.V, 1)} V`;
    $('#mo-r-out').textContent = `${fmt(q.R, 1)} Ω`;
    $('#mo-k-out').textContent = fmt(q.k, 3);
    $('#mo-j-out').textContent = `${sci(q.J)} kg·m²`;
    $('#mo-b-out').textContent = `${sci(q.b)} N·m·s`;
    const p = motorParams(q.V, q.R, q.k, q.J, q.b);
    const wss = p.K * p.V, wref = REF.K * REF.V;
    const TMAX = nice(5 * Math.max(p.tau, REF.tau), [0.5, 1, 2, 5, 10, 20, 50, 100, 200]);
    const YMAX = nice(1.1 * Math.max(wss, wref), [100, 200, 500, 1000, 2000, 5000, 10000, 20000]);
    const X = (t) => ml + (t / TMAX) * (W - ml - mr), Y = (v) => mt + (1 - v / YMAX) * (H - mt - mb);
    const resp = (pp, t) => pp.K * pp.V * (1 - Math.exp(-t / pp.tau));
    let g = '';
    for (let i = 0; i <= 5; i++) { const t = (i * TMAX) / 5; g += `<line x1="${X(t)}" y1="${mt}" x2="${X(t)}" y2="${H - mb}" class="s-grid"/><text x="${X(t)}" y="${H - 12}" class="s-s" text-anchor="middle">${fmt(t, TMAX <= 5 ? 1 : 0)} s</text>`; }
    for (let i = 0; i <= 4; i++) { const v = (i * YMAX) / 4; g += `<line x1="${ml}" y1="${Y(v)}" x2="${W - mr}" y2="${Y(v)}" class="s-grid"/><text x="${ml - 6}" y="${Y(v) + 4}" class="s-s" text-anchor="end">${fmt(v, 0)}</text>`; }
    g += `<text x="${ml}" y="${mt + 10}" class="s-s" dx="4">rad/s</text>`;
    let pr = '', pc = '';
    for (let i = 0; i <= 200; i++) {
      const t = (i / 200) * TMAX;
      pr += `${i ? 'L' : 'M'}${X(t).toFixed(1)},${Y(resp(REF, t)).toFixed(1)}`;
      pc += `${i ? 'L' : 'M'}${X(t).toFixed(1)},${Y(resp(p, t)).toFixed(1)}`;
    }
    g += `<path d="${pr}" class="s-ln-mut" style="opacity:.6"/><text x="${W - mr - 4}" y="${Y(resp(REF, TMAX)) - 6}" class="s-s" text-anchor="end">curva inicial (comparação)</text>`;
    g += `<line x1="${ml}" y1="${Y(wss)}" x2="${W - mr}" y2="${Y(wss)}" class="s-ln-mut"/>`;
    g += `<path d="${pc}" class="s-ln-acc" style="stroke-width:2.4"/>`;
    if (p.tau <= TMAX) {
      const y63 = Y(wss * (1 - Math.exp(-1)));
      g += `<line x1="${X(p.tau)}" y1="${y63}" x2="${X(p.tau)}" y2="${H - mb}" class="s-ln-mut"/><circle cx="${X(p.tau)}" cy="${y63}" r="4" class="s-fill-acc"/><text x="${X(p.tau) + 6}" y="${y63 + 16}" class="s-s">τ (63%)</text>`;
    }
    svg.innerHTML = g;
    $('#mo-gain').textContent = `${fmt(p.K, 1)} rad/s por V`;
    $('#mo-tau').textContent = p.tau < 1 ? `${fmt(p.tau * 1000, 0)} ms` : `${fmt(p.tau, 2)} s`;
    $('#mo-ss').textContent = `${fmt(wss, 0)} rad/s ≈ ${fmt((wss * 60) / (2 * Math.PI), 0)} rpm`;
    $('#mo-4tau').textContent = 4 * p.tau < 1 ? `${fmt(4 * p.tau * 1000, 0)} ms` : `${fmt(4 * p.tau, 2)} s`;
  }
  ids.forEach((i) => on(el[i], 'input', draw));
  draw();
}

/* ---------- §07 mini Bode de G(jω) ---------- */
function initBode($, on) {
  const svg = $('#bo-plot'), inp = $('#bo-w');
  const W = 640, H = 340, ml = 56, mr = 16;
  const L0 = Math.log10(0.05), L1 = Math.log10(50);
  const mag = (w) => (BETA * K) / (w * Math.sqrt(w * w + BETA * BETA) * Math.sqrt(TAU * TAU * w * w + 1));
  const db = (w) => 20 * Math.log10(mag(w));
  const ph = (w) => -90 - (Math.atan(w / BETA) * 180) / Math.PI - (Math.atan(w * TAU) * 180) / Math.PI;
  const X = (w) => ml + ((Math.log10(w) - L0) / (L1 - L0)) * (W - ml - mr);
  const P1 = { t: 14, b: 158, lo: -90, hi: 30 }, P2 = { t: 192, b: 308, lo: -270, hi: -90 };
  const Y1 = (v) => P1.t + (1 - (v - P1.lo) / (P1.hi - P1.lo)) * (P1.b - P1.t);
  const Y2 = (v) => P2.t + (1 - (v - P2.lo) / (P2.hi - P2.lo)) * (P2.b - P2.t);
  const ticks = [0.05, 0.1, 0.5, 1, 5, 10, 50];
  function curve(f, Y) {
    let d = '';
    for (let i = 0; i <= 160; i++) { const w = Math.pow(10, L0 + (i / 160) * (L1 - L0)); d += `${i ? 'L' : 'M'}${X(w).toFixed(1)},${Y(f(w)).toFixed(1)}`; }
    return d;
  }
  function draw() {
    const w = Math.pow(10, +inp.value);
    $('#bo-w-out').textContent = `${fmt(w, w < 1 ? 3 : 2)} rad/s`;
    let g = '';
    for (const t of ticks) g += `<line x1="${X(t)}" y1="${P1.t}" x2="${X(t)}" y2="${P2.b}" class="s-grid"/><text x="${X(t)}" y="${H - 12}" class="s-s" text-anchor="middle">${String(t).replace('.', ',')}</text>`;
    for (const v of [-90, -60, -30, 0, 30]) g += `<line x1="${ml}" y1="${Y1(v)}" x2="${W - mr}" y2="${Y1(v)}" class="${v === 0 ? 's-ln-mut' : 's-grid'}"/><text x="${ml - 6}" y="${Y1(v) + 4}" class="s-s" text-anchor="end">${v}</text>`;
    for (const v of [-270, -225, -180, -135, -90]) g += `<line x1="${ml}" y1="${Y2(v)}" x2="${W - mr}" y2="${Y2(v)}" class="${v === -180 ? 's-ln-mut' : 's-grid'}"/><text x="${ml - 6}" y="${Y2(v) + 4}" class="s-s" text-anchor="end">${v}</text>`;
    g += `<text x="${ml + 4}" y="${P1.t + 10}" class="s-s">ganho (dB)</text><text x="${ml + 4}" y="${P2.t + 10}" class="s-s">fase (graus)</text><text x="${W - mr}" y="${H - 28}" class="s-s" text-anchor="end">ω (rad/s)</text>`;
    g += `<path d="${curve(db, Y1)}" class="s-ln-acc" style="stroke-width:2.2"/><path d="${curve(ph, Y2)}" class="s-ln-acc" style="stroke-width:2.2"/>`;
    g += `<line x1="${X(w)}" y1="${P1.t}" x2="${X(w)}" y2="${P2.b}" class="s-ln"/>`;
    g += `<circle cx="${X(w)}" cy="${Y1(db(w))}" r="4.5" class="s-fill-ink"/><circle cx="${X(w)}" cy="${Y2(ph(w))}" r="4.5" class="s-fill-ink"/>`;
    svg.innerHTML = g;
    $('#bo-mag').textContent = fmt(mag(w), mag(w) < 0.1 ? 4 : 3);
    $('#bo-db').textContent = `${db(w) > 0 ? '+' : ''}${fmt(db(w), 2)} dB`;
    $('#bo-ph').textContent = `${fmt(ph(w), 1)}°`;
    $('#bo-amp').textContent = `1 → ${fmt(mag(w), mag(w) < 0.1 ? 4 : 3)}`;
  }
  on(inp, 'input', draw);
  draw();
}

/* ---------- §08 espaço de estados: resposta dos três estados a um degrau de δv_a ---------- */
function initEstados($, on) {
  const svg = $('#es-plot'), inp = $('#es-u');
  const W = 640, H = 260, ml = 56, mr = 14, mt = 12, mb = 32, TMAX = 8, DT = 0.005;
  // A, B do modelo em desvios (seção 08); x = [δz, δż, δV_w]
  const A = [[0, 1, 0], [0, -BETA, BETA], [0, 0, -1 / TAU]], B = [0, 0, K / TAU];
  const f = (x, u) => A.map((row, i) => row[0] * x[0] + row[1] * x[1] + row[2] * x[2] + B[i] * u);
  function simula(u) {
    let x = [0, 0, 0];
    const out = [[0, ...x]], n = Math.round(TMAX / DT);
    const add = (a, b, h) => a.map((v, j) => v + h * b[j]);
    for (let i = 1; i <= n; i++) {
      const k1 = f(x, u), k2 = f(add(x, k1, DT / 2), u), k3 = f(add(x, k2, DT / 2), u), k4 = f(add(x, k3, DT), u);
      x = x.map((v, j) => v + (DT / 6) * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]));
      if (i % 8 === 0) out.push([i * DT, ...x]);
    }
    return { out, xf: x };
  }
  const cores = ['var(--d1)', 'var(--d2)', 'var(--d3)'];
  function draw() {
    const u = +inp.value;
    $('#es-u-out').textContent = (u > 0 ? '+' : u < 0 ? '−' : '') + fmt(Math.abs(u), 2) + ' V';
    const { out, xf } = simula(u);
    let m = 0;
    out.forEach((r) => { for (let j = 1; j <= 3; j++) m = Math.max(m, Math.abs(r[j])); });
    const YM = nice(Math.max(m, 0.05) * 1.1, [0.1, 0.2, 0.5, 1, 2, 5]);
    const X = (t) => ml + (t / TMAX) * (W - ml - mr), Y = (v) => mt + (1 - (v + YM) / (2 * YM)) * (H - mt - mb);
    let g = '';
    for (let t = 0; t <= TMAX; t += 2) g += `<line x1="${X(t)}" y1="${mt}" x2="${X(t)}" y2="${H - mb}" class="s-grid"/><text x="${X(t)}" y="${H - 12}" class="s-s" text-anchor="middle">${t} s</text>`;
    for (const v of [-YM, -YM / 2, 0, YM / 2, YM]) g += `<line x1="${ml}" y1="${Y(v)}" x2="${W - mr}" y2="${Y(v)}" class="${v === 0 ? 's-ln' : 's-grid'}" style="${v === 0 ? 'stroke-width:1' : ''}"/><text x="${ml - 6}" y="${Y(v) + 4}" class="s-s" text-anchor="end">${v < 0 ? '−' + fmt(-v, 2) : fmt(v, 2)}</text>`;
    for (let j = 1; j <= 3; j++) {
      let p = '';
      out.forEach((r, i) => { p += `${i ? 'L' : 'M'}${X(r[0]).toFixed(1)},${Y(r[j]).toFixed(1)}`; });
      g += `<path d="${p}" class="s-ln" style="stroke:${cores[j - 1]};stroke-width:2.4"/>`;
    }
    svg.innerHTML = g;
    $('#es-z').textContent = `${fmt(xf[0], 3)} m`;
    $('#es-zd').textContent = `${fmt(xf[1], 3)} m/s`;
    $('#es-vw').textContent = `${fmt(xf[2], 3)} m/s`;
    $('#es-slope').textContent = `${fmt(K * u, 3)} m/s`;
  }
  on(inp, 'input', draw);
  draw();
}

/* ---------- §06 linearização: curva g(x²−1) e reta 2g(x−1) ---------- */
function initTaylor($, on) {
  const G = 9.81, svg = $('#ty-plot'), inp = $('#ty-x');
  const W = 640, H = 260, ml = 56, mr = 14, mt = 12, mb = 30;
  const X0 = 0.5, X1 = 1.5, Y0 = -10, Y1 = 13;
  const X = (x) => ml + ((x - X0) / (X1 - X0)) * (W - ml - mr);
  const Y = (y) => mt + (1 - (y - Y0) / (Y1 - Y0)) * (H - mt - mb);
  const f = (x) => G * (x * x - 1), l = (x) => 2 * G * (x - 1);
  function draw() {
    const x = +inp.value;
    $('#ty-x-out').textContent = fmt(x, 2);
    let g = '';
    for (let i = 0; i <= 4; i++) { const t = X0 + (i * (X1 - X0)) / 4; g += `<line x1="${X(t)}" y1="${mt}" x2="${X(t)}" y2="${H - mb}" class="s-grid"/><text x="${X(t)}" y="${H - 10}" class="s-s" text-anchor="middle">${fmt(t, 2)}</text>`; }
    for (const v of [-10, -5, 0, 5, 10]) g += `<line x1="${ml}" y1="${Y(v)}" x2="${W - mr}" y2="${Y(v)}" class="${v === 0 ? 's-ln' : 's-grid'}"/><text x="${ml - 6}" y="${Y(v) + 4}" class="s-s" text-anchor="end">${v}</text>`;
    g += `<text x="${ml + 4}" y="${mt + 10}" class="s-s">m/s²</text>`;
    let p = '';
    for (let i = 0; i <= 100; i++) { const t = X0 + (i / 100) * (X1 - X0); p += `${i ? 'L' : 'M'}${X(t).toFixed(1)},${Y(f(t)).toFixed(1)}`; }
    g += `<path d="${p}" class="s-ln-alert" style="stroke-width:2.2"/>`;
    g += `<line x1="${X(X0)}" y1="${Y(l(X0))}" x2="${X(X1)}" y2="${Y(l(X1))}" class="s-ln-acc" style="stroke-width:2.2"/>`;
    g += `<line x1="${X(x)}" y1="${Y(f(x))}" x2="${X(x)}" y2="${Y(l(x))}" class="s-ln" style="stroke-width:3"/>`;
    g += `<circle cx="${X(x)}" cy="${Y(f(x))}" r="4.5" class="s-fill-ink"/><circle cx="${X(x)}" cy="${Y(l(x))}" r="4.5" class="s-fill-acc"/>`;
    svg.innerHTML = g;
    const e = G * (x - 1) * (x - 1);
    $('#ty-f').textContent = `${fmt(f(x), 3)} m/s²`;
    $('#ty-l').textContent = `${fmt(l(x), 3)} m/s²`;
    $('#ty-e').textContent = `${fmt(e, 3)} m/s²`;
    $('#ty-p').textContent = Math.abs(x - 1) < 1e-9 ? '0%' : `${fmt((Math.abs(x - 1) / Math.abs(x + 1)) * 100, 1)}%`;
  }
  on(inp, 'input', draw);
  draw();
}

function simulate(mode, uExtra, kp, T = 20, DT = 0.005) {
  const f = (x, u) => [x[1], -BETA * x[1] + BETA * x[2], (-x[2] + K * u) / TAU];
  let x = [0, 0, 0];
  const out = [];
  const n = Math.round(T / DT);
  for (let i = 0; i <= n; i++) {
    const t = i * DT;
    const u = (y) => (mode === 'open' ? uExtra : kp * (1 - y[0]));
    if (i % 4 === 0) out.push([t, x[0]]);
    const add = (a, b, h) => a.map((v, j) => v + h * b[j]);
    const k1 = f(x, u(x));
    const x2 = add(x, k1, DT / 2), k2 = f(x2, u(x2));
    const x3 = add(x, k2, DT / 2), k3 = f(x3, u(x3));
    const x4 = add(x, k3, DT), k4 = f(x4, u(x4));
    x = x.map((v, j) => v + (DT / 6) * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]));
    if (!isFinite(x[0]) || Math.abs(x[0]) > 1e6) break;
  }
  return out;
}

function initLoop($, on) {
  const svg = $('#loop-plot'), su = $('#loop-u'), sk = $('#loop-kp');
  const W = 640, H = 250, ml = 46, mr = 14, mt = 12, mb = 32, TMAX = 20, YMIN = -1, YMAX = 3;
  const X = (t) => ml + (t / TMAX) * (W - ml - mr);
  const Y = (v) => mt + (1 - (v - YMIN) / (YMAX - YMIN)) * (H - mt - mb);
  const mode = () => (document.querySelector('input[name="loop-mode"]:checked') || {}).value || 'open';

  function draw() {
    const m = mode(), u = +su.value, kp = +sk.value;
    $('#loop-u-out').textContent = (u > 0 ? '+' : u < 0 ? '−' : '') + fmt(Math.abs(u), 2) + ' V';
    $('#loop-kp-out').textContent = fmt(kp, 1);
    su.closest('label').style.opacity = m === 'open' ? 1 : 0.35;
    sk.closest('label').style.opacity = m === 'closed' ? 1 : 0.35;
    su.disabled = m !== 'open';
    sk.disabled = m !== 'closed';

    const d = simulate(m, u, kp, TMAX);
    let g = '';
    for (let t = 0; t <= TMAX; t += 5) g += `<line x1="${X(t)}" y1="${mt}" x2="${X(t)}" y2="${H - mb}" class="s-grid"/><text x="${X(t)}" y="${H - 12}" class="s-s" text-anchor="middle">${t} s</text>`;
    for (let v = YMIN; v <= YMAX; v += 1) g += `<line x1="${ml}" y1="${Y(v)}" x2="${W - mr}" y2="${Y(v)}" class="${v === 0 ? 's-ln' : 's-grid'}" style="${v === 0 ? 'stroke-width:1' : ''}"/><text x="${ml - 6}" y="${Y(v) + 4}" class="s-s" text-anchor="end">${v < 0 ? '−' + -v : v}</text>`;
    if (m === 'closed') g += `<line x1="${ml}" y1="${Y(1)}" x2="${W - mr}" y2="${Y(1)}" class="s-ln-mut"/>`;
    let p = '', out = false;
    for (const [t, z] of d) {
      if (z > YMAX || z < YMIN) { out = true; break; }
      p += `${p ? 'L' : 'M'}${X(t).toFixed(1)},${Y(z).toFixed(1)}`;
    }
    g += `<path d="${p}" class="s-ln-acc" style="stroke-width:2.4"/>`;
    if (out) g += `<text x="${W - mr - 6}" y="${mt + 14}" class="s-s" text-anchor="end" style="fill:var(--alert)">saiu do gráfico (bateu no fim do tubo)</text>`;
    svg.innerHTML = g;

    const mp = $('#loop-mp'), ts = $('#loop-ts'), v = $('#loop-v'), note = $('#loop-note');
    if (m === 'open') {
      mp.textContent = '—'; ts.textContent = 'nunca'; ts.className = 'bad';
      if (Math.abs(u) < 1e-9) {
        v.textContent = 'parada (por sorte)'; v.className = '';
        note.textContent = 'Com u extra = 0 a bola fica onde está, mas qualquer empurrão ou variação de tensão a tira dali, e nada a traz de volta.';
      } else {
        v.textContent = u > 0 ? 'subindo sem parar' : 'caindo sem parar'; v.className = 'bad';
        note.textContent = 'Um pouco de tensão a mais ou a menos e a altura cresce ou diminui sem parar: é o integrador (polo em s = 0) agindo.';
      }
      return;
    }
    const zs = d.map((r) => r[1]);
    const peak = Math.max(...zs);
    mp.textContent = peak > 1 ? `${fmt(100 * (peak - 1), 1)} %` : '0 %';
    mp.className = peak - 1 > 0.1 ? 'bad' : 'good';
    let last = -1;
    d.forEach(([t, z]) => { if (Math.abs(z - 1) > 0.02) last = t; });
    const settled = last < TMAX - 1;
    ts.textContent = settled ? `${fmt(Math.max(0, last), 1)} s` : 'não acomoda em 20 s';
    ts.className = settled && last < 5 ? 'good' : settled ? '' : 'bad';
    if (kp < KU - 0.05) {
      v.textContent = 'estável'; v.className = 'good';
      note.textContent = kp > 4 ? `Estável, mas perto do limite (Ku ≈ ${fmt(KU, 2)}): oscila muito antes de parar.` : 'A realimentação puxa a bola para a referência e ela se acomoda.';
    } else if (kp <= KU + 0.05) {
      v.textContent = 'no limite'; v.className = '';
      note.textContent = `Kp ≈ Ku = ${fmt(KU, 3)}: oscilação permanente. O período dessa oscilação é o Pu ≈ 2,85 s do método de Ziegler–Nichols.`;
    } else {
      v.textContent = 'instável'; v.className = 'bad';
      note.textContent = `Acima de Ku ≈ ${fmt(KU, 2)} a oscilação cresce: ganho demais deixa a malha fechada instável.`;
    }
  }
  document.querySelectorAll('input[name="loop-mode"]').forEach((r) => on(r, 'change', draw));
  [su, sk].forEach((el) => on(el, 'input', draw));
  draw();
}

/* ---------- §09 respostas ao degrau e ao impulso em malha aberta ---------- */
function initDegrau($, on) {
  const svg = $('#dg-plot'), inpAmp = $('#dg-amp');
  const tipoRadios = document.querySelectorAll('input[name="dg-tipo"]');
  const W = 640, H = 260, ml = 56, mr = 16, mt = 14, mb = 32, TMAX = 10;
  const C1 = 1 + 1 / BETA;
  const C2 = BETA / (BETA - 1);
  const C3 = 1 / (BETA * (BETA - 1));
  const C_IMP3 = 1 / (BETA - 1);

  const yStep = (t) => t - C1 + C2 * Math.exp(-t) - C3 * Math.exp(-BETA * t);
  const gImp = (t) => 1 - C2 * Math.exp(-t) + C_IMP3 * Math.exp(-BETA * t);

  function getTipo() {
    const checked = document.querySelector('input[name="dg-tipo"]:checked');
    return checked ? checked.value : 'step';
  }

  function draw() {
    const tipo = getTipo();
    const amp = +inpAmp.value;
    $('#dg-amp-out').textContent = tipo === 'step' ? `${fmt(amp, 2)} V` : `${fmt(amp, 2)} V·s`;

    let yMax;
    if (tipo === 'step') {
      const y10 = amp * yStep(TMAX);
      yMax = nice(Math.max(y10, 0.5) * 1.1, [0.5, 1, 2, 5, 10, 15, 20]);
    } else {
      yMax = nice(amp * 1.25, [0.2, 0.5, 1, 1.5, 2]);
    }

    const X = (t) => ml + (t / TMAX) * (W - ml - mr);
    const Y = (v) => mt + (1 - v / yMax) * (H - mt - mb);

    let g = '';
    // Eixos e grade temporal
    for (let t = 0; t <= TMAX; t += 2) {
      g += `<line x1="${X(t)}" y1="${mt}" x2="${X(t)}" y2="${H - mb}" class="s-grid"/><text x="${X(t)}" y="${H - 12}" class="s-s" text-anchor="middle">${t} s</text>`;
    }
    // Eixo vertical
    const nTicks = 4;
    for (let i = 0; i <= nTicks; i++) {
      const v = (i * yMax) / nTicks;
      g += `<line x1="${ml}" y1="${Y(v)}" x2="${W - mr}" y2="${Y(v)}" class="${i === 0 ? 's-ln' : 's-grid'}"/><text x="${ml - 6}" y="${Y(v) + 4}" class="s-s" text-anchor="end">${fmt(v, yMax < 2 ? 2 : 1)}</text>`;
    }
    g += `<text x="${ml + 4}" y="${mt + 10}" class="s-s">δz (m)</text>`;

    // Assíntota / referência
    if (tipo === 'step') {
      const t0 = C1;
      if (t0 < TMAX) {
        g += `<line x1="${X(t0)}" y1="${Y(0)}" x2="${X(TMAX)}" y2="${Y(amp * (TMAX - C1))}" class="s-ln-mut" style="stroke-dasharray:5 4"/>`;
      }
    } else {
      g += `<line x1="${ml}" y1="${Y(amp)}" x2="${W - mr}" y2="${Y(amp)}" class="s-ln-mut" style="stroke-dasharray:5 4"/>`;
    }

    // Curva analítica
    let path = '';
    const nPts = 160;
    for (let i = 0; i <= nPts; i++) {
      const t = (i / nPts) * TMAX;
      const val = amp * (tipo === 'step' ? yStep(t) : gImp(t));
      path += `${i ? 'L' : 'M'}${X(t).toFixed(1)},${Y(val).toFixed(1)}`;
    }
    g += `<path d="${path}" class="s-ln-acc" style="stroke-width:2.4"/>`;
    svg.innerHTML = g;

    const y2 = amp * (tipo === 'step' ? yStep(2) : gImp(2));
    const y5 = amp * (tipo === 'step' ? yStep(5) : gImp(5));
    const y10 = amp * (tipo === 'step' ? yStep(10) : gImp(10));

    $('#dg-sig').textContent = tipo === 'step' ? `Degrau ${fmt(amp, 2)} V` : `Impulso ${fmt(amp, 2)} V·s`;
    $('#dg-y2').textContent = `${fmt(y2, 3)} m`;
    $('#dg-y5').textContent = `${fmt(y5, 3)} m`;
    $('#dg-y10').textContent = `${fmt(y10, 3)} m`;
    if (tipo === 'step') {
      $('#dg-lbl-regime').textContent = 'velocidade final K·δva';
      $('#dg-regime').textContent = `${fmt(K * amp, 3)} m/s`;
    } else {
      $('#dg-lbl-regime').textContent = 'deslocamento final';
      $('#dg-regime').textContent = `${fmt(amp, 3)} m`;
    }
  }

  on(inpAmp, 'input', draw);
  tipoRadios.forEach((r) => on(r, 'change', draw));
  draw();
}

/* ---------- §10 lugar das raízes interativo ---------- */
function solveCubicReal(a, b, c) {
  const p = b - (a * a) / 3.0;
  const q = (2.0 * a * a * a) / 27.0 - (a * b) / 3.0 + c;
  const delta = (q / 2.0) * (q / 2.0) + Math.pow(p / 3.0, 3);
  const shift = a / 3.0;

  if (delta <= 1e-12) {
    const r = Math.sqrt(-Math.pow(p / 3.0, 3));
    const val = Math.max(-1.0, Math.min(1.0, -q / (2.0 * r)));
    const theta = Math.acos(val);
    const m = 2.0 * Math.sqrt(-p / 3.0);
    const t1 = m * Math.cos(theta / 3.0);
    const t2 = m * Math.cos((theta + 2.0 * Math.PI) / 3.0);
    const t3 = m * Math.cos((theta + 4.0 * Math.PI) / 3.0);
    return [
      { re: t1 - shift, im: 0 },
      { re: t2 - shift, im: 0 },
      { re: t3 - shift, im: 0 }
    ].sort((r1, r2) => r1.re - r2.re);
  } else {
    const sqrtD = Math.sqrt(delta);
    const cbrt = (x) => Math.sign(x) * Math.pow(Math.abs(x), 1.0 / 3.0);
    const u = cbrt(-q / 2.0 + sqrtD);
    const v = cbrt(-q / 2.0 - sqrtD);
    const t1 = u + v;
    const re = -0.5 * (u + v) - shift;
    const im = (Math.sqrt(3.0) / 2.0) * Math.abs(u - v);
    return [
      { re: t1 - shift, im: 0 },
      { re: re, im: im },
      { re: re, im: -im }
    ];
  }
}

function initLgr($, on) {
  const svg = $('#lgr-plot'), inp = $('#lgr-kp');
  if (!svg || !inp) return;

  const btnMa = $('#lgr-btn-ma');
  const btnBreak = $('#lgr-btn-break');
  const btnFase2 = $('#lgr-btn-fase2');
  const btnKu = $('#lgr-btn-ku');

  const W = 640, H = 380, ml = 59.0, mt = 27.6, mr = 59.0, mb = 27.6;
  const sigMin = -7.2, sigMax = 1.8;
  const scale = 58.0;

  const X = (sig) => ml + (sig - sigMin) * scale;
  const Y = (om) => mt + (2.8 - om) * scale;

  // Curvas pré-calculadas dos ramos complexos
  const pathUp = "M 449.3,190.0 L 449.3,184.3 L 449.4,181.8 L 449.5,179.9 L 449.5,178.2 L 449.6,176.7 L 449.7,175.3 L 449.8,174.0 L 449.8,172.7 L 449.9,171.5 L 450.0,170.3 L 450.1,169.1 L 450.2,168.0 L 450.3,166.9 L 450.4,165.7 L 450.5,164.6 L 450.6,163.5 L 450.7,162.4 L 450.8,161.4 L 451.0,160.3 L 451.1,159.2 L 451.2,158.1 L 451.3,157.0 L 451.5,155.9 L 451.6,154.8 L 451.8,153.7 L 451.9,152.6 L 452.1,151.5 L 452.3,150.4 L 452.4,149.2 L 452.6,148.1 L 452.8,146.9 L 453.0,145.8 L 453.2,144.6 L 453.4,143.4 L 453.6,142.2 L 453.8,141.0 L 454.0,139.8 L 454.3,138.6 L 454.5,137.3 L 454.7,136.1 L 455.0,134.8 L 455.3,133.5 L 455.5,132.2 L 455.8,130.9 L 456.1,129.6 L 456.4,128.2 L 456.7,126.9 L 457.0,125.5 L 457.3,124.1 L 457.7,122.7 L 458.0,121.3 L 458.4,119.8 L 458.7,118.4 L 459.1,116.9 L 459.5,115.4 L 459.9,113.9 L 460.3,112.3 L 460.7,110.8 L 461.1,109.2 L 461.6,107.6 L 462.0,106.0 L 462.5,104.4 L 463.0,102.7 L 463.5,101.0 L 464.0,99.3 L 464.5,97.6 L 464.5,95.9 L 465.6,94.1 L 466.2,92.3 L 466.7,90.5 L 467.3,88.7 L 467.9,86.8 L 468.6,85.0 L 469.2,83.1 L 469.8,81.1 L 470.5,79.2 L 471.2,77.2 L 471.9,75.2 L 472.6,73.2 L 473.4,71.2 L 474.1,69.1 L 474.9,67.0 L 475.7,64.9 L 476.5,62.8 L 477.3,60.6 L 478.1,58.4 L 479.0,56.2 L 479.8,53.9 L 480.7,51.6 L 481.7,49.3 L 482.6,47.0 L 483.5,44.6 L 484.5,42.2 L 485.5,39.8 L 486.5,37.4 L 487.5,34.9 L 488.6,32.4 L 489.7,29.9 L 490.7,27.3";
  const pathLo = "M 449.3,190.0 L 449.3,195.7 L 449.4,198.2 L 449.5,200.1 L 449.5,201.8 L 449.6,203.3 L 449.7,204.7 L 449.8,206.0 L 449.8,207.3 L 449.9,208.5 L 450.0,209.7 L 450.1,210.9 L 450.2,212.0 L 450.3,213.1 L 450.4,214.3 L 450.5,215.4 L 450.6,216.5 L 450.7,217.6 L 450.8,218.6 L 451.0,219.7 L 451.1,220.8 L 451.2,221.9 L 451.3,223.0 L 451.5,224.1 L 451.6,225.2 L 451.8,226.3 L 451.9,227.4 L 452.1,228.5 L 452.3,229.6 L 452.4,230.8 L 452.6,231.9 L 452.8,233.1 L 453.0,234.2 L 453.2,235.4 L 453.4,236.6 L 453.6,237.8 L 453.8,239.0 L 454.0,240.2 L 454.3,241.4 L 454.5,242.7 L 454.7,243.9 L 455.0,245.2 L 455.3,246.5 L 455.5,247.8 L 455.8,249.1 L 456.1,250.4 L 456.4,251.8 L 456.7,253.1 L 457.0,254.5 L 457.3,255.9 L 457.7,257.3 L 458.0,258.7 L 458.4,260.2 L 458.7,261.6 L 459.1,263.1 L 459.5,264.6 L 459.9,266.1 L 460.3,267.7 L 460.7,269.2 L 461.1,270.8 L 461.6,272.4 L 462.0,274.0 L 462.5,275.6 L 463.0,277.3 L 463.5,279.0 L 464.0,280.7 L 464.5,282.4 L 465.0,284.1 L 465.6,285.9 L 466.2,287.7 L 466.7,289.5 L 467.3,291.3 L 467.9,293.2 L 468.6,295.0 L 469.2,296.9 L 469.8,298.9 L 470.5,300.8 L 471.2,302.8 L 471.9,304.8 L 472.6,306.8 L 473.4,308.8 L 474.1,310.9 L 474.9,313.0 L 475.7,315.1 L 476.5,317.2 L 477.3,319.4 L 478.1,321.6 L 479.0,323.8 L 479.8,326.1 L 480.7,328.4 L 481.7,330.7 L 482.6,333.0 L 483.5,335.4 L 484.5,337.8 L 485.5,340.2 L 486.5,342.6 L 487.5,345.1 L 488.6,347.6 L 489.7,350.1 L 490.7,352.7";

  function draw() {
    const kp = +inp.value;
    $('#lgr-kp-out').textContent = fmt(kp, 3);

    const aCoeff = 1.0 + BETA;
    const bCoeff = BETA;
    const cCoeff = BETA * kp;
    const roots = solveCubicReal(aCoeff, bCoeff, cCoeff);

    let r1, r2, r3, isComplex = false, wn = 0, zeta = 1.0;
    if (Math.abs(roots[1].im) > 0.005) {
      isComplex = true;
      r1 = roots[0];
      r2 = roots[1];
      r3 = roots[2];
      wn = Math.sqrt(r2.re * r2.re + r2.im * r2.im);
      zeta = -r2.re / wn;
    } else {
      r1 = roots[0];
      r2 = roots[1];
      r3 = roots[2];
      r2.im = 0;
      r3.im = 0;
      wn = Math.abs(r3.re);
      zeta = 1.0;
    }

    $('#lgr-r1').textContent = fmt(r1.re, 2);
    if (isComplex) {
      $('#lgr-r23').textContent = `${fmt(r2.re, 2)} ± j${fmt(Math.abs(r2.im), 2)}`;
      $('#lgr-zeta').textContent = fmt(zeta, 2);
      $('#lgr-wn').textContent = `${fmt(wn, 2)} rad/s`;
    } else {
      if (Math.abs(r2.re - r3.re) < 0.01) {
        $('#lgr-r23').textContent = `${fmt(r2.re, 2)} (duplo)`;
      } else {
        $('#lgr-r23').textContent = `${fmt(r2.re, 2)}; ${fmt(r3.re, 2)}`;
      }
      $('#lgr-zeta').textContent = '1,00';
      $('#lgr-wn').textContent = '–';
    }

    const stEl = $('#lgr-status');
    if (kp > 5.842) {
      stEl.textContent = 'Instável (polos no semiplano direito)';
      stEl.className = 'bad';
    } else if (Math.abs(kp - 5.842) < 0.02) {
      stEl.textContent = 'Marginalmente estável (Ku = 5,842)';
      stEl.className = 'bad';
    } else if (kp > 0.225) {
      stEl.textContent = 'Subamortecido (oscilatório)';
      stEl.className = 'good';
    } else if (Math.abs(kp - 0.225) < 0.01) {
      stEl.textContent = 'Criticamente amortecido (saída)';
      stEl.className = 'good';
    } else {
      stEl.textContent = 'Superamortecido (sem sobressinal)';
      stEl.className = 'good';
    }

    let g = '';
    // Regiões de fundo
    g += `<rect x="${ml}" y="${mt}" width="${X(0) - ml}" height="${H - mt - mb}" fill="var(--ok)" opacity="0.03"/>`;
    g += `<rect x="${X(0)}" y="${mt}" width="${W - mr - X(0)}" height="${H - mt - mb}" fill="var(--alert)" opacity="0.04"/>`;

    // Grade vertical
    for (let s = -7; s <= 1; s++) {
      g += `<line x1="${X(s).toFixed(1)}" y1="${mt}" x2="${X(s).toFixed(1)}" y2="${H - mb}" class="s-grid"/><text x="${X(s).toFixed(1)}" y="${H - 12}" class="s-s" text-anchor="middle">${s}</text>`;
    }
    // Grade horizontal
    for (const w of [-2, -1, 1, 2]) {
      g += `<line x1="${ml}" y1="${Y(w).toFixed(1)}" x2="${W - mr}" y2="${Y(w).toFixed(1)}" class="s-grid"/><text x="${ml - 6}" y="${(Y(w) + 4).toFixed(1)}" class="s-s" text-anchor="end">${w > 0 ? '+j' + w : '−j' + Math.abs(w)}</text>`;
    }

    // Eixos
    g += `<line x1="${ml}" y1="${Y(0).toFixed(1)}" x2="${W - mr}" y2="${Y(0).toFixed(1)}" class="s-ln"/><text x="${W - mr + 8}" y="${(Y(0) + 4).toFixed(1)}" class="s-t">σ</text>`;
    g += `<line x1="${X(0).toFixed(1)}" y1="${mt}" x2="${X(0).toFixed(1)}" y2="${H - mb}" class="s-ln"/><text x="${X(0).toFixed(1)}" y="${mt - 8}" class="s-t" text-anchor="middle">jω</text>`;

    // Assíntotas
    g += `<line x1="${X(-1.947).toFixed(1)}" y1="${Y(0).toFixed(1)}" x2="457.4" y2="27.6" class="s-ln-mut"/>`;
    g += `<line x1="${X(-1.947).toFixed(1)}" y1="${Y(0).toFixed(1)}" x2="457.4" y2="352.4" class="s-ln-mut"/>`;
    g += `<circle cx="${X(-1.947).toFixed(1)}" cy="${Y(0).toFixed(1)}" r="3" fill="var(--muted)"/>`;

    // Ramos estáticos do LGR
    g += `<line x1="${X(-1).toFixed(1)}" y1="${Y(0).toFixed(1)}" x2="${X(0).toFixed(1)}" y2="${Y(0).toFixed(1)}" class="s-ln-mut" style="stroke-width:2.4;opacity:.7"/>`;
    g += `<line x1="${ml}" y1="${Y(0).toFixed(1)}" x2="${X(-4.842).toFixed(1)}" y2="${Y(0).toFixed(1)}" class="s-ln-mut" style="stroke-width:2.4;opacity:.7"/>`;
    g += `<path d="${pathUp}" class="s-ln-mut" style="stroke-width:2;opacity:.7"/>`;
    g += `<path d="${pathLo}" class="s-ln-mut" style="stroke-width:2;opacity:.7"/>`;

    // Polos de malha aberta (marcados com ×)
    for (const p of [0, -1, -BETA]) {
      const px = X(p), py = Y(0);
      g += `<line x1="${px - 5}" y1="${py - 5}" x2="${px + 5}" y2="${py + 5}" stroke="var(--ink)" stroke-width="2"/>`;
      g += `<line x1="${px - 5}" y1="${py + 5}" x2="${px + 5}" y2="${py - 5}" stroke="var(--ink)" stroke-width="2"/>`;
    }

    // Polos atuais de malha fechada
    g += `<circle cx="${X(r1.re).toFixed(1)}" cy="${Y(0).toFixed(1)}" r="6" class="s-fill-acc" stroke="var(--surface)" stroke-width="2"/>`;
    g += `<text x="${X(r1.re).toFixed(1)}" y="${(Y(0) + 18).toFixed(1)}" class="s-s" text-anchor="middle" fill="var(--accent)">s₁</text>`;

    if (isComplex) {
      g += `<line x1="${X(r2.re).toFixed(1)}" y1="${Y(r2.im).toFixed(1)}" x2="${X(r3.re).toFixed(1)}" y2="${Y(r3.im).toFixed(1)}" class="s-ln-mut" style="opacity:.5"/>`;
      g += `<circle cx="${X(r2.re).toFixed(1)}" cy="${Y(r2.im).toFixed(1)}" r="6" class="s-fill-acc" stroke="var(--surface)" stroke-width="2"/>`;
      g += `<circle cx="${X(r3.re).toFixed(1)}" cy="${Y(r3.im).toFixed(1)}" r="6" class="s-fill-acc" stroke="var(--surface)" stroke-width="2"/>`;
      g += `<text x="${(X(r2.re) + 8).toFixed(1)}" y="${(Y(r2.im) - 4).toFixed(1)}" class="s-s" fill="var(--accent)">s₂</text>`;
      g += `<text x="${(X(r3.re) + 8).toFixed(1)}" y="${(Y(r3.im) + 12).toFixed(1)}" class="s-s" fill="var(--accent)">s₃</text>`;
    } else {
      g += `<circle cx="${X(r2.re).toFixed(1)}" cy="${Y(0).toFixed(1)}" r="6" class="s-fill-acc" stroke="var(--surface)" stroke-width="2"/>`;
      g += `<circle cx="${X(r3.re).toFixed(1)}" cy="${Y(0).toFixed(1)}" r="6" class="s-fill-acc" stroke="var(--surface)" stroke-width="2"/>`;
      g += `<text x="${X(r2.re).toFixed(1)}" y="${(Y(0) - 10).toFixed(1)}" class="s-s" text-anchor="middle" fill="var(--accent)">s₂</text>`;
      g += `<text x="${X(r3.re).toFixed(1)}" y="${(Y(0) - 10).toFixed(1)}" class="s-s" text-anchor="middle" fill="var(--accent)">s₃</text>`;
    }

    svg.innerHTML = g;
  }

  on(inp, 'input', draw);
  if (btnMa) on(btnMa, 'click', () => { inp.value = 0; draw(); });
  if (btnBreak) on(btnBreak, 'click', () => { inp.value = 0.225; draw(); });
  if (btnFase2) on(btnFase2, 'click', () => { inp.value = 1.0; draw(); });
  if (btnKu) on(btnKu, 'click', () => { inp.value = 5.842; draw(); });

  draw();
}


