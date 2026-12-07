/* Navegação, interatividade e animações da apresentação do drone (mesmo esquema do levitador). */
(() => {
  const E = window.DroneEngine;
  const { G, D2R, Drone, traj, getPalette, prepCanvas, desenhaDrone, desenhaSalaLado, seta, camera } = E;

  const slides = Array.from(document.querySelectorAll('.slide'));
  const total = slides.length;
  let current = 0;

  // ---------------------------------------------------------------- navegação e tema
  const dotsEl = document.getElementById('nav-dots');
  const counterEl = document.getElementById('slide-counter');
  const progressEl = document.getElementById('progress-fill');
  const btnTheme = document.getElementById('btn-theme');
  slides.forEach((_, idx) => {
    const b = document.createElement('button');
    b.className = 'nav-dot' + (idx === 0 ? ' active' : '');
    b.title = `Slide ${idx + 1}`;
    b.addEventListener('click', () => goTo(idx));
    dotsEl.appendChild(b);
  });
  function goTo(idx) {
    idx = Math.max(0, Math.min(total - 1, idx));
    if (idx === current) return;
    slides.forEach((s, i) => {
      s.classList.remove('active', 'prev');
      if (i === idx) s.classList.add('active');
      else if (i < idx) s.classList.add('prev');
    });
    current = idx;
    Array.from(dotsEl.children).forEach((d, i) => d.classList.toggle('active', i === current));
    counterEl.textContent = `${String(current + 1).padStart(2, '0')} / ${String(total).padStart(2, '0')}`;
    progressEl.style.width = `${((current + 1) / total) * 100}%`;
    onEnter(current);
  }
  progressEl.style.width = `${100 / total}%`;
  counterEl.textContent = `01 / ${String(total).padStart(2, '0')}`;
  function toggleTheme() {
    document.body.classList.toggle('theme-dark');
    btnTheme.textContent = document.body.classList.contains('theme-dark') ? 'Tema: Escuro' : 'Tema: Claro (Projetor)';
  }
  function toggleFullscreen() {
    if (!document.fullscreenElement) document.documentElement.requestFullscreen?.();
    else document.exitFullscreen?.();
  }
  document.getElementById('btn-prev').addEventListener('click', () => goTo(current - 1));
  document.getElementById('btn-next').addEventListener('click', () => goTo(current + 1));
  btnTheme.addEventListener('click', toggleTheme);
  document.getElementById('btn-fullscreen').addEventListener('click', toggleFullscreen);
  window.addEventListener('keydown', (e) => {
    if (e.target.tagName === 'INPUT') return;
    if (e.key === 'ArrowRight' || e.key === ' ' || e.key === 'PageDown') { e.preventDefault(); goTo(current + 1); }
    else if (e.key === 'ArrowLeft' || e.key === 'PageUp') { e.preventDefault(); goTo(current - 1); }
    else if (e.key === 't' || e.key === 'T') toggleTheme();
    else if (e.key === 'f' || e.key === 'F') toggleFullscreen();
    else if (e.key >= '1' && e.key <= '9') goTo(Number(e.key) - 1);
  });

  const fmt = (v, d = 2) => v.toFixed(d).replace('.', ',').replace(/^-(0,0+)$/, '$1');
  const tolDeSlider = (v) => 0.03 * Math.pow(0.5 / 0.03, v / 100);

  // ---------------------------------------------------------------- auxiliares de desenho
  function piso(ctx, cam, cx, cy, S, meia, passo, pal) {
    ctx.save();
    ctx.strokeStyle = pal.grid; ctx.lineWidth = 1;
    const P = (x, y) => { const c = cam([x, y, 0]); return [cx + S * c[0], cy - S * c[1]]; };
    for (let k = -meia; k <= meia + 1e-9; k += passo) {
      let a = P(k, -meia), b = P(k, meia);
      ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
      a = P(-meia, k); b = P(meia, k);
      ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
    }
    ctx.restore();
  }

  function rotulo(ctx, x, y, t1, t2, cor) {
    const pal = getPalette();
    ctx.save();
    ctx.font = '800 15px -apple-system, sans-serif';
    const w = Math.max(ctx.measureText(t1).width, (ctx.font = '600 13.5px -apple-system, sans-serif', ctx.measureText(t2).width)) + 26;
    ctx.fillStyle = pal.painel; ctx.strokeStyle = cor; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.roundRect(x, y, w, 56, 12); ctx.fill(); ctx.stroke();
    ctx.fillStyle = cor; ctx.font = '800 15px -apple-system, sans-serif'; ctx.fillText(t1, x + 12, y + 22);
    ctx.fillStyle = pal.vivo; ctx.font = '600 13.5px -apple-system, sans-serif'; ctx.fillText(t2, x + 12, y + 43);
    ctx.restore();
  }

  function plot(ctx, box, hist, yr, series, opts = {}) {
    const pal = getPalette();
    const pad = { l: 46, r: 12, t: 20, b: 8 };
    const gx = box.x + pad.l, gy = box.y + pad.t, gw = box.w - pad.l - pad.r, gh = box.h - pad.t - pad.b;
    const janela = opts.janela ?? 8;
    const tEnd = hist.length ? Math.max(janela, hist[hist.length - 1].t) : janela;
    const t0 = tEnd - janela;
    const mx = (t) => gx + ((t - t0) / janela) * gw;
    const my = (v) => gy + (1 - (v - yr[0]) / (yr[1] - yr[0])) * gh;
    ctx.save();
    ctx.strokeStyle = pal.grid; ctx.lineWidth = 1;
    ctx.font = '600 11.5px Menlo, monospace'; ctx.textAlign = 'right'; ctx.textBaseline = 'middle'; ctx.fillStyle = pal.linha;
    for (let k = 0; k <= 2; k++) {
      const v = yr[0] + ((yr[1] - yr[0]) * k) / 2;
      ctx.beginPath(); ctx.moveTo(gx, my(v)); ctx.lineTo(gx + gw, my(v)); ctx.stroke();
      ctx.fillText(fmt(v, Math.abs(yr[1]) < 2 ? 1 : 0), gx - 6, my(v));
    }
    if (opts.faixa != null) {
      ctx.fillStyle = pal.verm; ctx.globalAlpha = 0.10;
      ctx.fillRect(gx, my(yr[1]), gw, my(opts.faixa) - my(yr[1]));
      ctx.fillRect(gx, my(-opts.faixa), gw, my(yr[0]) - my(-opts.faixa));
      ctx.globalAlpha = 1;
    }
    ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
    if (opts.titulo) { ctx.fillStyle = opts.corTitulo ?? pal.vivo; ctx.font = '800 13px -apple-system, sans-serif'; ctx.fillText(opts.titulo, gx + 2, box.y + 13); }
    ctx.beginPath(); ctx.rect(gx, gy - 2, gw, gh + 4); ctx.clip();
    for (const s of series) {
      ctx.beginPath(); ctx.setLineDash(s.dash || []);
      let ok = false;
      for (const p of hist) {
        if (p.t < t0) continue;
        const x = mx(p.t), y = my(s.fn(p));
        if (!ok) { ctx.moveTo(x, y); ok = true; } else ctx.lineTo(x, y);
      }
      ctx.strokeStyle = s.cor; ctx.lineWidth = s.lw ?? 2.6; ctx.stroke();
    }
    ctx.restore();
  }

  // ================================================================ 1: capa
  const heroD = new Drone({ alvo: traj.oito(0.35, 9, 1.0) });
  function renderHero(dt) {
    heroD.step(dt);
    const pal = getPalette();
    const { ctx, w, h } = prepCanvas(document.getElementById('c-hero'));
    const cam = camera(-0.55, 0.42);
    const S = Math.min(w, h) * 0.55, cx = w / 2, cy = h * 0.78;
    piso(ctx, cam, cx, cy, S, 1, 0.25, pal);
    const c = cam(heroD.p);
    const pS = [cx + S * c[0], cy - S * c[1]];
    const sh = cam([heroD.p[0], heroD.p[1], 0]);
    ctx.fillStyle = pal.sombra; ctx.beginPath(); ctx.ellipse(cx + S * sh[0], cy - S * sh[1], S * 0.12, S * 0.035, 0, 0, Math.PI * 2); ctx.fill();
    desenhaDrone(ctx, { cx: pS[0], cy: pS[1], s: Math.min(w, h) * 2.6, ang: heroD.ang, helice: heroD.helice, motores: heroD.motores(), cam: { az: -0.55, el: 0.42 } });
  }

  // ================================================================ 2: anatomia
  let parte = 'olhos';
  document.querySelectorAll('[data-part]').forEach((row) => row.addEventListener('click', () => {
    document.querySelectorAll('[data-part]').forEach((c) => c.classList.remove('selected'));
    row.classList.add('selected'); parte = row.dataset.part;
  }));
  const anatD = new Drone({});
  let anatT = 0;
  function renderAnat(dt) {
    anatD.step(dt); anatT += dt;
    const pal = getPalette();
    const { ctx, w, h } = prepCanvas(document.getElementById('c-anat'));
    const s = Math.min(w, h) * 4.2, cx = w * 0.5, cy = h * 0.56;
    if (parte === 'olhos') {
      // duas torres Lighthouse varrendo o ar
      const torres = [[w * 0.1, h * 0.2], [w * 0.9, h * 0.2]];
      torres.forEach(([tx, ty], i) => {
        ctx.fillStyle = pal.placa; ctx.beginPath(); ctx.roundRect(tx - 14, ty - 18, 28, 36, 6); ctx.fill();
        ctx.fillStyle = pal.verm; ctx.beginPath(); ctx.arc(tx, ty, 5, 0, Math.PI * 2); ctx.fill();
        const ang = Math.PI / 2 + (i ? 0.5 : -0.5) + 0.55 * Math.sin(anatT * 3 + i * 1.7);
        const L = Math.hypot(w, h);
        ctx.strokeStyle = pal.verm; ctx.globalAlpha = 0.35; ctx.lineWidth = 10;
        ctx.beginPath(); ctx.moveTo(tx, ty); ctx.lineTo(tx + L * Math.cos(ang), ty + L * Math.sin(ang)); ctx.stroke();
        ctx.globalAlpha = 1;
      });
    }
    desenhaDrone(ctx, {
      cx, cy, s, ang: anatD.ang, helice: anatD.helice, motores: anatD.motores(),
      cam: { az: -0.55, el: 0.5 }, destaque: parte, empuxo: parte === 'motores', rotulos: parte === 'motores',
    });
    if (parte === 'corpo') seta(ctx, cx, cy + 10, cx, cy + Math.min(140, h * 0.28), pal.verm, 4);
    if (parte === 'cerebro') {
      // computador e ondas de rádio
      const lx = w * 0.14, ly = h * 0.82;
      ctx.fillStyle = pal.placa; ctx.beginPath(); ctx.roundRect(lx - 46, ly - 50, 92, 58, 6); ctx.fill();
      ctx.fillStyle = pal.roxo; ctx.fillRect(lx - 40, ly - 44, 80, 46);
      ctx.fillStyle = pal.placa; ctx.fillRect(lx - 58, ly + 8, 116, 8);
      ctx.strokeStyle = pal.roxo; ctx.lineWidth = 3;
      for (let k = 0; k < 3; k++) {
        const r = ((anatT * 60 + k * 40) % 120) + 20;
        ctx.globalAlpha = 1 - r / 140;
        ctx.beginPath(); ctx.arc(lx + 30, ly - 60, r, -1.1, -0.2); ctx.stroke();
      }
      ctx.globalAlpha = 1;
    }
    const lab = {
      olhos: ['Olhos · Lighthouse', 'As torres varrem a sala com luz infravermelha', pal.azul],
      cerebro: ['Cérebro · computador + chip', 'Rádio de 2,4 GHz liga os dois', pal.roxo],
      motores: ['Músculos · M1 a M4', 'Seta maior = motor mais rápido', pal.ambar],
      corpo: ['Corpo · 30 g', 'O peso puxa para baixo o tempo todo', pal.verde],
    }[parte];
    rotulo(ctx, 14, h - 72, lab[0], lab[1], lab[2]);
  }

  // ================================================================ 3: roll pitch yaw
  let mov = 'roll', movT = 0;
  document.querySelectorAll('[data-mov]').forEach((row) => row.addEventListener('click', () => { mov = row.dataset.mov; movT = 0; marcaMov(); }));
  function marcaMov() {
    const cls = { roll: 'sel-crimson', pitch: 'sel-green', yaw: 'selected', sobe: 'sel-amber' };
    document.querySelectorAll('[data-mov]').forEach((el) => {
      el.classList.remove('sel-crimson', 'sel-green', 'selected', 'sel-amber');
      if (el.dataset.mov === mov) el.classList.add(cls[mov]);
    });
  }
  marcaMov();
  const heliceMov = [0, 0, 0, 0];
  // perfil em fases: começa a girar, segura, freia (S'' do polinômio de 7ª ordem dá a aceleração)
  function perfil(t) {
    const fases = [[0, 1, 1], [1, 1, 0], [1, 0, 1], [0, 0, 0.7], [0, -1, 1], [-1, -1, 1], [-1, 0, 1], [0, 0, 0.7]];
    const per = fases.reduce((s, f) => s + f[2], 0);
    let tt = t % per;
    for (const [a, b, d] of fases) {
      if (tt <= d) {
        const s = tt / d;
        const S = E.suave7(s);
        const S2 = 420 * s * s * (1 - s) ** 2 * (1 - 2 * s);
        const fase = a === b ? 'segura' : (S2 * (b - a) > 0 ? 'acelera' : 'freia');
        return { v: a + (b - a) * S, acc: ((b - a) * S2) / (d * d), fase };
      }
      tt -= d;
    }
    return { v: 0, acc: 0, fase: 'segura' };
  }
  function renderMov(dt) {
    movT += dt;
    const pal = getPalette();
    const pf = perfil(movT);
    const A = 20 * D2R;
    const ang = [0, 0, 0];
    let u2 = 0, u3 = 0, u4 = 0, base = 1, dz = 0;
    if (mov === 'roll') { ang[0] = A * pf.v; u2 = pf.acc * 22; }
    if (mov === 'pitch') { ang[1] = A * pf.v; u3 = pf.acc * 22; }
    if (mov === 'yaw') { ang[2] = 1.4 * pf.v; u4 = pf.acc * 8; }
    if (mov === 'sobe') { dz = 0.03 * pf.v; base = 1 + 0.06 * pf.acc; }
    const f = E.mixer(base, u2, u3, u4);
    for (let i = 0; i < 4; i++) heliceMov[i] += dt * 40 * Math.sqrt(Math.max(0.05, f[i])) * (i % 2 === 0 ? -1 : 1);
    const { ctx, w, h } = prepCanvas(document.getElementById('c-mov'));
    const s = Math.min(w * 0.8, h) * 3.7;
    desenhaDrone(ctx, {
      cx: w * 0.5, cy: h * 0.47 - dz * s, s, ang, helice: heliceMov, motores: f, cam: { az: -0.6, el: 0.42 },
      eixos: true, eixoAtivo: mov === 'sobe' ? 'yaw' : mov, empuxo: true, rotulos: true,
    });
    const txt = {
      roll: ['Roll (φ): inclinar para o lado', 'M3+M4 (esquerda) contra M1+M2 (direita)', pal.verm],
      pitch: ['Pitch (θ): nariz para baixo/cima', 'M2+M3 (trás) contra M1+M4 (frente)', pal.verde],
      yaw: ['Yaw (ψ): girar como pião', 'Par M2+M4 contra par M1+M3', pal.azul],
      sobe: ['Empuxo: subir e descer', 'Os 4 motores juntos', pal.ambar],
    }[mov];
    rotulo(ctx, 14, 14, txt[0], txt[1], txt[2]);
    // fase do movimento
    const faseTxt = { acelera: 'começando a girar', freia: 'freando o giro', segura: 'segurando (motores iguais)' }[pf.fase];
    ctx.save();
    ctx.font = '800 15px -apple-system, sans-serif'; ctx.textAlign = 'right';
    ctx.fillStyle = pf.fase === 'segura' ? pal.linha : pal.vivo;
    ctx.fillText(faseTxt, w - 16, 36);
    ctx.restore();
    // barras dos motores
    const nomes = ['M1 frente-dir', 'M2 trás-dir', 'M3 trás-esq', 'M4 frente-esq'];
    const bw = Math.min(110, (w - 40) / 4 - 10), bh = 52, by = h - bh - 34;
    ctx.save();
    for (let i = 0; i < 4; i++) {
      const bx = 14 + i * (bw + 10);
      ctx.fillStyle = pal.painel; ctx.beginPath(); ctx.roundRect(bx, by, bw, bh, 8); ctx.fill();
      const fr = Math.min(1, Math.max(0.05, f[i] * 0.5));
      ctx.fillStyle = f[i] > 1.04 ? pal.verde : f[i] < 0.96 ? pal.verm : pal.ambar;
      ctx.beginPath(); ctx.roundRect(bx, by + bh * (1 - fr), bw, bh * fr, 8); ctx.fill();
      ctx.fillStyle = pal.vivo; ctx.font = '700 12px -apple-system, sans-serif'; ctx.textAlign = 'center';
      ctx.fillText(nomes[i], bx + bw / 2, by + bh + 16);
    }
    ctx.textAlign = 'left'; ctx.fillStyle = pal.linha; ctx.font = '700 12px -apple-system, sans-serif';
    ctx.fillText('força de cada motor · verde = mais rápido · vermelho = mais lento · ● vermelho no drone = frente', 14, by - 8);
    ctx.restore();
  }

  // ================================================================ 4: física
  const slTh = document.getElementById('sl-th');
  const valTh = document.getElementById('val-th');
  const fisStatus = document.getElementById('fis-status');
  let fisTh = 0, fisX = 0, fisV = 0;
  const heliceFis = [0, 0, 0, 0];
  function setTh(v) {
    fisTh = v; slTh.value = v; valTh.textContent = `${fmt(v, 1)}°`;
    const a = G * Math.tan(v * D2R);
    if (Math.abs(v) < 0.3) { fisStatus.textContent = 'Reto: todo o empurrão segura o peso. Sem aceleração para os lados.'; fisStatus.style.color = 'var(--green)'; }
    else { fisStatus.textContent = `Inclinado ${fmt(Math.abs(v), 1)}°: acelera ${fmt(Math.abs(a), 2)} m/s² para ${v > 0 ? 'a frente' : 'trás'}.`; fisStatus.style.color = 'var(--cyan)'; }
  }
  slTh.addEventListener('input', () => setTh(parseFloat(slTh.value)));
  document.getElementById('btn-th-tras').addEventListener('click', () => setTh(-10));
  document.getElementById('btn-th-zero').addEventListener('click', () => { setTh(0); fisV = 0; fisX = 0; });
  document.getElementById('btn-th-frente').addEventListener('click', () => setTh(10));
  setTh(0);
  function renderFis(dt) {
    const th = fisTh * D2R;
    fisV += G * Math.tan(th) * dt - 0.15 * fisV * dt;
    fisX += fisV * dt;
    if (fisX > 1.6) fisX = -1.6; if (fisX < -1.6) fisX = 1.6;
    const pal = getPalette();
    const { ctx, w, h } = prepCanvas(document.getElementById('c-fis'));
    for (let i = 0; i < 4; i++) heliceFis[i] += dt * 40 * (i % 2 ? 1 : -1);
    // chão e grade
    const chao = h - 30;
    ctx.fillStyle = pal.chao; ctx.fillRect(0, chao, w, 30);
    ctx.strokeStyle = pal.grid;
    const S = w / 3.6;
    for (let k = -2; k <= 2; k += 0.5) { const xx = w / 2 + (((k - fisX) % 3.6 + 5.4) % 3.6 - 1.8) * S; ctx.beginPath(); ctx.moveTo(xx, 40); ctx.lineTo(xx, chao); ctx.stroke(); }
    const cx = w / 2, cy = h * 0.5;
    const s = Math.min(w, h) * 3.2;
    desenhaDrone(ctx, { cx, cy, s, ang: [0, th, 0], helice: heliceFis, cam: { az: 0, el: 0.12 }, sombraY: chao + 6 });
    // forças: empuxo ao longo do "para cima" do drone
    const F = 120 / Math.cos(th);
    const fx = F * Math.sin(th), fy = F * Math.cos(th);
    seta(ctx, cx, cy - 6, cx + fx, cy - 6 - fy, pal.ciano, 5);
    ctx.setLineDash([6, 5]);
    seta(ctx, cx, cy - 6, cx, cy - 6 - fy, pal.verm, 3);
    seta(ctx, cx, cy - 6, cx + fx, cy - 6, pal.verde, 3);
    ctx.setLineDash([]);
    seta(ctx, cx, cy + 14, cx, cy + 14 + 120, pal.vivo, 4);
    ctx.font = '800 14px -apple-system, sans-serif';
    ctx.fillStyle = pal.ciano; ctx.fillText('Empurrão das hélices (F)', cx + fx + 10, cy - fy - 10);
    ctx.fillStyle = pal.verm; ctx.fillText('segura o peso', cx + 8, cy - fy * 0.55);
    if (Math.abs(fx) > 15) { ctx.fillStyle = pal.verde; ctx.fillText('empurra para o lado', cx + fx / 2 - 60, cy + 12); }
    ctx.fillStyle = pal.vivo; ctx.fillText('Peso (m·g)', cx + 10, cy + 130);
    ctx.fillStyle = pal.linha; ctx.font = '700 14px Menlo, monospace';
    ctx.fillText(`velocidade: ${fmt(fisV, 2)} m/s`, 14, 26);
  }

  // ================================================================ 5: cadeia de integradores
  const cad = { t: 0, th: 0, q: 0, v: 0, x: 0, u: 0, toque: -1, hist: [] };
  function cadReset() { Object.assign(cad, { t: 0, th: 0, q: 0, v: 0, x: 0, u: 0, toque: -1, hist: [] }); }
  document.getElementById('btn-toque').addEventListener('click', () => { cad.toque = cad.t; });
  document.getElementById('btn-toque-reset').addEventListener('click', cadReset);
  const heliceCad = [0, 0, 0, 0];
  function renderCadeia(dt) {
    const U = 2.8, Tp = 0.25;
    const n = Math.round(dt / 0.001);
    for (let k = 0; k < n; k++) {
      const tt = cad.toque >= 0 ? cad.t - cad.toque : -1;
      cad.u = tt < 0 ? 0 : tt < Tp ? U : tt < 3 * Tp ? -U : tt < 4 * Tp ? U : 0;
      cad.q += cad.u * 0.001; cad.th += cad.q * 0.001; cad.v += G * cad.th * 0.001; cad.x += cad.v * 0.001;
      cad.t += 0.001;
    }
    cad.hist.push({ t: cad.t, u: cad.u, th: cad.th / D2R, v: cad.v, x: cad.x });
    if (cad.hist.length > 800) cad.hist.shift();
    const pal = getPalette();
    const { ctx, w, h } = prepCanvas(document.getElementById('c-cadeia'));
    // faixa de cima: o drone andando
    const top = h * 0.2;
    ctx.fillStyle = pal.chao; ctx.fillRect(0, top - 6, w, 6);
    const xs = w * 0.12 + ((cad.x * w * 0.35) % (w * 0.8));
    for (let i = 0; i < 4; i++) heliceCad[i] += dt * 40 * (i % 2 ? 1 : -1);
    desenhaDrone(ctx, { cx: xs, cy: top * 0.55, s: Math.min(w, h) * 1.7, ang: [0, cad.th, 0], helice: heliceCad, cam: { az: 0, el: 0.12 } });
    const hh = (h - top - 8) / 4;
    const box = (i) => ({ x: 0, y: top + 6 + i * hh, w, h: hh });
    plot(ctx, box(0), cad.hist, [-3.5, 3.5], [{ fn: (p) => p.u, cor: pal.ambar }], { titulo: '1 · Motores: comando de giro u (rad/s²)', corTitulo: pal.ambar });
    plot(ctx, box(1), cad.hist, [-12, 12], [{ fn: (p) => p.th, cor: pal.verde }], { titulo: '2 · Inclinação θ (graus)', corTitulo: pal.verde });
    plot(ctx, box(2), cad.hist, [-1.2, 1.2], [{ fn: (p) => p.v, cor: pal.roxo }], { titulo: '3 · Velocidade (m/s)', corTitulo: pal.roxo });
    plot(ctx, box(3), cad.hist, [0, 6], [{ fn: (p) => p.x, cor: pal.azul }], { titulo: '4 · Posição x (m)', corTitulo: pal.azul });
  }

  // ================================================================ 6: espaço de estados
  const estD = new Drone({});
  document.getElementById('btn-est-empurra').addEventListener('click', () => {
    const a = Math.random() * Math.PI * 2;
    estD.rajada(5 * Math.cos(a), 5 * Math.sin(a), 2, 0.4);
  });
  document.getElementById('btn-est-gira').addEventListener('click', () => { estD.psiAlvo += Math.PI / 2; });
  const btnMatrix = document.getElementById('btn-toggle-matrix');
  const drawer = document.getElementById('matrix-drawer');
  btnMatrix.addEventListener('click', () => {
    const open = drawer.classList.toggle('open');
    btnMatrix.textContent = open ? 'Esconder matriz' : 'Ver como matriz';
  });
  const sv = (id, v) => { document.getElementById(id).textContent = v; };
  function renderEstado(dt) {
    estD.step(dt);
    sv('sv-x', `${fmt(estD.p[0])} m`); sv('sv-y', `${fmt(estD.p[1])} m`); sv('sv-z', `${fmt(estD.p[2])} m`);
    sv('sv-vx', `${fmt(estD.v[0])} m/s`); sv('sv-vy', `${fmt(estD.v[1])} m/s`); sv('sv-vz', `${fmt(estD.v[2])} m/s`);
    sv('sv-ph', `${fmt(estD.ang[0] / D2R, 1)}°`); sv('sv-th', `${fmt(estD.ang[1] / D2R, 1)}°`); sv('sv-ps', `${fmt(estD.ang[2] / D2R, 0)}°`);
    sv('sv-p', `${fmt(estD.w[0] / D2R, 0)}°/s`); sv('sv-q', `${fmt(estD.w[1] / D2R, 0)}°/s`); sv('sv-r', `${fmt(estD.w[2] / D2R, 0)}°/s`);
    const pal = getPalette();
    const { ctx, w, h } = prepCanvas(document.getElementById('c-estado'));
    const az = -0.55, el = 0.45, cam = camera(az, el);
    const S = Math.min(w, h) * 0.6, cx = w / 2, cy = h * 0.82;
    piso(ctx, cam, cx, cy, S, 1, 0.25, pal);
    // eixos x, y, z no chão
    const P = (v) => { const c = cam(v); return [cx + S * c[0], cy - S * c[1]]; };
    const o = P([-1, -1, 0]);
    [[[-0.6, -1, 0], pal.verm, 'x'], [[-1, -0.6, 0], pal.verde, 'y'], [[-1, -1, 0.4], pal.azul, 'z']].forEach(([v, cor, nome]) => {
      const p = P(v); seta(ctx, o[0], o[1], p[0], p[1], cor, 3);
      ctx.fillStyle = cor; ctx.font = '800 15px -apple-system, sans-serif'; ctx.fillText(nome, p[0] + 6, p[1] - 4);
    });
    // alvo
    const alvo = P([0, 0, 1]);
    ctx.strokeStyle = pal.verm; ctx.setLineDash([5, 4]); ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(alvo[0], alvo[1], 14, 0, Math.PI * 2); ctx.stroke(); ctx.setLineDash([]);
    // sombra e drone
    const sh = P([estD.p[0], estD.p[1], 0]);
    ctx.fillStyle = pal.sombra; ctx.beginPath(); ctx.ellipse(sh[0], sh[1], S * 0.1, S * 0.03, 0, 0, Math.PI * 2); ctx.fill();
    const pd = P(estD.p);
    ctx.strokeStyle = pal.grid; ctx.setLineDash([3, 4]); ctx.beginPath(); ctx.moveTo(sh[0], sh[1]); ctx.lineTo(pd[0], pd[1]); ctx.stroke(); ctx.setLineDash([]);
    if (estD.ventoT > 0) seta(ctx, pd[0] - estD.vento[0] * 25 - 40, pd[1] + estD.vento[1] * 6, pd[0] - 30, pd[1], pal.ciano, 4);
    desenhaDrone(ctx, { cx: pd[0], cy: pd[1], s: Math.min(w, h) * 2.4, ang: estD.ang, helice: estD.helice, motores: estD.motores(), cam: { az, el } });
  }

  // ================================================================ 7: malha aberta x fechada
  const abertaD = new Drone({ malhaAberta: true, histMax: 300 });
  const fechadaD = new Drone({ histMax: 300 });
  function resetMalhas() { abertaD.reset(); fechadaD.reset(); }
  document.getElementById('btn-rajada').addEventListener('click', () => { abertaD.rajada(4, 0, 0, 0.5); fechadaD.rajada(4, 0, 0, 0.5); });
  document.getElementById('btn-reset-malhas').addEventListener('click', resetMalhas);
  function renderMalhas(dt) {
    const pal = getPalette();
    for (const [d, id, cor] of [[abertaD, 'c-aberta', pal.verm], [fechadaD, 'c-fechada', pal.verde]]) {
      d.step(dt);
      const { ctx, w, h } = prepCanvas(document.getElementById(id));
      desenhaSalaLado(ctx, { x: 0, y: 0, w, h }, [-1.5, 1.5], 1.7, [{ d, cor }], { escalaDrone: Math.min(w, h) * 2.4 });
      ctx.font = '700 14px Menlo, monospace'; ctx.fillStyle = pal.linha;
      ctx.fillText(`distância do alvo: ${fmt(Math.abs(d.p[0]), 2)} m`, 14, 22);
      if (Math.abs(d.p[0]) > 1.5) {
        ctx.fillStyle = cor; ctx.font = '800 20px -apple-system, sans-serif';
        ctx.fillText('Saiu da sala! Ninguém mandou parar.', 14, h * 0.78);
      }
    }
  }

  // ================================================================ 8: cascata
  let casc = 'ext', cascT = 0;
  document.querySelectorAll('[data-casc]').forEach((row) => row.addEventListener('click', () => {
    document.querySelectorAll('[data-casc]').forEach((c) => c.classList.remove('selected'));
    row.classList.add('selected'); casc = row.dataset.casc;
  }));
  function caixa(ctx, x, y, bw, bh, t1, t2, cor, ativo) {
    const pal = getPalette();
    ctx.save();
    ctx.fillStyle = ativo ? cor : pal.painel; ctx.globalAlpha = ativo ? 0.16 : 1;
    ctx.beginPath(); ctx.roundRect(x - bw / 2, y - bh / 2, bw, bh, 14); ctx.fill();
    ctx.globalAlpha = 1; ctx.strokeStyle = cor; ctx.lineWidth = ativo ? 3.5 : 2; ctx.stroke();
    ctx.textAlign = 'center'; ctx.fillStyle = cor; ctx.font = `800 ${Math.max(13, bw * 0.075)}px -apple-system, sans-serif`;
    ctx.fillText(t1, x, y - 2);
    ctx.fillStyle = pal.vivo; ctx.font = `600 ${Math.max(12, bw * 0.06)}px -apple-system, sans-serif`;
    ctx.fillText(t2, x, y + 18);
    ctx.restore();
  }
  function renderCascata(dt) {
    cascT += dt;
    const pal = getPalette();
    const { ctx, w, h } = prepCanvas(document.getElementById('c-cascata'));
    const bw = Math.min(210, w * 0.36), bh = 66;
    const A = [w * 0.27, h * 0.36], B = [w * 0.71, h * 0.36], C = [w * 0.71, h * 0.74], D = [w * 0.27, h * 0.74], Rf = [w * 0.27, h * 0.09];
    const lw = 3;
    const linha = (p, q, cor, txt, lado = -1) => {
      seta(ctx, p[0], p[1], q[0], q[1], cor, lw);
      if (txt) { ctx.fillStyle = cor; ctx.font = '700 13px -apple-system, sans-serif'; ctx.textAlign = p[1] === q[1] ? 'center' : (lado < 0 ? 'right' : 'left'); ctx.fillText(txt, (p[0] + q[0]) / 2 + (p[1] === q[1] ? 0 : lado * 10), (p[1] + q[1]) / 2 + (p[1] === q[1] ? -10 : 4)); ctx.textAlign = 'left'; }
    };
    linha([Rf[0], Rf[1] + 22], [A[0], A[1] - bh / 2 - 4], pal.verm, 'caminho desejado', 1);
    linha([A[0] + bw / 2, A[1]], [B[0] - bw / 2 - 4, B[1]], pal.roxo, 'rádio');
    linha([B[0], B[1] + bh / 2], [C[0], C[1] - bh / 2 - 4], pal.ambar, 'motores', -1);
    linha([C[0] - bw / 2, C[1]], [D[0] + bw / 2 + 4, D[1]], pal.azul, 'luz IR');
    linha([D[0], D[1] - bh / 2], [A[0], A[1] + bh / 2 + 4], pal.azul, 'posição', -1);
    // laço interno: giroscópio
    const gx = Math.min(w - 16, C[0] + bw / 2 + 34);
    ctx.strokeStyle = pal.ambar; ctx.lineWidth = lw; ctx.setLineDash([6, 5]);
    ctx.beginPath(); ctx.moveTo(C[0] + bw / 2, C[1]); ctx.lineTo(gx, C[1]); ctx.lineTo(gx, B[1]); ctx.stroke(); ctx.setLineDash([]);
    seta(ctx, gx, B[1], B[0] + bw / 2 + 4, B[1], pal.ambar, lw);
    ctx.save(); ctx.translate(gx + 14, (B[1] + C[1]) / 2); ctx.rotate(Math.PI / 2); ctx.fillStyle = pal.ambar; ctx.font = '700 13px -apple-system, sans-serif'; ctx.textAlign = 'center'; ctx.fillText('giroscópio', 0, 0); ctx.restore();
    ctx.fillStyle = pal.verm; ctx.font = '800 14px -apple-system, sans-serif'; ctx.textAlign = 'center'; ctx.fillText('Trajetória (círculo, oito...)', Rf[0], Rf[1] + 10); ctx.textAlign = 'left';
    caixa(ctx, A[0], A[1], bw, bh, 'Computador', 'LQR · 50 vezes/s', pal.roxo, casc === 'ext');
    caixa(ctx, B[0], B[1], bw, bh, 'Chip do drone', 'atitude · 500 vezes/s', pal.ambar, casc === 'int');
    caixa(ctx, C[0], C[1], bw, bh, 'Drone voando', '4 motores + física', pal.verde, false);
    caixa(ctx, D[0], D[1], bw, bh, 'Lighthouse', 'filtro de Kalman', pal.azul, casc === 'olhos');
    // pulsos em câmera lenta: 1 volta externa enquanto a interna dá 10
    const cam = 50; // fator de câmera lenta
    const fase = (cascT / (cam * 0.02)) % 1;
    const percurso = [A, B, C, D, A];
    const segs = 4, sIdx = Math.floor(fase * segs), sf = fase * segs - sIdx;
    const P0 = percurso[sIdx], P1 = percurso[sIdx + 1];
    ctx.fillStyle = pal.roxo; ctx.beginPath(); ctx.arc(P0[0] + (P1[0] - P0[0]) * sf, P0[1] + (P1[1] - P0[1]) * sf, 9, 0, Math.PI * 2); ctx.fill();
    const fi = (cascT / (cam * 0.002)) % 1;
    const laco = [[B[0], B[1] + bh / 2], [C[0], C[1] - bh / 2], [C[0] + bw / 2, C[1]], [gx, C[1]], [gx, B[1]], [B[0] + bw / 2, B[1]], [B[0], B[1] + bh / 2]];
    const comp = laco.slice(1).map((q, k) => Math.hypot(q[0] - laco[k][0], q[1] - laco[k][1]));
    let resto = fi * comp.reduce((x, y) => x + y, 0), ip = laco[0];
    for (let k = 0; k < comp.length; k++) {
      if (resto <= comp[k]) { const f = resto / comp[k]; ip = [laco[k][0] + (laco[k + 1][0] - laco[k][0]) * f, laco[k][1] + (laco[k + 1][1] - laco[k][1]) * f]; break; }
      resto -= comp[k];
    }
    ctx.fillStyle = pal.ambar; ctx.beginPath(); ctx.arc(ip[0], ip[1], 6, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = pal.linha; ctx.font = '700 13px Menlo, monospace';
    ctx.fillText('câmera lenta 50× · ● roxo = externa · ● laranja = interna (10× mais rápida)', 12, h - 12);
  }

  // ================================================================ 9: LQR
  const slTol = document.getElementById('sl-tol');
  const valTol = document.getElementById('val-tol');
  const ganhosK = document.getElementById('ganhos-k');
  const degrau = (t) => [(Math.floor(t / 4) % 2 ? 0.6 : -0.6), 0, 1];
  const lqrD = new Drone({ alvo: degrau, antecipa: false, histMax: 700 });
  function setTol(tol) {
    lqrD.setTol(tol);
    valTol.textContent = `${Math.round(tol * 100)} cm`;
    const k = lqrD.K.x;
    ganhosK.innerHTML = `K (eixo x) = [ ${k.map((v) => fmt(v, 1)).join(' · ')} ]<br><span style="font-size:12.5px">ganhos para x, velocidade, θ e giro: quanto mais alto, mais forte a correção</span>`;
    document.querySelectorAll('[data-tol]').forEach((b) => b.classList.toggle('primary', Math.abs(parseFloat(b.dataset.tol) - tol) < 0.005));
  }
  slTol.addEventListener('input', () => setTol(tolDeSlider(parseFloat(slTol.value))));
  document.querySelectorAll('[data-tol]').forEach((b) => b.addEventListener('click', () => {
    const tol = parseFloat(b.dataset.tol);
    slTol.value = (100 * Math.log(tol / 0.03)) / Math.log(0.5 / 0.03);
    setTol(tol);
  }));
  setTol(0.1);
  function renderLqr(dt) {
    lqrD.step(dt);
    const pal = getPalette();
    const { ctx, w, h } = prepCanvas(document.getElementById('c-lqr'));
    const hs = h * 0.46;
    desenhaSalaLado(ctx, { x: 0, y: 0, w, h: hs }, [-1.2, 1.2], 1.5, [{ d: lqrD, cor: pal.azul }], { escalaDrone: Math.min(w, h) * 2.2 });
    const hist = lqrD.hist;
    plot(ctx, { x: 0, y: hs + 4, w, h: (h - hs) / 2 }, hist, [-0.9, 0.9], [
      { fn: (p) => p.rx, cor: pal.verm, dash: [6, 4], lw: 2 }, { fn: (p) => p.x, cor: pal.azul },
    ], { titulo: 'Posição x (m) · tracejado = alvo', corTitulo: pal.azul, janela: 8 });
    plot(ctx, { x: 0, y: hs + 4 + (h - hs) / 2, w, h: (h - hs) / 2 - 4 }, hist, [-25, 25], [
      { fn: (p) => p.th / D2R, cor: pal.ambar },
    ], { titulo: 'Inclinação θ (graus) · faixa vermelha = além de 20°', corTitulo: pal.ambar, janela: 8, faixa: 20 });
  }

  // ================================================================ 10: formação
  const Rtri = 0.7 / Math.sqrt(3);
  const offs = [90, 210, 330].map((g) => [Rtri * Math.cos(g * D2R), Rtri * Math.sin(g * D2R), 0]);
  const caminhos = {
    circulo: () => traj.circulo(0.6, 9, 1.0),
    oito: () => traj.oito(0.8, 11, 1.0),
    waypoints: () => traj.waypoints([[-0.6, -0.6, 1], [0.6, -0.6, 1], [0.6, 0.6, 1], [-0.6, 0.6, 1], [-0.6, -0.6, 1]], 2.5),
  };
  let formNome = 'circulo', consenso = true;
  let form = [];
  function montaFormacao() {
    const alvo = caminhos[formNome]();
    form = offs.map((o) => new Drone({ alvo, deslocamento: o, histMax: 10 }));
  }
  montaFormacao();
  document.querySelectorAll('[data-form]').forEach((b) => b.addEventListener('click', () => {
    formNome = b.dataset.form;
    document.querySelectorAll('[data-form]').forEach((x) => x.classList.toggle('active-tab', x === b));
    montaFormacao();
  }));
  document.getElementById('btn-form-rajada').addEventListener('click', () => {
    const d = form[0], c = [0, 0];
    form.forEach((q) => { c[0] += q.p[0] / 3; c[1] += q.p[1] / 3; });
    const dx = c[0] - d.p[0], dy = c[1] - d.p[1], n = Math.hypot(dx, dy) || 1;
    d.rajada((7 * dx) / n, (7 * dy) / n, 0, 0.45);
  });
  const btnCons = document.getElementById('btn-form-consenso');
  btnCons.addEventListener('click', () => { consenso = !consenso; btnCons.textContent = `Consenso: ${consenso ? 'ligado' : 'desligado'}`; });
  const formDist = document.getElementById('form-dist');
  function renderForm(dt) {
    const gamma = consenso ? 0.5 : 0, dseg = 0.35, krep = 1.5;
    let dmin = Infinity;
    for (let i = 0; i < 3; i++) {
      const e = [0, 0, 0];
      for (let j = 0; j < 3; j++) {
        if (i === j) continue;
        const pi = form[i].p, pj = form[j].p;
        for (let k = 0; k < 3; k++) e[k] += gamma * ((pi[k] - pj[k]) - (offs[i][k] - offs[j][k]));
        const d = Math.hypot(pi[0] - pj[0], pi[1] - pj[1], pi[2] - pj[2]);
        if (j > i) dmin = Math.min(dmin, d);
        if (d < dseg) for (let k = 0; k < 3; k++) e[k] -= (krep * (dseg - d) * (pi[k] - pj[k])) / (d || 1e-3);
      }
      form[i].extraErro = e;
    }
    form.forEach((d) => d.step(dt));
    formDist.textContent = `distância mínima: ${fmt(dmin, 2)} m`;
    formDist.className = `pill ${dmin < dseg ? 'pill-crimson' : 'pill-green'}`;
    const pal = getPalette();
    const { ctx, w, h } = prepCanvas(document.getElementById('c-form'));
    const S = Math.min(w, h) / 3.0, cx = w / 2, cy = h / 2;
    const X = (x) => cx + x * S, Y = (y) => cy - y * S;
    ctx.strokeStyle = pal.grid; ctx.lineWidth = 1;
    for (let k = -1.5; k <= 1.5; k += 0.5) {
      ctx.beginPath(); ctx.moveTo(X(k), Y(-1.5)); ctx.lineTo(X(k), Y(1.5)); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(X(-1.5), Y(k)); ctx.lineTo(X(1.5), Y(k)); ctx.stroke();
    }
    // caminho do centro
    const fn = form[0].alvo;
    ctx.strokeStyle = pal.verm; ctx.globalAlpha = 0.5; ctx.setLineDash([6, 5]); ctx.lineWidth = 2;
    ctx.beginPath();
    for (let k = 0; k <= 400; k++) { const p = fn(3 + (k / 400) * 12); if (k) ctx.lineTo(X(p[0]), Y(p[1])); else ctx.moveTo(X(p[0]), Y(p[1])); }
    ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha = 1;
    const c = fn(form[0].t);
    ctx.fillStyle = pal.verm; ctx.beginPath(); ctx.arc(X(c[0]), Y(c[1]), 5, 0, Math.PI * 2); ctx.fill();
    // triângulo
    ctx.strokeStyle = pal.verde; ctx.lineWidth = 2.5;
    ctx.beginPath(); form.forEach((d, i) => (i ? ctx.lineTo(X(d.p[0]), Y(d.p[1])) : ctx.moveTo(X(d.p[0]), Y(d.p[1])))); ctx.closePath(); ctx.stroke();
    const cores = [pal.azul, pal.roxo, pal.ambar];
    form.forEach((d, i) => {
      ctx.strokeStyle = cores[i]; ctx.globalAlpha = 0.5; ctx.lineWidth = 2;
      ctx.beginPath(); d.trilha.forEach((q, k) => (k ? ctx.lineTo(X(q[0]), Y(q[1])) : ctx.moveTo(X(q[0]), Y(q[1])))); ctx.stroke();
      ctx.globalAlpha = 0.18; ctx.fillStyle = cores[i];
      ctx.beginPath(); ctx.arc(X(d.p[0]), Y(d.p[1]), (dseg / 2) * S, 0, Math.PI * 2); ctx.fill();
      ctx.globalAlpha = 1;
      desenhaDrone(ctx, { cx: X(d.p[0]), cy: Y(d.p[1]), s: S * 1.4, ang: d.ang, helice: d.helice, cam: { az: 0, el: Math.PI / 2 } });
      ctx.fillStyle = cores[i]; ctx.font = '800 14px -apple-system, sans-serif';
      ctx.fillText(`${i + 1}`, X(d.p[0]) + S * 0.1, Y(d.p[1]) - S * 0.1);
    });
    ctx.fillStyle = pal.linha; ctx.font = '700 12.5px -apple-system, sans-serif';
    ctx.fillText('● vermelho = centro da formação · círculo colorido = espaço pessoal (35 cm entre drones)', 10, h - 10);
  }

  // ================================================================ 11: segurança
  const slVel = document.getElementById('sl-vel');
  const valVel = document.getElementById('val-vel');
  const segStatus = document.getElementById('seg-status');
  const rCirc = 0.5, vMax = Math.sqrt(rCirc * G * Math.tan(20 * D2R));
  let segD = null, segV = 1.0, maxAng = 0, trilhaSeg = [];
  function setVel(v) {
    segV = v; slVel.value = v; valVel.textContent = `${fmt(v, 2)} m/s`;
    segD = new Drone({ alvo: traj.circulo(rCirc, (2 * Math.PI * rCirc) / v, 1.0), histMax: 10 });
    maxAng = 0; trilhaSeg = [];
    const pede = Math.atan(v * v / (rCirc * G)) / D2R;
    if (v <= vMax) { segStatus.textContent = `Precisa inclinar ${fmt(pede, 1)}° — dentro do limite de 20°. Curva possível!`; segStatus.style.color = 'var(--green)'; }
    else { segStatus.textContent = `Precisaria inclinar ${fmt(pede, 1)}° — passou de 20°. O drone escorrega para fora da curva!`; segStatus.style.color = 'var(--crimson)'; }
  }
  slVel.addEventListener('input', () => setVel(parseFloat(slVel.value)));
  setVel(1.0);
  function renderSeg(dt) {
    segD.step(dt);
    const angAtual = Math.hypot(segD.ang[0], segD.ang[1]) / D2R;
    if (segD.t > 3) maxAng = Math.max(maxAng, angAtual);
    trilhaSeg.push([segD.p[0], segD.p[1], segD.satur]);
    if (trilhaSeg.length > 500) trilhaSeg.shift();
    const pal = getPalette();
    const { ctx, w, h } = prepCanvas(document.getElementById('c-seg'));
    const S = Math.min(w, h * 1.0) / 2.4, cx = w * 0.45, cy = h / 2;
    const X = (x) => cx + x * S, Y = (y) => cy - y * S;
    ctx.strokeStyle = pal.grid;
    for (let k = -1; k <= 1; k += 0.5) {
      ctx.beginPath(); ctx.moveTo(X(k), Y(-1.1)); ctx.lineTo(X(k), Y(1.1)); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(X(-1.1), Y(k)); ctx.lineTo(X(1.1), Y(k)); ctx.stroke();
    }
    ctx.strokeStyle = pal.verm; ctx.setLineDash([6, 5]); ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(X(0), Y(0), rCirc * S, 0, Math.PI * 2); ctx.stroke(); ctx.setLineDash([]);
    ctx.lineWidth = 3;
    for (let k = 1; k < trilhaSeg.length; k++) {
      const a = trilhaSeg[k - 1], b = trilhaSeg[k];
      ctx.strokeStyle = b[2] ? pal.verm : pal.verde; ctx.globalAlpha = 0.25 + 0.75 * (k / trilhaSeg.length);
      ctx.beginPath(); ctx.moveTo(X(a[0]), Y(a[1])); ctx.lineTo(X(b[0]), Y(b[1])); ctx.stroke();
    }
    ctx.globalAlpha = 1;
    const r = segD.ref.p;
    ctx.fillStyle = pal.verm; ctx.beginPath(); ctx.arc(X(r[0]), Y(r[1]), 6, 0, Math.PI * 2); ctx.fill();
    desenhaDrone(ctx, { cx: X(segD.p[0]), cy: Y(segD.p[1]), s: S * 1.5, ang: segD.ang, helice: segD.helice, cam: { az: 0, el: Math.PI / 2 } });
    // medidor de inclinação
    const mx = w - 70, my0 = h * 0.12, mh = h * 0.7, lim = 25;
    ctx.fillStyle = pal.painel; ctx.beginPath(); ctx.roundRect(mx, my0, 30, mh, 10); ctx.fill();
    const yLim = my0 + mh * (1 - 20 / lim);
    const frac = Math.min(1, angAtual / lim);
    ctx.fillStyle = angAtual > 19.5 ? pal.verm : pal.verde;
    ctx.beginPath(); ctx.roundRect(mx, my0 + mh * (1 - frac), 30, mh * frac, 10); ctx.fill();
    ctx.strokeStyle = pal.verm; ctx.lineWidth = 2.5; ctx.beginPath(); ctx.moveTo(mx - 8, yLim); ctx.lineTo(mx + 38, yLim); ctx.stroke();
    ctx.fillStyle = pal.vivo; ctx.font = '800 13px -apple-system, sans-serif'; ctx.textAlign = 'center';
    ctx.fillText('inclinação', mx + 15, my0 - 10);
    ctx.fillText(`${fmt(angAtual, 0)}°`, mx + 15, my0 + mh + 20);
    ctx.fillStyle = pal.verm; ctx.fillText('20°', mx - 22, yLim + 4);
    ctx.textAlign = 'left';
    ctx.fillStyle = pal.linha; ctx.font = '700 13px Menlo, monospace';
    ctx.fillText(`limite para r = 0,5 m: ${fmt(vMax, 2)} m/s`, 12, 22);
    ctx.fillText('trilha verde = ok · vermelha = no limite de 20°', 12, h - 12);
  }

  // ================================================================ 12: laboratório
  const labD = new Drone({ alvo: traj.ponto([0, 0, 1]), histMax: 10 });
  let labAlvo = [0, 0, 1];
  const labCanvas = document.getElementById('c-lab');
  let labMap = null;
  labCanvas.addEventListener('click', (ev) => {
    if (!labMap) return;
    const r = labCanvas.getBoundingClientRect();
    const x = labMap.ix(ev.clientX - r.left), y = labMap.iy(ev.clientY - r.top);
    labAlvo = [Math.max(-1.4, Math.min(1.4, x)), Math.max(-1.4, Math.min(1.4, y)), labAlvo[2]];
    labD.alvo = traj.ponto(labAlvo);
  });
  document.querySelectorAll('[data-alt]').forEach((b) => b.addEventListener('click', () => {
    document.querySelectorAll('[data-alt]').forEach((x) => x.classList.toggle('active-tab', x === b));
    labAlvo = [labAlvo[0], labAlvo[1], parseFloat(b.dataset.alt)];
    labD.alvo = traj.ponto(labAlvo);
  }));
  document.getElementById('btn-lab-rajada').addEventListener('click', () => {
    const a = Math.random() * Math.PI * 2; labD.rajada(6 * Math.cos(a), 6 * Math.sin(a), 0, 0.4);
  });
  const slLabTol = document.getElementById('sl-lab-tol');
  slLabTol.addEventListener('input', () => {
    const tol = tolDeSlider(parseFloat(slLabTol.value));
    labD.setTol(tol);
    document.getElementById('lab-tol-v').textContent = `${Math.round(tol * 100)} cm`;
  });
  const labInfo = document.getElementById('lab-info');
  function renderLab(dt) {
    labD.step(dt);
    const pal = getPalette();
    const { ctx, w, h } = prepCanvas(labCanvas);
    const S = Math.min(w, h) / 3.2, cx = w / 2, cy = h / 2;
    const X = (x) => cx + x * S, Y = (y) => cy - y * S;
    labMap = { ix: (px) => (px - cx) / S, iy: (py) => (cy - py) / S };
    ctx.strokeStyle = pal.grid; ctx.lineWidth = 1;
    for (let k = -1.5; k <= 1.5; k += 0.5) {
      ctx.beginPath(); ctx.moveTo(X(k), Y(-1.5)); ctx.lineTo(X(k), Y(1.5)); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(X(-1.5), Y(k)); ctx.lineTo(X(1.5), Y(k)); ctx.stroke();
    }
    ctx.strokeStyle = pal.linha; ctx.lineWidth = 2; ctx.strokeRect(X(-1.5), Y(1.5), 3 * S, 3 * S);
    ctx.fillStyle = pal.linha; ctx.font = '700 12px Menlo, monospace';
    ctx.fillText('sala 3 m × 3 m', X(-1.5) + 6, Y(1.5) + 16);
    // alvo
    ctx.strokeStyle = pal.verm; ctx.lineWidth = 2; ctx.setLineDash([5, 4]);
    ctx.beginPath(); ctx.arc(X(labAlvo[0]), Y(labAlvo[1]), 14, 0, Math.PI * 2); ctx.stroke(); ctx.setLineDash([]);
    // trilha
    ctx.strokeStyle = pal.azul; ctx.globalAlpha = 0.5; ctx.lineWidth = 2.5;
    ctx.beginPath(); labD.trilha.forEach((q, k) => (k ? ctx.lineTo(X(q[0]), Y(q[1])) : ctx.moveTo(X(q[0]), Y(q[1])))); ctx.stroke();
    ctx.globalAlpha = 1;
    if (labD.ventoT > 0) seta(ctx, X(labD.p[0]) - labD.vento[0] * 14, Y(labD.p[1]) + labD.vento[1] * 14, X(labD.p[0]), Y(labD.p[1]), pal.ciano, 4);
    desenhaDrone(ctx, { cx: X(labD.p[0]), cy: Y(labD.p[1]), s: S * 1.6, ang: labD.ang, helice: labD.helice, cam: { az: 0, el: Math.PI / 2 } });
    const dist = Math.hypot(labD.p[0] - labAlvo[0], labD.p[1] - labAlvo[1], labD.p[2] - labAlvo[2]);
    labInfo.textContent = `falta ${fmt(dist, 2)} m · altura ${fmt(labD.p[2], 2)} m`;

    const c2 = prepCanvas(document.getElementById('c-lab-drone'));
    desenhaDrone(c2.ctx, {
      cx: c2.w / 2, cy: c2.h * 0.6, s: Math.min(c2.w, c2.h) * 4.2, ang: labD.ang, helice: labD.helice,
      motores: labD.motores(), cam: { az: -0.6, el: 0.42 }, empuxo: true, rotulos: true,
    });
    c2.ctx.fillStyle = pal.linha; c2.ctx.font = '700 13px Menlo, monospace';
    c2.ctx.fillText(`roll ${fmt(labD.ang[0] / D2R, 1)}°  pitch ${fmt(labD.ang[1] / D2R, 1)}°`, 12, 20);
  }

  // ---------------------------------------------------------------- ao entrar em cada slide
  function onEnter(i) {
    if (i === 3) { setTh(0); fisV = 0; fisX = 0; }
    if (i === 4) cadReset();
    if (i === 6) resetMalhas();
    if (i === 9) montaFormacao();
    if (i === 10) setVel(segV);
  }

  const renders = [renderHero, renderAnat, renderMov, renderFis, renderCadeia, renderEstado, renderMalhas, renderCascata, renderLqr, renderForm, renderSeg, renderLab];
  let last = performance.now();
  function tick(now) {
    const dt = Math.min(0.05, (now - last) / 1000);
    last = now;
    try { renders[current]?.(dt); } catch (err) { console.error(err); }
    requestAnimationFrame(tick);
  }
  requestAnimationFrame(tick);
})();
