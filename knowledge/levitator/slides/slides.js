/* Controlador de slides, interatividade e animações estilo 3Blue1Brown */
(() => {
  const {
    G, ALTURA_MAX, VEQ, K_PWM,
    getPalette, GemeoSim, prepCanvas, drawLevitador,
  } = window.LevitadorEngine;

  const slides = Array.from(document.querySelectorAll('.slide'));
  const total = slides.length;
  let current = 0;

  // -------- Navegação e Temas --------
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
    onEnterSlide(current);
  }

  function toggleTheme() {
    document.body.classList.toggle('theme-dark');
    const dark = document.body.classList.contains('theme-dark');
    btnTheme.textContent = dark ? 'Tema: 3B1B Escuro' : 'Tema: Claro (Projetor)';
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

  // -------- Slide 1: Capa --------
  const heroSim = new GemeoSim({ ref: 22, z0: 12, ruido: 0.05 });
  const heroTargets = [22, 32, 14, 24];
  let heroTimer = 0, heroIdx = 0;

  // -------- Slide 2: Anatomia --------
  const anatSim = new GemeoSim({ ref: 22, z0: 22, ruido: 0.05 });
  let anatPart = 'sensor';
  document.querySelectorAll('[data-part]').forEach((row) => {
    row.addEventListener('click', () => {
      document.querySelectorAll('[data-part]').forEach((c) => c.classList.remove('selected'));
      row.classList.add('selected');
      anatPart = row.dataset.part;
    });
  });

  // -------- Slide 3: Física --------
  const physSim = new GemeoSim({ openLoop: true, openLoopPwm: 111, z0: 20, ruido: 0 });
  const slVw = document.getElementById('sl-vw');
  const valVw = document.getElementById('val-vw');
  const physStatus = document.getElementById('physics-status');

  function setPhysVw(v) {
    slVw.value = v.toFixed(2);
    valVw.textContent = `${v.toFixed(2)} m/s`;
    physSim.openLoopPwm = v / K_PWM;
    const diff = v - VEQ;
    if (Math.abs(diff) < 0.07) {
      physStatus.textContent = 'Equilíbrio! Empurrão do vento = Peso → bola pode pairar';
      physStatus.style.color = 'var(--green)';
    } else if (diff > 0) {
      physStatus.textContent = 'Vento vence a gravidade → força para CIMA (bola sobe!)';
      physStatus.style.color = 'var(--cyan)';
    } else {
      physStatus.textContent = 'Gravidade vence o vento → força para BAIXO (bola cai!)';
      physStatus.style.color = 'var(--crimson)';
    }
  }
  slVw.addEventListener('input', () => setPhysVw(parseFloat(slVw.value)));
  document.getElementById('btn-vw-drop').addEventListener('click', () => setPhysVw(3.2));
  document.getElementById('btn-vw-eq').addEventListener('click', () => { physSim.reset(20); setPhysVw(VEQ); });
  document.getElementById('btn-vw-up').addEventListener('click', () => setPhysVw(4.9));
  setPhysVw(VEQ);

  // -------- Slide 4: Linearização (Zoom 3B1B) --------
  const slZoom = document.getElementById('sl-zoom');
  const valZoom = document.getElementById('val-zoom');
  let zoomLevel = 1.0;
  let zoomAnim = false;
  slZoom.addEventListener('input', () => {
    zoomAnim = false;
    zoomLevel = parseFloat(slZoom.value);
    valZoom.textContent = `${zoomLevel.toFixed(1)}×`;
  });
  document.getElementById('btn-zoom-anim').addEventListener('click', () => { zoomLevel = 1.0; zoomAnim = true; });
  document.getElementById('btn-zoom-reset').addEventListener('click', () => {
    zoomAnim = false; zoomLevel = 1.0; slZoom.value = '1'; valZoom.textContent = '1.0×';
  });

  // -------- Slide 5: Espaço de Estados --------
  const stateSim = new GemeoSim({ ref: 20, z0: 20, ruido: 0.02 });
  let phaseTrail = [];
  document.getElementById('btn-state-push').addEventListener('click', () => {
    stateSim.vz += 0.42;
    stateSim.perturbar(1.3);
  });
  let stateToggle = false;
  document.getElementById('btn-state-step').addEventListener('click', () => {
    stateToggle = !stateToggle;
    stateSim.ref = stateToggle ? 32 : 16;
    phaseTrail = [];
  });
  const btnMatrix = document.getElementById('btn-toggle-matrix');
  const matrixDrawer = document.getElementById('matrix-drawer');
  btnMatrix.addEventListener('click', () => {
    const open = matrixDrawer.classList.toggle('open');
    btnMatrix.textContent = open ? 'Ocultar matriz' : 'Ver como matriz';
  });

  // -------- Slide 6: Malha Aberta vs Fechada --------
  const openSim = new GemeoSim({ openLoop: true, openLoopPwm: 111.0, z0: 20, ref: 20, ruido: 0 });
  const closedSim = new GemeoSim({ ref: 20, z0: 20, ruido: 0.04 });
  function resetLoops() {
    openSim.reset(20); openSim.openLoopPwm = 111.0;
    closedSim.reset(20);
  }
  document.getElementById('btn-disturb').addEventListener('click', () => {
    openSim.openLoopPwm = 114.5;
    openSim.perturbar(1.1);
    closedSim.perturbar(1.8);
  });
  document.getElementById('btn-reset-loops').addEventListener('click', resetLoops);

  // -------- Slide 7: PID --------
  const pidSim = new GemeoSim({ ref: 25, z0: 5, ruido: 0.03 });
  let pidMode = 'pid';
  function applyPidMode(mode) {
    pidMode = mode;
    document.querySelectorAll('[data-pid]').forEach((b) => b.classList.toggle('active-tab', b.dataset.pid === mode));
    if (mode === 'p') { pidSim.kp = 6.5; pidSim.ki = 0.0; pidSim.kd = 0.0; }
    else if (mode === 'pi') { pidSim.kp = 4.8; pidSim.ki = 4.2; pidSim.kd = 0.0; }
    else { pidSim.kp = 4.46; pidSim.ki = 3.46; pidSim.kd = 1.43; }
    pidSim.reset(5);
    pidSim.ref = 25;
  }
  document.querySelectorAll('[data-pid]').forEach((b) => b.addEventListener('click', () => applyPidMode(b.dataset.pid)));
  document.getElementById('btn-pid-step').addEventListener('click', () => applyPidMode(pidMode));

  // -------- Slide 8: Corrida dos 3 Métodos (curvas reais da Fase 3 + 3 bolinhas subindo!) --------
  function simulateTransfer(num, den, tMax = 11, dt = 0.015) {
    const n = den.length - 1;
    const a = den.map((v) => v / den[0]);
    const b = new Array(den.length).fill(0);
    for (let i = 0; i < num.length; i++) b[den.length - num.length + i] = num[i] / den[0];
    let x = new Array(n).fill(0);
    const out = [];
    const deriv = (st) => {
      const dx = new Array(n).fill(0);
      for (let i = 0; i < n - 1; i++) dx[i] = st[i + 1];
      let acc = 1.0;
      for (let i = 0; i < n; i++) acc -= a[n - i] * st[i];
      dx[n - 1] = acc;
      return dx;
    };
    for (let t = 0; t <= tMax; t += dt) {
      let y = 0;
      for (let i = 0; i < n; i++) y += b[n - i] * x[i];
      out.push([t, y]);
      const k1 = deriv(x);
      const k2 = deriv(x.map((v, i) => v + 0.5 * dt * k1[i]));
      const k3 = deriv(x.map((v, i) => v + 0.5 * dt * k2[i]));
      const k4 = deriv(x.map((v, i) => v + dt * k3[i]));
      x = x.map((v, i) => v + (dt / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
    }
    return out;
  }

  const curveZN = simulateTransfer([6.04, 16.97, 11.91], [1, 5.842, 10.88, 16.97, 11.91]);
  const curveRL = simulateTransfer([8.25, 13.75, 6.876], [1, 5.842, 13.092, 13.75, 6.876]);
  const curveAP = simulateTransfer([23.236, 143.236, 150.0], [1, 15.5, 84.5, 190.0, 150.0]);
  let methodsTime = 0;
  let activeMethod = 'all'; // 'all' | 'zn' | 'rl' | 'ap'

  function selectMethod(m) {
    activeMethod = m;
    methodsTime = 0;
    document.querySelectorAll('.item-row[data-method]').forEach((el) => {
      el.classList.remove('sel-crimson', 'sel-amber', 'sel-green');
      if (el.dataset.method === m) {
        if (m === 'zn') el.classList.add('sel-crimson');
        if (m === 'rl') el.classList.add('sel-amber');
        if (m === 'ap') el.classList.add('sel-green');
      }
    });
    const allBtn = document.querySelector('button[data-method="all"]');
    if (allBtn) allBtn.classList.toggle('active-tab', m === 'all');
  }
  document.querySelectorAll('[data-method]').forEach((el) => {
    el.addEventListener('click', () => selectMethod(el.dataset.method));
  });
  document.getElementById('btn-replay-methods').addEventListener('click', () => { methodsTime = 0; });

  // -------- Slide 9: Laboratório ao Vivo --------
  const labSim = new GemeoSim({ ref: 20, z0: 10, ruido: 0.08 });
  const slKp = document.getElementById('sl-lab-kp');
  const slKi = document.getElementById('sl-lab-ki');
  const slKd = document.getElementById('sl-lab-kd');
  function syncLabSliders() {
    labSim.kp = parseFloat(slKp.value);
    labSim.ki = parseFloat(slKi.value);
    labSim.kd = parseFloat(slKd.value);
    document.getElementById('lab-kp-v').textContent = labSim.kp.toFixed(2);
    document.getElementById('lab-ki-v').textContent = labSim.ki.toFixed(2);
    document.getElementById('lab-kd-v').textContent = labSim.kd.toFixed(2);
  }
  [slKp, slKi, slKd].forEach((s) => s.addEventListener('input', syncLabSliders));
  document.querySelectorAll('[data-ref]').forEach((b) => {
    b.addEventListener('click', () => {
      document.querySelectorAll('[data-ref]').forEach((x) => x.classList.remove('active-tab'));
      b.classList.add('active-tab');
      labSim.ref = Number(b.dataset.ref);
    });
  });
  document.getElementById('btn-lab-push').addEventListener('click', () => { labSim.vz += 0.35; labSim.perturbar(1.8); });
  document.getElementById('btn-lab-reset').addEventListener('click', () => {
    slKp.value = '4.46'; slKi.value = '3.46'; slKd.value = '1.43';
    syncLabSliders();
    labSim.ref = 20;
    document.querySelectorAll('[data-ref]').forEach((x) => x.classList.toggle('active-tab', x.dataset.ref === '20'));
    labSim.reset(5);
  });

  function onEnterSlide(idx) {
    if (idx === 3) { zoomLevel = 1.0; slZoom.value = '1'; valZoom.textContent = '1.0×'; zoomAnim = false; }
    if (idx === 4) { phaseTrail = []; stateSim.vz += 0.28; }
    if (idx === 5) resetLoops();
    if (idx === 6) applyPidMode(pidMode);
    if (idx === 7) methodsTime = 0;
  }

  // -------- Auxiliar de mini-gráfico --------
  function drawMiniPlot(ctx, box, hist, yRange, series, opts = {}) {
    const pal = getPalette();
    const pad = { l: 42, r: 14, t: 18, b: 22 };
    const gx = box.x + pad.l, gy = box.y + pad.t;
    const gw = Math.max(20, box.w - pad.l - pad.r);
    const gh = Math.max(20, box.h - pad.t - pad.b);
    const tEnd = hist.length ? Math.max(opts.window || 12, hist[hist.length - 1].t) : (opts.window || 12);
    const tStart = tEnd - (opts.window || 12);
    const mapX = (t) => gx + ((t - tStart) / (tEnd - tStart)) * gw;
    const mapY = (v) => gy + (1 - (v - yRange[0]) / (yRange[1] - yRange[0])) * gh;

    ctx.save();
    if (opts.band != null) {
      const yTop = mapY(opts.band), yBot = mapY(-opts.band);
      ctx.fillStyle = pal.ok; ctx.globalAlpha = 0.14;
      ctx.fillRect(gx, yTop, gw, yBot - yTop);
      ctx.globalAlpha = 1;
    }
    ctx.font = '600 12px Menlo, monospace';
    ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    for (let k = 0; k <= 4; k++) {
      const v = yRange[0] + ((yRange[1] - yRange[0]) * k) / 4;
      const y = mapY(v);
      ctx.strokeStyle = pal.grid; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(gx, y); ctx.lineTo(gx + gw, y); ctx.stroke();
      ctx.fillStyle = pal.linha;
      ctx.fillText(Math.round(v).toString(), gx - 6, y);
    }
    if (opts.title) {
      ctx.fillStyle = pal.vivo;
      ctx.font = '800 13px -apple-system, sans-serif';
      ctx.textAlign = 'left'; ctx.textBaseline = 'top';
      ctx.fillText(opts.title, gx + 4, box.y + 1);
    }
    for (const s of series) {
      ctx.beginPath();
      ctx.setLineDash(s.dash || []);
      let started = false;
      for (const pt of hist) {
        if (pt.t < tStart) continue;
        const x = mapX(pt.t);
        const y = mapY(Math.max(yRange[0], Math.min(yRange[1], s.fn(pt))));
        if (!started) { ctx.moveTo(x, y); started = true; }
        else ctx.lineTo(x, y);
      }
      ctx.strokeStyle = s.color; ctx.lineWidth = s.lw || 2.6; ctx.stroke();
    }
    ctx.restore();
  }

  // -------- Renderização dos 9 slides --------
  function renderHero(dt) {
    heroTimer += dt;
    if (heroTimer > 4.2) {
      heroTimer = 0;
      heroIdx = (heroIdx + 1) % heroTargets.length;
      heroSim.ref = heroTargets[heroIdx];
    }
    heroSim.step(dt);
    const { ctx, w, h } = prepCanvas(document.getElementById('c-hero'));
    ctx.clearRect(0, 0, w, h);
    drawLevitador(ctx, { x: 0, y: 0, w, h }, {
      h: heroSim.z * 100, r: heroSim.ref, pwm: heroSim.pwm,
      faseAr: heroSim.faseAr, faseHelice: heroSim.faseHelice, t: heroSim.t,
    });
  }

  function renderAnatomy(dt) {
    anatSim.step(dt);
    const { ctx, w, h } = prepCanvas(document.getElementById('c-anatomy'));
    ctx.clearRect(0, 0, w, h);
    drawLevitador(ctx, { x: 0, y: 0, w, h }, {
      h: anatSim.z * 100, r: anatSim.ref, pwm: anatSim.pwm,
      faseAr: anatSim.faseAr, faseHelice: anatSim.faseHelice, t: anatSim.t,
    }, { highlight: anatPart });

    const pal = getPalette();
    const labels = {
      sensor: ['1 · Olhos (Sensor Ultrassônico)', 'Mede a altura da bola pelo eco do som'],
      brain:  ['2 · Cérebro (Arduino)', 'Calcula o erro e ajusta o vento 50×/s'],
      fan:    ['3 · Músculo (Ventoinha)', 'Transforma eletricidade em vento para cima'],
      ball:   ['4 · Objeto (Bola no Tubo)', 'Flutua equilibrada pelo fluxo de ar'],
    };
    const [t1, t2] = labels[anatPart];
    ctx.save();
    ctx.fillStyle = pal.painel;
    ctx.strokeStyle = pal.simulado;
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.roundRect(14, 14, Math.min(w - 28, 330), 56, 12); ctx.fill(); ctx.stroke();
    ctx.fillStyle = pal.simulado; ctx.font = '800 15px -apple-system, sans-serif';
    ctx.fillText(t1, 26, 35);
    ctx.fillStyle = pal.vivo; ctx.font = '600 13.5px -apple-system, sans-serif';
    ctx.fillText(t2, 26, 56);
    ctx.restore();
  }

  function renderPhysics(dt) {
    physSim.step(dt);
    const rel = physSim.vAr - physSim.vz;
    const fArNorm = (rel * Math.abs(rel)) / (VEQ * VEQ);
    const { ctx, w, h } = prepCanvas(document.getElementById('c-physics'));
    ctx.clearRect(0, 0, w, h);
    drawLevitador(ctx, { x: 0, y: 0, w, h }, {
      h: physSim.z * 100, r: 20, pwm: physSim.pwm,
      faseAr: physSim.faseAr, faseHelice: physSim.faseHelice, t: physSim.t, fArNorm,
    }, { showRef: false, showForces: true });
  }

  function renderLinear(dt) {
    if (zoomAnim) {
      zoomLevel += dt * (2.6 + zoomLevel * 0.45);
      if (zoomLevel >= 14) { zoomLevel = 14; zoomAnim = false; }
      slZoom.value = zoomLevel.toFixed(2);
      valZoom.textContent = `${zoomLevel.toFixed(1)}×`;
    }
    const pal = getPalette();
    const { ctx, w, h } = prepCanvas(document.getElementById('c-linear'));
    ctx.clearRect(0, 0, w, h);

    const pad = { l: 56, r: 24, t: 36, b: 46 };
    const gx = pad.l, gy = pad.t, gw = w - pad.l - pad.r, gh = h - pad.t - pad.b;
    const spanX = 1.15 / zoomLevel, spanY = 14.0 / zoomLevel;
    const xMin = 1 - spanX, xMax = 1 + spanX, yMin = -spanY, yMax = spanY;
    const mx = (x) => gx + ((x - xMin) / (xMax - xMin)) * gw;
    const my = (y) => gy + (1 - (y - yMin) / (yMax - yMin)) * gh;

    ctx.save();
    ctx.beginPath(); ctx.rect(gx, gy, gw, gh); ctx.clip();

    ctx.strokeStyle = pal.grid; ctx.lineWidth = 1;
    const stepX = zoomLevel > 5 ? 0.05 : zoomLevel > 2 ? 0.1 : 0.25;
    for (let x = Math.ceil(xMin / stepX) * stepX; x <= xMax; x += stepX) {
      ctx.beginPath(); ctx.moveTo(mx(x), gy); ctx.lineTo(mx(x), gy + gh); ctx.stroke();
    }
    const stepY = zoomLevel > 5 ? 0.5 : zoomLevel > 2 ? 2 : 5;
    for (let y = Math.ceil(yMin / stepY) * stepY; y <= yMax; y += stepY) {
      ctx.beginPath(); ctx.moveTo(gx, my(y)); ctx.lineTo(gx + gw, my(y)); ctx.stroke();
    }

    ctx.strokeStyle = pal.linha; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(gx, my(0)); ctx.lineTo(gx + gw, my(0)); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(mx(1), gy); ctx.lineTo(mx(1), gy + gh); ctx.stroke();

    // Curva real (parábola)
    ctx.beginPath();
    for (let i = 0; i <= 200; i++) {
      const x = xMin + ((xMax - xMin) * i) / 200;
      const y = G * (x * x - 1);
      if (i === 0) ctx.moveTo(mx(x), my(y)); else ctx.lineTo(mx(x), my(y));
    }
    ctx.strokeStyle = pal.simulado; ctx.lineWidth = 4; ctx.stroke();

    // Reta tangente
    ctx.beginPath(); ctx.setLineDash([10, 6]);
    ctx.moveTo(mx(xMin), my(2 * G * (xMin - 1)));
    ctx.lineTo(mx(xMax), my(2 * G * (xMax - 1)));
    ctx.strokeStyle = pal.referencia; ctx.lineWidth = 3.2; ctx.stroke();
    ctx.setLineDash([]);

    // Ponto de equilíbrio
    ctx.beginPath(); ctx.arc(mx(1), my(0), 7.5, 0, Math.PI * 2);
    ctx.fillStyle = pal.ok; ctx.fill();
    ctx.strokeStyle = pal.pagina; ctx.lineWidth = 2.5; ctx.stroke();
    ctx.restore();

    ctx.save();
    ctx.fillStyle = pal.vivo; ctx.font = '700 14px -apple-system, sans-serif';
    ctx.fillText('Aceleração da bola (m/s²)', gx + 6, gy - 12);
    ctx.textAlign = 'right';
    ctx.fillText('Velocidade do vento (1 = equilíbrio 4,05 m/s)', gx + gw, gy + gh + 30);

    ctx.textAlign = 'left';
    ctx.fillStyle = pal.simulado;   ctx.fillText('━━  Curva Real (ao quadrado)', gx + 14, gy + 22);
    ctx.fillStyle = pal.referencia; ctx.fillText('┅┅  Reta Simples (linearizada)', gx + 14, gy + 44);
    ctx.fillStyle = pal.ok;         ctx.fillText('●   Ponto onde a bola paira', gx + 14, gy + 66);

    const errEdge = Math.abs(G * (xMax * xMax - 1) - 2 * G * (xMax - 1));
    ctx.fillStyle = pal.painel;
    ctx.beginPath(); ctx.roundRect(gx + gw - 210, gy + 10, 198, 44, 10); ctx.fill();
    ctx.fillStyle = pal.vivo; ctx.font = '700 13px Menlo, monospace';
    ctx.fillText(`Zoom: ${zoomLevel.toFixed(1)}×`, gx + gw - 196, gy + 28);
    ctx.fillStyle = errEdge < 0.25 ? pal.ok : pal.amber;
    ctx.fillText(`Diferença: ${errEdge.toFixed(2)} m/s²`, gx + gw - 196, gy + 45);
    ctx.restore();
  }

  function renderState(dt) {
    stateSim.step(dt);
    const hCm = stateSim.z * 100;
    const vCm = stateSim.vz * 100;
    phaseTrail.push([hCm - stateSim.ref, vCm]);
    if (phaseTrail.length > 260) phaseTrail.shift();

    document.getElementById('v-z').textContent = `${hCm.toFixed(1)} cm`;
    document.getElementById('m-z').style.width = `${(hCm / ALTURA_MAX) * 100}%`;
    document.getElementById('v-v').textContent = `${vCm >= 0 ? '+' : ''}${vCm.toFixed(1)} cm/s`;
    document.getElementById('m-v').style.width = `${Math.max(4, Math.min(96, 50 + vCm))}%`;
    document.getElementById('v-vw').textContent = `${stateSim.vAr.toFixed(2)} m/s`;
    document.getElementById('m-vw').style.width = `${Math.max(4, Math.min(100, (stateSim.vAr / 7.5) * 100))}%`;

    const c1 = prepCanvas(document.getElementById('c-state-lev'));
    c1.ctx.clearRect(0, 0, c1.w, c1.h);
    drawLevitador(c1.ctx, { x: 0, y: 0, w: c1.w, h: c1.h }, {
      h: hCm, r: stateSim.ref, pwm: stateSim.pwm,
      faseAr: stateSim.faseAr, faseHelice: stateSim.faseHelice, t: stateSim.t,
    });

    const pal = getPalette();
    const { ctx, w, h } = prepCanvas(document.getElementById('c-phase'));
    ctx.clearRect(0, 0, w, h);
    const cx = w / 2, cy = h / 2;
    const sx = (w - 46) / 36, sy = (h - 54) / 80;
    ctx.save();
    ctx.strokeStyle = pal.grid; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(16, cy); ctx.lineTo(w - 16, cy); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(cx, 16); ctx.lineTo(cx, h - 16); ctx.stroke();

    ctx.beginPath(); ctx.ellipse(cx, cy, 1.5 * sx, 8 * sy, 0, 0, Math.PI * 2);
    ctx.fillStyle = pal.ok; ctx.globalAlpha = 0.14; ctx.fill(); ctx.globalAlpha = 1;

    if (phaseTrail.length > 1) {
      for (let i = 1; i < phaseTrail.length; i++) {
        const a = i / phaseTrail.length;
        ctx.strokeStyle = pal.erro; ctx.globalAlpha = 0.15 + 0.85 * a; ctx.lineWidth = 1.5 + 2.2 * a;
        ctx.beginPath();
        ctx.moveTo(cx + phaseTrail[i - 1][0] * sx, cy - phaseTrail[i - 1][1] * sy);
        ctx.lineTo(cx + phaseTrail[i][0] * sx, cy - phaseTrail[i][1] * sy);
        ctx.stroke();
      }
      ctx.globalAlpha = 1;
      const [ex, ev] = phaseTrail[phaseTrail.length - 1];
      ctx.beginPath(); ctx.arc(cx + ex * sx, cy - ev * sy, 6.5, 0, Math.PI * 2);
      ctx.fillStyle = pal.simulado; ctx.fill();
    }
    ctx.beginPath(); ctx.arc(cx, cy, 5, 0, Math.PI * 2); ctx.fillStyle = pal.ok; ctx.fill();
    ctx.fillStyle = pal.linha; ctx.font = '700 12px Menlo, monospace';
    ctx.fillText('erro →', w - 58, cy - 8);
    ctx.fillText('↑ veloc.', cx + 8, 24);
    ctx.restore();
  }

  function renderLoops(dt) {
    openSim.step(dt);
    closedSim.step(dt);
    const pal = getPalette();

    const drawPair = (canvasId, sim, color, isOpen) => {
      const { ctx, w, h } = prepCanvas(document.getElementById(canvasId));
      ctx.clearRect(0, 0, w, h);
      const levH = h * 0.67;
      drawLevitador(ctx, { x: 0, y: 0, w, h: levH }, {
        h: sim.z * 100, r: sim.ref, pwm: sim.pwm,
        faseAr: sim.faseAr, faseHelice: sim.faseHelice, t: sim.t,
      });
      drawMiniPlot(ctx, { x: 4, y: levH + 2, w: w - 8, h: h - levH - 6 }, sim.hist, [0, ALTURA_MAX], [
        { fn: (p) => p.h, color, lw: 3 },
        { fn: (p) => p.r, color: pal.referencia, lw: 2, dash: [6, 4] },
      ], { title: isOpen ? 'Sem sensor: bola foge do alvo!' : 'Com sensor + PID: volta sozinha!', window: 12 });
    };
    drawPair('c-open', openSim, pal.referencia, true);
    drawPair('c-closed', closedSim, pal.ok, false);
  }

  function renderPid(dt) {
    pidSim.step(dt);
    const pal = getPalette();
    const { ctx, w, h } = prepCanvas(document.getElementById('c-pid'));
    ctx.clearRect(0, 0, w, h);

    const clampBar = (val) => `${Math.max(4, Math.min(100, 50 + (val / 160) * 50))}%`;
    document.getElementById('txt-p').textContent = `${pidSim.uP >= 0 ? '+' : ''}${pidSim.uP.toFixed(0)}`;
    document.getElementById('bar-p').style.width = clampBar(pidSim.uP);
    document.getElementById('txt-i').textContent = `${pidSim.uI >= 0 ? '+' : ''}${pidSim.uI.toFixed(0)}`;
    document.getElementById('bar-i').style.width = `${Math.max(4, Math.min(100, (pidSim.uI / 220) * 100))}%`;
    document.getElementById('txt-d').textContent = `${pidSim.uD >= 0 ? '+' : ''}${pidSim.uD.toFixed(0)}`;
    document.getElementById('bar-d').style.width = clampBar(pidSim.uD);

    const levW = Math.min(280, w * 0.44);
    drawLevitador(ctx, { x: 0, y: 0, w: levW, h }, {
      h: pidSim.z * 100, r: pidSim.ref, pwm: pidSim.pwm,
      faseAr: pidSim.faseAr, faseHelice: pidSim.faseHelice, t: pidSim.t,
    });
    drawMiniPlot(ctx, { x: levW, y: 6, w: w - levW - 4, h: h * 0.56 }, pidSim.hist, [0, ALTURA_MAX], [
      { fn: (p) => p.h, color: pal.simulado, lw: 3 },
      { fn: (p) => p.r, color: pal.referencia, lw: 2.2, dash: [6, 4] },
    ], { title: 'Altura da bola (cm) vs. Alvo', window: 12 });
    drawMiniPlot(ctx, { x: levW, y: h * 0.58, w: w - levW - 4, h: h * 0.40 }, pidSim.hist, [0, 255], [
      { fn: (p) => p.pwm, color: pal.ambar, lw: 2.4 },
    ], { title: 'Força do Ventilador (0–255)', window: 12 });
  }

  function renderMethods(dt) {
    methodsTime = Math.min(11.0, methodsTime + dt * 2.1);
    const pal = getPalette();
    const { ctx, w, h } = prepCanvas(document.getElementById('c-methods'));
    ctx.clearRect(0, 0, w, h);

    // Esquerda: 3 mini-tubos lado a lado mostrando as 3 bolinhas subindo juntas!
    // Direita: gráfico das 3 curvas alinhadas na MESMA altura Y!
    const tubesW = Math.min(168, w * 0.25);
    const pad = { l: tubesW + 42, r: 20, t: 28, b: 44 };
    const gx = pad.l, gy = pad.t, gw = w - pad.l - pad.r, gh = h - pad.t - pad.b;
    const mx = (t) => gx + (t / 11) * gw;
    const my = (y) => gy + (1 - y / 1.75) * gh;

    const sampleAt = (pts, t) => {
      let val = pts[0][1];
      for (const [tt, yy] of pts) {
        if (tt > t) break;
        val = yy;
      }
      return val;
    };

    const items = [
      { id: 'zn', name: 'ZN', full: 'Ziegler-Nichols', pts: curveZN, color: pal.referencia, note: 'Pico +62%' },
      { id: 'rl', name: 'LR', full: 'Lugar das Raízes', pts: curveRL, color: pal.ambar, note: 'Pico +33%' },
      { id: 'ap', name: 'AP', full: 'Alocação de Polos', pts: curveAP, color: pal.ok, note: 'Só +5% ✓' },
    ];

    ctx.save();
    // Faixa verde da meta (±10% do alvo)
    ctx.fillStyle = pal.ok; ctx.globalAlpha = 0.11;
    ctx.fillRect(14, my(1.10), w - 34, my(0.90) - my(1.10));
    ctx.globalAlpha = 1;

    // Linha do alvo (100%) atravessando tubos E gráfico!
    ctx.strokeStyle = pal.linha;
    ctx.setLineDash([6, 4]);
    ctx.lineWidth = 1.6;
    ctx.beginPath(); ctx.moveTo(14, my(1.0)); ctx.lineTo(gx + gw, my(1.0)); ctx.stroke();
    ctx.setLineDash([]);

    // 3 mini-tubos à esquerda
    const colW = (tubesW - 20) / 3;
    items.forEach((it, i) => {
      const dim = activeMethod !== 'all' && activeMethod !== it.id;
      const tx = 14 + i * colW + colW / 2;
      const tw = Math.min(34, colW - 10);
      ctx.save();
      ctx.globalAlpha = dim ? 0.2 : 1.0;
      // Tubo
      ctx.fillStyle = pal.acrilico;
      ctx.strokeStyle = pal.detalhe;
      ctx.lineWidth = 1.4;
      ctx.beginPath(); ctx.roundRect(tx - tw / 2, gy, tw, gh, 8); ctx.fill(); ctx.stroke();
      // Bola na altura atual da curva!
      const curY = sampleAt(it.pts, methodsTime);
      const by = Math.max(gy + 12, Math.min(gy + gh - 12, my(curY)));
      ctx.beginPath(); ctx.arc(tx, by, tw * 0.36, 0, Math.PI * 2);
      ctx.fillStyle = it.color; ctx.fill();
      ctx.strokeStyle = pal.pagina; ctx.lineWidth = 2; ctx.stroke();
      // Rótulo embaixo do tubo
      ctx.fillStyle = it.color;
      ctx.font = '800 13px Menlo, monospace';
      ctx.textAlign = 'center'; ctx.textBaseline = 'top';
      ctx.fillText(it.name, tx, gy + gh + 8);
      ctx.restore();
    });

    // Grade do gráfico
    ctx.font = '600 12px Menlo, monospace';
    ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    for (const [v, lbl] of [[0, '0%'], [0.5, '50%'], [1.0, 'Alvo'], [1.5, '150%']]) {
      const y = my(v);
      if (v !== 1.0) {
        ctx.strokeStyle = pal.grid; ctx.lineWidth = 1;
        ctx.beginPath(); ctx.moveTo(gx, y); ctx.lineTo(gx + gw, y); ctx.stroke();
      }
      ctx.fillStyle = v === 1.0 ? pal.vivo : pal.linha;
      ctx.fillText(lbl, gx - 8, y);
    }
    ctx.textAlign = 'center'; ctx.textBaseline = 'top';
    for (let t = 0; t <= 10; t += 2) {
      ctx.fillStyle = pal.linha;
      ctx.fillText(`${t}s`, mx(t), gy + gh + 8);
    }

    // Curvas animadas
    for (const it of items) {
      const dim = activeMethod !== 'all' && activeMethod !== it.id;
      ctx.save();
      ctx.globalAlpha = dim ? 0.16 : 1.0;
      ctx.beginPath();
      let last = it.pts[0];
      for (const [t, y] of it.pts) {
        if (t > methodsTime) break;
        const x = mx(t), yy = my(y);
        if (t === 0) ctx.moveTo(x, yy); else ctx.lineTo(x, yy);
        last = [t, y];
      }
      ctx.strokeStyle = it.color;
      ctx.lineWidth = dim ? 2 : 3.6;
      ctx.stroke();
      ctx.beginPath(); ctx.arc(mx(last[0]), my(last[1]), 6, 0, Math.PI * 2);
      ctx.fillStyle = it.color; ctx.fill();
      ctx.restore();
    }

    // Legenda limpa no topo direito
    ctx.textAlign = 'left'; ctx.font = '800 13.5px -apple-system, sans-serif';
    const lx = gx + gw - 220;
    items.forEach((it, idx) => {
      ctx.globalAlpha = (activeMethod !== 'all' && activeMethod !== it.id) ? 0.3 : 1;
      ctx.fillStyle = it.color;
      ctx.fillText(`●  ${it.full} (${it.note})`, lx, gy + 16 + idx * 22);
    });
    ctx.globalAlpha = 1;
    ctx.restore();
  }

  function renderLab(dt) {
    labSim.step(dt);
    const pal = getPalette();

    const cLev = prepCanvas(document.getElementById('c-lab-lev'));
    cLev.ctx.clearRect(0, 0, cLev.w, cLev.h);
    drawLevitador(cLev.ctx, { x: 0, y: 0, w: cLev.w, h: cLev.h }, {
      h: labSim.z * 100, r: labSim.ref, pwm: labSim.pwm,
      faseAr: labSim.faseAr, faseHelice: labSim.faseHelice, t: labSim.t,
    });

    const cPlot = prepCanvas(document.getElementById('c-lab-plot'));
    cPlot.ctx.clearRect(0, 0, cPlot.w, cPlot.h);
    const h1 = cPlot.h * 0.36, h2 = cPlot.h * 0.32, h3 = cPlot.h * 0.32;
    drawMiniPlot(cPlot.ctx, { x: 0, y: 0, w: cPlot.w, h: h1 }, labSim.hist, [0, ALTURA_MAX], [
      { fn: (p) => p.h, color: pal.simulado, lw: 3 },
      { fn: (p) => p.r, color: pal.referencia, lw: 2.2, dash: [6, 4] },
    ], { title: 'ALTURA DA BOLA (cm) vs. ALVO', window: 15 });
    drawMiniPlot(cPlot.ctx, { x: 0, y: h1, w: cPlot.w, h: h2 }, labSim.hist, [-15, 15], [
      { fn: (p) => p.r - p.h, color: pal.erro, lw: 2.8 },
    ], { title: 'ERRO (alvo − altura) · faixa verde ±1 cm', band: 1.0, window: 15 });
    drawMiniPlot(cPlot.ctx, { x: 0, y: h1 + h2, w: cPlot.w, h: h3 }, labSim.hist, [0, 255], [
      { fn: (p) => p.pwm, color: pal.ambar, lw: 2.4 },
    ], { title: 'FORÇA DO VENTILADOR (PWM 0–255)', window: 15 });
  }

  // -------- Loop 60fps --------
  let lastT = performance.now();
  function tick(now) {
    const dt = Math.min(0.05, (now - lastT) / 1000);
    lastT = now;
    switch (current) {
      case 0: renderHero(dt); break;
      case 1: renderAnatomy(dt); break;
      case 2: renderPhysics(dt); break;
      case 3: renderLinear(dt); break;
      case 4: renderState(dt); break;
      case 5: renderLoops(dt); break;
      case 6: renderPid(dt); break;
      case 7: renderMethods(dt); break;
      case 8: renderLab(dt); break;
    }
    requestAnimationFrame(tick);
  }
  requestAnimationFrame(tick);
})();
