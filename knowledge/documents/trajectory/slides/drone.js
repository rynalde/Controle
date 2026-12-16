/* Motor físico, controlador DLQR em cascata e desenho do Crazyflie 2.X para a apresentação.
 *
 * Constantes e equações portadas de flight/sim/modelo.py (o navegador não importa Python):
 *   M = 0,030 kg · inclinação máxima 20° · empuxo máximo U1_MAX = 4·KF·ω_max²/M
 *   ẍ = u1 cosφ sinθ,  ÿ = −u1 sinφ,  z̈ = u1 cosφ cosθ − g,  φ̈ = u2,  θ̈ = u3,  ψ̈ = u4
 *   Pesos de Bryson de modelo.pesos(): 0,1 m · 0,5 m/s · 10° · 2 rad/s · 0,5 g · 20 rad/s²
 *   Ganho DLQR por eixo (o modelo linear se separa em x, y, z e ψ), ZOH exato, Q·Δt e R·Δt.
 * Malha externa (posição) a 50 Hz, malha interna (atitude) a 500 Hz, planta a 1 kHz.
 */
window.DroneEngine = (() => {
  const G = 9.81;
  const M = 0.030;
  const KF = 2.12e-8;
  const OMEGA_MAX = 2618.0;
  const U1_MAX = (4 * KF * OMEGA_MAX ** 2) / M;
  const ANG_MAX = (20 * Math.PI) / 180;
  const BRACO = 0.046 / Math.SQRT2;
  const DT_EXT = 0.02;   // 50 Hz, computador
  const DT_INT = 0.002;  // 500 Hz, firmware
  const DT_PLANTA = 0.001;
  const D2R = Math.PI / 180;

  // ------------------------------------------------------------------ álgebra pequena
  const zeros = (r, c) => Array.from({ length: r }, () => new Array(c).fill(0));
  const eye = (n) => { const I = zeros(n, n); for (let i = 0; i < n; i++) I[i][i] = 1; return I; };
  const mul = (A, B) => {
    const r = A.length, c = B[0].length, n = B.length, C = zeros(r, c);
    for (let i = 0; i < r; i++) for (let k = 0; k < n; k++) { const a = A[i][k]; if (a) for (let j = 0; j < c; j++) C[i][j] += a * B[k][j]; }
    return C;
  };
  const add = (A, B, s = 1) => A.map((row, i) => row.map((v, j) => v + s * B[i][j]));
  const scale = (A, s) => A.map((row) => row.map((v) => v * s));
  const T = (A) => A[0].map((_, j) => A.map((row) => row[j]));

  // ZOH exato de uma cadeia de integradores (A nilpotente: a série termina)
  function c2d(A, B, dt) {
    const n = A.length;
    let Ad = eye(n), S = scale(eye(n), dt), Ak = eye(n), fact = 1;
    for (let k = 1; k <= n; k++) {
      Ak = mul(Ak, A); fact *= k;
      Ad = add(Ad, scale(Ak, dt ** k / fact));
      S = add(S, scale(Ak, dt ** (k + 1) / (fact * (k + 1))));
    }
    return { Ad, Bd: mul(S, B) };
  }

  // DLQR de uma entrada: itera a equação de Riccati discreta até convergir
  function dlqr1(A, B, qDiag, r, dt) {
    const { Ad, Bd } = c2d(A, B, dt);
    const n = A.length;
    const Q = zeros(n, n); qDiag.forEach((q, i) => { Q[i][i] = q * dt; });
    const R = r * dt;
    let P = Q.map((row) => row.slice());
    let K = zeros(1, n);
    for (let it = 0; it < 6000; it++) {
      const BtP = mul(T(Bd), P);
      const den = R + mul(BtP, Bd)[0][0];
      K = scale(mul(BtP, Ad), 1 / den);
      const Pn = add(Q, mul(mul(T(Ad), P), add(Ad, mul(Bd, K), -1)));
      let diff = 0;
      for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) diff = Math.max(diff, Math.abs(Pn[i][j] - P[i][j]));
      P = Pn;
      if (diff < 1e-9 * (1 + Math.abs(P[0][0]))) break;
    }
    const Acl = add(Ad, mul(Bd, K), -1);
    return { K: K[0], Ad, Bd, Acl };
  }

  // Ganhos de cada eixo. tolPos = erro de posição aceitável (regra de Bryson), em metros.
  function ganhos(tolPos = 0.1) {
    const q = (m) => 1 / (m * m);
    const ang = 10 * D2R;
    // eixo x: [x, vx, θ, q], entrada θ̈ ; ẍ = gθ
    const Ax = [[0, 1, 0, 0], [0, 0, G, 0], [0, 0, 0, 1], [0, 0, 0, 0]];
    const Bx = [[0], [0], [0], [1]];
    const kx = dlqr1(Ax, Bx, [q(tolPos), q(0.5), q(ang), q(2)], q(20), DT_EXT);
    // eixo y: [y, vy, φ, p], entrada φ̈ ; ÿ = −gφ
    const Ay = [[0, 1, 0, 0], [0, 0, -G, 0], [0, 0, 0, 1], [0, 0, 0, 0]];
    const ky = dlqr1(Ay, Bx, [q(tolPos), q(0.5), q(ang), q(2)], q(20), DT_EXT);
    // eixo z: [z, vz], entrada δu1
    const Az = [[0, 1], [0, 0]];
    const kz = dlqr1(Az, [[0], [1]], [q(tolPos), q(0.5)], q(0.5 * G), DT_EXT);
    // guinada: [ψ, r], entrada ψ̈
    const kpsi = dlqr1(Az, [[0], [1]], [q(ang), q(2)], q(20), DT_EXT);
    return {
      x: kx.K, y: ky.K, z: kz.K, psi: kpsi.K,
    };
  }

  // ------------------------------------------------------------------ trajetórias
  const suave7 = (s) => { s = Math.min(1, Math.max(0, s)); return 35 * s ** 4 - 84 * s ** 5 + 70 * s ** 6 - 20 * s ** 7; };
  // fase com rampa suave (integral de w·suave7(t/t_rampa)), sem parada no fim
  function faseRampa(t, w, tr = 2.0) {
    if (t <= 0) return 0;
    if (t >= tr) return w * (t - tr) + w * tr * 0.5;
    // ∫0^t suave7(τ/tr) dτ = tr ∫0^s suave7
    const s = t / tr;
    const I = 7 * s ** 5 - 14 * s ** 6 + 10 * s ** 7 - 2.5 * s ** 8;
    return w * tr * I;
  }
  const traj = {
    ponto: (P) => () => P.slice(),
    circulo: (r = 0.5, periodo = 4, z = 1.0, c = [0, 0]) => (t) => {
      const a = faseRampa(t, (2 * Math.PI) / periodo);
      return [c[0] + r * Math.sin(a), c[1] + r * (1 - Math.cos(a)) - r, z];
    },
    oito: (a = 0.7, periodo = 7, z = 1.0) => (t) => {
      const f = faseRampa(t, (2 * Math.PI) / periodo);
      return [a * Math.sin(f), 0.5 * a * Math.sin(2 * f), z];
    },
    waypoints: (pts, tSeg = 2.5) => (t) => {
      const n = pts.length - 1;
      const per = n * tSeg + 1.5;
      let tt = t % per;
      const i = Math.min(n - 1, Math.floor(tt / tSeg));
      const s = suave7((tt - i * tSeg) / tSeg);
      return pts[i].map((v, k) => v + (pts[i + 1][k] - v) * s);
    },
  };
  // posição, velocidade e aceleração por diferenças finitas centrais
  function amostra(fn, t) {
    const h = 0.01;
    const p0 = fn(t), pm = fn(t - h), pp = fn(t + h);
    return {
      p: p0,
      v: p0.map((_, i) => (pp[i] - pm[i]) / (2 * h)),
      a: p0.map((_, i) => (pp[i] - 2 * p0[i] + pm[i]) / (h * h)),
    };
  }

  // ------------------------------------------------------------------ simulação
  class Drone {
    constructor(opts = {}) {
      this.K = ganhos(opts.tolPos ?? 0.1);
      this.integral = opts.integral ?? true;
      this.malhaAberta = opts.malhaAberta ?? false;
      this.alvo = opts.alvo ?? traj.ponto([0, 0, 1]);
      this.psiAlvo = 0;
      this.deslocamento = opts.deslocamento ?? [0, 0, 0];
      this.antecipa = opts.antecipa ?? true;
      this.reset(opts.p0 ?? null);
      this.histMax = opts.histMax ?? 900;
    }
    setTol(tolPos) { this.K = ganhos(tolPos); }
    reset(p0 = null) {
      this.t = 0;
      const r = amostra(this.alvo, 0).p.map((v, i) => v + this.deslocamento[i]);
      this.p = p0 ? p0.slice() : r;
      this.v = [0, 0, 0];
      this.ang = [0, 0, 0];   // φ (roll), θ (pitch), ψ (yaw)
      this.w = [0, 0, 0];     // taxas
      this.zI = [0, 0, 0];
      this.cmd = { phi: 0, th: 0, u1: G };
      this.u = [G, 0, 0, 0];
      this.vento = [0, 0, 0];
      this.ventoT = 0;
      this.ext = 0; this.intAcc = 0; this.plAcc = 0;
      this.hist = [];
      this.trilha = [];
      this.satur = false;
      this.helice = [0, 0, 0, 0];
      this.ref = amostra(this.alvo, 0);
      this.extraErro = [0, 0, 0];
    }
    rajada(ax, ay, az = 0, dur = 0.5) { this.vento = [ax, ay, az]; this.ventoT = dur; }

    referencia() {
      const r = amostra(this.alvo, this.t);
      r.p = r.p.map((v, i) => v + this.deslocamento[i]);
      if (!this.antecipa) { r.v = [0, 0, 0]; r.a = [0, 0, 0]; }
      return r;
    }

    malhaExterna() {
      const r = this.referencia();
      this.ref = r;
      if (this.malhaAberta) {
        this.cmd = { phi: 0, th: 0, u1: G };
        return;
      }
      const e = this.p.map((v, i) => v - r.p[i] + this.extraErro[i]);
      const ev = this.v.map((v, i) => v - r.v[i]);
      const lim = 0.5;
      if (this.integral) {
        for (let i = 0; i < 3; i++) this.zI[i] = Math.max(-lim, Math.min(lim, this.zI[i] + e[i] * DT_EXT));
      }
      const [Kx, Kvx, Kth] = this.K.x;
      const [Ky, Kvy, Kph] = this.K.y;
      const [Kz, Kvz] = this.K.z;
      const kI = 0.35 * Kx, kIz = 0.35 * Kz;
      // planicidade: ângulos e empuxo que fazem a aceleração desejada
      const u1ref = Math.hypot(r.a[0], r.a[1], G + r.a[2]);
      const thRef = Math.atan2(r.a[0], G + r.a[2]);
      const phRef = Math.asin(Math.max(-1, Math.min(1, -r.a[1] / u1ref)));
      let th = thRef - (Kx * e[0] + Kvx * ev[0] + kI * this.zI[0]) / Kth;
      let ph = phRef - (Ky * e[1] + Kvy * ev[1] + kI * this.zI[1]) / Kph;
      const thS = Math.max(-ANG_MAX, Math.min(ANG_MAX, th));
      const phS = Math.max(-ANG_MAX, Math.min(ANG_MAX, ph));
      this.satur = thS !== th || phS !== ph;
      let u1 = u1ref - Kz * e[2] - Kvz * ev[2] - kIz * this.zI[2];
      u1 = u1 / Math.max(0.5, Math.cos(phS) * Math.cos(thS));
      u1 = Math.max(0, Math.min(U1_MAX, u1));
      this.cmd = { phi: phS, th: thS, u1 };
    }

    malhaInterna() {
      const [, , Kth, Kq] = this.K.x;
      const [, , Kph, Kp] = this.K.y;
      const [Kpsi, Kr] = this.K.psi;
      const lim = 400;
      const u2 = Math.max(-lim, Math.min(lim, -Kph * (this.ang[0] - this.cmd.phi) - Kp * this.w[0]));
      const u3 = Math.max(-lim, Math.min(lim, -Kth * (this.ang[1] - this.cmd.th) - Kq * this.w[1]));
      const u4 = Math.max(-lim, Math.min(lim, -Kpsi * (this.ang[2] - this.psiAlvo) - Kr * this.w[2]));
      this.u = [this.cmd.u1, u2, u3, u4];
    }

    planta(dt) {
      const [u1, u2, u3, u4] = this.u;
      const [ph, th] = this.ang;
      const vt = this.ventoT > 0 ? this.vento : [0, 0, 0];
      const acc = [
        u1 * Math.cos(ph) * Math.sin(th) + vt[0] - 0.05 * this.v[0],
        -u1 * Math.sin(ph) + vt[1] - 0.05 * this.v[1],
        u1 * Math.cos(ph) * Math.cos(th) - G + vt[2],
      ];
      this.w[0] += u2 * dt; this.w[1] += u3 * dt; this.w[2] += u4 * dt;
      for (let i = 0; i < 3; i++) this.ang[i] += this.w[i] * dt;
      for (let i = 0; i < 3; i++) { this.v[i] += acc[i] * dt; this.p[i] += this.v[i] * dt; }
      if (this.p[2] < 0) { this.p[2] = 0; this.v = [0, 0, 0]; }
      if (this.ventoT > 0) this.ventoT -= dt;
      this.acc = acc;
    }

    step(dtFrame) {
      dtFrame = Math.min(dtFrame, 0.05);
      let n = Math.round(dtFrame / DT_PLANTA);
      for (let k = 0; k < n; k++) {
        if (this.ext <= 1e-9) { this.malhaExterna(); this.ext += DT_EXT; }
        if (this.intAcc <= 1e-9) { this.malhaInterna(); this.intAcc += DT_INT; }
        this.planta(DT_PLANTA);
        this.t += DT_PLANTA;
        this.ext -= DT_PLANTA; this.intAcc -= DT_PLANTA;
      }
      // hélices: velocidade proporcional a ω de cada motor
      const f = this.motores();
      for (let i = 0; i < 4; i++) this.helice[i] += dtFrame * 40 * Math.sqrt(Math.max(0.05, f[i])) * (i % 2 === 0 ? -1 : 1);
      this.hist.push({
        t: this.t, x: this.p[0], y: this.p[1], z: this.p[2], vx: this.v[0], vz: this.v[2],
        rx: this.ref.p[0], ry: this.ref.p[1], rz: this.ref.p[2],
        phi: this.ang[0], th: this.ang[1], psi: this.ang[2],
      });
      if (this.hist.length > this.histMax) this.hist.shift();
      this.trilha.push([this.p[0], this.p[1], this.p[2]]);
      if (this.trilha.length > 260) this.trilha.shift();
    }

    // empuxo relativo de cada motor (1 = pairar), só para desenho: M1 FD, M2 TD, M3 TE, M4 FE
    motores() { return mixer(this.u[0] / G, this.u[1], this.u[2], this.u[3]); }
  }

  // sinais da matriz MIXER de modelo.py (linhas τx, τy, τz)
  const SX = [-1, -1, 1, 1], SY = [-1, 1, 1, -1], SZ = [-1, 1, -1, 1];
  function mixer(base, u2, u3, u4) {
    return [0, 1, 2, 3].map((i) => Math.max(0, base + 0.0022 * (SX[i] * u2 + SY[i] * u3) + 0.006 * SZ[i] * u4));
  }

  // ------------------------------------------------------------------ desenho
  function getPalette() {
    const dark = document.body.classList.contains('theme-dark');
    return dark ? {
      dark, pagina: '#0c1017', painel: '#161d2b', chao: '#1c2434', linha: '#94a3b8', vivo: '#f1f5f9',
      grid: 'rgba(148,163,184,0.16)', azul: '#58c4dd', verm: '#fc6255', verde: '#83c167', roxo: '#c084fc',
      ambar: '#f59e0b', ciano: '#38bdf8', corpo: '#cbd5e1', placa: '#334155', sombra: 'rgba(0,0,0,0.45)',
    } : {
      dark, pagina: '#ffffff', painel: '#eef2f6', chao: '#e2e8f0', linha: '#2b3645', vivo: '#0b1220',
      grid: 'rgba(100,116,139,0.20)', azul: '#1d4ed8', verm: '#be123c', verde: '#15803d', roxo: '#7c3aed',
      ambar: '#c2410c', ciano: '#0284c7', corpo: '#334155', placa: '#64748b', sombra: 'rgba(15,23,42,0.18)',
    };
  }

  function prepCanvas(canvas) {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = canvas.getBoundingClientRect();
    const w = Math.max(10, Math.round(rect.width));
    const h = Math.max(10, Math.round(rect.height));
    if (canvas.width !== w * dpr || canvas.height !== h * dpr) { canvas.width = w * dpr; canvas.height = h * dpr; }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    return { ctx, w, h };
  }

  // rotação do corpo para o mundo: Rz(ψ) Ry(θ) Rx(φ)
  function rotacao(ph, th, ps) {
    const cf = Math.cos(ph), sf = Math.sin(ph), ct = Math.cos(th), st = Math.sin(th), cp = Math.cos(ps), sp = Math.sin(ps);
    return [
      [cp * ct, cp * st * sf - sp * cf, cp * st * cf + sp * sf],
      [sp * ct, sp * st * sf + cp * cf, sp * st * cf - cp * sf],
      [-st, ct * sf, ct * cf],
    ];
  }
  const aplica = (R, v) => [0, 1, 2].map((i) => R[i][0] * v[0] + R[i][1] * v[1] + R[i][2] * v[2]);

  // câmera: az gira em torno de z, el inclina olhando de cima. Devolve [sx, sy (para cima), profundidade]
  function camera(az, el) {
    const ca = Math.cos(az), sa = Math.sin(az), ce = Math.cos(el), se = Math.sin(el);
    return (p) => {
      const x1 = ca * p[0] - sa * p[1];
      const y1 = sa * p[0] + ca * p[1];
      return [x1, p[2] * ce + y1 * se, y1 * ce - p[2] * se];
    };
  }

  /* Desenha o Crazyflie em 3D.
   * o = { cx, cy, s (px por metro), ang:[φ,θ,ψ], helice:[4], motores:[4], cam:{az,el},
   *       destaque: 'motores'|'olhos'|'cerebro'|'corpo'|null, eixos: bool, empuxo: bool, eixoAtivo }
   */
  function desenhaDrone(ctx, o) {
    const pal = getPalette();
    const cam = camera(o.cam?.az ?? -0.6, o.cam?.el ?? 0.45);
    const R = rotacao(o.ang[0], o.ang[1], o.ang[2]);
    const proj = (v) => { const c = cam(aplica(R, v)); return [o.cx + o.s * c[0], o.cy - o.s * c[1], c[2]]; };
    const projMundo = (v) => { const c = cam(v); return [o.cx + o.s * c[0], o.cy - o.s * c[1], c[2]]; };
    const a = BRACO, rh = 0.023;
    const rotores = [[a, -a], [-a, -a], [-a, a], [a, a]]; // M1 FD, M2 TD, M3 TE, M4 FE
    const mot = o.motores ?? [1, 1, 1, 1];
    const lw = Math.max(1.2, o.s * 0.004);

    // eixos de rotação (atrás do drone)
    if (o.eixos) {
      const L = 0.085;
      const eixos = [
        { v: [L, 0, 0], cor: pal.verm, nome: 'Roll (φ)', id: 'roll' },
        { v: [0, L, 0], cor: pal.verde, nome: 'Pitch (θ)', id: 'pitch' },
        { v: [0, 0, L * 0.85], cor: pal.azul, nome: 'Yaw (ψ)', id: 'yaw' },
      ];
      ctx.save();
      ctx.font = `800 ${Math.min(18, Math.max(12, o.s * 0.028))}px -apple-system, sans-serif`;
      for (const e of eixos) {
        const p0 = proj(e.v.map((x) => -x * 0.9));
        const p1 = proj(e.v);
        const ativo = !o.eixoAtivo || o.eixoAtivo === e.id;
        ctx.globalAlpha = ativo ? 1 : 0.25;
        ctx.strokeStyle = e.cor; ctx.lineWidth = ativo ? lw * 1.6 : lw; ctx.setLineDash([lw * 3, lw * 2.5]);
        ctx.beginPath(); ctx.moveTo(p0[0], p0[1]); ctx.lineTo(p1[0], p1[1]); ctx.stroke();
        ctx.setLineDash([]);
        // seta curva em volta do eixo
        const u = e.v.map((x) => x / L);
        const perp1 = Math.abs(u[2]) > 0.5 ? [1, 0, 0] : [0, 0, 1];
        const perp2 = [u[1] * perp1[2] - u[2] * perp1[1], u[2] * perp1[0] - u[0] * perp1[2], u[0] * perp1[1] - u[1] * perp1[0]];
        const rr = 0.018, base = e.v.map((x) => x * 0.82);
        ctx.beginPath();
        let last = null, prev = null;
        for (let k = 0; k <= 24; k++) {
          const ang = (k / 24) * Math.PI * 1.5;
          const q = [0, 1, 2].map((i) => base[i] + rr * (Math.cos(ang) * perp1[i] + Math.sin(ang) * perp2[i]));
          const pp = proj(q);
          if (k === 0) ctx.moveTo(pp[0], pp[1]); else ctx.lineTo(pp[0], pp[1]);
          prev = last; last = pp;
        }
        ctx.lineWidth = ativo ? lw * 1.8 : lw; ctx.stroke();
        if (prev && last) {
          const dx = last[0] - prev[0], dy = last[1] - prev[1], d = Math.hypot(dx, dy) || 1;
          const hx = dx / d, hy = dy / d, hs = Math.max(7, o.s * 0.013);
          ctx.fillStyle = e.cor; ctx.beginPath();
          ctx.moveTo(last[0] + hx * hs, last[1] + hy * hs);
          ctx.lineTo(last[0] - hy * hs * 0.7, last[1] + hx * hs * 0.7);
          ctx.lineTo(last[0] + hy * hs * 0.7, last[1] - hx * hs * 0.7);
          ctx.closePath(); ctx.fill();
        }
        ctx.fillStyle = e.cor;
        ctx.fillText(e.nome, p1[0] + 8, p1[1] - 6);
      }
      ctx.globalAlpha = 1;
      ctx.restore();
    }

    // sombra no chão
    if (o.sombraY != null) {
      ctx.save();
      ctx.fillStyle = pal.sombra;
      ctx.beginPath(); ctx.ellipse(o.cx, o.sombraY, o.s * 0.06, o.s * 0.012, 0, 0, Math.PI * 2); ctx.fill();
      ctx.restore();
    }

    // peças ordenadas por profundidade (longe primeiro)
    const pecas = [];
    rotores.forEach((r, i) => {
      const c = proj([r[0], r[1], 0]);
      pecas.push({ z: c[2], tipo: 'rotor', i, r });
    });
    pecas.push({ z: proj([0, 0, 0])[2] + 0.0001, tipo: 'corpo' });
    pecas.sort((p, q) => q.z - p.z);

    const corDest = (parte) => (o.destaque === parte ? pal.ambar : null);

    for (const pc of pecas) {
      if (pc.tipo === 'corpo') {
        // placa central
        const cs = 0.016;
        const quad = [[cs * 1.4, -cs], [-cs * 1.4, -cs], [-cs * 1.4, cs], [cs * 1.4, cs]].map((q) => proj([q[0], q[1], 0.004]));
        ctx.fillStyle = corDest('corpo') ?? corDest('cerebro') ?? pal.placa;
        ctx.strokeStyle = pal.linha; ctx.lineWidth = lw;
        ctx.beginPath(); quad.forEach((q, k) => (k ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1]))); ctx.closePath();
        ctx.fill(); ctx.stroke();
        // deck Lighthouse (olhos) em cima
        const dk = 0.011;
        const deck = [[dk, -dk], [-dk, -dk], [-dk, dk], [dk, dk]].map((q) => proj([q[0], q[1], 0.012]));
        ctx.fillStyle = corDest('olhos') ?? (pal.dark ? '#475569' : '#1e293b');
        ctx.beginPath(); deck.forEach((q, k) => (k ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1]))); ctx.closePath(); ctx.fill();
        // sensores (4 pontinhos)
        ctx.fillStyle = pal.dark ? '#e2e8f0' : '#f8fafc';
        [[0.006, 0.006], [-0.006, 0.006], [-0.006, -0.006], [0.006, -0.006]].forEach((q) => {
          const pp = proj([q[0], q[1], 0.0125]);
          ctx.beginPath(); ctx.arc(pp[0], pp[1], Math.max(1.2, o.s * 0.0022), 0, Math.PI * 2); ctx.fill();
        });
        // marca da frente
        const f0 = proj([0.03, 0, 0.004]);
        ctx.fillStyle = pal.verm;
        ctx.beginPath(); ctx.arc(f0[0], f0[1], Math.max(2, o.s * 0.004), 0, Math.PI * 2); ctx.fill();
        continue;
      }
      // braço + motor + hélice
      const i = pc.i, r = pc.r;
      const c0 = proj([r[0] * 0.25, r[1] * 0.25, 0]);
      const c1 = proj([r[0], r[1], 0]);
      ctx.strokeStyle = pal.corpo; ctx.lineWidth = Math.max(2, o.s * 0.007); ctx.lineCap = 'round';
      ctx.beginPath(); ctx.moveTo(c0[0], c0[1]); ctx.lineTo(c1[0], c1[1]); ctx.stroke();
      // motor (cilindro)
      const m0 = proj([r[0], r[1], -0.008]), m1 = proj([r[0], r[1], 0.008]);
      ctx.strokeStyle = corDest('motores') ?? pal.linha; ctx.lineWidth = Math.max(3, o.s * 0.011);
      ctx.beginPath(); ctx.moveTo(m0[0], m0[1]); ctx.lineTo(m1[0], m1[1]); ctx.stroke();
      // disco da hélice
      const disco = [];
      for (let k = 0; k <= 28; k++) {
        const t = (k / 28) * Math.PI * 2;
        disco.push(proj([r[0] + rh * Math.cos(t), r[1] + rh * Math.sin(t), 0.01]));
      }
      const intensidade = Math.min(1, Math.max(0, mot[i]));
      ctx.fillStyle = o.destaque === 'motores' ? 'rgba(245,158,11,0.22)' : (pal.dark ? 'rgba(88,196,221,0.10)' : 'rgba(29,78,216,0.07)');
      ctx.strokeStyle = pal.grid; ctx.lineWidth = 1;
      ctx.beginPath(); disco.forEach((q, k) => (k ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1]))); ctx.closePath(); ctx.fill(); ctx.stroke();
      // pás girando
      const fase = (o.helice?.[i] ?? 0);
      ctx.strokeStyle = pal.dark ? 'rgba(241,245,249,0.75)' : 'rgba(15,23,42,0.6)';
      ctx.lineWidth = Math.max(1.5, o.s * 0.004);
      for (const off of [0, Math.PI]) {
        const t = fase + off;
        const b0 = proj([r[0], r[1], 0.01]);
        const b1 = proj([r[0] + rh * 0.95 * Math.cos(t), r[1] + rh * 0.95 * Math.sin(t), 0.01]);
        ctx.beginPath(); ctx.moveTo(b0[0], b0[1]); ctx.lineTo(b1[0], b1[1]); ctx.stroke();
      }
      // seta de empuxo
      if (o.empuxo) {
        const L = 0.045 * mot[i];
        const top = proj([r[0], r[1], 0.012 + L]);
        const bas = proj([r[0], r[1], 0.012]);
        const cor = mot[i] > 1.04 ? pal.verde : mot[i] < 0.96 ? pal.verm : pal.ambar;
        seta(ctx, bas[0], bas[1], top[0], top[1], cor, Math.max(2.5, o.s * 0.006));
      }
      if (o.rotulos) {
        const lab = proj([r[0] * 1.55, r[1] * 1.55, 0]);
        ctx.fillStyle = pal.vivo; ctx.font = `800 ${Math.min(17, Math.max(11, o.s * 0.022))}px -apple-system, sans-serif`;
        ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
        ctx.fillText(`M${i + 1}`, lab[0], lab[1]);
        ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
      }
    }
    return { proj, projMundo };
  }

  function seta(ctx, x0, y0, x1, y1, cor, lw = 3) {
    const dx = x1 - x0, dy = y1 - y0, d = Math.hypot(dx, dy);
    if (d < 2) return;
    const ux = dx / d, uy = dy / d, hs = Math.max(7, lw * 3);
    ctx.save();
    ctx.strokeStyle = cor; ctx.fillStyle = cor; ctx.lineWidth = lw; ctx.lineCap = 'round';
    ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1 - ux * hs * 0.8, y1 - uy * hs * 0.8); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(x1, y1);
    ctx.lineTo(x1 - ux * hs - uy * hs * 0.55, y1 - uy * hs + ux * hs * 0.55);
    ctx.lineTo(x1 - ux * hs + uy * hs * 0.55, y1 - uy * hs - ux * hs * 0.55);
    ctx.closePath(); ctx.fill();
    ctx.restore();
  }

  /* Sala vista de lado (plano x–z). box = {x,y,w,h}; xr = [xmin,xmax] em m; zmax em m.
   * drones = [{d: Drone, cor}], devolve mapeadores. */
  function desenhaSalaLado(ctx, box, xr, zmax, drones, opts = {}) {
    const pal = getPalette();
    const padB = 26, padT = 14;
    const sx = box.w / (xr[1] - xr[0]);
    const sz = (box.h - padB - padT) / zmax;
    const s = Math.min(sx, sz);
    const X = (x) => box.x + (x - xr[0]) * (box.w / (xr[1] - xr[0]));
    const Z = (z) => box.y + box.h - padB - z * s;
    ctx.save();
    // grade
    ctx.strokeStyle = pal.grid; ctx.lineWidth = 1;
    for (let gx = Math.ceil(xr[0] * 2) / 2; gx <= xr[1]; gx += 0.5) { ctx.beginPath(); ctx.moveTo(X(gx), Z(0)); ctx.lineTo(X(gx), Z(zmax)); ctx.stroke(); }
    for (let gz = 0.5; gz <= zmax; gz += 0.5) { ctx.beginPath(); ctx.moveTo(box.x, Z(gz)); ctx.lineTo(box.x + box.w, Z(gz)); ctx.stroke(); }
    ctx.fillStyle = pal.linha; ctx.font = '600 12px Menlo, monospace';
    for (let gz = 0.5; gz <= zmax; gz += 0.5) ctx.fillText(`${gz.toFixed(1)} m`, box.x + 4, Z(gz) - 4);
    // chão
    ctx.fillStyle = pal.chao; ctx.fillRect(box.x, Z(0), box.w, padB);
    ctx.strokeStyle = pal.linha; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(box.x, Z(0)); ctx.lineTo(box.x + box.w, Z(0)); ctx.stroke();
    for (const it of drones) {
      const d = it.d;
      // alvo
      if (opts.alvo !== false) {
        ctx.strokeStyle = pal.verm; ctx.lineWidth = 2; ctx.setLineDash([5, 4]);
        const rx = X(d.ref.p[0]), rz = Z(d.ref.p[2]);
        ctx.beginPath(); ctx.arc(rx, rz, 11, 0, Math.PI * 2); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(rx - 16, rz); ctx.lineTo(rx + 16, rz); ctx.moveTo(rx, rz - 16); ctx.lineTo(rx, rz + 16); ctx.stroke();
        ctx.setLineDash([]);
      }
      // trilha
      if (d.trilha.length > 1) {
        ctx.strokeStyle = it.cor ?? pal.azul; ctx.globalAlpha = 0.45; ctx.lineWidth = 2;
        ctx.beginPath(); d.trilha.forEach((q, k) => (k ? ctx.lineTo(X(q[0]), Z(q[2])) : ctx.moveTo(X(q[0]), Z(q[2])))); ctx.stroke();
        ctx.globalAlpha = 1;
      }
      // vento
      if (d.ventoT > 0) {
        for (let k = 0; k < 3; k++) {
          const yy = Z(d.p[2]) - 18 + k * 18;
          const dir = Math.sign(d.vento[0]) || 1;
          seta(ctx, X(d.p[0]) - dir * 120, yy, X(d.p[0]) - dir * 55, yy, pal.ciano, 3);
        }
      }
      desenhaDrone(ctx, {
        cx: X(d.p[0]), cy: Z(d.p[2]), s: opts.escalaDrone ?? Math.max(400, s * 0.5),
        ang: [0, d.ang[1], 0], helice: d.helice, motores: d.motores(),
        cam: { az: 0, el: 0.16 }, empuxo: opts.empuxo, sombraY: Z(0) + 4,
      });
    }
    ctx.restore();
    return { X, Z, s };
  }

  return {
    G, M, U1_MAX, ANG_MAX, D2R, DT_EXT, DT_INT, BRACO,
    ganhos, traj, amostra, Drone, mixer, getPalette, prepCanvas, desenhaDrone, desenhaSalaLado, seta, suave7, camera,
  };
})();
