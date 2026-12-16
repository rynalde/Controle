/* Motor físico e renderizador isométrico do Gêmeo Digital do Levitador Pneumático
 * Mesmos parâmetros físicos do projeto Rust (knowledge/levitator/twin) e dos PDFs LABSECI:
 *   - Tubo: 50 cm, Bola: Ø 7 cm (altura útil do topo da bola: 0..43 cm)
 *   - Ca = 1.17, rho = 1.225 kg/m³, A = 0.0025 m², m = 0.003 kg
 *   - Veq = sqrt(m*g/alpha) ≈ 4.051 m/s, beta = 2*g/Veq ≈ 4.842 s⁻¹
 *   - Controlador PID discreto (Tustin + anti-windup + derivada filtrada)
 */

window.LevitadorEngine = (() => {
  const G = 9.81;
  const TUBO_CM = 50.0;
  const BOLA_CM = 7.0;
  const ALTURA_MAX = TUBO_CM - BOLA_CM; // 43 cm
  const ALPHA = (1.17 * 1.225 * 0.0025) / 2.0;
  const MASSA = 0.003; // mg = 0.02943 N
  const VEQ = Math.sqrt((MASSA * G) / ALPHA); // ~4.051 m/s
  const BETA = (2 * G) / VEQ; // ~4.842
  const K_PWM = VEQ / 111.0; // ganho do ventilador calibrado na bancada

  function getPalette() {
    const dark = document.body.classList.contains('theme-dark');
    if (dark) {
      return {
        dark: true,
        pagina: '#0c1017',
        painel: '#161d2b',
        corpo: '#1c2434',
        tampo: '#253045',
        bola: '#2d3748',
        linha: '#94a3b8',
        detalhe: '#334155',
        vivo: '#f1f5f9',
        simulado: '#58c4dd',
        referencia: '#fc6255',
        erro: '#c084fc',
        ok: '#83c167',
        ambar: '#f59e0b',
        fluxo: '#38bdf8',
        acrilico: 'rgba(88, 196, 221, 0.07)',
        reflexo: 'rgba(241, 245, 249, 0.16)',
        grid: 'rgba(148, 163, 184, 0.18)',
        pillText: '#0b1220',
      };
    }
    return {
      dark: false,
      pagina: '#ffffff',
      painel: '#eef2f6',
      corpo: '#d8e0ea',
      tampo: '#eef2f7',
      bola: '#f8fafc',
      linha: '#2b3645',
      detalhe: '#adb8c6',
      vivo: '#0b1220',
      simulado: '#1d4ed8',
      referencia: '#be123c',
      erro: '#7c3aed',
      ok: '#15803d',
      ambar: '#c2410c',
      fluxo: '#0284c7',
      acrilico: 'rgba(37, 99, 235, 0.06)',
      reflexo: 'rgba(255, 255, 255, 0.78)',
      grid: 'rgba(100, 116, 139, 0.22)',
      pillText: '#ffffff',
    };
  }

  class GemeoSim {
    constructor(opts = {}) {
      this.tau = opts.tau ?? 0.45;
      this.kp = opts.kp ?? 4.46;
      this.ki = opts.ki ?? 3.46;
      this.kd = opts.kd ?? 1.43;
      this.ts = 0.02;
      this.ruido = opts.ruido ?? 0.08;
      this.ref = opts.ref ?? 20.0;
      this.openLoop = opts.openLoop ?? false;
      this.openLoopPwm = opts.openLoopPwm ?? 111.0;
      this.reset(opts.z0 ?? 0.0);
    }

    reset(z0Cm = 0.0) {
      this.z = z0Cm / 100.0; // metros (0 .. 0.43)
      this.vz = 0.0;         // m/s
      this.vAr = z0Cm > 0.1 ? VEQ : 0.0;
      this.pwm = z0Cm > 0.1 ? 111 : 0;
      this.t = 0.0;
      this.medida = z0Cm;
      this.erroAnt = 0.0;
      this.iTerm = z0Cm > 0.1 ? (111 / Math.max(this.ki, 0.001)) : 0.0;
      this.uAnt = this.pwm;
      this.uSatAnt = this.pwm;
      this.hAnt = z0Cm;
      this.dFilt = 0.0;
      this.uP = 0.0;
      this.uI = 0.0;
      this.uD = 0.0;
      this.disturbio = 0.0; // força/vento extra temporário
      this.faseAr = 0.0;
      this.faseHelice = 0.0;
      this.hist = [];
      this.seed = 0x9e3779b9;
    }

    gauss() {
      let s = this.seed | 0;
      const next = () => {
        s = (s + 0x6d2b79f5) | 0;
        let t = Math.imul(s ^ (s >>> 15), 1 | s);
        t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
        return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
      };
      const a = Math.max(next(), 1e-9);
      const b = next();
      this.seed = s;
      return Math.sqrt(-2 * Math.log(a)) * Math.cos(2 * Math.PI * b);
    }

    perturbar(dvAr = 1.6) {
      this.disturbio += dvAr;
    }

    step(dtFrame) {
      const steps = Math.max(1, Math.min(4, Math.round(dtFrame / this.ts)));
      for (let s = 0; s < steps; s++) {
        this._stepOne();
      }
      this.faseAr += dtFrame * (this.pwm / 255) * 32.0;
      this.faseHelice += dtFrame * this.pwm * 0.14;
    }

    _stepOne() {
      const hCm = this.z * 100.0;
      this.medida = Math.max(0, Math.min(ALTURA_MAX, hCm + this.ruido * this.gauss()));

      if (this.openLoop) {
        this.pwm = Math.max(0, Math.min(255, this.openLoopPwm));
        this.uP = this.pwm; this.uI = 0; this.uD = 0;
      } else {
        const { kp, ki, kd, ts } = this;
        const erro = this.ref - this.medida;
        const ti = ki > 1e-4 ? kp / ki : 1e6;
        const td = kp > 1e-4 ? kd / kp : 0.0;
        const tt = td > 1e-4 ? Math.sqrt(ti * td) : ti / 2.0;
        if (ki > 1e-4) {
          this.iTerm += (ts / 2) * (erro + this.erroAnt) + tt * (this.uSatAnt - this.uAnt);
        } else {
          this.iTerm = 0;
        }
        const dRaw = (this.medida - this.hAnt) / ts;
        const tf = td > 1e-4 ? td / 10.0 : 0.05;
        this.dFilt += (ts / (tf + ts)) * (dRaw - this.dFilt);

        this.uP = kp * erro;
        this.uI = ki * this.iTerm;
        this.uD = -kd * this.dFilt;
        const u = this.uP + this.uI + this.uD;
        const uSat = Math.max(0, Math.min(255, u));
        this.uAnt = u;
        this.uSatAnt = uSat;
        this.erroAnt = erro;
        this.hAnt = this.medida;
        this.pwm = uSat;
      }

      // Integração física em sub-passos de 2 ms
      const sub = 10;
      const dt = this.ts / sub;
      for (let i = 0; i < sub; i++) {
        this.vAr += (dt / this.tau) * (K_PWM * this.pwm - this.vAr);
        this.disturbio *= Math.exp(-dt * 2.2);
        const rel = this.vAr + this.disturbio - this.vz;
        const far = ALPHA * rel * Math.abs(rel);
        const az = far / MASSA - G;
        this.vz += az * dt;
        this.z += this.vz * dt;
        if (this.z < 0) {
          this.z = 0;
          if (this.vz < 0) this.vz = -0.15 * this.vz;
        } else if (this.z > ALTURA_MAX / 100.0) {
          this.z = ALTURA_MAX / 100.0;
          if (this.vz > 0) this.vz = -0.15 * this.vz;
        }
      }
      this.t += this.ts;
      this.hist.push({
        t: this.t,
        r: this.ref,
        h: this.z * 100.0,
        v: this.vz * 100.0,
        vAr: this.vAr,
        pwm: this.pwm,
        uP: this.uP,
        uI: this.uI,
        uD: this.uD,
      });
      while (this.hist.length > 0 && this.hist[0].t < this.t - 18.0) {
        this.hist.shift();
      }
    }
  }

  // Configura canvas com DPI retina nítido
  function prepCanvas(canvas) {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = canvas.getBoundingClientRect();
    const w = Math.max(10, Math.round(rect.width));
    const h = Math.max(10, Math.round(rect.height));
    if (canvas.width !== w * dpr || canvas.height !== h * dpr) {
      canvas.width = w * dpr;
      canvas.height = h * dpr;
    }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, w, h };
  }

  // Desenho isométrico do levitador (fiel ao app Rust, com régua 0–43 cm à direita alinhada ao topo da bola)
  function drawLevitador(ctx, box, state, opts = {}) {
    const pal = getPalette();
    const CHAPA_H = 1.5;
    const CAIXA_H = 8.0;
    const BASE_H = CHAPA_H + CAIXA_H;
    const CX = 9.0, CY = 9.0;
    const R_TUBO = 4.2;
    const zTopo = BASE_H + TUBO_CM;
    const rb = BOLA_CM / 2.0;
    const C30 = 0.8660254, S30 = 0.5;
    const A_DIR = -Math.PI / 4;
    const A_ESQ = (3 * Math.PI) / 4;

    const showRuler = opts.ruler !== false;
    const showRef = opts.showRef !== false;
    const showForces = opts.showForces === true;
    const highlight = opts.highlight || null; // 'sensor' | 'brain' | 'fan' | 'ball'

    const bruto = (x, y, z) => [(x - y) * C30, (x + y) * S30 - z];
    let mnX = 1e9, mnY = 1e9, mxX = -1e9, mxY = -1e9;
    for (const x of [0, 18]) for (const y of [0, 18]) for (const z of [0, zTopo + 4]) {
      const [u, v] = bruto(x, y, z);
      mnX = Math.min(mnX, u); mnY = Math.min(mnY, v);
      mxX = Math.max(mxX, u); mxY = Math.max(mxY, v);
    }
    const padL = showRef ? 76 : 24;
    const padR = showRuler ? 115 : 24;
    const padT = 22, padB = 18;
    const availW = Math.max(40, box.w - padL - padR);
    const availH = Math.max(40, box.h - padT - padB);
    const s = Math.min(availW / (mxX - mnX), availH / (mxY - mnY));
    const ox = box.x + padL + availW / 2 - ((mnX + mxX) / 2) * s;
    const oy = box.y + padT + availH / 2 - ((mnY + mxY) / 2) * s;
    const p = (x, y, z) => {
      const [u, v] = bruto(x, y, z);
      return [u * s + ox, v * s + oy];
    };

    const poly = (pts, fill, stroke, lw = 1.3) => {
      ctx.beginPath();
      pts.forEach(([x, y], i) => (i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y)));
      ctx.closePath();
      if (fill) { ctx.fillStyle = fill; ctx.fill(); }
      if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = lw; ctx.stroke(); }
    };
    const line = (pts, stroke, lw = 1.3, dash = []) => {
      if (pts.length < 2) return;
      ctx.save();
      ctx.beginPath();
      ctx.setLineDash(dash);
      pts.forEach(([x, y], i) => (i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y)));
      ctx.strokeStyle = stroke;
      ctx.lineWidth = lw;
      ctx.stroke();
      ctx.restore();
    };
    const arcoZ = (cx, cy, z, r, a0, a1, n = 28) => {
      const out = [];
      for (let i = 0; i <= n; i++) {
        const a = a0 + ((a1 - a0) * i) / n;
        out.push(p(cx + r * Math.cos(a), cy + r * Math.sin(a), z));
      }
      return out;
    };
    const anelZ = (cx, cy, z, r) => arcoZ(cx, cy, z, r, 0, Math.PI * 2, 36);
    const caixa = (x, y, z, cw, cd, ch, hi = false) => {
      const x1 = x + cw, y1 = y + cd, z1 = z + ch;
      const st = hi ? pal.ambar : pal.linha;
      const lw = hi ? 2.4 : 1.25;
      poly([p(x1, y, z1), p(x1, y1, z1), p(x1, y1, z), p(x1, y, z)], pal.corpo, st, lw);
      poly([p(x, y1, z1), p(x1, y1, z1), p(x1, y1, z), p(x, y1, z)], pal.corpo, st, lw);
      poly([p(x, y, z1), p(x1, y, z1), p(x1, y1, z1), p(x, y1, z1)], pal.tampo, st, lw);
    };
    const cilindro = (cx, cy, z0, r, h, hi = false) => {
      const st = hi ? pal.simulado : pal.linha;
      const lw = hi ? 2.4 : 1.25;
      const lado = [...arcoZ(cx, cy, z0, r, A_DIR, A_ESQ), ...arcoZ(cx, cy, z0 + h, r, A_ESQ, A_DIR)];
      poly(lado, pal.corpo, st, lw);
      poly(anelZ(cx, cy, z0 + h, r), pal.tampo, st, lw);
    };
    const pill = (txt, xAnc, yc, w, h, bg, fg, alignRight) => {
      const bx = alignRight ? xAnc - w : xAnc;
      const by = yc - h / 2;
      ctx.save();
      ctx.fillStyle = bg;
      ctx.beginPath();
      ctx.roundRect(bx, by, w, h, 6);
      ctx.fill();
      ctx.fillStyle = fg;
      ctx.font = '700 13px Menlo, "SF Mono", monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(txt, bx + w / 2, yc + 0.5);
      ctx.restore();
    };

    const acesa = Math.max(0, Math.min(1, (state.pwm || 0) / 255));
    const hVal = Math.max(0, Math.min(ALTURA_MAX, state.h ?? 20));
    const rVal = Math.max(0, Math.min(ALTURA_MAX, state.r ?? 20));
    const naFaixa = Math.abs(rVal - hVal) <= 1.0;

    // Chapa de base e caixa do ventilador
    caixa(0, 0, 0, 18, 18, CHAPA_H, false);
    caixa(2, 2, CHAPA_H, 14, 14, CAIXA_H, highlight === 'fan' || highlight === 'brain');
    for (let i = 0; i < 5; i++) {
      const z = CHAPA_H + 1.6 + i * 1.2;
      line([p(4, 16, z), p(14, 16, z)], pal.detalhe, 1.1);
      line([p(16, 4, z), p(16, 14, z)], pal.detalhe, 1.1);
    }

    // Hélice no bocal
    poly(anelZ(CX, CY, BASE_H, R_TUBO), pal.pagina, pal.linha, 1.3);
    for (let k = 0; k < 7; k++) {
      const a = (state.faseHelice || 0) + (k * Math.PI * 2) / 7;
      const pa = [
        p(CX + 1.0 * Math.cos(a), CY + 1.0 * Math.sin(a), BASE_H),
        p(CX + 3.8 * Math.cos(a + 0.25), CY + 3.8 * Math.sin(a + 0.25), BASE_H),
        p(CX + 3.8 * Math.cos(a + 0.6), CY + 3.8 * Math.sin(a + 0.6), BASE_H),
      ];
      ctx.save();
      ctx.globalAlpha = 0.25 + 0.7 * acesa;
      poly(pa, pal.ambar, pal.ambar, 1.2);
      ctx.restore();
    }
    poly(anelZ(CX, CY, BASE_H, 1.0), pal.tampo, pal.linha, 1.2);

    // Tubo: aros traseiros
    line(arcoZ(CX, CY, BASE_H, R_TUBO, A_ESQ, A_DIR + Math.PI * 2), pal.detalhe, 1.1);
    line(arcoZ(CX, CY, zTopo, R_TUBO, A_ESQ, A_DIR + Math.PI * 2), pal.detalhe, 1.1);

    // Fluxo de ar
    const fios = [[-2.2, -1.0, 0.0], [1.8, -2.0, 0.37], [-1.0, 2.4, 0.71], [2.5, 1.5, 0.13], [0.0, 0.0, 0.55], [-2.8, 1.2, 0.9]];
    ctx.save();
    ctx.globalAlpha = 0.22 + 0.62 * acesa;
    for (const [dx, dy, f] of fios) {
      for (let n = 0; n < 3; n++) {
        const raw = ((f + n / 3) * TUBO_CM + (state.faseAr || 0)) % (TUBO_CM - 4);
        const z = BASE_H + (raw < 0 ? raw + (TUBO_CM - 4) : raw);
        line([p(CX + dx, CY + dy, z), p(CX + dx, CY + dy, z + 1.7)], pal.fluxo, 1.6);
      }
    }
    ctx.restore();

    // Referência: metade traseira (no topo da bola!)
    const zr = BASE_H + rVal + BOLA_CM;
    if (showRef) {
      ctx.save();
      ctx.globalAlpha = 0.6;
      line(arcoZ(CX, CY, zr, R_TUBO + 0.4, A_ESQ, A_DIR + Math.PI * 2), pal.referencia, 1.8, [5, 4]);
      ctx.restore();
    }

    // Bola de isopor
    const zBolaCentro = BASE_H + hVal + rb;
    const [pcx, pcy] = p(CX, CY, zBolaCentro);
    const corBola = highlight === 'ball' ? pal.purple : (showRef ? (naFaixa ? pal.ok : pal.simulado) : pal.simulado);
    ctx.save();
    ctx.beginPath();
    ctx.arc(pcx, pcy, rb * s, 0, Math.PI * 2);
    ctx.fillStyle = pal.bola;
    ctx.fill();
    ctx.strokeStyle = corBola;
    ctx.lineWidth = highlight === 'ball' ? 3.2 : (naFaixa ? 2.6 : 2.1);
    ctx.stroke();
    ctx.restore();
    line(arcoZ(CX, CY, zBolaCentro, rb * 0.99, A_DIR, A_ESQ), pal.detalhe, 1.1);

    // Pulso ultrassônico do sensor até o topo da bola
    const fase = ((state.t || 0) * 6.0) % 1;
    ctx.save();
    ctx.globalAlpha = highlight === 'sensor' ? 0.95 : (0.35 + 0.5 * (1 - fase));
    line([p(CX, CY, zTopo), p(CX, CY, BASE_H + hVal + BOLA_CM)], pal.simulado, highlight === 'sensor' ? 2.6 : 1.6, [5, 4]);
    ctx.restore();

    // Tubo frontal (acrílico) + silhuetas + marcas 5..40 cm alinhadas ao topo da bola
    const frente = [...arcoZ(CX, CY, BASE_H, R_TUBO, A_DIR, A_ESQ), ...arcoZ(CX, CY, zTopo, R_TUBO, A_ESQ, A_DIR)];
    poly(frente, pal.acrilico, null);
    const em = (a, z) => p(CX + R_TUBO * Math.cos(a), CY + R_TUBO * Math.sin(a), z);
    line([em(A_ESQ, BASE_H), em(A_ESQ, zTopo)], pal.linha, 1.3);
    line([em(A_DIR, BASE_H), em(A_DIR, zTopo)], pal.linha, 1.3);
    line([em(2.0, BASE_H + 2), em(2.0, zTopo - 2)], pal.reflexo, 2.0);
    line(arcoZ(CX, CY, BASE_H, R_TUBO, A_DIR, A_ESQ), pal.linha, 1.3);
    poly(anelZ(CX, CY, zTopo, R_TUBO), null, pal.linha, 1.3);

    for (let cm = 5; cm <= ALTURA_MAX; cm += 5) {
      const z = BASE_H + BOLA_CM + cm;
      const larg = cm % 10 === 0 ? 0.45 : 0.22;
      line(arcoZ(CX, CY, z, R_TUBO, 0.25 - larg, 0.25 + larg, 8), pal.linha, cm % 10 === 0 ? 1.5 : 1.0);
    }

    // Referência frontal + pílula à esquerda
    if (showRef) {
      line(arcoZ(CX, CY, zr, R_TUBO + 0.4, A_DIR, A_ESQ), pal.referencia, 2.8);
      const [mx, my] = p(CX + (R_TUBO + 0.4) * Math.cos(A_ESQ), CY + (R_TUBO + 0.4) * Math.sin(A_ESQ), zr);
      poly([[mx, my], [mx - 10, my - 5], [mx - 10, my + 5]], pal.referencia, null);
      pill(`ref ${rVal.toFixed(1)}`, mx - 12, my, 76, 23, pal.referencia, '#ffffff', true);
    }

    // Tampa + Sensor HC-SR04
    const tampaH = 1.4;
    cilindro(CX, CY, zTopo, R_TUBO + 0.5, tampaH, highlight === 'sensor');
    const zp = zTopo + tampaH;
    caixa(CX - 2.25, CY - 1.0, zp, 4.5, 2.0, 0.2, highlight === 'sensor');
    for (const dx of [-1.3, 1.3]) {
      poly(anelZ(CX + dx, CY + 0.1, zp + 0.2, 0.8), pal.corpo, highlight === 'sensor' ? pal.simulado : pal.linha, 1.3);
    }

    // Fios laterais (2 fios limpos)
    const aFio = A_DIR + 0.35;
    const rF = R_TUBO + 0.7;
    for (let i = 0; i < 2; i++) {
      const a = aFio + (i - 0.5) * 0.12;
      line(
        [
          p(CX + rF * Math.cos(a), CY + rF * Math.sin(a), zTopo + tampaH),
          p(CX + rF * Math.cos(a), CY + rF * Math.sin(a), BASE_H + 0.8),
        ],
        i === 1 ? pal.ambar : pal.linha,
        1.5
      );
    }

    // Vetores de força (para o Slide 3 — Física!)
    if (showForces) {
      const fAr = state.fArNorm ?? 1.0; // 1.0 = igual à gravidade mg
      const fG = 1.0;
      const lenBase = Math.max(36, 5.2 * s);
      const drawArrow = (x, y0, y1, color, label, side) => {
        ctx.save();
        ctx.strokeStyle = color;
        ctx.fillStyle = color;
        ctx.lineWidth = 4;
        ctx.beginPath();
        ctx.moveTo(x, y0);
        ctx.lineTo(x, y1);
        ctx.stroke();
        const dir = y1 < y0 ? -1 : 1;
        ctx.beginPath();
        ctx.moveTo(x, y1 + dir * 2);
        ctx.lineTo(x - 7, y1 - dir * 11);
        ctx.lineTo(x + 7, y1 - dir * 11);
        ctx.closePath();
        ctx.fill();
        ctx.font = '800 15px -apple-system, sans-serif';
        ctx.textAlign = side === 'left' ? 'right' : 'left';
        ctx.textBaseline = 'middle';
        ctx.fillText(label, x + (side === 'left' ? -12 : 12), (y0 + y1) / 2);
        ctx.restore();
      };
      const lenAr = Math.min(lenBase * 2.1, Math.max(12, lenBase * fAr));
      drawArrow(pcx, pcy - rb * s - 4, pcy - rb * s - 4 - lenAr, pal.fluxo, `F_ar`, 'left');
      drawArrow(pcx, pcy + rb * s + 4, pcy + rb * s + 4 + lenBase * fG, pal.referencia, `F_g = mg`, 'left');
    }

    // Régua vertical graduada (0–43 cm) à DIREITA do tubo, alinhada ao TOPO da bola
    if (showRuler) {
      const xDirTubo = em(A_DIR, BASE_H)[0];
      const xReg = xDirTubo + 26;
      const regW = 13;
      const yCm = (cm) => p(CX, CY, BASE_H + BOLA_CM + cm)[1];
      const y0 = yCm(0);
      const ymax = yCm(ALTURA_MAX);
      const yH = yCm(hVal);
      const yR = yCm(rVal);

      // Corpo
      ctx.save();
      ctx.fillStyle = pal.painel;
      ctx.strokeStyle = pal.detalhe;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.roundRect(xReg, ymax - 2, regW, y0 - ymax + 4, 3);
      ctx.fill();
      ctx.stroke();
      ctx.restore();

      // Faixa verde ±1 cm em torno da referência
      if (showRef) {
        const ySup = yCm(Math.min(ALTURA_MAX, rVal + 1));
        const yInf = yCm(Math.max(0, rVal - 1));
        ctx.save();
        ctx.fillStyle = pal.ok;
        ctx.globalAlpha = 0.25;
        ctx.fillRect(xReg + 1, ySup, regW - 2, Math.max(2, yInf - ySup));
        ctx.globalAlpha = 0.9;
        line([[xReg + regW - 1.5, ySup], [xReg + regW - 1.5, yInf]], pal.ok, 2.5);
        ctx.restore();
      }

      // Eixo principal
      line([[xReg, ymax], [xReg, y0]], pal.linha, 1.8);

      // "cm" no topo
      ctx.save();
      ctx.fillStyle = pal.linha;
      ctx.font = '700 12px Menlo, monospace';
      ctx.textAlign = 'left';
      ctx.textBaseline = 'bottom';
      ctx.fillText('cm', xReg + 1, ymax - 6);

      // Ticks 0..43
      for (let cm = 0; cm <= ALTURA_MAX; cm++) {
        const y = yCm(cm);
        const major = cm % 10 === 0 || cm === ALTURA_MAX;
        const mid = cm % 5 === 0;
        const comp = major ? 12 : mid ? 8 : 4;
        line([[xReg, y], [xReg + comp, y]], major ? pal.vivo : mid ? pal.linha : pal.detalhe, major ? 1.7 : 1.0);

        if (Math.abs(y - yH) >= 16) {
          if (cm % 10 === 0) {
            ctx.fillStyle = pal.vivo;
            ctx.font = '700 12.5px Menlo, monospace';
            ctx.textBaseline = 'middle';
            ctx.fillText(String(cm), xReg + regW + 6, y);
          } else if (cm === ALTURA_MAX && Math.abs(yCm(40) - y) >= 15) {
            ctx.fillStyle = pal.linha;
            ctx.font = '700 11.5px Menlo, monospace';
            ctx.textBaseline = 'middle';
            ctx.fillText(String(cm), xReg + regW + 6, y);
          }
        }
      }
      ctx.restore();

      // Marcador carmim da referência na régua
      if (showRef) {
        poly([[xReg, yR], [xReg - 8, yR - 4.5], [xReg - 8, yR + 4.5]], pal.referencia, null);
      }

      // Guia + pílula da altura atual (topo da bola)
      line([[xDirTubo, yH], [xReg, yH]], corBola, 1.5, [4, 3]);
      poly([[xReg, yH], [xReg + 8, yH - 4.5], [xReg + 8, yH + 4.5]], corBola, null);
      pill(`${hVal.toFixed(1)} cm`, xReg + regW + 4, yH, 70, 23, corBola, '#ffffff', false);
    }
  }

  return {
    G, TUBO_CM, BOLA_CM, ALTURA_MAX, ALPHA, MASSA, VEQ, BETA, K_PWM,
    getPalette, GemeoSim, prepCanvas, drawLevitador,
  };
})();
