/* Aula animada da seção 08 do Caderno de Formação: polos e estabilidade. */

const AREIA = '#D4A574', AZUL = '#58C4DD', VERDE = '#83C167', LARANJA = '#FF862F', VERMELHO = '#FC6255', AMARELO = '#FFFF00', CINZA = '#888888';

/** Fórmula que espera o KaTeX terminar de desenhar (no manim-web isso é assíncrono). */
async function tex(M, latex, o = {}) {
  const m = new M.MathTex({ latex, fontSize: 44, ...o });
  await m.waitForRender();
  const err = m.getRenderError();
  if (err) console.warn('[aula] fórmula', latex, err);
  return m;
}
const txt = (M, text, o = {}) => new M.Text({ fontFamily: 'Inter, sans-serif', text, fontSize: 28, ...o });
const fadeAll = (M, list) => list.filter(Boolean).map((o) => new M.FadeOut(o));

export default {
  id: 'formation-08',
  title: 'Polos e estabilidade',
  steps: [
    {
      caption: 'Comece com um único erro, como o de um drone indo para o alvo: \\(\\dot e = -k\\,e\\). A solução é uma exponencial, e o número no expoente, \\(s = -k\\), é o polo. Ele sozinho diz o futuro do erro.',
      async run(s, ctx, M) {
        const t = txt(M, 'Polos e estabilidade', { fontSize: 60, color: AREIA }).shift([0, 2.4, 0]);
        await s.play(new M.Write(t));
        const ode = await tex(M, ['\\dot e', '=', '-k', '\\, e'], { fontSize: 60 });
        ode.shift([-3.2, 0.3, 0]);
        const arrow = new M.Arrow({ start: [-0.9, 0.3, 0], end: [0.4, 0.3, 0], color: CINZA });
        const sol = await tex(M, 'e(t) = e(0)\\,e^{-k\\,t}', { fontSize: 60 });
        sol.shift([3.3, 0.3, 0]);
        await s.play(new M.Write(ode));
        await s.play(new M.GrowArrow(arrow), new M.Write(sol));
        const lab = (await tex(M, 's = -k \\;\\text{ é o polo}', { fontSize: 44, color: AMARELO })).shift([2.8, -1.4, 0]);
        const tip = [sol.getRight()[0] - 0.5, sol.getTop()[1] - 0.42, 0];
        const seta = new M.Arrow({ start: [lab.getCenter()[0] + 0.4, lab.getTop()[1] + 0.05, 0], end: tip, color: AMARELO });
        await s.play(new M.FadeIn(lab, { shift: [0, 0.3, 0] }), new M.GrowArrow(seta));
        ctx.intro = [t, ode, arrow, sol, lab, seta];
        await s.wait(1.2);
      },
    },
    {
      caption: 'Veja quatro polos diferentes, todos partindo de um erro de 100%. Com polo negativo o erro some; com polo zero ele fica parado; com polo positivo ele cresce sem parar.',
      async run(s, ctx, M) {
        await s.play(...fadeAll(M, ctx.intro));
        const ax = new M.Axes({ xRange: [0, 3, 1], yRange: [0, 2, 0.5], xLength: 9, yLength: 4.6, tips: false });
        ax.shift([-1, -0.2, 0]);
        const xl = (await tex(M, 't', { fontSize: 36 })).moveTo(ax.c2p(3.12, -0.2));
        const yl = (await tex(M, 'e(t)', { fontSize: 36 })).moveTo(ax.c2p(0, 2.2));
        await s.play(new M.Create(ax), new M.FadeIn(xl), new M.FadeIn(yl));
        const polos = [[-2, VERDE], [-1, AZUL], [0, CINZA], [1, VERMELHO]];
        ctx.curvas = [];
        for (const [p, c] of polos) {
          const tmax = p > 0 ? Math.log(2) / p : 3;
          const g = ax.plot((t) => Math.exp(p * t), { color: c, strokeWidth: 5, xRange: [0, tmax] });
          const end = p > 0 ? ax.c2p(tmax, 2) : ax.c2p(3, Math.exp(p * 3));
          const l = (await tex(M, `s = ${p > 0 ? '+' : ''}${p}`, { fontSize: 34, color: c })).moveTo([end[0] + 1.1, end[1] + (p === -2 ? -0.05 : p === -1 ? 0.55 : p === 0 ? 0.25 : 0), 0]);
          await s.play(new M.Create(g, { duration: 1.4 }), new M.FadeIn(l));
          ctx.curvas.push(g, l);
        }
        ctx.ax = ax; ctx.axl = [xl, yl];
        await s.wait(1);
      },
    },
    {
      caption: 'Na reta dos números, quanto mais à esquerda o polo, mais rápido o erro morre. A constante de tempo é \\(T_c = 1/|s|\\): com \\(s = -2\\), meio segundo; com \\(s = -1\\), um segundo. Depois de \\(3T_c\\) sobram só 5%.',
      async run(s, ctx, M) {
        await s.play(...fadeAll(M, [ctx.ax, ...ctx.axl, ...ctx.curvas]));
        const nl = new M.NumberLine({ xRange: [-3, 2, 1], length: 10, includeTicks: true });
        nl.shift([0, 1.2, 0]);
        const labs = [];
        for (let n = -3; n <= 2; n++) labs.push((await tex(M, String(n), { fontSize: 30 })).moveTo([nl.numberToPoint(n)[0], 0.75, 0]));
        await s.play(new M.Create(nl), ...labs.map((l) => new M.FadeIn(l)));
        const zona = new M.Rectangle({ width: 6, height: 0.9, color: VERDE, fillOpacity: 0.15, strokeWidth: 0 }).moveTo([nl.numberToPoint(-1.5)[0], 1.2, 0]);
        const zt = txt(M, 'estável (polo negativo)', { fontSize: 26, color: VERDE }).moveTo([nl.numberToPoint(-1.5)[0], 2.1, 0]);
        const it = txt(M, 'instável', { fontSize: 26, color: VERMELHO }).moveTo([nl.numberToPoint(1)[0], 2.1, 0]);
        await s.play(new M.FadeIn(zona), new M.FadeIn(zt), new M.FadeIn(it));
        const d2 = new M.Dot({ point: nl.numberToPoint(-2), color: VERDE, radius: 0.12 });
        const d1 = new M.Dot({ point: nl.numberToPoint(-1), color: AZUL, radius: 0.12 });
        await s.play(new M.GrowFromCenter(d2), new M.GrowFromCenter(d1));
        const tc = await tex(M, 'T_c = \\dfrac{1}{|s|}', { fontSize: 52 });
        tc.shift([-3.5, -1.3, 0]);
        const tab = await tex(M, '\\begin{array}{c|c} s & T_c \\\\ \\hline -2 & 0{,}5\\ \\text{s} \\\\ -1 & 1\\ \\text{s} \\end{array}', { fontSize: 44 });
        tab.shift([2.5, -1.4, 0]);
        await s.play(new M.Write(tc));
        await s.play(new M.FadeIn(tab));
        ctx.nl = [nl, ...labs, zona, zt, it, d2, d1, tc, tab];
        await s.wait(1.2);
      },
    },
    {
      caption: 'Um polo pode ser complexo, como os \\(-1 \\pm 2j\\) do massa-mola. A parte real decide se o movimento morre ou cresce. A parte imaginária só decide se ele oscila, e com que rapidez.',
      async run(s, ctx, M) {
        await s.play(...fadeAll(M, ctx.nl));
        const plane = new M.Axes({ xRange: [-3, 1, 1], yRange: [-3, 3, 1], xLength: 4.5, yLength: 5.4, tips: false });
        plane.shift([-4, -0.3, 0]);
        const re = (await tex(M, '\\text{Re}', { fontSize: 30 })).moveTo(plane.c2p(1.3, 0));
        const im = (await tex(M, '\\text{Im}', { fontSize: 30 })).moveTo(plane.c2p(0, 3.3));
        await s.play(new M.Create(plane), new M.FadeIn(re), new M.FadeIn(im));
        const p1 = new M.Dot({ point: plane.c2p(-1, 2), color: AMARELO, radius: 0.12 });
        const p2 = new M.Dot({ point: plane.c2p(-1, -2), color: AMARELO, radius: 0.12 });
        const pl = (await tex(M, '-1 \\pm 2j', { fontSize: 36, color: AMARELO })).moveTo(plane.c2p(-2.1, 2.5));
        await s.play(new M.GrowFromCenter(p1), new M.GrowFromCenter(p2), new M.FadeIn(pl));
        const ax = new M.Axes({ xRange: [0, 5, 1], yRange: [-1, 1, 0.5], xLength: 6.4, yLength: 4, tips: false });
        ax.shift([2.6, -0.3, 0]);
        const env1 = ax.plot((t) => Math.exp(-t), { color: CINZA, strokeWidth: 2 });
        const env2 = ax.plot((t) => -Math.exp(-t), { color: CINZA, strokeWidth: 2 });
        const g = ax.plot((t) => Math.exp(-t) * Math.cos(2 * t), { color: AREIA, strokeWidth: 5 });
        const l1 = txt(M, 'parte real −1: o envelope encolhe', { fontSize: 22, color: '#BBBBBB' }).moveTo([2.6, 2.3, 0]);
        const l2 = txt(M, 'parte imaginária 2: oscila', { fontSize: 22, color: AREIA }).moveTo([2.6, -2.8, 0]);
        await s.play(new M.Create(ax));
        await s.play(new M.Create(env1), new M.Create(env2), new M.FadeIn(l1));
        await s.play(new M.Create(g, { duration: 2.5 }), new M.FadeIn(l2));
        ctx.cx = [plane, re, im, p1, p2, pl, ax, env1, env2, g, l1, l2];
        await s.wait(1.2);
      },
    },
    {
      caption: 'Com três drones, o erro vira um vetor e \\(A\\) vira uma matriz 3 por 3, com três polos. Cada polo é o ritmo de um modo do erro. A regra: todos os polos com parte real negativa. Basta um polo ruim para o erro inteiro crescer.',
      async run(s, ctx, M) {
        await s.play(...fadeAll(M, ctx.cx));
        const eq = await tex(M, '\\dot{\\mathbf e} = A\\,\\mathbf e, \\qquad \\mathbf e = \\begin{bmatrix} e_1 \\\\ e_2 \\\\ e_3 \\end{bmatrix}', { fontSize: 54 });
        eq.shift([0, 1.4, 0]);
        await s.play(new M.Write(eq));
        const pol = await tex(M, ['s_1', ',\\;', 's_2', ',\\;', 's_3'], { fontSize: 56 });
        pol.shift([0, -0.6, 0]);
        await s.play(new M.FadeIn(pol, { shift: [0, 0.4, 0] }));
        const ok = txt(M, 'todos com parte real negativa  →  estável', { fontSize: 30, color: VERDE }).shift([0, -1.9, 0]);
        await s.play(new M.FadeIn(ok));
        await s.play(new M.Indicate(pol.getPart(4), { color: VERMELHO }));
        const bad = txt(M, 'um só positivo  →  instável', { fontSize: 30, color: VERMELHO }).shift([0, -2.7, 0]);
        await s.play(new M.FadeIn(bad));
        ctx.modos = [eq, pol, ok, bad];
        await s.wait(1);
      },
    },
    {
      caption: 'No líder-seguidor a matriz é triangular. O determinante de uma triangular é o produto da diagonal, então os polos são os próprios números da diagonal: \\(-k\\), três vezes. Polos reais: a formação converge sem balançar.',
      async run(s, ctx, M) {
        await s.play(...fadeAll(M, ctx.modos));
        const m = await tex(M, 'sI - A_{\\text{lf}} = \\begin{bmatrix} s+k & 0 & 0 \\\\ -k & s+k & 0 \\\\ -k & 0 & s+k \\end{bmatrix}', { fontSize: 50 });
        m.shift([0, 1.3, 0]);
        await s.play(new M.Write(m));
        const d = await tex(M, '\\det(sI - A_{\\text{lf}}) = (s+k)^3', { fontSize: 52 });
        d.shift([0, -0.9, 0]);
        await s.play(new M.Write(d));
        const r = await tex(M, 's = -k \\;\\; (\\times 3)', { fontSize: 52, color: AMARELO });
        r.shift([0, -2.2, 0]);
        await s.play(new M.FadeIn(r, { shift: [0, 0.3, 0] }));
        ctx.lf = [m, d, r];
        await s.wait(1.2);
      },
    },
    {
      caption: 'No consenso aparece o Laplaciano do grafo. Se \\(L\\,v = \\lambda\\,v\\), então cada autovalor \\(\\lambda\\) do grafo vira um polo \\(-(k\\lambda + k_{\\text{ref}})\\). Como o primeiro autovalor é sempre zero, um dos polos é só \\(-k_{\\text{ref}}\\).',
      async run(s, ctx, M) {
        await s.play(...fadeAll(M, ctx.lf));
        const a = await tex(M, 'L\\,\\mathbf v = \\lambda\\,\\mathbf v', { fontSize: 52 });
        a.shift([0, 2, 0]);
        const b = await tex(M, '(kL + k_{\\text{ref}} I)\\,\\mathbf v = (k\\lambda + k_{\\text{ref}})\\,\\mathbf v', { fontSize: 50 });
        b.shift([0, 0.6, 0]);
        const c = await tex(M, 's = -(k\\lambda + k_{\\text{ref}})', { fontSize: 56, color: AMARELO });
        c.shift([0, -0.9, 0]);
        const d = await tex(M, '\\lambda_1 = 0 \\;\\Rightarrow\\; s_1 = -k_{\\text{ref}}', { fontSize: 46, color: AZUL });
        d.shift([0, -2.3, 0]);
        await s.play(new M.Write(a));
        await s.play(new M.Write(b));
        await s.play(new M.FadeIn(c, { shift: [0, 0.3, 0] }));
        await s.play(new M.Write(d));
        ctx.cons = [a, b, c, d];
        await s.wait(1.2);
      },
    },
    {
      caption: 'Com \\(k = 1\\), \\(k_{\\text{ref}} = 0{,}5\\) e o grafo completo, os polos do consenso são \\(-0{,}5\\) e \\(-3{,}5\\) duas vezes. Os modos rápidos arrumam a forma do triângulo; o modo lento leva o grupo inteiro até o lugar certo.',
      async run(s, ctx, M) {
        await s.play(...fadeAll(M, ctx.cons));
        const nl = new M.NumberLine({ xRange: [-4, 0, 1], length: 9, includeTicks: true });
        nl.shift([0, 2, 0]);
        const labs = [];
        for (let n = -4; n <= 0; n++) labs.push((await tex(M, String(n), { fontSize: 28 })).moveTo([nl.numberToPoint(n)[0], 1.55, 0]));
        await s.play(new M.Create(nl), ...labs.map((l) => new M.FadeIn(l)));
        const lento = new M.Dot({ point: nl.numberToPoint(-0.5), color: AZUL, radius: 0.13 });
        const rap = new M.Dot({ point: nl.numberToPoint(-3.5), color: LARANJA, radius: 0.13 });
        const lt = txt(M, 'grupo (lento)', { fontSize: 22, color: AZUL }).moveTo([nl.numberToPoint(-0.5)[0], 2.55, 0]);
        const rt = txt(M, 'forma (rápido, ×2)', { fontSize: 22, color: LARANJA }).moveTo([nl.numberToPoint(-3.5)[0], 2.55, 0]);
        await s.play(new M.GrowFromCenter(lento), new M.GrowFromCenter(rap), new M.FadeIn(lt), new M.FadeIn(rt));
        const ax = new M.Axes({ xRange: [0, 6, 1], yRange: [0, 1, 0.5], xLength: 9, yLength: 3.2, tips: false });
        ax.shift([0, -1.4, 0]);
        const g1 = ax.plot((t) => Math.exp(-0.5 * t), { color: AZUL, strokeWidth: 5 });
        const g2 = ax.plot((t) => Math.exp(-3.5 * t), { color: LARANJA, strokeWidth: 5 });
        await s.play(new M.Create(ax));
        await s.play(new M.Create(g2, { duration: 1.2 }), new M.Create(g1, { duration: 2.5 }));
        ctx.num = [nl, ...labs, lento, rap, lt, rt, ax, g1, g2];
        await s.wait(1.2);
      },
    },
    {
      caption: 'O PC só age a cada \\(\\Delta t = 0{,}05\\) s. Cada polo \\(s\\) vira \\(z = 1 + \\Delta t\\,s\\), e a regra passa a ser ficar dentro do círculo de raio 1. Aumentando \\(k\\), o polo anda para a esquerda até sair do círculo: ganho demais deixa o sistema instável.',
      async run(s, ctx, M) {
        await s.play(...fadeAll(M, ctx.num));
        const R = 2.4, C = [-1.5, -0.3, 0];
        const circ = new M.Circle({ radius: R, color: AREIA, strokeWidth: 3 }).moveTo(C);
        const hx = new M.Line({ start: [C[0] - R - 1, C[1], 0], end: [C[0] + R + 1, C[1], 0], color: '#555555' });
        const vy = new M.Line({ start: [C[0], C[1] - R - 0.4, 0], end: [C[0], C[1] + R + 0.4, 0], color: '#555555' });
        const one = (await tex(M, '1', { fontSize: 30 })).moveTo([C[0] + R + 0.25, C[1] - 0.35, 0]);
        const m1 = (await tex(M, '-1', { fontSize: 30 })).moveTo([C[0] - R - 0.35, C[1] - 0.35, 0]);
        const f = (await tex(M, 'z = 1 + \\Delta t\\, s', { fontSize: 46 })).moveTo([4.3, 2, 0]);
        const rule = (await tex(M, '|z| \\lt 1', { fontSize: 46, color: VERDE })).moveTo([4.3, 0.9, 0]);
        await s.play(new M.Create(hx), new M.Create(vy), new M.Create(circ), new M.FadeIn(one), new M.FadeIn(m1));
        await s.play(new M.Write(f), new M.Write(rule));
        const zOf = (k) => 1 - 0.05 * k; // polo s = -k, Δt = 0,05
        const P = (z) => [C[0] + R * z, C[1], 0];
        const dot = new M.Dot({ point: P(zOf(1)), color: AMARELO, radius: 0.13 });
        const kl = (await tex(M, 'k = 1', { fontSize: 40, color: AMARELO })).moveTo([4.3, -0.4, 0]);
        await s.play(new M.GrowFromCenter(dot), new M.FadeIn(kl));
        let atual = kl;
        for (const k of [10, 30, 40, 46]) {
          const nk = (await tex(M, `k = ${k}`, { fontSize: 40, color: k > 40 ? VERMELHO : AMARELO })).moveTo([4.3, -0.4, 0]);
          await s.play(dot.animate.moveTo(P(zOf(k))), new M.ReplacementTransform(atual, nk));
          atual = nk;
          if (k > 40) dot.setColor(VERMELHO);
          await s.wait(0.4);
        }
        const lim = (await tex(M, 'k \\lt \\dfrac{2}{\\Delta t} = 40', { fontSize: 44, color: VERMELHO })).moveTo([4.3, -1.7, 0]);
        await s.play(new M.Write(lim));
        await s.wait(2);
      },
    },
  ],
};
