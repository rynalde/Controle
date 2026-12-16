/* Aula animada da seção 01a do Caderno de Formação:
 * espaço de estados, passo a passo, com o massa-mola-amortecedor. */

const MOLA = '#FF862F', AMORT = '#83C167', ENTRADA = '#58C4DD', DESTAQUE = '#FFFF00', AREIA = '#D4A574';

/** Cria uma fórmula e espera o KaTeX terminar de desenhar (no manim-web isso é assíncrono). */
async function tex(M, latex, o = {}) {
  const m = new M.MathTex({ latex, fontSize: 44, ...o });
  await m.waitForRender();
  const err = m.getRenderError();
  if (err) console.warn('[aula] fórmula', latex, err);
  return m;
}

export default {
  id: 'formation-01a',
  title: 'Espaço de estados com um bloco, uma mola e um amortecedor',
  steps: [
    {
      caption: 'Um modelo em espaço de estados responde uma pergunta só: sabendo como o sistema está agora, e o que estou fazendo com ele agora, como ele vai mudar no próximo instante?',
      async run(s, ctx, M) {
        const t = new M.Text({ fontFamily: 'Inter, sans-serif', text: 'Espaço de estados', fontSize: 64, color: AREIA });
        const f = (await tex(M, '\\dot{\\mathbf x} = f(\\mathbf x,\\, u)', { fontSize: 60 })).shift([0, -1.2, 0]);
        await s.play(new M.Write(t));
        await s.play(t.animate.shift([0, 1.4, 0]), new M.FadeIn(f, { shift: [0, 0.5, 0] }));
        const l1 = new M.Text({ fontFamily: 'Inter, sans-serif', text: 'como muda', fontSize: 28, color: DESTAQUE }).nextTo(f, M.DOWN, 0.6).shift([-1.6, 0, 0]);
        const l2 = new M.Text({ fontFamily: 'Inter, sans-serif', text: 'estado e entrada agora', fontSize: 28, color: DESTAQUE }).nextTo(f, M.DOWN, 0.6).shift([1.6, 0, 0]);
        await s.play(new M.FadeIn(l1), new M.FadeIn(l2));
        ctx.intro = [t, f, l1, l2];
        await s.wait(1.5);
      },
    },
    {
      caption: 'O exemplo: um bloco preso à parede. A mola puxa de volta, proporcional à distância. O amortecedor freia, proporcional à velocidade. E a força \\(F\\) é a única coisa que nós escolhemos.',
      async run(s, ctx, M) {
        await s.play(...ctx.intro.map((o) => new M.FadeOut(o)));
        const Y = 1.6; // a cena fica na metade de cima do quadro
        const wall = new M.Line({ start: [-6, Y - 0.7, 0], end: [-6, Y + 1.0, 0], color: '#BBBBBB', strokeWidth: 6 });
        const floor = new M.Line({ start: [-6, Y - 0.7, 0], end: [3.5, Y - 0.7, 0], color: '#666666' });
        const block = new M.Square({ sideLength: 1.2, color: AREIA, fillOpacity: 0.2 }).moveTo([0, Y, 0]);
        const pts = [[-6, Y + 0.3, 0]];
        for (let i = 1; i < 12; i++) pts.push([-6 + (5.4 * i) / 12, Y + (i % 2 ? 0.55 : 0.05), 0]);
        pts.push([-0.6, Y + 0.3, 0]);
        const spring = new M.VGroup(...pts.slice(1).map((p, i) => new M.Line({ start: pts[i], end: p, color: MOLA, strokeWidth: 4 })));
        const damper = new M.Line({ start: [-6, Y - 0.3, 0], end: [-0.6, Y - 0.3, 0], color: AMORT, strokeWidth: 4 });
        const piston = new M.Rectangle({ width: 1.1, height: 0.38, color: AMORT }).moveTo([-3.3, Y - 0.3, 0]);
        const fArrow = new M.Arrow({ start: [0.6, Y, 0], end: [2.6, Y, 0], color: ENTRADA });
        const lk = await tex(M, 'k', { color: MOLA }).then((m) => m.moveTo([-3.3, Y + 0.95, 0]));
        const lc = await tex(M, 'c', { color: AMORT }).then((m) => m.moveTo([-3.3, Y - 0.85, 0]));
        const lm = await tex(M, 'm').then((m) => m.moveTo([0, Y, 0]));
        const lF = await tex(M, 'F', { color: ENTRADA }).then((m) => m.moveTo([1.6, Y + 0.5, 0]));
        ctx.cena = [wall, floor, block, spring, damper, piston, fArrow, lk, lc, lm, lF];
        await s.play(new M.Create(wall), new M.Create(floor));
        await s.play(new M.FadeIn(block), new M.Write(lm));
        await s.play(new M.Create(spring), new M.Write(lk));
        await s.play(new M.Create(damper), new M.Create(piston), new M.Write(lc));
        await s.play(new M.GrowArrow(fArrow), new M.Write(lF));
        await s.wait(1);
      },
    },
    {
      caption: 'Newton: massa vezes aceleração é a soma das forças. A mola entra como \\(-k\\,y\\), o amortecedor como \\(-c\\,\\dot y\\), e a entrada como \\(+F\\). Os sinais de menos querem dizer “contra”.',
      async run(s, ctx, M) {
        const eq = await tex(M, ['m\\,\\ddot y', '=', 'F', '-', 'c\\,\\dot y', '-', 'k\\,y'], { fontSize: 56 }).then((m) => m.shift([0, -1.4, 0]));
        eq.getPart(2).setColor(ENTRADA);
        eq.getPart(4).setColor(AMORT);
        eq.getPart(6).setColor(MOLA);
        ctx.newton = eq;
        await s.play(new M.Write(eq));
        await s.wait(1.2);
      },
    },
    {
      caption: 'Só que aparece \\(\\ddot y\\), uma segunda derivada. O espaço de estados só aceita primeiras derivadas. O truque é trocar uma equação de ordem 2 por duas equações de ordem 1.',
      async run(s, ctx, M) {
        const box = new M.SurroundingRectangle(ctx.newton.getPart(0), { color: DESTAQUE, buff: 0.12 });
        await s.play(new M.Create(box));
        await s.play(new M.Indicate(ctx.newton.getPart(0), { color: DESTAQUE }));
        await s.wait(1);
        await s.play(new M.FadeOut(box));
      },
    },
    {
      caption: 'Quais números preciso saber agora para prever o futuro? Dois blocos na mesma posição: um parado, outro passando rápido. Os futuros são diferentes. Então o estado precisa da posição e da velocidade.',
      async run(s, ctx, M) {
        await s.play(...ctx.cena.map((o) => new M.FadeOut(o)), ctx.newton.animate.toEdge(M.UP, 0.5).scale(0.8));
        const a = new M.Square({ sideLength: 0.9, color: AREIA, fillOpacity: 0.3 }).moveTo([-3, 0.3, 0]);
        const b = new M.Square({ sideLength: 0.9, color: AREIA, fillOpacity: 0.3 }).moveTo([3, 0.3, 0]);
        const va = new M.Text({ fontFamily: 'Inter, sans-serif', text: 'parado', fontSize: 26 }).nextTo(a, M.DOWN, 0.3);
        const vb = new M.Arrow({ start: [3.5, 0.3, 0], end: [5.3, 0.3, 0], color: DESTAQUE });
        const tb = new M.Text({ fontFamily: 'Inter, sans-serif', text: '2 m/s', fontSize: 26, color: DESTAQUE }).nextTo(b, M.DOWN, 0.3);
        await s.play(new M.FadeIn(a), new M.FadeIn(b), new M.FadeIn(va), new M.FadeIn(tb));
        await s.play(new M.GrowArrow(vb));
        const st = (await tex(M, ['x_1 = y', '\\qquad', 'x_2 = \\dot y'], { fontSize: 54 })).shift([0, -2.1, 0]);
        await s.play(new M.Write(st));
        await s.wait(1.2);
        ctx.estados = st;
        ctx.blocos = [a, b, va, vb, tb];
      },
    },
    {
      caption: 'Agora derivamos cada estado. A derivada da posição é a velocidade: \\(\\dot x_1 = x_2\\). E isolando a aceleração na equação de Newton, a segunda linha só tem \\(x_1\\), \\(x_2\\) e \\(F\\).',
      async run(s, ctx, M) {
        await s.play(...ctx.blocos.map((o) => new M.FadeOut(o)));
        await s.play(ctx.estados.animate.shift([0, 1.6, 0]).scale(0.8));
        const e1 = (await tex(M, ['\\dot x_1', '=', 'x_2'])).shift([0, -0.5, 0]);
        const e2 = (await tex(M, ['\\dot x_2', '=', '-\\tfrac{k}{m}\\,x_1', '-\\tfrac{c}{m}\\,x_2', '+\\tfrac{1}{m}\\,F'])).shift([0, -1.7, 0]);
        e2.getPart(2).setColor(MOLA);
        e2.getPart(3).setColor(AMORT);
        e2.getPart(4).setColor(ENTRADA);
        await s.play(new M.Write(e1));
        await s.play(new M.Write(e2));
        ctx.e1 = e1; ctx.e2 = e2;
        await s.wait(1.2);
      },
    },
    {
      caption: 'Cada coeficiente vai para o seu lugar numa matriz. O que multiplica o estado forma a matriz \\(A\\): como o sistema evolui sozinho. O que multiplica a entrada forma \\(B\\): como o empurrão entra.',
      async run(s, ctx, M) {
        const mat = (await tex(M, '\\begin{bmatrix}\\dot x_1\\\\ \\dot x_2\\end{bmatrix} = \\begin{bmatrix}0 & 1\\\\ -k/m & -c/m\\end{bmatrix}\\begin{bmatrix}x_1\\\\ x_2\\end{bmatrix} + \\begin{bmatrix}0\\\\ 1/m\\end{bmatrix} F', { fontSize: 46 })).shift([0, -0.9, 0]);
        await s.play(new M.FadeOut(ctx.newton), new M.FadeOut(ctx.estados));
        await s.play(new M.FadeOut(ctx.e1), new M.FadeOut(ctx.e2));
        await s.play(new M.Write(mat));
        const lab = (await tex(M, '\\dot{\\mathbf x} = A\\,\\mathbf x + B\\,F', { fontSize: 60, color: AREIA })).shift([0, 1.9, 0]);
        await s.play(new M.Write(lab));
        ctx.mat = mat; ctx.lab = lab;
        await s.wait(1.5);
      },
    },
    {
      caption: 'Com \\(m = 1\\), \\(c = 2\\) e \\(k = 5\\), os polos são os autovalores de \\(A\\): \\(s = -1 \\pm 2j\\). A parte real negativa faz o movimento morrer; a parte imaginária faz o bloco balançar.',
      async run(s, ctx, M) {
        const num = (await tex(M, 'A = \\begin{bmatrix}0 & 1\\\\ -5 & -2\\end{bmatrix}', { fontSize: 50 })).shift([-3.2, 0.2, 0]);
        const det = (await tex(M, 's^2 + 2s + 5 = 0', { fontSize: 46 })).shift([2.6, 0.7, 0]);
        const pol = (await tex(M, 's = -1 \\pm 2j', { fontSize: 56, color: DESTAQUE })).shift([2.6, -0.5, 0]);
        await s.play(new M.FadeOut(ctx.mat), ctx.lab.animate.scale(0.8).toEdge(M.UP, 0.4));
        await s.play(new M.Write(num));
        await s.play(new M.Write(det));
        await s.play(new M.Write(pol));
        ctx.num = new M.VGroup(num, det, pol);
        await s.wait(1.2);
      },
    },
    {
      caption: 'Puxe o bloco 1 metro e solte. A posição oscila (parte imaginária, 2 rad/s) dentro de um envelope que encolhe como \\(e^{-t}\\) (parte real, \\(-1\\)). Estável: o bloco volta ao repouso.',
      async run(s, ctx, M) {
        await s.play(new M.FadeOut(ctx.num), new M.FadeOut(ctx.lab));
        const ax = new M.Axes({ xRange: [0, 6, 1], yRange: [-1, 1, 0.5], xLength: 11, yLength: 5.2, tips: false });
        ax.shift([0, -0.2, 0]);
        const x1 = (t) => Math.exp(-t) * (Math.cos(2 * t) + 0.5 * Math.sin(2 * t));
        const g = ax.plot(x1, { color: AREIA, strokeWidth: 5 });
        const up = ax.plot((t) => Math.exp(-t), { color: '#888888', strokeWidth: 2 });
        const dn = ax.plot((t) => -Math.exp(-t), { color: '#888888', strokeWidth: 2 });
        const lx = (await tex(M, 'x_1(t)', { color: AREIA, fontSize: 40 })).moveTo(ax.c2p(4.8, 0.6));
        const le = (await tex(M, '\\pm e^{-t}', { color: '#BBBBBB', fontSize: 36 })).moveTo(ax.c2p(1.6, 0.75));
        await s.play(new M.Create(ax));
        await s.play(new M.Create(g, { duration: 3 }), new M.Write(lx));
        await s.play(new M.Create(up), new M.Create(dn), new M.Write(le));
        await s.wait(2);
      },
    },
  ],
};
