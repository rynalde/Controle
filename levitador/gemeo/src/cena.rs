//! Desenho isométrico do levitador e gráficos (paleta e projeção do iso-figure).

use crate::gemeo::{BOLA_CM, TUBO_CM};
use gpui::{Bounds, Hsla, PathBuilder, Pixels, Point, Window, canvas, point, prelude::*, px, rgb};
// ---------------------------------------------------------------------------- paleta
// Tema escuro do iso-figure: painel #141516 sobre página #0c0d0e, dois cinzas de linha, um "live".
pub fn cor(hex: u32, a: f32) -> Hsla {
    let mut c: Hsla = rgb(hex).into();
    c.a = a;
    c
}
pub const PAGINA: u32 = 0x0c0d0e;
pub const PAINEL: u32 = 0x141516;
pub const CORPO: u32 = 0x1a1c1e;
pub const TAMPO: u32 = 0x24272a;
pub const LINHA: u32 = 0x80868c;
pub const DETALHE: u32 = 0x3e4348;
pub const VIVO: u32 = 0xf1f1ee;
pub const AMBAR: u32 = 0xffb347;
pub const FONTE: &str = "JetBrainsMono Nerd Font";

pub const TOL_CM: f64 = 1.0; // faixa ±tol, igual ao padrão do plot_levitador_serial.py

// ---------------------------------------------------------------------------- isométrico
// Núcleo do iso-figure: +x desce à direita, +y desce à esquerda, +z sobe; 30°.
#[derive(Clone, Copy)]
struct Iso {
    s: f32,
    ox: f32,
    oy: f32,
}
const C30: f32 = 0.866_025_4;
const S30: f32 = 0.5;

impl Iso {
    fn bruto(x: f32, y: f32, z: f32) -> (f32, f32) {
        ((x - y) * C30, (x + y) * S30 - z)
    }
    fn p(&self, x: f32, y: f32, z: f32) -> Point<Pixels> {
        let (u, v) = Self::bruto(x, y, z);
        point(px(u * self.s + self.ox), px(v * self.s + self.oy))
    }
    /// enquadra a caixa [0,x1]×[0,y1]×[0,z1] em `b` com margem
    fn enquadrar(b: Bounds<Pixels>, x1: f32, y1: f32, z1: f32, margem: f32) -> Self {
        let mut mn = (f32::MAX, f32::MAX);
        let mut mx = (f32::MIN, f32::MIN);
        for &x in &[0.0, x1] {
            for &y in &[0.0, y1] {
                for &z in &[0.0, z1] {
                    let (u, v) = Self::bruto(x, y, z);
                    mn = (mn.0.min(u), mn.1.min(v));
                    mx = (mx.0.max(u), mx.1.max(v));
                }
            }
        }
        let (w, h) = (b.size.width / px(1.), b.size.height / px(1.));
        let s = ((w * (1.0 - 2.0 * margem)) / (mx.0 - mn.0)).min((h * (1.0 - 2.0 * margem)) / (mx.1 - mn.1));
        let (x0, y0) = (b.origin.x / px(1.), b.origin.y / px(1.));
        Iso {
            s,
            ox: x0 + w / 2.0 - (mn.0 + mx.0) / 2.0 * s,
            oy: y0 + h / 2.0 - (mn.1 + mx.1) / 2.0 * s,
        }
    }
}

pub fn poligono(w: &mut Window, pts: &[Point<Pixels>], preench: Option<Hsla>, traco: Option<Hsla>) {
    if let Some(c) = preench {
        let mut b = PathBuilder::fill();
        b.add_polygon(pts, true);
        if let Ok(p) = b.build() {
            w.paint_path(p, c);
        }
    }
    if let Some(c) = traco {
        let mut b = PathBuilder::stroke(px(1.));
        b.add_polygon(pts, true);
        if let Ok(p) = b.build() {
            w.paint_path(p, c);
        }
    }
}

pub fn linha(w: &mut Window, pts: &[Point<Pixels>], c: Hsla, tracejado: bool) {
    if pts.len() < 2 {
        return;
    }
    let mut b = PathBuilder::stroke(px(1.));
    if tracejado {
        b = b.dash_array(&[px(4.), px(3.)]);
    }
    b.add_polygon(pts, false);
    if let Ok(p) = b.build() {
        w.paint_path(p, c);
    }
}

fn circulo(c: Point<Pixels>, r: f32) -> Vec<Point<Pixels>> {
    (0..48)
        .map(|i| {
            let a = i as f32 / 48.0 * std::f32::consts::TAU;
            point(c.x + px(r * a.cos()), c.y + px(r * a.sin()))
        })
        .collect()
}

/// elipse de raio r no plano z = const (círculo visto em isométrico)
fn anel_z(iso: &Iso, cx: f32, cy: f32, z: f32, r: f32) -> Vec<Point<Pixels>> {
    (0..48)
        .map(|i| {
            let a = i as f32 / 48.0 * std::f32::consts::TAU;
            iso.p(cx + r * a.cos(), cy + r * a.sin(), z)
        })
        .collect()
}

/// caixa (x,y,z,w,d,h): faces x=máx, y=máx e topo, nessa ordem de pintura
fn caixa(w: &mut Window, iso: &Iso, (x, y, z): (f32, f32, f32), (cw, cd, ch): (f32, f32, f32)) {
    let (x1, y1, z1) = (x + cw, y + cd, z + ch);
    let l = Some(cor(LINHA, 1.0));
    poligono(w, &[iso.p(x1, y, z1), iso.p(x1, y1, z1), iso.p(x1, y1, z), iso.p(x1, y, z)], Some(cor(CORPO, 1.0)), l);
    poligono(w, &[iso.p(x, y1, z1), iso.p(x1, y1, z1), iso.p(x1, y1, z), iso.p(x, y1, z)], Some(cor(CORPO, 1.0)), l);
    poligono(w, &[iso.p(x, y, z1), iso.p(x1, y, z1), iso.p(x1, y1, z1), iso.p(x, y1, z1)], Some(cor(TAMPO, 1.0)), l);
}

#[derive(Clone, Copy)]
pub struct Cena {
    pub h: f32,
    pub hb: Option<f32>,
    pub r: f32,
    pub pwm: f32,
    pub medida: f32,
    pub fase_ar: f32,
    pub fase_helice: f32,
    pub t: f32,
}

// medidas em cm: chapa de base, caixa do ventilador, tubo de acrílico Ø8,4×50, HC-SR04 no topo
const CHAPA_H: f32 = 1.5;
const CAIXA_H: f32 = 8.0;
const BASE_H: f32 = CHAPA_H + CAIXA_H; // fundo do tubo
const CX: f32 = 9.0;
const CY: f32 = 9.0;
const R_TUBO: f32 = 4.2;

use std::f32::consts::{FRAC_PI_4, PI, TAU};
const A_DIR: f32 = -FRAC_PI_4; // silhueta direita do cilindro em isométrico
const A_ESQ: f32 = 3.0 * FRAC_PI_4; // silhueta esquerda

/// arco de círculo no plano z = const, de a0 a a1 (rad)
fn arco_z(iso: &Iso, (cx, cy, z): (f32, f32, f32), r: f32, a0: f32, a1: f32) -> Vec<Point<Pixels>> {
    (0..=32)
        .map(|i| {
            let a = a0 + (a1 - a0) * i as f32 / 32.0;
            iso.p(cx + r * a.cos(), cy + r * a.sin(), z)
        })
        .collect()
}

/// cilindro vertical opaco (latas do sensor, pés): lateral + tampa
fn cilindro(w: &mut Window, iso: &Iso, (cx, cy, z0): (f32, f32, f32), r: f32, h: f32, tampa_em_cima: bool) {
    let mut lado = arco_z(iso, (cx, cy, z0), r, A_DIR, A_ESQ);
    lado.extend(arco_z(iso, (cx, cy, z0 + h), r, A_ESQ, A_DIR));
    poligono(w, &lado, Some(cor(CORPO, 1.0)), Some(cor(LINHA, 1.0)));
    let zt = if tampa_em_cima { z0 + h } else { z0 };
    poligono(w, &anel_z(iso, cx, cy, zt, r), Some(cor(TAMPO, 1.0)), Some(cor(LINHA, 1.0)));
}

pub fn desenhar_cena(w: &mut Window, b: Bounds<Pixels>, c: Cena) {
    let z_topo = BASE_H + TUBO_CM as f32;
    let iso = Iso::enquadrar(b, 18.0, 18.0, z_topo + 4.0, 0.08);
    let rb = BOLA_CM as f32 / 2.0;
    let acesa = c.pwm / 255.0;
    let det = cor(DETALHE, 1.0);
    let lin = cor(LINHA, 1.0);

    // chapa de base
    caixa(w, &iso, (0.0, 0.0, 0.0), (18.0, 18.0, CHAPA_H));

    // caixa do ventilador: grade de ventilação na frente, bocal circular no topo
    caixa(w, &iso, (2.0, 2.0, CHAPA_H), (14.0, 14.0, CAIXA_H));
    for i in 0..5 {
        let z = CHAPA_H + 1.6 + i as f32 * 1.2;
        linha(w, &[iso.p(4.0, 16.0, z), iso.p(14.0, 16.0, z)], det, false);
        linha(w, &[iso.p(16.0, 4.0, z), iso.p(16.0, 14.0, z)], det, false);
    }
    for (x, y) in [(3.2, 3.2), (14.8, 3.2), (14.8, 14.8), (3.2, 14.8)] {
        poligono(w, &anel_z(&iso, x, y, BASE_H, 0.45), None, Some(det)); // parafusos
    }
    // hélice dentro do bocal: pás âmbar conforme o PWM
    poligono(w, &anel_z(&iso, CX, CY, BASE_H, R_TUBO), Some(cor(PAGINA, 1.0)), Some(lin));
    for k in 0..7 {
        let a = c.fase_helice + k as f32 * TAU / 7.0;
        let pa = [
            iso.p(CX + 1.0 * a.cos(), CY + 1.0 * a.sin(), BASE_H),
            iso.p(CX + 3.8 * (a + 0.25).cos(), CY + 3.8 * (a + 0.25).sin(), BASE_H),
            iso.p(CX + 3.8 * (a + 0.6).cos(), CY + 3.8 * (a + 0.6).sin(), BASE_H),
        ];
        poligono(w, &pa, Some(cor(AMBAR, 0.08 + 0.5 * acesa)), Some(cor(AMBAR, 0.25 + 0.6 * acesa)));
    }
    poligono(w, &anel_z(&iso, CX, CY, BASE_H, 1.0), Some(cor(TAMPO, 1.0)), Some(lin));

    // tubo: metade de trás dos aros
    linha(w, &arco_z(&iso, (CX, CY, BASE_H), R_TUBO, A_ESQ, A_DIR + TAU), det, false);
    linha(w, &arco_z(&iso, (CX, CY, z_topo), R_TUBO, A_ESQ, A_DIR + TAU), det, false);

    // fluxo de ar
    let fios = [(-2.2, -1.0, 0.0), (1.8, -2.0, 0.37), (-1.0, 2.4, 0.71), (2.5, 1.5, 0.13), (0.0, 0.0, 0.55), (-2.8, 1.2, 0.9)];
    for (dx, dy, f) in fios {
        for n in 0..3 {
            let z = BASE_H + ((f + n as f32 / 3.0) * TUBO_CM as f32 + c.fase_ar).rem_euclid(TUBO_CM as f32 - 4.0);
            linha(w, &[iso.p(CX + dx, CY + dy, z), iso.p(CX + dx, CY + dy, z + 1.5)], cor(LINHA, 0.15 + 0.35 * acesa), false);
        }
    }

    // referência: metade de trás do aro
    let zr = BASE_H + c.r + BOLA_CM as f32; // anel no topo da bola quando h = ref (ref do firmware = base)
    linha(w, &arco_z(&iso, (CX, CY, zr), R_TUBO + 0.4, A_ESQ, A_DIR + TAU), cor(AMBAR, 0.5), true);

    // fantasma: altura medida na bancada
    if let Some(hb) = c.hb {
        let pc = iso.p(CX, CY, BASE_H + hb + rb);
        linha(w, &circulo(pc, rb * iso.s), cor(AMBAR, 0.9), true);
    }

    // bola de isopor: contorno vivo quando está na faixa ±tol
    let pc = iso.p(CX, CY, BASE_H + c.h + rb);
    let na_faixa = ((c.r - c.h).abs() as f64) <= TOL_CM;
    poligono(w, &circulo(pc, rb * iso.s), Some(cor(0x2c3034, 1.0)), Some(cor(if na_faixa { VIVO } else { LINHA }, 1.0)));
    linha(w, &arco_z(&iso, (CX, CY, BASE_H + c.h + rb), rb * 0.99, A_DIR, A_ESQ), det, false); // equador
    let brilho_bola: Vec<_> = (0..12)
        .map(|i| {
            let a = PI * 1.05 + i as f32 / 11.0 * 0.5 * PI;
            point(pc.x + px(rb * iso.s * 0.7 * a.cos()), pc.y + px(rb * iso.s * 0.7 * a.sin()))
        })
        .collect();
    linha(w, &brilho_bola, cor(VIVO, 0.55), false);

    // pulso do ultrassônico até o topo medido
    let fase = (c.t * 10.0).fract();
    linha(
        w,
        &[iso.p(CX, CY, z_topo), iso.p(CX, CY, BASE_H + c.medida + BOLA_CM as f32)],
        cor(AMBAR, 0.15 + 0.35 * (1.0 - fase)),
        true,
    );

    // tubo: superfície da frente (acrílico), silhuetas, aros e régua
    let mut frente = arco_z(&iso, (CX, CY, BASE_H), R_TUBO, A_DIR, A_ESQ);
    frente.extend(arco_z(&iso, (CX, CY, z_topo), R_TUBO, A_ESQ, A_DIR));
    poligono(w, &frente, Some(cor(VIVO, 0.035)), None);
    let em = |a: f32, z: f32| iso.p(CX + R_TUBO * a.cos(), CY + R_TUBO * a.sin(), z);
    linha(w, &[em(A_ESQ, BASE_H), em(A_ESQ, z_topo)], lin, false);
    linha(w, &[em(A_DIR, BASE_H), em(A_DIR, z_topo)], lin, false);
    linha(w, &[em(2.0, BASE_H + 2.0), em(2.0, z_topo - 2.0)], cor(VIVO, 0.12), false); // reflexo
    linha(w, &arco_z(&iso, (CX, CY, BASE_H), R_TUBO, A_DIR, A_ESQ), lin, false);
    poligono(w, &anel_z(&iso, CX, CY, z_topo, R_TUBO), None, Some(lin));
    for cm in (5..TUBO_CM as i32).step_by(5) {
        let z = BASE_H + cm as f32;
        let larg = if cm % 10 == 0 { 0.45 } else { 0.22 };
        linha(w, &arco_z(&iso, (CX, CY, z), R_TUBO, 0.25 - larg, 0.25 + larg), cor(LINHA, 0.7), false);
    }
    // referência: metade da frente do aro e marcador
    linha(w, &arco_z(&iso, (CX, CY, zr), R_TUBO + 0.4, A_DIR, A_ESQ), cor(AMBAR, 1.0), false);
    let m = iso.p(CX + (R_TUBO + 0.4) * A_DIR.cos(), CY + (R_TUBO + 0.4) * A_DIR.sin(), zr);
    poligono(w, &[m, point(m.x + px(9.), m.y - px(4.)), point(m.x + px(9.), m.y + px(4.))], Some(cor(AMBAR, 1.0)), None);

    // tampa do tubo com o HC-SR04 de kit (45×20 mm, latas Ø16 mm) deitado; as latas olham para dentro do tubo
    let tampa_h = 1.4;
    cilindro(w, &iso, (CX, CY, z_topo), R_TUBO + 0.5, tampa_h, true);
    poligono(w, &anel_z(&iso, CX, CY, z_topo + tampa_h, R_TUBO - 0.2), None, Some(det)); // borda interna
    let zp = z_topo + tampa_h;
    caixa(w, &iso, (CX - 2.25, CY - 1.0, zp), (4.5, 2.0, 0.16)); // placa
    let zt = zp + 0.16;
    for dx in [-1.3f32, 1.3] {
        poligono(w, &anel_z(&iso, CX + dx, CY + 0.1, zt, 0.8), Some(cor(CORPO, 1.0)), Some(lin)); // lata
        poligono(w, &anel_z(&iso, CX + dx, CY + 0.1, zt, 0.5), None, Some(det)); // tela
    }
    caixa(w, &iso, (CX - 0.4, CY - 0.1, zt), (0.8, 0.3, 0.25)); // cristal
    for i in 0..4 {
        caixa(w, &iso, (CX - 1.2 + i as f32 * 0.7, CY - 0.9, zt), (0.2, 0.2, 0.6)); // VCC TRIG ECHO GND
    }

    // fios do sensor: saem dos pinos em arco, deitam sobre a borda da tampa e caem soltos rente ao tubo,
    // lado a lado; embaixo fazem uma curva suave até o conector na caixa do ventilador
    let a0 = A_DIR + 0.35; // um pouco à frente da silhueta direita, para os 4 fios aparecerem
    let r_borda = R_TUBO + 0.55; // raio da tampa
    let bezier = |p: [(f32, f32, f32); 4], n: usize| -> Vec<Point<Pixels>> {
        (0..=n)
            .map(|k| {
                let t = k as f32 / n as f32;
                let u = 1.0 - t;
                let (b0, b1, b2, b3) = (u * u * u, 3.0 * u * u * t, 3.0 * u * t * t, t * t * t);
                let c = |i: usize| match i {
                    0 => b0 * p[0].0 + b1 * p[1].0 + b2 * p[2].0 + b3 * p[3].0,
                    1 => b0 * p[0].1 + b1 * p[1].1 + b2 * p[2].1 + b3 * p[3].1,
                    _ => b0 * p[0].2 + b1 * p[1].2 + b2 * p[2].2 + b3 * p[3].2,
                };
                iso.p(c(0), c(1), c(2))
            })
            .collect()
    };
    let no_raio = |a: f32, r: f32, z: f32| (CX + r * a.cos(), CY + r * a.sin(), z);
    let z_tampa = z_topo + tampa_h;
    let r_con = R_TUBO + 2.6;
    for i in 0..4 {
        let a = a0 + (i as f32 - 1.5) * 0.11;
        let pino = (CX - 1.1 + i as f32 * 0.7, CY - 0.8, zt + 0.6);
        let borda = no_raio(a, r_borda, z_tampa + 0.05);
        // arco do pino até a borda da tampa
        let mut fio = bezier([pino, (pino.0, pino.1, pino.2 + 1.2), (borda.0, borda.1, borda.2 + 1.0), borda], 14);
        // dobra na quina da tampa e queda livre rente ao tubo
        fio.push(iso.p(CX + (r_borda + 0.15) * a.cos(), CY + (r_borda + 0.15) * a.sin(), z_tampa - 0.25));
        let baixo = no_raio(a, r_borda + 0.15, BASE_H + 2.0);
        // curva na base até o conector
        let con = no_raio(a0, r_con, BASE_H + 0.5);
        let ponta = (con.0 + (i as f32 - 1.5) * 0.35 * a0.sin().abs(), con.1 - (i as f32 - 1.5) * 0.35 * a0.cos().abs(), con.2);
        fio.extend(bezier([baixo, (baixo.0, baixo.1, BASE_H + 0.3), (ponta.0, ponta.1, BASE_H + 1.2), ponta], 10));
        linha(w, &fio, cor(if i == 2 { AMBAR } else { LINHA }, if i == 2 { 0.7 } else { 0.85 }), false);
    }
    // conector de 4 vias
    let con = no_raio(a0, r_con, BASE_H);
    caixa(w, &iso, (con.0 - 0.8, con.1 - 0.8, BASE_H), (1.6, 1.6, 0.5));
}

// ---------------------------------------------------------------------------- gráficos
pub struct Serie {
    pub pts: Vec<(f64, f64)>,
    pub cor: Hsla,
    pub tracejada: bool,
}

pub fn grafico(series: Vec<Serie>, (y0, y1): (f64, f64), (t0, t1): (f64, f64), faixa: Option<f64>, cursor: Option<f64>) -> impl IntoElement {
    canvas(
        |_, _, _| {},
        move |b, _, w, _| {
            let (x, y) = (b.origin.x / px(1.), b.origin.y / px(1.));
            let (lw, lh) = (b.size.width / px(1.), b.size.height / px(1.));
            let map = |t: f64, v: f64| {
                let u = ((t - t0) / (t1 - t0)).clamp(0.0, 1.0) as f32;
                let s = ((v - y0) / (y1 - y0)).clamp(0.0, 1.0) as f32;
                point(px(x + u * lw), px(y + (1.0 - s) * lh))
            };
            if let Some(f) = faixa {
                let p = [map(t0, f), map(t1, f), map(t1, -f), map(t0, -f)];
                poligono(w, &p, Some(cor(AMBAR, 0.07)), None);
            }
            for k in 0..=4 {
                let v = y0 + (y1 - y0) * k as f64 / 4.0;
                linha(w, &[map(t0, v), map(t1, v)], cor(DETALHE, 0.6), false);
            }
            for s in series {
                let p: Vec<_> = s.pts.iter().map(|&(t, v)| map(t, v)).collect();
                linha(w, &p, s.cor, s.tracejada);
            }
            if let Some(tc) = cursor {
                linha(w, &[map(tc, y0), map(tc, y1)], cor(VIVO, 0.6), false);
            }
        },
    )
    .w_full()
    .flex_1()
    .min_h(px(60.))
}

pub fn rms(v: impl Iterator<Item = f64>) -> Option<f64> {
    let (n, s) = v.fold((0usize, 0.0), |(n, s), x| (n + 1, s + x * x));
    (n > 0).then(|| (s / n as f64).sqrt())
}
