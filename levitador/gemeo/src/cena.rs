//! Desenho isométrico do levitador e gráficos (paleta e projeção do iso-figure).

use crate::gemeo::{ALTURA_MAX, BOLA_CM, TUBO_CM};
use gpui::{
    App, BorderStyle, Bounds, Font, FontWeight, Hsla, PathBuilder, Pixels, Point, SharedString, TextRun, Window,
    canvas, point, prelude::*, px, quad, rgb, size,
};
// ---------------------------------------------------------------------------- paleta
pub fn cor(hex: u32, a: f32) -> Hsla {
    let mut c: Hsla = rgb(hex).into();
    c.a = a;
    c
}

#[derive(Clone, Copy)]
pub struct Tema {
    pub claro: bool,
    pub pagina: u32,
    pub painel: u32,
    pub corpo: u32,
    pub tampo: u32,
    pub bola: u32,
    pub linha: u32,
    pub detalhe: u32,
    pub selecao: u32,
    pub vivo: u32,
    pub ambar: u32,      // real (Arduino/log), PWM, hélice, destaque ativo
    pub simulado: u32,   // curva simulada / gêmeo digital
    pub referencia: u32, // linha e anel de referência
    pub erro: u32,       // curva de erro (na simulação)
    pub ok: u32,         // faixa ±tol e indicador dentro da faixa
    pub fluxo: u32,
    pub acrilico: u32,
    pub acrilico_a: f32,
    pub reflexo: u32,
    pub reflexo_a: f32,
}

impl Tema {
    /// Tema claro de alto contraste otimizado para apresentação em projetor.
    pub const fn claro() -> Self {
        Self {
            claro: true,
            pagina: 0xffffff,
            painel: 0xeef2f6,
            corpo: 0xd8e0ea,
            tampo: 0xeef2f7,
            bola: 0xf8fafc,
            linha: 0x2b3645,
            detalhe: 0xadb8c6,
            selecao: 0xd2dce8,
            vivo: 0x0b1220,
            ambar: 0xc2410c,      // laranja queimado
            simulado: 0x1d4ed8,   // azul cobalto
            referencia: 0xbe123c, // carmim intenso
            erro: 0x7c3aed,       // violeta forte
            ok: 0x15803d,         // verde esmeralda
            fluxo: 0x0284c7,      // azul-ar
            acrilico: 0x2563eb,
            acrilico_a: 0.06,
            reflexo: 0xffffff,
            reflexo_a: 0.75,
        }
    }

    /// Tema escuro original do iso-figure (com cores distintas nos gráficos).
    pub const fn escuro() -> Self {
        Self {
            claro: false,
            pagina: 0x0c0d0e,
            painel: 0x141516,
            corpo: 0x1a1c1e,
            tampo: 0x24272a,
            bola: 0x2c3034,
            linha: 0x80868c,
            detalhe: 0x3e4348,
            selecao: 0x3e4348,
            vivo: 0xf1f1ee,
            ambar: 0xffb347,
            simulado: 0x60a5fa,
            referencia: 0xfb7185,
            erro: 0xa78bfa,
            ok: 0x34d399,
            fluxo: 0x38bdf8,
            acrilico: 0xf1f1ee,
            acrilico_a: 0.035,
            reflexo: 0xf1f1ee,
            reflexo_a: 0.12,
        }
    }
}

#[cfg(target_os = "macos")]
pub const FONTE: &str = "Menlo";
#[cfg(windows)]
pub const FONTE: &str = "Consolas";
#[cfg(not(any(target_os = "macos", windows)))]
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

pub fn poligono_esp(w: &mut Window, pts: &[Point<Pixels>], preench: Option<Hsla>, traco: Option<Hsla>, esp: f32) {
    if let Some(c) = preench {
        let mut b = PathBuilder::fill();
        b.add_polygon(pts, true);
        if let Ok(p) = b.build() {
            w.paint_path(p, c);
        }
    }
    if let Some(c) = traco {
        let mut b = PathBuilder::stroke(px(esp));
        b.add_polygon(pts, true);
        if let Ok(p) = b.build() {
            w.paint_path(p, c);
        }
    }
}

pub fn poligono(w: &mut Window, pts: &[Point<Pixels>], preench: Option<Hsla>, traco: Option<Hsla>) {
    poligono_esp(w, pts, preench, traco, 1.0);
}

pub fn linha_esp(w: &mut Window, pts: &[Point<Pixels>], c: Hsla, tracejado: bool, esp: f32) {
    if pts.len() < 2 {
        return;
    }
    let mut b = PathBuilder::stroke(px(esp));
    if tracejado {
        b = b.dash_array(&[px(5.), px(3.5)]);
    }
    b.add_polygon(pts, false);
    if let Ok(p) = b.build() {
        w.paint_path(p, c);
    }
}

pub fn linha(w: &mut Window, pts: &[Point<Pixels>], c: Hsla, tracejado: bool) {
    linha_esp(w, pts, c, tracejado, 1.0);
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
fn caixa(w: &mut Window, iso: &Iso, tema: Tema, (x, y, z): (f32, f32, f32), (cw, cd, ch): (f32, f32, f32)) {
    let (x1, y1, z1) = (x + cw, y + cd, z + ch);
    let l = Some(cor(tema.linha, 1.0));
    let esp = if tema.claro { 1.3 } else { 1.0 };
    poligono_esp(w, &[iso.p(x1, y, z1), iso.p(x1, y1, z1), iso.p(x1, y1, z), iso.p(x1, y, z)], Some(cor(tema.corpo, 1.0)), l, esp);
    poligono_esp(w, &[iso.p(x, y1, z1), iso.p(x1, y1, z1), iso.p(x1, y1, z), iso.p(x, y1, z)], Some(cor(tema.corpo, 1.0)), l, esp);
    poligono_esp(w, &[iso.p(x, y, z1), iso.p(x1, y, z1), iso.p(x1, y1, z1), iso.p(x, y1, z1)], Some(cor(tema.tampo, 1.0)), l, esp);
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
fn cilindro(w: &mut Window, iso: &Iso, tema: Tema, (cx, cy, z0): (f32, f32, f32), r: f32, h: f32, tampa_em_cima: bool) {
    let esp = if tema.claro { 1.3 } else { 1.0 };
    let mut lado = arco_z(iso, (cx, cy, z0), r, A_DIR, A_ESQ);
    lado.extend(arco_z(iso, (cx, cy, z0 + h), r, A_ESQ, A_DIR));
    poligono_esp(w, &lado, Some(cor(tema.corpo, 1.0)), Some(cor(tema.linha, 1.0)), esp);
    let zt = if tampa_em_cima { z0 + h } else { z0 };
    poligono_esp(w, &anel_z(iso, cx, cy, zt, r), Some(cor(tema.tampo, 1.0)), Some(cor(tema.linha, 1.0)), esp);
}

fn fonte_cena(weight: FontWeight) -> Font {
    let mut f = gpui::font(FONTE);
    f.weight = weight;
    f
}

/// desenha texto vetorial alinhado pela esquerda (`alinhar_dir = false`) ou direita (`true`), centralizado em `yc`
fn texto_cena(w: &mut Window, cx: &mut App, txt: String, x: Pixels, yc: Pixels, tam: f32, weight: FontWeight, c: Hsla, alinhar_dir: bool) {
    let run = TextRun {
        len: txt.len(),
        font: fonte_cena(weight),
        color: c,
        background_color: None,
        underline: None,
        strikethrough: None,
    };
    let shaped = w.text_system().shape_line(SharedString::from(txt), px(tam), &[run], None);
    let lh = px(tam * 1.25);
    let ox = if alinhar_dir { x - shaped.width } else { x };
    let oy = yc - lh / 2.0;
    let _ = shaped.paint(point(ox, oy), lh, w, cx);
}

/// pílula com fundo sólido e texto centralizado em `(xc, yc)` (ou ancorada à esquerda/direita)
fn pilula(w: &mut Window, cx: &mut App, txt: String, x_ancora: Pixels, yc: Pixels, larg: f32, alt: f32, tam: f32, bg: Hsla, fg: Hsla, ancorar_dir: bool) {
    let bx = if ancorar_dir { x_ancora - px(larg) } else { x_ancora };
    let by = yc - px(alt / 2.0);
    w.paint_quad(quad(
        Bounds::new(point(bx, by), size(px(larg), px(alt))),
        px(5.),
        bg,
        px(0.),
        bg,
        BorderStyle::Solid,
    ));
    let run = TextRun {
        len: txt.len(),
        font: fonte_cena(FontWeight::BOLD),
        color: fg,
        background_color: None,
        underline: None,
        strikethrough: None,
    };
    let shaped = w.text_system().shape_line(SharedString::from(txt), px(tam), &[run], None);
    let lh = px(tam * 1.25);
    let tx = bx + (px(larg) - shaped.width) / 2.0;
    let ty = yc - lh / 2.0;
    let _ = shaped.paint(point(tx, ty), lh, w, cx);
}

pub fn desenhar_cena(w: &mut Window, cx: &mut App, b: Bounds<Pixels>, c: Cena, tema: Tema) {
    let z_topo = BASE_H + TUBO_CM as f32;
    let iso = Iso::enquadrar(b, 18.0, 18.0, z_topo + 4.0, 0.08);
    let rb = BOLA_CM as f32 / 2.0;
    let acesa = c.pwm / 255.0;
    let det = cor(tema.detalhe, 1.0);
    let lin = cor(tema.linha, 1.0);
    let esp = if tema.claro { 1.3 } else { 1.0 };

    // chapa de base
    caixa(w, &iso, tema, (0.0, 0.0, 0.0), (18.0, 18.0, CHAPA_H));

    // caixa do ventilador: grade de ventilação na frente, bocal circular no topo
    caixa(w, &iso, tema, (2.0, 2.0, CHAPA_H), (14.0, 14.0, CAIXA_H));
    for i in 0..5 {
        let z = CHAPA_H + 1.6 + i as f32 * 1.2;
        linha_esp(w, &[iso.p(4.0, 16.0, z), iso.p(14.0, 16.0, z)], det, false, esp);
        linha_esp(w, &[iso.p(16.0, 4.0, z), iso.p(16.0, 14.0, z)], det, false, esp);
    }
    for (x, y) in [(3.2, 3.2), (14.8, 3.2), (14.8, 14.8), (3.2, 14.8)] {
        poligono_esp(w, &anel_z(&iso, x, y, BASE_H, 0.45), None, Some(det), esp); // parafusos
    }
    // hélice dentro do bocal: pás âmbar conforme o PWM
    poligono_esp(w, &anel_z(&iso, CX, CY, BASE_H, R_TUBO), Some(cor(tema.pagina, 1.0)), Some(lin), esp);
    for k in 0..7 {
        let a = c.fase_helice + k as f32 * TAU / 7.0;
        let pa = [
            iso.p(CX + 1.0 * a.cos(), CY + 1.0 * a.sin(), BASE_H),
            iso.p(CX + 3.8 * (a + 0.25).cos(), CY + 3.8 * (a + 0.25).sin(), BASE_H),
            iso.p(CX + 3.8 * (a + 0.6).cos(), CY + 3.8 * (a + 0.6).sin(), BASE_H),
        ];
        let (a_fill, a_stroke) = if tema.claro {
            (0.18 + 0.62 * acesa, 0.45 + 0.55 * acesa)
        } else {
            (0.08 + 0.5 * acesa, 0.25 + 0.6 * acesa)
        };
        poligono_esp(w, &pa, Some(cor(tema.ambar, a_fill)), Some(cor(tema.ambar, a_stroke)), esp);
    }
    poligono_esp(w, &anel_z(&iso, CX, CY, BASE_H, 1.0), Some(cor(tema.tampo, 1.0)), Some(lin), esp);

    // tubo: metade de trás dos aros
    linha_esp(w, &arco_z(&iso, (CX, CY, BASE_H), R_TUBO, A_ESQ, A_DIR + TAU), det, false, esp);
    linha_esp(w, &arco_z(&iso, (CX, CY, z_topo), R_TUBO, A_ESQ, A_DIR + TAU), det, false, esp);

    // fluxo de ar
    let fios = [(-2.2, -1.0, 0.0), (1.8, -2.0, 0.37), (-1.0, 2.4, 0.71), (2.5, 1.5, 0.13), (0.0, 0.0, 0.55), (-2.8, 1.2, 0.9)];
    for (dx, dy, f) in fios {
        for n in 0..3 {
            let z = BASE_H + ((f + n as f32 / 3.0) * TUBO_CM as f32 + c.fase_ar).rem_euclid(TUBO_CM as f32 - 4.0);
            let a_fluxo = if tema.claro { 0.25 + 0.55 * acesa } else { 0.15 + 0.35 * acesa };
            linha_esp(w, &[iso.p(CX + dx, CY + dy, z), iso.p(CX + dx, CY + dy, z + 1.5)], cor(tema.fluxo, a_fluxo), false, if tema.claro { 1.5 } else { 1.0 });
        }
    }

    // referência: metade de trás do aro
    let zr = BASE_H + c.r + BOLA_CM as f32; // anel no topo da bola quando h = ref (ref do firmware = base)
    linha_esp(
        w,
        &arco_z(&iso, (CX, CY, zr), R_TUBO + 0.4, A_ESQ, A_DIR + TAU),
        cor(tema.referencia, if tema.claro { 0.65 } else { 0.55 }),
        true,
        if tema.claro { 2.0 } else { 1.2 },
    );

    // fantasma: altura medida na bancada (planta real = âmbar)
    if let Some(hb) = c.hb {
        let pc = iso.p(CX, CY, BASE_H + hb + rb);
        linha_esp(w, &circulo(pc, rb * iso.s), cor(tema.ambar, 0.95), true, if tema.claro { 2.4 } else { 1.4 });
    }

    // bola de isopor: contorno verde quando está na faixa ±tol, azul (simulado) fora da faixa
    let pc = iso.p(CX, CY, BASE_H + c.h + rb);
    let na_faixa = ((c.r - c.h).abs() as f64) <= TOL_CM;
    let cor_bola_borda = if na_faixa { tema.ok } else { tema.simulado };
    let bola_esp = if tema.claro { if na_faixa { 2.6 } else { 2.0 } } else if na_faixa { 1.8 } else { 1.3 };
    poligono_esp(w, &circulo(pc, rb * iso.s), Some(cor(tema.bola, 1.0)), Some(cor(cor_bola_borda, 1.0)), bola_esp);
    linha_esp(w, &arco_z(&iso, (CX, CY, BASE_H + c.h + rb), rb * 0.99, A_DIR, A_ESQ), det, false, esp); // equador
    let brilho_bola: Vec<_> = (0..12)
        .map(|i| {
            let a = PI * 1.05 + i as f32 / 11.0 * 0.5 * PI;
            point(pc.x + px(rb * iso.s * 0.7 * a.cos()), pc.y + px(rb * iso.s * 0.7 * a.sin()))
        })
        .collect();
    if tema.claro {
        linha_esp(w, &brilho_bola, cor(tema.detalhe, 0.85), false, 1.4);
    } else {
        linha(w, &brilho_bola, cor(tema.vivo, 0.55), false);
    }

    // pulso do ultrassônico até o topo medido
    let fase = (c.t * 10.0).fract();
    let a_pulso = if tema.claro { 0.35 + 0.5 * (1.0 - fase) } else { 0.15 + 0.35 * (1.0 - fase) };
    linha_esp(
        w,
        &[iso.p(CX, CY, z_topo), iso.p(CX, CY, BASE_H + c.medida + BOLA_CM as f32)],
        cor(tema.simulado, a_pulso),
        true,
        if tema.claro { 1.8 } else { 1.2 },
    );

    // tubo: superfície da frente (acrílico), silhuetas, aros e régua
    let mut frente = arco_z(&iso, (CX, CY, BASE_H), R_TUBO, A_DIR, A_ESQ);
    frente.extend(arco_z(&iso, (CX, CY, z_topo), R_TUBO, A_ESQ, A_DIR));
    poligono(w, &frente, Some(cor(tema.acrilico, tema.acrilico_a)), None);
    let em = |a: f32, z: f32| iso.p(CX + R_TUBO * a.cos(), CY + R_TUBO * a.sin(), z);
    linha_esp(w, &[em(A_ESQ, BASE_H), em(A_ESQ, z_topo)], lin, false, esp);
    linha_esp(w, &[em(A_DIR, BASE_H), em(A_DIR, z_topo)], lin, false, esp);
    linha_esp(w, &[em(2.0, BASE_H + 2.0), em(2.0, z_topo - 2.0)], cor(tema.reflexo, tema.reflexo_a), false, if tema.claro { 2.0 } else { 1.0 }); // reflexo
    linha_esp(w, &arco_z(&iso, (CX, CY, BASE_H), R_TUBO, A_DIR, A_ESQ), lin, false, esp);
    poligono_esp(w, &anel_z(&iso, CX, CY, z_topo, R_TUBO), None, Some(lin), esp);
    for cm in (5..=(ALTURA_MAX as i32)).step_by(5) {
        let z = BASE_H + BOLA_CM as f32 + cm as f32;
        let larg = if cm % 10 == 0 { 0.45 } else { 0.22 };
        let traco_regua = if tema.claro && cm % 10 == 0 { 1.6 } else { esp };
        linha_esp(w, &arco_z(&iso, (CX, CY, z), R_TUBO, 0.25 - larg, 0.25 + larg), cor(tema.linha, if tema.claro { 0.85 } else { 0.7 }), false, traco_regua);
    }
    // referência: metade da frente do aro (no topo da bola) e etiqueta à esquerda do tubo
    linha_esp(w, &arco_z(&iso, (CX, CY, zr), R_TUBO + 0.4, A_DIR, A_ESQ), cor(tema.referencia, 1.0), false, if tema.claro { 2.8 } else { 1.6 });
    let m_esq = iso.p(CX + (R_TUBO + 0.4) * A_ESQ.cos(), CY + (R_TUBO + 0.4) * A_ESQ.sin(), zr);
    poligono(w, &[m_esq, point(m_esq.x - px(11.), m_esq.y - px(5.5)), point(m_esq.x - px(11.), m_esq.y + px(5.5))], Some(cor(tema.referencia, 1.0)), None);
    pilula(
        w,
        cx,
        format!("ref {:4.1} cm", c.r),
        m_esq.x - px(13.),
        m_esq.y,
        102.,
        24.,
        13.,
        cor(tema.referencia, 1.0),
        cor(0xffffff, 1.0),
        true,
    );

    // régua vertical graduada (0–43 cm) à direita do tubo, alinhada exatamente ao TOPO da bola
    let x_dir_tubo = em(A_DIR, BASE_H).x;
    let x_regua = x_dir_tubo + px(34.);
    let regua_w = px(14.);
    let h_max = ALTURA_MAX as f32;
    let y_cm = |cm: f32| iso.p(CX, CY, BASE_H + BOLA_CM as f32 + cm).y;
    let y0 = y_cm(0.0);
    let ymax = y_cm(h_max);

    // corpo da régua (à direita do eixo x_regua)
    w.paint_quad(quad(
        Bounds::new(point(x_regua, ymax - px(2.)), size(regua_w, (y0 - ymax) + px(4.))),
        px(3.),
        cor(tema.painel, 1.0),
        px(1.),
        cor(tema.detalhe, 1.0),
        BorderStyle::Solid,
    ));

    // faixa de tolerância ±1 cm na régua (em torno da referência no topo da bola)
    let r_inf = (c.r - TOL_CM as f32).clamp(0.0, h_max);
    let r_sup = (c.r + TOL_CM as f32).clamp(0.0, h_max);
    let y_rinf = y_cm(r_inf);
    let y_rsup = y_cm(r_sup);
    w.paint_quad(quad(
        Bounds::new(point(x_regua + px(1.), y_rsup), size(regua_w - px(2.), (y_rinf - y_rsup).max(px(2.)))),
        px(1.),
        cor(tema.ok, if tema.claro { 0.24 } else { 0.3 }),
        px(0.),
        cor(tema.ok, 0.0),
        BorderStyle::Solid,
    ));
    linha_esp(w, &[point(x_regua + regua_w - px(1.5), y_rsup), point(x_regua + regua_w - px(1.5), y_rinf)], cor(tema.ok, 0.9), false, 2.5);

    // eixo principal da régua (borda esquerda, voltada para o tubo)
    linha_esp(w, &[point(x_regua, ymax), point(x_regua, y0)], cor(tema.linha, 0.95), false, if tema.claro { 1.8 } else { 1.3 });

    // unidade "cm" no topo da régua
    texto_cena(w, cx, "cm".into(), x_regua + px(2.), ymax - px(15.), 12.5, FontWeight::BOLD, cor(tema.linha, 1.0), false);

    // posição vertical da altura atual (topo da bola) para evitar colisão de rótulos
    let y_h = y_cm(c.h.clamp(0.0, h_max));
    let mostrar_5 = (y0 - ymax) >= px(280.);

    // ticks de 0 a 43 cm e números à direita da régua
    for cm in 0..=(ALTURA_MAX as i32) {
        let y = y_cm(cm as f32);
        let (comp, esp_t, cor_t) = if cm % 10 == 0 || cm == ALTURA_MAX as i32 {
            (13.0, if tema.claro { 1.8 } else { 1.4 }, cor(tema.vivo, 0.95))
        } else if cm % 5 == 0 {
            (8.5, if tema.claro { 1.4 } else { 1.1 }, cor(tema.linha, 0.95))
        } else {
            (4.5, 1.0, cor(tema.detalhe, 0.95))
        };
        linha_esp(w, &[point(x_regua, y), point(x_regua + px(comp), y)], cor_t, false, esp_t);

        let perto_pilula = (y - y_h).abs() < px(16.);
        if !perto_pilula {
            if cm % 10 == 0 {
                texto_cena(w, cx, format!("{cm}"), x_regua + regua_w + px(6.), y, 13.5, FontWeight::SEMIBOLD, cor(tema.vivo, 0.95), false);
            } else if cm == ALTURA_MAX as i32 {
                // evita colidir com o rótulo 40 caso a janela seja baixa
                if (y_cm(40.0) - y).abs() >= px(16.) {
                    texto_cena(w, cx, format!("{cm}"), x_regua + regua_w + px(6.), y, 12.0, FontWeight::SEMIBOLD, cor(tema.linha, 0.9), false);
                }
            } else if cm % 5 == 0 && mostrar_5 {
                texto_cena(w, cx, format!("{cm}"), x_regua + regua_w + px(6.), y, 11.5, FontWeight::NORMAL, cor(tema.linha, 0.8), false);
            }
        }
    }

    // marcador carmim da referência na régua (lado esquerdo do eixo, alinhado ao anel carmim)
    let y_r = y_cm(c.r.clamp(0.0, h_max));
    poligono(
        w,
        &[point(x_regua, y_r), point(x_regua - px(8.), y_r - px(4.5)), point(x_regua - px(8.), y_r + px(4.5))],
        Some(cor(tema.referencia, 1.0)),
        None,
    );

    // marcador opcional da altura real (Arduino / replay) na régua (topo da bola real)
    if let Some(hb) = c.hb {
        let y_hb = y_cm(hb.clamp(0.0, h_max));
        linha_esp(w, &[point(x_dir_tubo, y_hb), point(x_regua, y_hb)], cor(tema.ambar, 0.75), true, 1.5);
        poligono(
            w,
            &[point(x_regua, y_hb), point(x_regua - px(7.), y_hb - px(4.)), point(x_regua - px(7.), y_hb + px(4.))],
            Some(cor(tema.ambar, 1.0)),
            None,
        );
    }

    // linha guia do topo da bola até a régua + ponteiro e pílula dinâmica da medida atual
    let cor_medida = cor(cor_bola_borda, 1.0);
    linha_esp(w, &[point(x_dir_tubo, y_h), point(x_regua, y_h)], cor(cor_bola_borda, if tema.claro { 0.75 } else { 0.8 }), true, 1.5);
    poligono(
        w,
        &[point(x_regua, y_h), point(x_regua + px(9.), y_h - px(5.)), point(x_regua + px(9.), y_h + px(5.))],
        Some(cor_medida),
        None,
    );
    pilula(
        w,
        cx,
        format!("{:4.1} cm", c.h),
        x_regua + regua_w + px(4.),
        y_h,
        74.,
        24.,
        13.5,
        cor_medida,
        cor(0xffffff, 1.0),
        false,
    );

    // tampa do tubo com o HC-SR04 de kit (45×20 mm, latas Ø16 mm) deitado; as latas olham para dentro do tubo
    let tampa_h = 1.4;
    cilindro(w, &iso, tema, (CX, CY, z_topo), R_TUBO + 0.5, tampa_h, true);
    poligono_esp(w, &anel_z(&iso, CX, CY, z_topo + tampa_h, R_TUBO - 0.2), None, Some(det), esp); // borda interna
    let zp = z_topo + tampa_h;
    caixa(w, &iso, tema, (CX - 2.25, CY - 1.0, zp), (4.5, 2.0, 0.16)); // placa
    let zt = zp + 0.16;
    for dx in [-1.3f32, 1.3] {
        poligono_esp(w, &anel_z(&iso, CX + dx, CY + 0.1, zt, 0.8), Some(cor(tema.corpo, 1.0)), Some(lin), esp); // lata
        poligono_esp(w, &anel_z(&iso, CX + dx, CY + 0.1, zt, 0.5), None, Some(det), esp); // tela
    }
    caixa(w, &iso, tema, (CX - 0.4, CY - 0.1, zt), (0.8, 0.3, 0.25)); // cristal
    for i in 0..4 {
        caixa(w, &iso, tema, (CX - 1.2 + i as f32 * 0.7, CY - 0.9, zt), (0.2, 0.2, 0.6)); // VCC TRIG ECHO GND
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
        linha_esp(w, &fio, cor(if i == 2 { tema.ambar } else { tema.linha }, if i == 2 { 0.85 } else { 0.9 }), false, esp);
    }
    // conector de 4 vias
    let con = no_raio(a0, r_con, BASE_H);
    caixa(w, &iso, tema, (con.0 - 0.8, con.1 - 0.8, BASE_H), (1.6, 1.6, 0.5));
}

// ---------------------------------------------------------------------------- gráficos
pub struct Serie {
    pub pts: Vec<(f64, f64)>,
    pub cor: Hsla,
    pub tracejada: bool,
}

pub fn grafico(series: Vec<Serie>, (y0, y1): (f64, f64), (t0, t1): (f64, f64), faixa: Option<f64>, cursor: Option<f64>, tema: Tema) -> impl IntoElement {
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
                poligono(w, &p, Some(cor(tema.ok, if tema.claro { 0.13 } else { 0.14 })), None);
                let borda = cor(tema.ok, if tema.claro { 0.5 } else { 0.45 });
                linha_esp(w, &[map(t0, f), map(t1, f)], borda, true, 1.2);
                linha_esp(w, &[map(t0, -f), map(t1, -f)], borda, true, 1.2);
            }
            for k in 0..=4 {
                let v = y0 + (y1 - y0) * k as f64 / 4.0;
                let zero = y0 < 0.0 && y1 > 0.0 && v.abs() < 1e-6;
                let c_grade = if zero {
                    cor(tema.linha, if tema.claro { 0.45 } else { 0.5 })
                } else {
                    cor(tema.detalhe, if tema.claro { 0.75 } else { 0.6 })
                };
                linha_esp(w, &[map(t0, v), map(t1, v)], c_grade, false, if zero { 1.3 } else { 1.0 });
            }
            for s in series {
                let p: Vec<_> = s.pts.iter().map(|&(t, v)| map(t, v)).collect();
                let esp = if tema.claro {
                    if s.tracejada { 2.2 } else { 2.6 }
                } else if s.tracejada {
                    1.5
                } else {
                    2.0
                };
                linha_esp(w, &p, s.cor, s.tracejada, esp);
            }
            if let Some(tc) = cursor {
                linha_esp(w, &[map(tc, y0), map(tc, y1)], cor(tema.vivo, if tema.claro { 0.9 } else { 0.7 }), false, if tema.claro { 2.0 } else { 1.4 });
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
