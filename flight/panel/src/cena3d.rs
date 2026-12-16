//! Mapa 3D da sala: chão com grade, eixos, estações Lighthouse (com o campo de visão), os drones com o modelo do
//! Crazyflie na pose estimada, rastro, alvo e linhas de visada drone ↔ estação. Desenho por software em GPUI
//! (projeção + pintor), sem OpenGL. Assinaturas públicas fixas (contrato com a interface).

use crate::estado::{Estacao, V3};
use crate::malha::Modelo;
use crate::tema::{FONTE, Tema, cor};
use gpui::{
    App, Bounds, ContentMask, FontWeight, Hsla, IntoElement, Path, PathBuilder, Pixels, Point,
    Rgba, SharedString, Styled, TextRun, Window, canvas, point, px,
};
use std::cell::RefCell;
use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::rc::Rc;

type P3 = [f32; 3];

const ELEV_MIN: f32 = -0.1;
const ELEV_MAX: f32 = FRAC_PI_2 - 0.001;
const DIST_MIN: f32 = 0.5;
const DIST_MAX: f32 = 30.0;
/// tan(meio campo vertical) da câmera em perspectiva (50°).
const TAN_FOV: f32 = 0.466_307_66;
/// Plano próximo, m.
const PERTO: f32 = 0.05;
/// Campo de visão do Lighthouse V2: tan(150°/2) na horizontal, tan(110°/2) na vertical.
const LH_TAN_H: f32 = 3.732_051;
const LH_TAN_V: f32 = 1.428_148;
/// Comprimento das arestas do cone de visão desenhado, m.
const LH_ALCANCE: f32 = 1.0;
/// Luz fixa no mundo (de cima, um pouco de -x -y).
const LUZ: P3 = [-0.326_860_2, -0.466_943_1, 0.821_668_3];
const EIXO_X: u32 = 0xef4444;
const EIXO_Y: u32 = 0x22c55e;
const EIXO_Z: u32 = 0x3b82f6;

// ---------------------------------------------------------------------------- vetores
fn soma(a: P3, b: P3) -> P3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: P3, b: P3) -> P3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn mul(a: P3, k: f32) -> P3 {
    [a[0] * k, a[1] * k, a[2] * k]
}
fn esc(a: P3, b: P3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn unit(a: P3) -> P3 {
    let n = esc(a, a).sqrt();
    if n > 0.0 { mul(a, 1.0 / n) } else { a }
}
fn f3(v: V3) -> P3 {
    [v[0] as f32, v[1] as f32, v[2] as f32]
}
fn rgb3(hex: u32) -> P3 {
    [
        ((hex >> 16) & 0xff) as f32 / 255.0,
        ((hex >> 8) & 0xff) as f32 / 255.0,
        (hex & 0xff) as f32 / 255.0,
    ]
}

/// Rotação corpo → mundo Rz(ψ) Ry(θ) Rx(φ), att = [φ, θ, ψ] (θ > 0 nariz para baixo). Linhas da matriz.
fn rotacao(att: V3) -> [P3; 3] {
    let (sf, cf) = (att[0] as f32).sin_cos();
    let (st, ct) = (att[1] as f32).sin_cos();
    let (sp, cp) = (att[2] as f32).sin_cos();
    [
        [cp * ct, cp * st * sf - sp * cf, cp * st * cf + sp * sf],
        [sp * ct, sp * st * sf + cp * cf, sp * st * cf - cp * sf],
        [-st, ct * sf, ct * cf],
    ]
}
fn aplicar(r: &[P3; 3], v: P3) -> P3 {
    [esc(r[0], v), esc(r[1], v), esc(r[2], v)]
}
/// A matriz da estação (como na cflib: rot[i][j], colunas = eixos da estação no mundo).
fn rot_estacao(e: &Estacao) -> [P3; 3] {
    [f3(e.rot[0]), f3(e.rot[1]), f3(e.rot[2])]
}

// ---------------------------------------------------------------------------- câmera
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera {
    /// rad, em torno de z, a partir de +x.
    pub azimute: f32,
    /// rad acima do plano do chão.
    pub elevacao: f32,
    /// m do alvo (com `ortho`, a meia-altura visível).
    pub distancia: f32,
    pub alvo: [f32; 3],
    pub ortho: bool,
}

impl Camera {
    pub fn iso() -> Self {
        Self {
            azimute: -0.785,
            elevacao: 0.615,
            distancia: 6.0,
            alvo: [0.0, 0.0, 0.8],
            ortho: false,
        }
    }
    pub fn topo() -> Self {
        Self {
            azimute: -FRAC_PI_2,
            elevacao: ELEV_MAX,
            distancia: 2.6,
            alvo: [0.0, 0.0, 0.0],
            ortho: true,
        }
    }
    pub fn frente() -> Self {
        Self {
            azimute: -FRAC_PI_2,
            elevacao: 0.0,
            distancia: 1.9,
            alvo: [0.0, 0.0, 1.2],
            ortho: true,
        }
    }
    pub fn lado() -> Self {
        Self {
            azimute: 0.0,
            elevacao: 0.0,
            distancia: 1.9,
            alvo: [0.0, 0.0, 1.2],
            ortho: true,
        }
    }
    /// Arrasto do mouse em px: gira a câmera.
    pub fn orbitar(&mut self, dx: f32, dy: f32) {
        let a = self.azimute - dx * 0.008;
        self.azimute = (a + PI).rem_euclid(TAU) - PI;
        self.elevacao = (self.elevacao + dy * 0.008).clamp(ELEV_MIN, ELEV_MAX);
    }
    /// fator > 1 aproxima.
    pub fn zoom(&mut self, fator: f32) {
        if fator.is_finite() && fator > 0.0 {
            self.distancia = (self.distancia / fator).clamp(DIST_MIN, DIST_MAX);
        }
    }
    /// Arrasto com o botão direito / shift em px: desloca o alvo no plano da tela.
    pub fn deslocar(&mut self, dx: f32, dy: f32) {
        // m por px no alvo, para uma tela de ~700 px de altura
        let k = self.distancia
            * if self.ortho {
                0.0029
            } else {
                2.0 * TAN_FOV / 700.0
            };
        let (_, r, u) = self.base();
        self.alvo = soma(self.alvo, soma(mul(r, -dx * k), mul(u, dy * k)));
    }
    /// (alvo → olho, direita, cima), unitários.
    fn base(&self) -> (P3, P3, P3) {
        let (sa, ca) = self.azimute.sin_cos();
        let (se, ce) = self.elevacao.sin_cos();
        let e = [ce * ca, ce * sa, se];
        let r = [-sa, ca, 0.0];
        let u = [
            e[1] * r[2] - e[2] * r[1],
            e[2] * r[0] - e[0] * r[2],
            e[0] * r[1] - e[1] * r[0],
        ];
        (e, r, u)
    }
}

/// Projeção da câmera sobre um retângulo da janela.
#[derive(Clone, Copy)]
struct Proj {
    olho: P3,
    /// alvo → olho (a direção de vista é o oposto).
    e: P3,
    r: P3,
    u: P3,
    escala: f32,
    cx: f32,
    cy: f32,
    ortho: bool,
}

impl Proj {
    fn new(c: &Camera, b: Bounds<Pixels>) -> Self {
        let (e, r, u) = c.base();
        let (w, h) = (f32::from(b.size.width), f32::from(b.size.height).max(1.0));
        // em orto o olho recua, para todo ponto da cena ter profundidade positiva
        let recuo = if c.ortho {
            c.distancia + 50.0
        } else {
            c.distancia
        };
        Proj {
            olho: soma(c.alvo, mul(e, recuo)),
            e,
            r,
            u,
            escala: if c.ortho {
                h / 2.0 / c.distancia
            } else {
                h / 2.0 / TAN_FOV
            },
            cx: f32::from(b.origin.x) + w / 2.0,
            cy: f32::from(b.origin.y) + h / 2.0,
            ortho: c.ortho,
        }
    }
    /// Coordenadas de câmera: [direita, cima, profundidade].
    fn cam(&self, p: P3) -> P3 {
        let q = sub(p, self.olho);
        [esc(q, self.r), esc(q, self.u), -esc(q, self.e)]
    }
    fn tela_c(&self, c: P3) -> Option<(f32, f32)> {
        if self.ortho {
            return Some((self.cx + c[0] * self.escala, self.cy - c[1] * self.escala));
        }
        if c[2] < PERTO {
            return None;
        }
        let k = self.escala / c[2];
        Some((self.cx + c[0] * k, self.cy - c[1] * k))
    }
    fn tela(&self, p: P3) -> Option<(f32, f32)> {
        self.tela_c(self.cam(p))
    }
    fn px_por_m(&self, prof: f32) -> f32 {
        if self.ortho {
            self.escala
        } else {
            self.escala / prof.max(PERTO)
        }
    }
    /// Direção do ponto para o olho (para a iluminação de duas faces).
    fn para_olho(&self, p: P3) -> P3 {
        if self.ortho {
            self.e
        } else {
            sub(self.olho, p)
        }
    }
}

// ---------------------------------------------------------------------------- recorte no plano próximo
fn corta(a: P3, b: P3) -> P3 {
    let t = (PERTO - a[2]) / (b[2] - a[2]);
    soma(a, mul(sub(b, a), t))
}

/// Segmento em coordenadas de câmera, recortado no plano próximo.
fn seg_cam(pr: &Proj, a: P3, b: P3) -> Option<((f32, f32), (f32, f32))> {
    if pr.ortho {
        return Some((pr.tela_c(a)?, pr.tela_c(b)?));
    }
    let (a, b) = match (a[2] >= PERTO, b[2] >= PERTO) {
        (true, true) => (a, b),
        (false, false) => return None,
        (true, false) => (a, corta(a, b)),
        (false, true) => (corta(a, b), b),
    };
    Some((pr.tela_c(a)?, pr.tela_c(b)?))
}

/// Polígono do mundo → pontos na tela, recortado no plano próximo (Sutherland–Hodgman).
fn poli_tela(pr: &Proj, pts: &[P3], saida: &mut Vec<Px>) {
    saida.clear();
    let n = pts.len();
    for i in 0..n {
        let a = pr.cam(pts[i]);
        let b = pr.cam(pts[(i + 1) % n]);
        if pr.ortho {
            saida.extend(pr.tela_c(a));
            continue;
        }
        let (va, vb) = (a[2] >= PERTO, b[2] >= PERTO);
        if va {
            saida.extend(pr.tela_c(a));
        }
        if va != vb {
            saida.extend(pr.tela_c(corta(a, b)));
        }
    }
}

// ---------------------------------------------------------------------------- lista de desenho
/// Ponto na tela, px da janela.
pub(crate) type Px = (f32, f32);

/// Comandos de desenho já projetados. A geometria vira esta lista; `executar` a pinta em GPUI (e a demonstração
/// a rasteriza na CPU para conferir a imagem sem captura de tela).
pub(crate) enum Cmd {
    /// Triângulos (3 pontos cada) de uma só cor, num caminho.
    Tris { v: Vec<Px>, cor: Hsla },
    /// Polilinhas de mesma cor e espessura.
    Traco {
        linhas: Vec<Vec<Px>>,
        esp: f32,
        tracejado: bool,
        cor: Hsla,
    },
    /// Texto centrado em (x, y).
    Texto {
        txt: String,
        x: f32,
        y: f32,
        tam: f32,
        negrito: bool,
        cor: Hsla,
    },
}

#[derive(Default)]
pub(crate) struct Lista {
    pub cmds: Vec<Cmd>,
    /// quantos comandos são o fundo (chão e eixos)
    pub fundo: usize,
}

impl Lista {
    /// Polígono convexo preenchido, em leque.
    fn leque(&mut self, pts: &[Px], cor: Hsla) {
        if pts.len() < 3 {
            return;
        }
        let mut v = Vec::with_capacity(3 * (pts.len() - 2));
        for i in 1..pts.len() - 1 {
            v.extend([pts[0], pts[i], pts[i + 1]]);
        }
        self.cmds.push(Cmd::Tris { v, cor });
    }
    fn traco(&mut self, t: Tracos, cor: Hsla) {
        if !t.linhas.is_empty() {
            self.cmds.push(Cmd::Traco {
                linhas: t.linhas,
                esp: t.esp,
                tracejado: t.tracejado,
                cor,
            });
        }
    }
    fn texto(&mut self, txt: String, (x, y): Px, tam: f32, negrito: bool, cor: Hsla) {
        self.cmds.push(Cmd::Texto {
            txt,
            x,
            y,
            tam,
            negrito,
            cor,
        });
    }
}

fn pt((x, y): Px) -> Point<Pixels> {
    point(px(x), px(y))
}

/// Pinta a lista na janela.
fn executar(w: &mut Window, cx: &mut App, lista: Lista) {
    let st = (point(0., 1.), point(0., 1.), point(0., 1.));
    for c in lista.cmds {
        match c {
            Cmd::Tris { v, cor } => {
                if v.len() < 3 {
                    continue;
                }
                // triângulos direto no caminho, sem tesselação
                let mut p = Path::new(pt(v[0]));
                for t in v.as_chunks::<3>().0 {
                    p.push_triangle((pt(t[0]), pt(t[1]), pt(t[2])), st);
                }
                w.paint_path(p, cor);
            }
            Cmd::Traco {
                linhas,
                esp,
                tracejado,
                cor,
            } => {
                let mut b = PathBuilder::stroke(px(esp));
                if tracejado {
                    b = b.dash_array(&[px(TRACO), px(VAO)]);
                }
                for l in &linhas {
                    if let Some((p0, resto)) = l.split_first() {
                        b.move_to(pt(*p0));
                        for q in resto {
                            b.line_to(pt(*q));
                        }
                    }
                }
                if let Ok(p) = b.build() {
                    w.paint_path(p, cor);
                }
            }
            Cmd::Texto {
                txt,
                x,
                y,
                tam,
                negrito,
                cor,
            } => {
                let mut fonte = gpui::font(FONTE);
                fonte.weight = if negrito {
                    FontWeight::BOLD
                } else {
                    FontWeight::SEMIBOLD
                };
                let run = TextRun {
                    len: txt.len(),
                    font: fonte,
                    color: cor,
                    background_color: None,
                    underline: None,
                    strikethrough: None,
                };
                let linha =
                    w.text_system()
                        .shape_line(SharedString::from(txt), px(tam), &[run], None);
                let lh = tam * 1.25;
                let _ = linha.paint(
                    point(px(x) - linha.width / 2.0, px(y - lh / 2.0)),
                    px(lh),
                    w,
                    cx,
                );
            }
        }
    }
}

/// Tracejado, px.
pub(crate) const TRACO: f32 = 4.0;
pub(crate) const VAO: f32 = 3.5;

/// Traços (várias polilinhas) de mesma cor e espessura.
struct Tracos {
    linhas: Vec<Vec<Px>>,
    esp: f32,
    tracejado: bool,
}

impl Tracos {
    fn new(esp: f32, tracejado: bool) -> Self {
        Tracos {
            linhas: Vec::new(),
            esp,
            tracejado,
        }
    }
    fn seg(&mut self, pr: &Proj, a: P3, b: P3) {
        if let Some((p, q)) = seg_cam(pr, pr.cam(a), pr.cam(b)) {
            self.linhas.push(vec![p, q]);
        }
    }
    /// Polilinha (fechada: repete o primeiro ponto); quebra onde passa atrás da câmera.
    fn linha(&mut self, pr: &Proj, pts: &[P3], fechada: bool) {
        let n = pts.len();
        let mut atual: Vec<Px> = Vec::new();
        for j in 1..n + usize::from(fechada) {
            let (a, b) = (pr.cam(pts[j - 1]), pr.cam(pts[j % n]));
            match seg_cam(pr, a, b) {
                Some((p, q)) => {
                    let inteiro = pr.ortho || (a[2] >= PERTO && b[2] >= PERTO);
                    if atual.is_empty() {
                        atual.push(p);
                    }
                    atual.push(q);
                    if !inteiro {
                        self.linhas.push(std::mem::take(&mut atual));
                    }
                }
                None => {
                    if atual.len() >= 2 {
                        self.linhas.push(std::mem::take(&mut atual));
                    }
                    atual.clear();
                }
            }
        }
        if atual.len() >= 2 {
            self.linhas.push(atual);
        }
    }
    /// Polilinha já na tela.
    fn tela(&mut self, pts: &[Px], fechada: bool) {
        if pts.len() >= 2 {
            let mut l = pts.to_vec();
            if fechada {
                l.push(pts[0]);
            }
            self.linhas.push(l);
        }
    }
}

/// Círculo horizontal (plano z = centro[2]) no mundo.
fn anel(centro: P3, r: f32, n: usize) -> Vec<P3> {
    (0..n)
        .map(|i| {
            let a = i as f32 / n as f32 * TAU;
            [centro[0] + r * a.cos(), centro[1] + r * a.sin(), centro[2]]
        })
        .collect()
}

fn circulo_tela(c: Px, r: f32) -> Vec<Px> {
    (0..40)
        .map(|i| {
            let a = i as f32 / 40.0 * TAU;
            (c.0 + r * a.cos(), c.1 + r * a.sin())
        })
        .collect()
}

fn hsla(c: P3, a: f32) -> Hsla {
    Rgba {
        r: c[0].clamp(0.0, 1.0),
        g: c[1].clamp(0.0, 1.0),
        b: c[2].clamp(0.0, 1.0),
        a,
    }
    .into()
}

/// Lambert de duas faces com luz fixa: intensidade 0..1, quantizada para juntar triângulos em menos caminhos.
fn luz(n: P3, para_olho: P3, claro: bool) -> f32 {
    let n = if esc(n, para_olho) < 0.0 {
        mul(n, -1.0)
    } else {
        n
    };
    let l = esc(n, LUZ).max(0.0);
    let (amb, dif) = if claro { (0.50, 0.50) } else { (0.40, 0.62) };
    ((amb + dif * l) * 10.0).round() / 10.0
}

// ---------------------------------------------------------------------------- modelo do drone
/// Camadas de profundidade do pintor no modelo do drone.
const CAMADAS: usize = 6;

/// Triângulo projetado: profundidade, vértices na tela, cor quantizada (RGB 6 bits por canal).
#[derive(Clone, Copy)]
struct TriTela {
    prof: f32,
    v: [Px; 3],
    chave: u32,
}

thread_local! {
    static TRIS: RefCell<Vec<TriTela>> = const { RefCell::new(Vec::new()) };
}

fn chave_cor(c: P3) -> u32 {
    let q = |x: f32| ((x.clamp(0.0, 1.0) * 63.0).round() as u32) & 63;
    (q(c[0]) << 12) | (q(c[1]) << 6) | q(c[2])
}
fn cor_chave(k: u32) -> Hsla {
    let d = |s: u32| ((k >> s) & 63) as f32 / 63.0;
    hsla([d(12), d(6), d(0)], 1.0)
}

/// Velocidade visual reduzida para que as pás sejam distinguíveis na taxa de quadros do painel.
pub(crate) fn girar_helices(angulos: &mut [f32; 4], pwm: [f64; 4], dt: f32) -> bool {
    let mut girou = false;
    for (i, (angulo, pwm)) in angulos.iter_mut().zip(pwm).enumerate() {
        if pwm > 0.0 {
            let sentido = if i % 2 == 0 { 1.0 } else { -1.0 };
            let rad_s = 8.0 + 24.0 * (pwm as f32 / f32::from(u16::MAX)).clamp(0.0, 1.0);
            *angulo = (*angulo + sentido * rad_s * dt).rem_euclid(std::f32::consts::TAU);
            girou = true;
        }
    }
    girou
}

/// O modelo em `pos` com a atitude `att`, escala `s`, cores puxadas para `tinta`. Pintor: do fundo para a frente;
/// triângulos seguidos de mesma cor vão num só caminho.
#[allow(clippy::too_many_arguments)]
fn desenhar_modelo(
    l: &mut Lista,
    pr: &Proj,
    m: &Modelo,
    pos: P3,
    att: V3,
    s: f32,
    tinta: P3,
    claro: bool,
    helices: [f32; 4],
) {
    let r = rotacao(att);
    let giros = helices.map(f32::sin_cos);
    let mistura = if claro { 0.30 } else { 0.38 };
    TRIS.with_borrow_mut(|buf| {
        buf.clear();
        for t in &m.tris {
            let (v, n) = t.motor.map_or((t.v, t.n), |i| {
                let [x, y] = m.eixos_helices[i];
                let eixo = [x, y, 0.0];
                let (s, c) = giros[i];
                let girar = |[x, y, z]: P3| [c * x - s * y, s * x + c * y, z];
                (t.v.map(|p| soma(girar(sub(p, eixo)), eixo)), girar(t.n))
            });
            let mut cam = [[0.0; 3]; 3];
            let mut tela = [(0.0, 0.0); 3];
            let mut ok = true;
            for k in 0..3 {
                cam[k] = pr.cam(soma(pos, mul(aplicar(&r, v[k]), s)));
                match pr.tela_c(cam[k]) {
                    Some(q) => tela[k] = q,
                    None => ok = false,
                }
            }
            if !ok {
                continue;
            }
            let centro = soma(
                pos,
                mul(aplicar(&r, mul(soma(soma(v[0], v[1]), v[2]), 1.0 / 3.0)), s),
            );
            let i = luz(aplicar(&r, n), pr.para_olho(centro), claro);
            let base = soma(mul(t.cor, 1.0 - mistura), mul(tinta, mistura));
            buf.push(TriTela {
                prof: (cam[0][2] + cam[1][2] + cam[2][2]) / 3.0,
                v: tela,
                chave: chave_cor(mul(base, i)),
            });
        }
        buf.sort_unstable_by(|a, b| b.prof.total_cmp(&a.prof));
        // camadas de profundidade; dentro de cada uma, agrupa por cor (ordem estável): poucos caminhos por drone
        let por_camada = buf.len().div_ceil(CAMADAS).max(1);
        for camada in buf.chunks_mut(por_camada) {
            camada.sort_by_key(|t| t.chave);
        }
        let mut i = 0;
        while i < buf.len() {
            let k = buf[i].chave;
            let fim = ((i / por_camada) + 1) * por_camada;
            let mut v = Vec::new();
            while i < buf.len() && i < fim && buf[i].chave == k {
                v.extend(buf[i].v);
                i += 1;
            }
            l.cmds.push(Cmd::Tris {
                v,
                cor: cor_chave(k),
            });
        }
    });
}

// ---------------------------------------------------------------------------- cena
#[derive(Clone, Debug)]
pub struct DroneCena {
    pub nome: String,
    pub cor: u32,
    pub pos: V3,
    /// [φ, θ, ψ] rad, θ > 0 nariz para baixo.
    pub att: V3,
    pub rastro: Vec<V3>,
    pub alvo: Option<V3>,
    /// Máscara das estações vistas (bit i = estação de id i).
    pub estacoes_vistas: u32,
    pub selecionado: bool,
    pub voando: bool,
    pub angulos_helices: [f32; 4],
}

#[derive(Clone, Copy, Debug)]
pub struct OpcoesCena {
    /// 1 = tamanho real (9 cm); maior para enxergar a atitude na escala da sala.
    pub escala_drone: f32,
    pub raios: bool,
    pub rastro: bool,
}

/// Meio lado do chão: cobre as estações com margem, no mínimo 2 m, múltiplo de 0,5 m.
fn meio_lado(estacoes: &[Estacao]) -> f32 {
    let m = estacoes
        .iter()
        .map(|e| (e.origem[0].abs().max(e.origem[1].abs())) as f32 + 0.5)
        .fold(2.0, f32::max);
    (m * 2.0).ceil() / 2.0
}

fn chao(l: &mut Lista, pr: &Proj, estacoes: &[Estacao], tema: &Tema, buf: &mut Vec<Px>) {
    let m = meio_lado(estacoes);
    poli_tela(
        pr,
        &[[-m, -m, 0.0], [m, -m, 0.0], [m, m, 0.0], [-m, m, 0.0]],
        buf,
    );
    l.leque(buf, cor(tema.grade, if tema.claro { 0.28 } else { 0.32 }));
    let mut fina = Tracos::new(1.0, false);
    let mut metro = Tracos::new(if tema.claro { 1.3 } else { 1.1 }, false);
    let n = (m / 0.5).round() as i32;
    for i in -n..=n {
        let x = i as f32 * 0.5;
        let t = if i % 2 == 0 { &mut metro } else { &mut fina };
        t.seg(pr, [x, -m, 0.0], [x, m, 0.0]);
        t.seg(pr, [-m, x, 0.0], [m, x, 0.0]);
    }
    l.traco(fina, cor(tema.grade, 1.0));
    l.traco(metro, cor(tema.borda, if tema.claro { 0.9 } else { 0.8 }));
}

fn eixos(l: &mut Lista, pr: &Proj) {
    for (k, (hex, nome)) in [(EIXO_X, "x"), (EIXO_Y, "y"), (EIXO_Z, "z")]
        .into_iter()
        .enumerate()
    {
        let mut fim = [0.0; 3];
        fim[k] = 0.3;
        let mut t = Tracos::new(2.0, false);
        t.seg(pr, [0.0; 3], fim);
        l.traco(t, cor(hex, 1.0));
        fim[k] = 0.38;
        if let Some(p) = pr.tela(fim) {
            l.texto(nome.into(), p, 10.0, true, cor(hex, 1.0));
        }
    }
}

/// Caixa da estação (só as faces de frente), o eixo de vista e o cone de 150° × 110°.
fn estacao(l: &mut Lista, pr: &Proj, e: &Estacao, tema: &Tema, buf: &mut Vec<Px>) {
    let o = f3(e.origem);
    let r = rot_estacao(e);
    let mundo = |v: P3| soma(o, aplicar(&r, v));
    // cone de visão: 4 faces translúcidas e as arestas
    let cantos: Vec<P3> = [(1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0)]
        .iter()
        .map(|&(sy, sz)| mundo(mul(unit([1.0, sy * LH_TAN_H, sz * LH_TAN_V]), LH_ALCANCE)))
        .collect();
    let campo = cor(tema.info, if tema.claro { 0.07 } else { 0.08 });
    for i in 0..4 {
        poli_tela(pr, &[o, cantos[i], cantos[(i + 1) % 4]], buf);
        l.leque(buf, campo);
    }
    let mut arestas = Tracos::new(1.0, false);
    for i in 0..4 {
        arestas.seg(pr, o, cantos[i]);
        arestas.seg(pr, cantos[i], cantos[(i + 1) % 4]);
    }
    l.traco(
        arestas,
        cor(tema.info, if tema.claro { 0.45 } else { 0.35 }),
    );
    let mut eixo = Tracos::new(1.6, false);
    eixo.seg(pr, o, mundo([0.45, 0.0, 0.0]));
    l.traco(eixo, cor(tema.info, 0.85));
    // caixa ~ 9 × 11 × 8 cm, a lente em +x
    let h = [0.045, 0.055, 0.04];
    let corpo = rgb3(tema.texto2);
    let lente = rgb3(tema.info);
    let mut faces: Vec<(f32, [P3; 4], P3, P3)> = Vec::with_capacity(6);
    for k in 0..3 {
        for s in [-1.0f32, 1.0] {
            let (a, b) = ((k + 1) % 3, (k + 2) % 3);
            let mut c = [[0.0; 3]; 4];
            for (j, (ua, ub)) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
                .into_iter()
                .enumerate()
            {
                let mut v = [0.0; 3];
                v[k] = s * h[k];
                v[a] = ua * h[a];
                v[b] = ub * h[b];
                c[j] = mundo(v);
            }
            let mut nl = [0.0; 3];
            nl[k] = s;
            let n = aplicar(&r, nl);
            let centro = mundo(mul(nl, h[k]));
            if esc(n, pr.para_olho(centro)) <= 0.0 {
                continue;
            }
            let base = if k == 0 && s > 0.0 { lente } else { corpo };
            faces.push((pr.cam(centro)[2], c, n, base));
        }
    }
    faces.sort_unstable_by(|a, b| b.0.total_cmp(&a.0));
    for (_, c, n, base) in faces {
        poli_tela(pr, &c, buf);
        l.leque(buf, hsla(mul(base, luz(n, n, tema.claro)), 1.0));
        let mut borda = Tracos::new(0.8, false);
        borda.tela(buf, true);
        l.traco(borda, cor(tema.pagina, 0.35));
    }
}

/// Rastro, linha de prumo, sombra, raios das estações e alvo de um drone (antes dos objetos).
#[allow(clippy::too_many_arguments)]
fn guias(
    l: &mut Lista,
    pr: &Proj,
    d: &DroneCena,
    estacoes: &[Estacao],
    o: &OpcoesCena,
    raio: f32,
    tema: &Tema,
    buf: &mut Vec<Px>,
) {
    let pos = f3(d.pos);
    let claro = tema.claro;
    if o.rastro && d.rastro.len() >= 2 {
        // do mais antigo (transparente) ao mais novo, em até 8 faixas
        let pts: Vec<P3> = d.rastro.iter().copied().map(f3).collect();
        let n = pts.len();
        let faixas = 8.min(n - 1);
        for f in 0..faixas {
            let (i0, i1) = (f * (n - 1) / faixas, (f + 1) * (n - 1) / faixas);
            let mut t = Tracos::new(if claro { 2.0 } else { 1.6 }, false);
            t.linha(pr, &pts[i0..=i1], false);
            l.traco(t, cor(d.cor, 0.1 + 0.75 * (f + 1) as f32 / faixas as f32));
        }
    }
    // prumo e sombra no chão
    let mut prumo = Tracos::new(1.0, true);
    prumo.seg(pr, pos, [pos[0], pos[1], 0.0]);
    l.traco(prumo, cor(d.cor, if claro { 0.6 } else { 0.5 }));
    poli_tela(pr, &anel([pos[0], pos[1], 0.002], raio * 0.7, 24), buf);
    l.leque(buf, cor(tema.texto, if claro { 0.16 } else { 0.14 }));
    if o.raios {
        let mut vistos = Tracos::new(if claro { 1.4 } else { 1.2 }, false);
        let mut cegos = Tracos::new(1.0, true);
        for e in estacoes {
            let t = if e.id < 32 && d.estacoes_vistas & (1 << e.id) != 0 {
                &mut vistos
            } else {
                &mut cegos
            };
            t.seg(pr, f3(e.origem), pos);
        }
        l.traco(vistos, cor(d.cor, if claro { 0.65 } else { 0.55 }));
        l.traco(cegos, cor(tema.texto2, if claro { 0.35 } else { 0.28 }));
    }
    if let Some(a) = d.alvo {
        let a = f3(a);
        let mut ligacao = Tracos::new(1.0, true);
        ligacao.seg(pr, pos, a);
        l.traco(ligacao, cor(d.cor, 0.7));
        let mut alvo = Tracos::new(if claro { 2.0 } else { 1.6 }, false);
        alvo.linha(pr, &anel(a, 0.08, 32), true);
        alvo.seg(pr, soma(a, [-0.03, 0.0, 0.0]), soma(a, [0.03, 0.0, 0.0]));
        alvo.seg(pr, soma(a, [0.0, -0.03, 0.0]), soma(a, [0.0, 0.03, 0.0]));
        l.traco(alvo, cor(d.cor, 0.95));
    }
}

/// A formação em voo ou em pré-visualização: caminho do centroide, referência atual, polígono dos drones,
/// área livre + folga de borda, trilhas por drone, waypoints da formação e drones fantasma da prévia animada.
#[derive(Clone, Debug, Default)]
pub struct FormacaoCena {
    pub caminho: Vec<V3>,
    pub referencia: Option<V3>,
    pub vertices: Vec<V3>,
    pub area: Option<[V3; 4]>,
    pub area_util: Option<[V3; 4]>,
    pub trilhas: Vec<(u32, Vec<V3>)>,
    pub waypoints: Vec<V3>,
    pub previa_invalida: bool,
    pub ponto_editado: Option<usize>,
    /// Posições fantasma da pré-visualização animada: (rótulo, cor, xyz)
    pub fantasmas: Vec<(String, u32, V3)>,
}

fn formacao(l: &mut Lista, pr: &Proj, f: &FormacaoCena, tema: &Tema) {
    let claro = tema.claro;
    if let Some(area) = f.area {
        let mut borda = Tracos::new(1.8, false);
        borda.linha(pr, &area.map(f3), true);
        l.traco(
            borda,
            cor(
                if f.previa_invalida {
                    tema.perigo
                } else {
                    tema.texto2
                },
                0.85,
            ),
        );
    }
    if let Some(util) = f.area_util {
        let mut borda = Tracos::new(1.1, true);
        borda.linha(pr, &util.map(f3), true);
        l.traco(
            borda,
            cor(
                if f.previa_invalida {
                    tema.perigo
                } else {
                    tema.ok
                },
                if claro { 0.65 } else { 0.5 },
            ),
        );
    }
    for (tinta, trilha) in &f.trilhas {
        let pts: Vec<P3> = trilha.iter().copied().map(f3).collect();
        let chao: Vec<P3> = pts.iter().map(|p| [p[0], p[1], 0.002]).collect();
        let mut sombra = Tracos::new(1.0, true);
        sombra.linha(pr, &chao, false);
        l.traco(sombra, cor(*tinta, 0.38));
        let mut caminho = Tracos::new(if claro { 2.0 } else { 1.8 }, false);
        caminho.linha(pr, &pts, false);
        if let Some(&p0) = pts.first() {
            caminho.linha(pr, &anel(p0, 0.022, 16), true);
        }
        if let Some(&pf) = pts.last() {
            caminho.linha(pr, &anel(pf, 0.015, 16), true);
        }
        l.traco(
            caminho,
            cor(*tinta, if f.previa_invalida { 0.55 } else { 0.90 }),
        );
    }
    if f.caminho.len() >= 2 {
        let pts: Vec<P3> = f.caminho.iter().copied().map(f3).collect();
        let chao: Vec<P3> = pts.iter().map(|p| [p[0], p[1], 0.002]).collect();
        let mut sombra = Tracos::new(1.0, true);
        sombra.linha(pr, &chao, false);
        l.traco(sombra, cor(tema.info, if claro { 0.32 } else { 0.25 }));
        let mut t = Tracos::new(if claro { 2.0 } else { 1.6 }, true);
        t.linha(pr, &pts, false);
        l.traco(t, cor(tema.info, 0.8));
    }
    if !f.waypoints.is_empty() {
        for (idx, wp) in f.waypoints.iter().enumerate() {
            let p = f3(*wp);
            let ativo = f.ponto_editado == Some(idx);
            let c = if ativo { tema.aviso } else { tema.info };
            let r = if ativo { 0.055 } else { 0.032 };
            let mut prumo = Tracos::new(1.0, true);
            prumo.seg(pr, p, [p[0], p[1], 0.0]);
            l.traco(prumo, cor(c, 0.5));
            let mut ring = Tracos::new(if ativo { 2.4 } else { 1.4 }, false);
            ring.linha(pr, &anel(p, r, 24), true);
            l.traco(ring, cor(c, 0.95));
            if let Some(q) = pr.tela(soma(p, [0.0, 0.0, 0.07])) {
                let lbl = if idx == 0 {
                    "Início".into()
                } else {
                    format!("P{idx}")
                };
                l.texto(lbl, q, if ativo { 12.0 } else { 10.5 }, ativo, cor(c, 0.95));
            }
        }
    }
    if f.vertices.len() >= 2 {
        let pts: Vec<P3> = f.vertices.iter().copied().map(f3).collect();
        let mut t = Tracos::new(1.4, true);
        t.linha(pr, &pts, pts.len() > 2);
        l.traco(t, cor(tema.texto, if claro { 0.65 } else { 0.55 }));
    }
    if f.fantasmas.len() >= 2 {
        let pts: Vec<P3> = f.fantasmas.iter().map(|(_, _, v)| f3(*v)).collect();
        let mut poli = Tracos::new(2.0, false);
        poli.linha(pr, &pts, pts.len() > 2);
        l.traco(
            poli,
            cor(
                if f.previa_invalida {
                    tema.perigo
                } else {
                    tema.info
                },
                0.9,
            ),
        );
        let mut buf = Vec::with_capacity(32);
        for (rotulo, hex, pos) in &f.fantasmas {
            let p = f3(*pos);
            let mut prumo = Tracos::new(1.0, true);
            prumo.seg(pr, p, [p[0], p[1], 0.0]);
            l.traco(prumo, cor(*hex, 0.45));
            poli_tela(pr, &anel(p, 0.042, 20), &mut buf);
            l.leque(&buf, cor(*hex, 0.35));
            let mut borda = Tracos::new(2.0, false);
            borda.linha(pr, &anel(p, 0.042, 20), true);
            borda.seg(pr, soma(p, [-0.025, 0.0, 0.0]), soma(p, [0.025, 0.0, 0.0]));
            borda.seg(pr, soma(p, [0.0, -0.025, 0.0]), soma(p, [0.0, 0.025, 0.0]));
            l.traco(borda, cor(*hex, 1.0));
            if let Some(q) = pr.tela(soma(p, [0.0, 0.0, 0.08])) {
                l.texto(rotulo.clone(), q, 11.0, true, cor(*hex, 1.0));
            }
        }
    }
    if let Some(r) = f.referencia {
        let r = f3(r);
        let d = 0.05;
        let losango = [
            soma(r, [d, 0.0, 0.0]),
            soma(r, [0.0, d, 0.0]),
            soma(r, [-d, 0.0, 0.0]),
            soma(r, [0.0, -d, 0.0]),
        ];
        let mut t = Tracos::new(2.0, false);
        t.linha(pr, &losango, true);
        t.seg(pr, soma(r, [0.0, 0.0, -d]), soma(r, [0.0, 0.0, d]));
        l.traco(t, cor(tema.info, 1.0));
        if let Some(q) = pr.tela(soma(r, [0.0, 0.0, 0.09])) {
            l.texto("ref".into(), q, 11.0, true, cor(tema.info, 1.0));
        }
    }
}

/// O mapa inteiro, ocupando o espaço do elemento pai. `modelo`: já simplificado, ~`malha::TRIS_MAPA` (1200)
/// triângulos; simplifique uma vez e guarde o `Rc`, não a cada quadro.
pub fn mapa(
    modelo: Rc<Modelo>,
    camera: Camera,
    estacoes: Vec<Estacao>,
    drones: Vec<DroneCena>,
    opcoes: OpcoesCena,
    formacao: Option<FormacaoCena>,
    tema: Tema,
) -> impl IntoElement {
    canvas(
        |_, _, _| (),
        move |b, _, w, cx| {
            let mut l = lista_mapa(b, &modelo, &camera, &estacoes, &drones, &opcoes, &tema);
            if let Some(f) = &formacao {
                // por cima do chão e dos eixos, por baixo dos drones: entra logo depois do que já está no fundo
                let mut extra = Lista::default();
                self::formacao(&mut extra, &Proj::new(&camera, b), f, &tema);
                let fundo = l.cmds.len().min(l.fundo);
                l.cmds.splice(fundo..fundo, extra.cmds);
            }
            w.with_content_mask(Some(ContentMask { bounds: b }), |w| executar(w, cx, l))
        },
    )
    .size_full()
}

/// A lista de desenho do mapa no retângulo `b`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn lista_mapa(
    b: Bounds<Pixels>,
    modelo: &Modelo,
    camera: &Camera,
    estacoes: &[Estacao],
    drones: &[DroneCena],
    o: &OpcoesCena,
    tema: &Tema,
) -> Lista {
    let mut l = Lista::default();
    let pr = Proj::new(camera, b);
    let mut buf = Vec::with_capacity(64);
    let s = o.escala_drone.max(0.1);
    let raio = modelo.raio.max(0.01) * s;
    chao(&mut l, &pr, estacoes, tema, &mut buf);
    eixos(&mut l, &pr);
    l.fundo = l.cmds.len();
    for d in drones {
        guias(&mut l, &pr, d, estacoes, o, raio, tema, &mut buf);
    }
    // objetos inteiros do fundo para a frente
    enum Obj {
        Estacao(usize),
        Drone(usize),
    }
    let mut objs: Vec<(f32, Obj)> = estacoes
        .iter()
        .enumerate()
        .map(|(i, e)| (pr.cam(f3(e.origem))[2], Obj::Estacao(i)))
        .chain(
            drones
                .iter()
                .enumerate()
                .map(|(i, d)| (pr.cam(f3(d.pos))[2], Obj::Drone(i))),
        )
        .collect();
    objs.sort_unstable_by(|a, b| b.0.total_cmp(&a.0));
    let mut rotulos = Vec::new();
    for (prof, obj) in &objs {
        match *obj {
            Obj::Estacao(i) => {
                let e = &estacoes[i];
                estacao(&mut l, &pr, e, tema, &mut buf);
                if let Some((x, y)) = pr.tela(f3(e.origem)) {
                    rotulos.push((
                        format!("LH{}", e.id + 1),
                        (x, y - 16.0),
                        11.0,
                        false,
                        cor(tema.texto, 0.85),
                    ));
                }
            }
            Obj::Drone(i) => {
                let d = &drones[i];
                if !pr.ortho && *prof < PERTO + raio {
                    continue;
                }
                let Some(c) = pr.tela(f3(d.pos)) else {
                    continue;
                };
                desenhar_modelo(
                    &mut l,
                    &pr,
                    modelo,
                    f3(d.pos),
                    d.att,
                    s,
                    rgb3(d.cor),
                    tema.claro,
                    d.angulos_helices,
                );
                let rp = raio * pr.px_por_m(*prof) * 1.05 + 5.0;
                let pts = circulo_tela(c, rp);
                if d.selecionado {
                    l.leque(&pts, cor(d.cor, 0.10));
                }
                let esp = if d.selecionado {
                    2.6
                } else if tema.claro {
                    1.4
                } else {
                    1.2
                };
                // fora de voo, o halo é tracejado
                let mut halo = Tracos::new(esp, !d.voando && !d.selecionado);
                halo.tela(&pts, true);
                l.traco(halo, cor(d.cor, if d.selecionado { 1.0 } else { 0.75 }));
                rotulos.push((
                    d.nome.clone(),
                    (c.0, c.1 - rp - 9.0),
                    12.0,
                    d.selecionado,
                    cor(d.cor, 1.0),
                ));
            }
        }
    }
    // rótulos por cima de tudo
    for (txt, p, tam, negrito, c) in rotulos {
        l.texto(txt, p, tam, negrito, c);
    }
    l
}

/// Miniatura do drone para o cartão: o modelo com a atitude `att`, câmera fixa (3/4 de cima), sem sala.
/// `modelo`: já simplificado, ~`malha::TRIS_MINIATURA` (3000) triângulos.
pub fn miniatura(
    modelo: Rc<Modelo>,
    att: V3,
    helices: [f32; 4],
    cor: u32,
    tema: Tema,
) -> impl IntoElement {
    canvas(
        |_, _, _| (),
        move |b, _, w, cx| {
            let l = lista_miniatura(b, &modelo, att, helices, cor, &tema);
            w.with_content_mask(Some(ContentMask { bounds: b }), |w| executar(w, cx, l))
        },
    )
    .size_full()
}

/// A lista de desenho da miniatura no retângulo `b`.
pub(crate) fn lista_miniatura(
    b: Bounds<Pixels>,
    modelo: &Modelo,
    att: V3,
    helices: [f32; 4],
    hex: u32,
    tema: &Tema,
) -> Lista {
    let mut l = Lista::default();
    let (lw, lh) = (f32::from(b.size.width), f32::from(b.size.height));
    if lw < 4.0 || lh < 4.0 {
        return l;
    }
    let raio = modelo.raio.max(0.01);
    // meia-altura que cabe a esfera envolvente (e o anel do chão) no lado menor
    let cam = Camera {
        azimute: -0.6,
        elevacao: 0.45,
        distancia: raio * 1.3 * lh / lw.min(lh),
        alvo: [0.0; 3],
        ortho: true,
    };
    let pr = Proj::new(&cam, b);
    // referência fixa: anel no "chão" e a direção +x do mundo
    let z = -0.75 * raio;
    let mut chao = Tracos::new(1.0, false);
    chao.linha(&pr, &anel([0.0, 0.0, z], raio * 1.1, 48), true);
    chao.seg(&pr, [-raio * 1.1, 0.0, z], [raio * 1.1, 0.0, z]);
    l.traco(chao, cor(tema.texto2, if tema.claro { 0.45 } else { 0.35 }));
    let mut frente = Tracos::new(1.4, false);
    frente.seg(&pr, [raio * 1.1, 0.0, z], [raio * 1.35, 0.0, z]);
    l.traco(frente, cor(EIXO_X, 0.8));
    desenhar_modelo(
        &mut l,
        &pr,
        modelo,
        [0.0; 3],
        att,
        1.0,
        rgb3(hex),
        tema.claro,
        helices,
    );
    l
}

#[cfg(test)]
mod testes {
    use super::*;
    use gpui::size;

    #[test]
    fn helices_giram_em_pares_e_param_sem_pwm() {
        let mut angulos = [0.0; 4];
        assert!(girar_helices(
            &mut angulos,
            [40_000.0, 40_000.0, 0.0, 0.0],
            0.05
        ));
        assert!(angulos[0] > 0.0 && angulos[1] > angulos[0]);
        assert!((angulos[0] + angulos[1] - std::f32::consts::TAU).abs() < 1e-5);
        assert_eq!(angulos[2..], [0.0; 2]);
        let antes = angulos;
        assert!(!girar_helices(&mut angulos, [0.0; 4], 0.05));
        assert_eq!(angulos, antes);
    }

    #[test]
    fn convencao_de_atitude() {
        let r = rotacao([0.0, 0.3, 0.0]);
        assert!(aplicar(&r, [1.0, 0.0, 0.0])[2] < 0.0, "θ > 0 baixa o nariz");
        let r = rotacao([0.0, 0.0, FRAC_PI_2 as f64]);
        let x = aplicar(&r, [1.0, 0.0, 0.0]);
        assert!(
            (x[1] - 1.0).abs() < 1e-6 && x[0].abs() < 1e-6,
            "ψ = π/2 leva +x a +y"
        );
        let r = rotacao([0.2, 0.0, 0.0]);
        assert!(aplicar(&r, [0.0, 1.0, 0.0])[2] > 0.0, "φ > 0 sobe a asa +y");
    }

    #[test]
    fn projecao_centra_o_alvo() {
        let b = Bounds::new(point(px(10.), px(20.)), size(px(800.), px(600.)));
        for cam in [
            Camera::iso(),
            Camera::topo(),
            Camera::frente(),
            Camera::lado(),
        ] {
            let pr = Proj::new(&cam, b);
            let (x, y) = pr.tela(cam.alvo).unwrap();
            assert!(
                (x - 410.0).abs() < 1e-3 && (y - 320.0).abs() < 1e-3,
                "{cam:?}: {x} {y}"
            );
            if cam.elevacao < 1.0 {
                let (_, y2) = pr.tela(soma(cam.alvo, [0.0, 0.0, 0.5])).unwrap();
                assert!(y2 < y, "{cam:?}: z acima fica acima na tela");
            }
        }
        // vista de cima: +x à direita, +y para cima
        let pr = Proj::new(&Camera::topo(), b);
        let (x, y) = pr.tela([1.0, 0.0, 0.0]).unwrap();
        assert!(x > 410.0 && (y - 320.0).abs() < 1.0);
        let (_, y) = pr.tela([0.0, 1.0, 0.0]).unwrap();
        assert!(y < 320.0);
        // atrás da câmera em perspectiva: fora
        let cam = Camera::iso();
        let pr = Proj::new(&cam, b);
        let (e, _, _) = cam.base();
        assert!(
            pr.tela(soma(cam.alvo, mul(e, cam.distancia + 1.0)))
                .is_none()
        );
    }

    #[test]
    fn orbita_e_zoom_limitados() {
        let mut c = Camera::iso();
        c.orbitar(0.0, 1e5);
        assert!((c.elevacao - ELEV_MAX).abs() < 1e-6);
        c.orbitar(0.0, -1e5);
        assert!((c.elevacao - ELEV_MIN).abs() < 1e-6);
        c.orbitar(1e4, 0.0);
        assert!(c.azimute.abs() <= PI + 1e-6);
        c.zoom(1e6);
        assert_eq!(c.distancia, DIST_MIN);
        c.zoom(1e-6);
        assert_eq!(c.distancia, DIST_MAX);
        c.zoom(0.0);
        assert_eq!(c.distancia, DIST_MAX);
        let mut t = Camera::topo();
        t.orbitar(0.0, 0.0);
        assert_eq!(
            t.elevacao,
            Camera::topo().elevacao,
            "o preset topo já está dentro dos limites"
        );
    }

    #[test]
    fn deslocar_segue_o_plano_da_tela() {
        let mut c = Camera::topo();
        c.deslocar(100.0, 0.0);
        assert!(c.alvo[0] < 0.0 && c.alvo[1].abs() < 1e-4 && c.alvo[2].abs() < 1e-4);
    }

    #[test]
    fn recorte_no_plano_proximo() {
        let b = Bounds::new(point(px(0.), px(0.)), size(px(800.), px(600.)));
        let pr = Proj::new(&Camera::iso(), b);
        let (e, _, _) = Camera::iso().base();
        let atras = soma(Camera::iso().alvo, mul(e, 10.0));
        let mut buf = Vec::new();
        poli_tela(&pr, &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], atras], &mut buf);
        assert!(buf.len() >= 3);
        assert!(seg_cam(&pr, pr.cam(atras), pr.cam(soma(atras, e))).is_none());
    }
}
