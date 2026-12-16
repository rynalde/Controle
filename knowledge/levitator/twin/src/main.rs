//! Levitador pneumático: gêmeo digital (MuJoCo + firmware PID) com desenho isométrico em GPUI.
//! Rodar da raiz: cargo run --release --manifest-path knowledge/levitator/twin/Cargo.toml [log.csv]
//!
//! Tempo real: lê a planta real pela serial (menu Planta) e roda o gêmeo em paralelo com a mesma referência;
//! sem planta, roda só o gêmeo. Replay: abre um log Tempo;Referencia;Altura;PWM e o percorre numa timeline.
//! Estilo: projeção e linhas finas do iso-figure (github.com/MrBongoC/ai-iso-skill), âmbar do iso-glow
//! (isoglow.dev) só nas partes acesas. Ícones: Lucide (ISC), em assets/icons.

#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]

mod cena;
mod gemeo;
mod planta;
mod logica;
mod interface;
mod vistas;

use cena::{Cena, FONTE, Serie, TOL_CM, Tema, cor, desenhar_cena, grafico, linha, linha_esp, poligono, rms};
use gemeo::{ALTURA_MAX, Ensaio, Gemeo};
use gpui::{
    AnyElement, App, Application, AssetSource, Bounds, Context, FocusHandle, FontWeight, Hsla, KeyDownEvent, MouseButton,
    MouseDownEvent, MouseMoveEvent, PathPromptOptions, Pixels, Render, SharedString, Window, WindowBounds,
    WindowOptions, canvas, deferred, div, point, prelude::*, px, relative, size, svg,
};
use planta::{Linha, Planta};
use interface::*;
use std::borrow::Cow;
use std::cell::Cell;
use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::time::Instant;

const JANELA_S: f64 = 20.0; // segundos visíveis nos gráficos em tempo real
const MEDIANA_N: usize = 5; // leituras da bancada na mediana da bola desenhada (~0,1 s a 50 Hz)
const TAU_BOLA_S: f64 = 0.12; // constante de tempo do filtro visual da bola real [s]

// ---------------------------------------------------------------------------- ícones
struct Icones;

macro_rules! icones {
    ($($n:literal),*) => {
        fn icone_bytes(p: &str) -> Option<&'static [u8]> {
            match p {
                $(concat!("icons/", $n, ".svg") => Some(include_bytes!(concat!("../assets/icons/", $n, ".svg"))),)*
                _ => None,
            }
        }
    };
}
icones!(
    "folder-open", "save", "file-text", "log-out", "plug", "unplug", "arrow-up", "arrow-down", "rotate-ccw",
    "plus", "minus", "cpu", "usb", "check", "sliders-horizontal", "chart-line", "play", "pause", "skip-back", "chevron-down"
);

impl AssetSource for Icones {
    fn load(&self, path: &str) -> gpui::Result<Option<Cow<'static, [u8]>>> {
        Ok(icone_bytes(path).map(Cow::Borrowed))
    }
    fn list(&self, _: &str) -> gpui::Result<Vec<SharedString>> {
        Ok(vec![])
    }
}

fn icone(nome: &str, c: Hsla) -> impl IntoElement {
    svg().path(format!("icons/{nome}.svg")).size(px(16.)).flex_none().text_color(c)
}

// ---------------------------------------------------------------------------- estado
#[derive(Clone, Copy)]
struct Amostra {
    t: f64,
    r: f64,
    h: f64,           // gêmeo
    pwm: f64,         // gêmeo
    hb: Option<f64>,  // planta (tempo real) ou log (replay)
    pwmb: Option<f64>,
}

#[derive(Clone, Copy, PartialEq)]
enum Vista {
    Simulacao,
    Arduino,
    Replay,
}

#[derive(Clone, Copy, PartialEq)]
enum Aba {
    Graficos,
    Parametros,
}

/// parâmetros editáveis na aba Parâmetros da simulação
#[derive(Clone, Copy, PartialEq)]
enum Param {
    Ref,
    K,
    Tau,
    Ruido,
    Kp,
    Ki,
    Kd,
    Ts,
}

/// ordem do Tab entre os campos
const ORDEM: [Param; 8] = [Param::Ref, Param::K, Param::Tau, Param::Ruido, Param::Kp, Param::Ki, Param::Kd, Param::Ts];

fn casas(p: Param) -> usize {
    match p {
        Param::K => 4,
        Param::Tau | Param::Kp | Param::Ki | Param::Kd => 2,
        Param::Ts => 0,
        Param::Ref | Param::Ruido => 1,
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Menu {
    Arquivo,
    Planta,
    Gemeo,
    Exibir,
}

#[derive(Clone)]
enum Acao {
    Abrir,
    Salvar,
    AbrirLog(PathBuf),
    Sair,
    Conectar(String),
    Desconectar,
    Ref(f64),
    Reiniciar,
    Ajustar(Param, f64), // parâmetro, número de passos (±1)
    Editar(Param),
    Padrao,
    Aba(Aba),
    Vista(Vista),
    Pausa,
    Pular(f64),
    Inicio,
    Vel,
    AlternarSim,
    AlternarTema,
}

struct Replay {
    e: Ensaio,
    amostras: Vec<Amostra>,
    cursor: f64,
    tocando: bool,
    vel: f64,
}

struct Levitador {
    dados: PathBuf,
    g: Gemeo,
    g_rep: Gemeo,
    planta: Option<Planta>,
    t0_planta: Option<f64>,
    desloc: f64,
    t_ult: f64,
    r_livre: f64,
    pausado: bool,
    ultimo: Instant,
    acum: f64,
    fase_ar: f64,
    fase_helice: f64,
    /// altura real só para desenhar a bola: mediana das últimas leituras + filtro de 1ª ordem
    hb_vis: Option<f64>,
    hist: VecDeque<Amostra>,
    registro: Vec<[f64; 4]>,
    vista: Vista,
    menu: Option<Menu>,
    replay: Option<Replay>,
    aba: Aba,
    /// campo em edição: parâmetro, texto digitado, se o próximo dígito substitui tudo
    editando: Option<(Param, String, bool)>,
    comparar: bool, // Arduino e Arquivo: sobrepor a simulação
    claro: bool,    // tema claro de alto contraste (projetor)
    trilha: Rc<Cell<Option<Bounds<Pixels>>>>,
    arrastando: bool,
    aviso: Option<(String, Instant)>,
    foco: FocusHandle,
}

impl Levitador {
    pub(crate) fn tema(&self) -> Tema {
        if self.claro { Tema::claro() } else { Tema::escuro() }
    }
}

impl Render for Levitador {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        self.avancar();
        window.request_animation_frame();
        let tema = self.tema();
        let corpo = match self.vista {
            Vista::Simulacao => self.vista_ao_vivo(false, cx),
            Vista::Arduino => self.vista_ao_vivo(true, cx),
            Vista::Replay => self.vista_replay(cx),
        };
        div()
            .id("raiz")
            .track_focus(&self.foco)
            .on_key_down(cx.listener(|this, ev: &KeyDownEvent, _, cx| this.tecla(ev, cx)))
            .on_mouse_up(MouseButton::Left, cx.listener(|this, _, _, _| this.arrastando = false))
            .size_full()
            .bg(cor(tema.pagina, 1.0))
            .font_family(FONTE)
            .flex()
            .flex_col()
            .child(self.barra_menus(cx))
            .child(
                div()
                    .id("conteudo")
                    .flex_1()
                    .min_w_0()
                    .flex()
                    .on_mouse_down(MouseButton::Left, cx.listener(|this, _, _, cx| {
                        this.menu = None;
                        this.confirmar(); // clique fora do campo confirma o valor
                        cx.notify();
                    }))
                    .child(corpo),
            )
    }
}

fn main() {
    Application::new().with_assets(Icones).run(|cx: &mut App| {
        let b = Bounds::centered(None, size(px(1400.), px(900.)), cx);
        cx.open_window(
            WindowOptions { window_bounds: Some(WindowBounds::Windowed(b)), focus: true, ..Default::default() },
            |window, cx| {
                let v = cx.new(Levitador::novo);
                window.focus(&v.read(cx).foco);
                v
            },
        )
        .unwrap();
        cx.on_window_closed(|cx| cx.quit()).detach();
        cx.activate(true);
    });
}
