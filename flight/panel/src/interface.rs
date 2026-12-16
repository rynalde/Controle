//! Peças da interface: ícones, botões, chips, rótulos. Grade de 4 px; números em fonte monoespaçada.

use crate::tema::{MONO, Tema, cor};
use gpui::{
    AnyElement, Div, ElementId, FontWeight, Hsla, IntoElement, ParentElement, SharedString,
    Stateful, Styled, Svg, div, prelude::*, px, svg,
};
use std::borrow::Cow;

// ---------------------------------------------------------------------------- ícones (Lucide, ISC)
pub struct Icones;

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
    "arrow-down",
    "arrow-up",
    "check",
    "gauge",
    "minus",
    "plus",
    "plug",
    "unplug",
    "rotate-ccw",
    "sun",
    "moon",
    "triangle-alert",
    "power",
    "x",
    "map",
    "ruler",
    "copy",
    "crosshair"
);

impl gpui::AssetSource for Icones {
    fn load(&self, path: &str) -> gpui::Result<Option<Cow<'static, [u8]>>> {
        Ok(icone_bytes(path).map(Cow::Borrowed))
    }
    fn list(&self, _: &str) -> gpui::Result<Vec<SharedString>> {
        Ok(vec![])
    }
}

pub fn icone(nome: &str, c: Hsla, tam: f32) -> Svg {
    svg()
        .path(format!("icons/{nome}.svg"))
        .size(px(tam))
        .flex_none()
        .text_color(c)
}

// ---------------------------------------------------------------------------- texto
/// Rótulo de seção: pequeno, em caixa alta, cor secundária.
pub fn rotulo(t: impl Into<SharedString>, tema: Tema) -> Div {
    div()
        .text_size(px(11.))
        .line_height(px(14.))
        .font_weight(FontWeight::SEMIBOLD)
        .text_color(cor(tema.texto2, 1.0))
        .whitespace_nowrap()
        .child(t.into().to_uppercase())
}

/// Número em monoespaçada, alinhado à direita numa caixa de largura fixa (não pula quando muda o número de dígitos).
pub fn numero(t: impl Into<SharedString>, larg: f32, tam: f32, c: Hsla) -> Div {
    div()
        .w(px(larg))
        .flex_none()
        .flex()
        .justify_end()
        .font_family(MONO)
        .text_size(px(tam))
        .text_color(c)
        .whitespace_nowrap()
        .child(t.into())
}

pub fn ponto(c: Hsla, d: f32) -> Div {
    div().size(px(d)).flex_none().rounded_full().bg(c)
}

/// Chip de estado: tingido, ou cheio (`cheio`) para o que exige atenção.
pub fn chip(t: impl Into<SharedString>, c: u32, cheio: bool, tema: Tema) -> Div {
    let d = div()
        .flex()
        .flex_none()
        .items_center()
        .gap_1()
        .h(px(22.))
        .px_2()
        .rounded_full()
        .border_1()
        .text_size(px(12.))
        .font_weight(FontWeight::SEMIBOLD)
        .whitespace_nowrap();
    if cheio {
        d.bg(cor(c, 1.0))
            .border_color(cor(c, 1.0))
            .text_color(cor(if tema.claro { 0xffffff } else { tema.pagina }, 1.0))
    } else {
        d.bg(cor(c, tema.tinta()))
            .border_color(cor(c, 0.45))
            .text_color(cor(c, 1.0))
    }
    .child(t.into())
}

// ---------------------------------------------------------------------------- botões
#[derive(Clone, Copy, PartialEq)]
pub enum Estilo {
    Normal,
    /// decolar
    Primario,
    /// pousar
    Aviso,
    /// cortar um drone
    Perigo,
    /// CORTAR TODOS
    PerigoCheio,
}

pub const ALTURA_BOTAO: f32 = 30.;

/// Botão sem ação: quem chama põe o `on_click` (só se `habilitado`). Desabilitado fica no lugar, apagado.
pub fn botao(
    id: impl Into<ElementId>,
    rotulo: &str,
    ic: &str,
    estilo: Estilo,
    habilitado: bool,
    tema: Tema,
) -> Stateful<Div> {
    let (fundo, a_fundo, borda, texto) = match estilo {
        Estilo::Normal => (tema.painel2, 1.0, tema.borda, tema.texto),
        Estilo::Primario => (tema.ok, tema.tinta(), tema.ok, tema.ok),
        Estilo::Aviso => (tema.aviso, tema.tinta(), tema.aviso, tema.aviso),
        Estilo::Perigo => (tema.perigo, tema.tinta(), tema.perigo, tema.perigo),
        Estilo::PerigoCheio => (tema.perigo_cheio(), 1.0, tema.perigo_cheio(), 0xffffff),
    };
    let a = if habilitado { 1.0 } else { 0.38 };
    let forte = matches!(
        estilo,
        Estilo::Aviso | Estilo::Perigo | Estilo::PerigoCheio | Estilo::Primario
    );
    let c = cor(texto, a);
    let mut d = div()
        .id(id.into())
        .flex()
        .flex_none()
        .items_center()
        .justify_center()
        .gap_1()
        .h(px(ALTURA_BOTAO))
        .px_3()
        .rounded_md()
        .border_1()
        .bg(cor(fundo, a_fundo * if habilitado { 1.0 } else { 0.5 }))
        .border_color(cor(
            borda,
            if habilitado {
                if estilo == Estilo::Normal { 1.0 } else { 0.7 }
            } else {
                0.35
            },
        ))
        .text_size(px(13.))
        .font_weight(if forte {
            FontWeight::SEMIBOLD
        } else {
            FontWeight::MEDIUM
        })
        .text_color(c)
        .whitespace_nowrap()
        .when(!ic.is_empty(), |d| d.child(icone(ic, c, 14.)))
        .when(!rotulo.is_empty(), |d| d.child(rotulo.to_string()));
    if habilitado {
        d = d.cursor_pointer().hover(move |s| match estilo {
            Estilo::PerigoCheio => s.bg(cor(tema.perigo, 1.0)),
            Estilo::Normal => s.border_color(cor(tema.texto2, 1.0)),
            _ => s.bg(cor(borda, tema.tinta() + 0.12)),
        });
    }
    d
}

/// Trilho de um controle segmentado (os segmentos vêm de `segmento`).
pub fn trilho(tema: Tema) -> Div {
    div()
        .flex()
        .flex_none()
        .items_center()
        .p(px(2.))
        .gap(px(2.))
        .rounded_md()
        .border_1()
        .border_color(cor(tema.borda, 1.0))
        .bg(cor(tema.pagina, if tema.claro { 1.0 } else { 0.85 }))
}

pub fn segmento(
    id: impl Into<ElementId>,
    t: impl Into<SharedString>,
    sel: bool,
    habilitado: bool,
    tema: Tema,
) -> Stateful<Div> {
    let c = cor(
        if sel { tema.texto } else { tema.texto2 },
        if habilitado { 1.0 } else { 0.4 },
    );
    div()
        .id(id.into())
        .flex()
        .items_center()
        .gap_1()
        .h(px(24.))
        .px_2()
        .rounded_sm()
        .text_size(px(12.))
        .font_weight(if sel {
            FontWeight::SEMIBOLD
        } else {
            FontWeight::NORMAL
        })
        .text_color(c)
        .whitespace_nowrap()
        .when(sel, |d| {
            d.bg(cor(tema.info, tema.tinta() + 0.06))
                .border_1()
                .border_color(cor(tema.info, 0.55))
        })
        .when(!sel && habilitado, |d| {
            d.cursor_pointer()
                .hover(|s| s.text_color(cor(tema.texto, 1.0)))
        })
        .child(t.into())
}

pub fn divisoria_v(tema: Tema) -> AnyElement {
    div()
        .w(px(1.))
        .h(px(24.))
        .flex_none()
        .bg(cor(tema.borda, 1.0))
        .into_any_element()
}
