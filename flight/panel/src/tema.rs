//! Paleta do painel. Escuro (laboratório) e claro (projetor), no estilo do gêmeo do levitador.

use gpui::{Hsla, rgb};

pub const FONTE: &str = ".SystemUIFont";
pub const MONO: &str = "Menlo";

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
    pub painel2: u32,
    pub borda: u32,
    pub texto: u32,
    pub texto2: u32,
    pub grade: u32,
    pub ok: u32,
    pub aviso: u32,
    pub perigo: u32,
    pub info: u32,
    /// Uma cor por drone (cf1, cf2, cf3), a mesma no mapa, no cartão e no registro.
    pub drones: [u32; 3],
}

impl Tema {
    pub const fn escuro() -> Self {
        Self {
            claro: false,
            pagina: 0x0c0d0e,
            painel: 0x141516,
            painel2: 0x1c1e20,
            borda: 0x2c3034,
            texto: 0xf1f1ee,
            texto2: 0x9aa0a6,
            grade: 0x2a2e33,
            ok: 0x4ade80,
            aviso: 0xffb347,
            perigo: 0xf87171,
            info: 0x60a5fa,
            drones: [0xe879f9, 0x38bdf8, 0xa3e635], // cf1 fúcsia: o laranja se confundia com o âmbar de aviso
        }
    }

    pub const fn claro() -> Self {
        Self {
            claro: true,
            pagina: 0xffffff,
            painel: 0xeef2f6,
            painel2: 0xe2e8f0,
            borda: 0xc5ceda,
            texto: 0x0b1220,
            texto2: 0x4b5563,
            grade: 0xd2dce8,
            ok: 0x15803d,
            aviso: 0xc2410c,
            perigo: 0xbe123c,
            info: 0x1d4ed8,
            drones: [0xc026d3, 0x0284c7, 0x4d7c0f],
        }
    }

    pub fn drone(&self, i: usize) -> u32 {
        self.drones[i % self.drones.len()]
    }
}

/// Auxiliares da interface (cartões, barra de cima).
impl Tema {
    /// Fundo do botão CORTAR TODOS: vermelho cheio, com texto branco legível nos dois temas.
    pub fn perigo_cheio(&self) -> u32 {
        if self.claro { 0xb91c1c } else { 0xdc2626 }
    }

    /// Transparência dos fundos tingidos (chips, botões coloridos): o tema claro pede mais cor.
    pub fn tinta(&self) -> f32 {
        if self.claro { 0.12 } else { 0.16 }
    }
}
