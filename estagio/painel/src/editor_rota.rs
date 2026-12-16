//! Editor em coordenadas da sala. A rota editável guarda deslocamentos do centroide de decolagem.
use crate::{Acao, DicaTexto, Estilo, FONTE, Painel, Tema, V3, cor, rotulo, trilho};
use gpui::{
    App, Bounds, ContentMask, Context, Hsla, MouseButton, PathBuilder, Pixels, Point, SharedString,
    TextRun, Window, canvas, div, fill, font, point, prelude::*, px, size,
};

type XY = [f64; 2];
pub(crate) const MAX_PONTOS: usize = 12;

#[derive(Clone, Copy, Default, PartialEq)]
pub(crate) enum Ferramenta {
    #[default]
    Selecionar,
    Ponto,
    Lapis,
    Rota,
    Area,
}

pub(crate) struct EditorRota {
    pub aberto: bool,
    pub ferramenta: Ferramenta,
    pub arrasto: Option<ArrastoRota>,
    historico: Vec<Edicao>,
    pub ajustes: bool,
}

impl Default for EditorRota {
    fn default() -> Self {
        Self {
            aberto: true,
            ferramenta: Ferramenta::default(),
            arrasto: None,
            historico: Vec::new(),
            ajustes: false,
        }
    }
}

#[derive(Clone, PartialEq)]
struct Edicao {
    personalizada: bool,
    trajetoria: usize,
    pontos: Vec<[f64; 4]>,
    centro: Option<XY>,
    selecionado: usize,
}

pub(crate) struct ArrastoRota {
    vista: Planta,
    antes: Edicao,
    inicio: XY,
    origem: XY,
    centro: XY,
    alvo: Alvo,
}

enum Alvo {
    Ponto(usize),
    Rota(Vec<[f64; 4]>),
    Area,
    Traco(Vec<XY>),
}

#[derive(Clone, Copy)]
struct Planta {
    bounds: Bounds<Pixels>,
    centro: XY,
    escala: f64,
}

fn xy([x, y, _]: V3) -> XY {
    [x, y]
}
fn distancia(a: XY, b: XY) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}
fn sub(a: XY, b: XY) -> XY {
    [a[0] - b[0], a[1] - b[1]]
}
fn soma(a: XY, b: XY) -> XY {
    [a[0] + b[0], a[1] + b[1]]
}

impl Planta {
    fn tela(self, [x, y]: XY) -> Point<Pixels> {
        self.bounds.center()
            + point(
                px(((x - self.centro[0]) * self.escala) as f32),
                px(((self.centro[1] - y) * self.escala) as f32),
            )
    }

    fn mundo(self, p: Point<Pixels>) -> XY {
        let p = p - self.bounds.center();
        [
            self.centro[0] + f64::from(f32::from(p.x)) / self.escala,
            self.centro[1] - f64::from(f32::from(p.y)) / self.escala,
        ]
    }
}

impl Painel {
    fn origem_rota(&self) -> XY {
        if let Some(p) = self
            .previa
            .as_ref()
            .filter(|p| !p.nominal)
            .and_then(|p| p.partida)
        {
            return xy(p);
        }
        let medidas: Vec<_> = self
            .drones
            .iter()
            .filter(|d| d.est.conectado)
            .filter_map(|d| d.est.pos.map(xy))
            .collect();
        if !medidas.is_empty() {
            let soma = medidas.iter().copied().fold([0.0; 2], soma);
            return soma.map(|v| v / medidas.len() as f64);
        }
        self.previa
            .as_ref()
            .and_then(|p| p.partida)
            .map(xy)
            .unwrap_or([0.0; 2])
    }

    fn edicao_rota(&self) -> Edicao {
        Edicao {
            personalizada: self.cfg_formacao.personalizada,
            trajetoria: self.trajetoria,
            pontos: self.cfg_formacao.pontos.clone(),
            centro: self.cfg_formacao.centro_area,
            selecionado: self.cfg_formacao.ponto_sel,
        }
    }

    fn guardar_edicao(&mut self, edicao: Edicao) {
        if self.editor_rota.historico.len() == 16 {
            self.editor_rota.historico.remove(0);
        }
        self.editor_rota.historico.push(edicao);
    }

    pub(crate) fn salvar_estado_rota(&mut self) {
        self.guardar_edicao(self.edicao_rota());
    }

    pub(crate) fn desfazer_rota(&mut self) {
        if let Some(estado) = self.editor_rota.historico.pop() {
            self.cfg_formacao.personalizada = estado.personalizada;
            self.trajetoria = estado.trajetoria;
            self.cfg_formacao.pontos = estado.pontos;
            self.cfg_formacao.centro_area = estado.centro;
            self.cfg_formacao.ponto_sel = estado.selecionado;
            self.atualizar_previa(true);
        }
    }

    fn converter_previa(&mut self, origem: XY) -> bool {
        if self.cfg_formacao.personalizada {
            return true;
        }
        let Some(previa) = self
            .previa
            .as_ref()
            .filter(|p| p.id == self.previa_id && p.erro.is_none())
        else {
            return false;
        };
        let trilha: Vec<_> = previa.centroide.iter().copied().map(xy).collect();
        let pontos = amostrar_rota(&trilha, MAX_PONTOS);
        if pontos.is_empty() {
            return false;
        }
        self.cfg_formacao.pontos = pontos
            .into_iter()
            .map(|p| {
                let [x, y] = sub(p, origem);
                [x, y, 0.0, 0.0]
            })
            .collect();
        self.cfg_formacao.personalizada = true;
        self.cfg_formacao.ponto_sel = 0;
        true
    }

    pub(crate) fn editar_predefinida(&mut self) {
        let antes = self.edicao_rota();
        if self.converter_previa(self.origem_rota()) && self.edicao_rota() != antes {
            self.guardar_edicao(antes);
            self.atualizar_previa(true);
        }
    }

    pub(crate) fn centralizar_rota(&mut self) {
        let antes = self.edicao_rota();
        let origem = self.origem_rota();
        if !self.converter_previa(origem) {
            return;
        }
        let centro_area = self.centro_area_formacao();
        let pontos = &mut self.cfg_formacao.pontos;
        let menor = pontos
            .iter()
            .fold([f64::INFINITY; 2], |v, p| [v[0].min(p[0]), v[1].min(p[1])]);
        let maior = pontos.iter().fold([f64::NEG_INFINITY; 2], |v, p| {
            [v[0].max(p[0]), v[1].max(p[1])]
        });
        let centro = soma(origem, soma(menor, maior).map(|v| v / 2.0));
        let delta = sub(centro_area, centro);
        for p in pontos {
            p[0] += delta[0];
            p[1] += delta[1];
        }
        if self.edicao_rota() != antes {
            self.guardar_edicao(antes);
            self.atualizar_previa(true);
        }
    }

    pub(crate) fn pode_editar_rota(&self) -> bool {
        self.pronto
            && self.formacao.is_none()
            && !self
                .drones
                .iter()
                .any(|d| d.est.voando || d.est.tarefa.is_some())
    }

    fn iniciar_arrasto_rota(&mut self, pos: Point<Pixels>, vista: Planta, cx: &mut Context<Self>) {
        if !self.pode_editar_rota() || self.editor_rota.arrasto.is_some() {
            return;
        }
        let inicio = vista.mundo(pos);
        let origem = self.origem_rota();
        let centro = self.centro_area_formacao();
        let antes = self.edicao_rota();
        let alvo = match self.editor_rota.ferramenta {
            Ferramenta::Area => Alvo::Area,
            Ferramenta::Rota => {
                if !self.converter_previa(origem) {
                    return;
                }
                Alvo::Rota(self.cfg_formacao.pontos.clone())
            }
            Ferramenta::Ponto => {
                let cfg = &mut self.cfg_formacao;
                if !cfg.personalizada {
                    cfg.pontos.clear();
                    cfg.personalizada = true;
                }
                if cfg.pontos.len() >= MAX_PONTOS {
                    return;
                }
                let [x, y] = sub(inicio, origem);
                cfg.pontos.push([x, y, 0.0, 0.0]);
                cfg.ponto_sel = cfg.pontos.len() - 1;
                Alvo::Ponto(cfg.ponto_sel)
            }
            Ferramenta::Lapis => Alvo::Traco(vec![inicio]),
            Ferramenta::Selecionar => {
                if !self.cfg_formacao.personalizada {
                    return;
                }
                let rel = sub(inicio, origem);
                let Some((indice, _)) = self
                    .cfg_formacao
                    .pontos
                    .iter()
                    .enumerate()
                    .map(|(i, p)| (i, distancia(rel, [p[0], p[1]])))
                    .filter(|(_, d)| *d * vista.escala <= 15.0)
                    .min_by(|a, b| a.1.total_cmp(&b.1))
                else {
                    return;
                };
                self.cfg_formacao.ponto_sel = indice;
                Alvo::Ponto(indice)
            }
        };
        let mut antes = antes;
        if self.editor_rota.ferramenta == Ferramenta::Selecionar {
            antes.selecionado = self.cfg_formacao.ponto_sel;
        }
        self.editor_rota.arrasto = Some(ArrastoRota {
            vista,
            antes,
            inicio,
            origem,
            centro,
            alvo,
        });
        cx.notify();
    }

    pub(crate) fn arrastar_rota(&mut self, pos: Point<Pixels>, cx: &mut Context<Self>) {
        let Some(arrasto) = self.editor_rota.arrasto.as_mut() else {
            return;
        };
        let p = arrasto.vista.mundo(pos);
        let delta = sub(p, arrasto.inicio);
        let cfg = &mut self.cfg_formacao;
        match &mut arrasto.alvo {
            Alvo::Ponto(i) => {
                let base = arrasto
                    .antes
                    .pontos
                    .get(*i)
                    .filter(|_| arrasto.antes.personalizada);
                let [x, y] =
                    base.map_or_else(|| sub(p, arrasto.origem), |p| soma([p[0], p[1]], delta));
                if let Some(wp) = cfg.pontos.get_mut(*i) {
                    wp[..2].copy_from_slice(&[x, y]);
                }
            }
            Alvo::Rota(bases) => {
                for (p, base) in cfg.pontos.iter_mut().zip(bases) {
                    p[..2].copy_from_slice(&soma([base[0], base[1]], delta));
                }
            }
            Alvo::Area => cfg.centro_area = Some(soma(arrasto.centro, delta)),
            Alvo::Traco(traco) => {
                if traco.len() < 1000 && traco.last().is_some_and(|&q| distancia(p, q) >= 0.015) {
                    traco.push(p);
                }
            }
        }
        cx.notify();
    }

    pub(crate) fn finalizar_arrasto_rota(&mut self, cx: &mut Context<Self>) {
        let Some(arrasto) = self.editor_rota.arrasto.take() else {
            return;
        };
        if let Alvo::Traco(traco) = arrasto.alvo {
            if traco.len() > 1 {
                let pontos = amostrar_rota(&traco, MAX_PONTOS - 1);
                self.cfg_formacao.pontos = std::iter::once(traco[0])
                    .chain(pontos)
                    .map(|p| {
                        let [x, y] = sub(p, arrasto.origem);
                        [x, y, 0.0, 0.0]
                    })
                    .collect();
                self.cfg_formacao.personalizada = true;
                self.cfg_formacao.ponto_sel = 0;
            }
        }
        if self.edicao_rota() != arrasto.antes {
            self.guardar_edicao(arrasto.antes);
            self.atualizar_previa(true);
        }
        cx.notify();
    }

    pub(crate) fn tela_rota(&self, cx: &mut Context<Self>) -> impl IntoElement {
        let tema = self.tema();
        let habilitado = self.pode_editar_rota();
        let pode_converter = self
            .previa
            .as_ref()
            .is_some_and(|p| p.id == self.previa_id && p.erro.is_none() && !p.centroide.is_empty());
        let cfg = &self.cfg_formacao;
        let origem = self
            .editor_rota
            .arrasto
            .as_ref()
            .map(|a| a.origem)
            .unwrap_or_else(|| self.origem_rota());
        let centro = self.centro_area_formacao();
        let area = cfg.area;
        let pontos = if cfg.personalizada {
            cfg.pontos
                .iter()
                .map(|p| soma(origem, [p[0], p[1]]))
                .collect()
        } else {
            Vec::new()
        };
        let previa = self.previa.as_ref().filter(|p| {
            p.id == self.previa_id && self.editor_rota.arrasto.is_none() && self.formacao.is_none()
        });
        let centroide = previa.map_or_else(
            || {
                self.formacao
                    .as_ref()
                    .map(|_| self.caminho.iter().copied().map(xy).collect())
                    .unwrap_or_default()
            },
            |p| p.centroide.iter().copied().map(xy).collect(),
        );
        let trilhas = previa
            .map(|p| {
                p.drones
                    .iter()
                    .zip(&p.trilhas)
                    .filter_map(|(nome, trilha)| {
                        self.indice(nome)
                            .map(|i| (tema.drone(i), trilha.iter().copied().map(xy).collect()))
                    })
                    .collect()
            })
            .unwrap_or_default();
        let marcadores_previa = previa
            .filter(|_| self.tocando_previa || self.animacao_previa > 0.0)
            .map(|p| {
                p.drones
                    .iter()
                    .zip(&p.trilhas)
                    .filter_map(|(nome, trilha)| {
                        let i = self.indice(nome)?;
                        (!trilha.is_empty()).then(|| {
                            (
                                xy(crate::demo::amostrar_trilha(trilha, self.animacao_previa)),
                                tema.drone(i),
                            )
                        })
                    })
                    .collect()
            })
            .unwrap_or_default();
        let drones = self
            .drones
            .iter()
            .enumerate()
            .filter_map(|(i, d)| {
                d.est
                    .pos
                    .filter(|_| d.est.conectado)
                    .map(|pos| (d.info.nome.clone(), xy(pos), tema.drone(i)))
            })
            .collect();
        let traco = self
            .editor_rota
            .arrasto
            .as_ref()
            .and_then(|a| match &a.alvo {
                Alvo::Traco(pontos) => Some(pontos.clone()),
                _ => None,
            })
            .unwrap_or_default();
        let desenho = Desenho {
            origem,
            centro,
            area,
            trilhas,
            centroide,
            drones,
            marcadores_previa,
            pontos,
            traco,
            selecionado: cfg.ponto_sel,
            folga: self.limites_formacao.folga_borda,
        };
        let arrasto = self.editor_rota.arrasto.as_ref().map(|a| a.vista);
        let ent = cx.entity().downgrade();
        let mapa = canvas(
            |b, w, _| w.insert_hitbox(b, gpui::HitboxBehavior::Normal),
            move |b, alvo, w, cx| {
                let vista = arrasto.unwrap_or_else(|| desenho.planta(b));
                let ent = ent.clone();
                w.on_mouse_event(move |ev: &gpui::MouseDownEvent, fase, w, cx| {
                    if fase == gpui::DispatchPhase::Bubble
                        && ev.button == MouseButton::Left
                        && alvo.is_hovered(w)
                    {
                        let _ =
                            ent.update(cx, |p, cx| p.iniciar_arrasto_rota(ev.position, vista, cx));
                    }
                });
                w.with_content_mask(Some(ContentMask { bounds: b }), |w| {
                    desenho.pintar(vista, tema, w, cx)
                });
            },
        )
        .size_full();
        let mut ferramentas = trilho(tema).flex_wrap();
        for (f, nome) in [
            (Ferramenta::Selecionar, "Mover ponto"),
            (Ferramenta::Ponto, "+ Ponto"),
            (Ferramenta::Lapis, "Lápis"),
            (Ferramenta::Rota, "Mover rota"),
            (Ferramenta::Area, "Mover área"),
        ] {
            ferramentas = ferramentas.child(self.seg(
                nome,
                nome,
                self.editor_rota.ferramenta == f,
                Acao::FerramentaRota(f),
                cx,
            ));
        }
        let dica = if !habilitado {
            "Edição disponível quando os drones estiverem livres."
        } else {
            match self.editor_rota.ferramenta {
                Ferramenta::Selecionar if !cfg.personalizada => {
                    "Use Editar rota para mover os pontos da manobra atual."
                }
                Ferramenta::Selecionar => "Arraste um ponto azul para ajustar sua posição.",
                Ferramenta::Ponto => "Clique no mapa para acrescentar um ponto.",
                Ferramenta::Lapis => "Arraste para desenhar uma nova rota.",
                Ferramenta::Rota => "Arraste para deslocar os pontos da rota.",
                Ferramenta::Area => "Arraste para deslocar o contorno da área.",
            }
        };
        div()
            .flex_1()
            .min_h_0()
            .flex()
            .flex_col()
            .rounded_md()
            .border_1()
            .border_color(cor(tema.borda, 1.0))
            .bg(cor(tema.painel, 1.0))
            .overflow_hidden()
            .child(
                div()
                    .flex()
                    .flex_wrap()
                    .items_center()
                    .gap_2()
                    .p_2()
                    .border_b_1()
                    .border_color(cor(tema.borda, 1.0))
                    .child(ferramentas)
                    .child(div().flex_1())
                    .when(!cfg.personalizada, |d| {
                        d.child(self.bt(
                            "converter-rota",
                            "Editar rota",
                            "",
                            Estilo::Normal,
                            habilitado && pode_converter,
                            Acao::EditarPredefinida,
                            cx,
                        ))
                    })
                    .child(self.bt(
                        "centralizar-rota",
                        "Centralizar rota",
                        "crosshair",
                        Estilo::Normal,
                        habilitado && (pode_converter || cfg.personalizada),
                        Acao::CentralizarRota,
                        cx,
                    ))
                    .child(
                        self.bt(
                            "desfazer-rota",
                            "",
                            "rotate-ccw",
                            Estilo::Normal,
                            habilitado && !self.editor_rota.historico.is_empty(),
                            Acao::DesfazerRota,
                            cx,
                        )
                        .tooltip_texto("Desfazer edição"),
                    )
                    .when(cfg.personalizada, |d| {
                        d.child(
                            self.bt(
                                "apagar-ponto-rota",
                                "",
                                "x",
                                Estilo::Normal,
                                habilitado && cfg.pontos.len() > 1,
                                Acao::RemoverPonto,
                                cx,
                            )
                            .tooltip_texto("Remover ponto selecionado"),
                        )
                    }),
            )
            .child(
                div()
                    .relative()
                    .flex_1()
                    .min_h_0()
                    .bg(cor(tema.pagina, 1.0))
                    .child(mapa)
                    .child(
                        div()
                            .absolute()
                            .top_2()
                            .left_2()
                            .child(rotulo("Planta XY · metros", tema)),
                    ),
            )
            .child(
                div()
                    .flex()
                    .items_center()
                    .flex_wrap()
                    .gap_2()
                    .px_2()
                    .py_1()
                    .border_t_1()
                    .border_color(cor(tema.borda, 1.0))
                    .text_size(px(12.))
                    .text_color(cor(tema.texto2, 1.0))
                    .child(dica)
                    .child(div().flex_1())
                    .child(format!("Área {:+.2}, {:+.2} m", centro[0], centro[1]))
                    .child(self.bt(
                        "reset-area-editor",
                        "Área na partida",
                        "",
                        Estilo::Normal,
                        habilitado && cfg.centro_area.is_some(),
                        Acao::DefinirCentroArea(None),
                        cx,
                    )),
            )
    }
}

/// Reamostra por distância percorrida. Mantém os vértices de traços curtos e o ponto final.
fn amostrar_rota(pontos: &[XY], max: usize) -> Vec<XY> {
    if pontos.len() <= max + 1 {
        return pontos.iter().skip(1).copied().collect();
    }
    let mut acumuladas = vec![0.0];
    for par in pontos.windows(2) {
        acumuladas.push(acumuladas.last().unwrap() + distancia(par[0], par[1]));
    }
    let comprimento = acumuladas[pontos.len() - 1];
    if comprimento < 0.015 {
        return Vec::new();
    }
    let passos = max.min((comprimento / 0.07).ceil() as usize);
    let mut j = 1;
    (1..=passos)
        .map(|i| {
            let s = comprimento * i as f64 / passos as f64;
            while j < pontos.len() - 1 && acumuladas[j] < s {
                j += 1;
            }
            let f = (s - acumuladas[j - 1]) / (acumuladas[j] - acumuladas[j - 1]).max(f64::EPSILON);
            let d = sub(pontos[j], pontos[j - 1]);
            soma(pontos[j - 1], d.map(|v| v * f))
        })
        .collect()
}

struct Desenho {
    origem: XY,
    centro: XY,
    area: XY,
    folga: f64,
    trilhas: Vec<(u32, Vec<XY>)>,
    centroide: Vec<XY>,
    drones: Vec<(String, XY, u32)>,
    marcadores_previa: Vec<(XY, u32)>,
    pontos: Vec<XY>,
    selecionado: usize,
    traco: Vec<XY>,
}

impl Desenho {
    fn planta(&self, bounds: Bounds<Pixels>) -> Planta {
        let [mut min, mut max] = [
            sub(self.centro, self.area.map(|v| v / 2.0)),
            soma(self.centro, self.area.map(|v| v / 2.0)),
        ];
        for p in self
            .pontos
            .iter()
            .chain(self.drones.iter().map(|(_, p, _)| p))
            .chain([&self.origem])
        {
            for i in 0..2 {
                min[i] = min[i].min(p[i]);
                max[i] = max[i].max(p[i]);
            }
        }
        let [largura, altura] = sub(max, min);
        let tamanho = bounds.size;
        let escala = ((f64::from(f32::from(tamanho.width)) - 100.0) / largura)
            .min((f64::from(f32::from(tamanho.height)) - 72.0) / altura)
            .max(10.0);
        Planta {
            bounds,
            centro: soma(min, max).map(|v| v / 2.0),
            escala,
        }
    }

    fn pintar(&self, v: Planta, tema: Tema, w: &mut Window, cx: &mut App) {
        let min = v.mundo(v.bounds.bottom_left());
        let max = v.mundo(v.bounds.top_right());
        let passo: f64 = if v.escala < 150.0 { 0.50 } else { 0.25 };
        for eixo in 0..2 {
            let outro = 1 - eixo;
            for i in (min[eixo] / passo).ceil() as i32..=(max[eixo] / passo).floor() as i32 {
                let n = f64::from(i) * passo;
                let (mut a, mut b) = (min, max);
                a[eixo] = n;
                b[eixo] = n;
                a[outro] = min[outro];
                b[outro] = max[outro];
                linha(
                    w,
                    [v.tela(a), v.tela(b)],
                    cor(if i == 0 { tema.texto2 } else { tema.grade }, 0.65),
                    1.,
                    false,
                );
                if i != 0 && i % 2 == 0 {
                    let at = if eixo == 0 {
                        v.tela([n, min[1]]) + point(px(4.), px(-19.))
                    } else {
                        v.tela([min[0], n]) + point(px(8.), px(-14.))
                    };
                    if at.y >= v.bounds.top() + px(26.) {
                        texto(w, cx, at, format!("{n:.1}"), cor(tema.texto2, 1.0));
                    }
                }
            }
        }
        texto(
            w,
            cx,
            v.tela([max[0], 0.0]) + point(px(-22.), px(-18.)),
            "X",
            cor(tema.texto2, 1.0),
        );
        texto(
            w,
            cx,
            v.tela([0.0, max[1]]) + point(px(7.), px(8.)),
            "Y",
            cor(tema.texto2, 1.0),
        );
        let ret = |folga: f64| {
            let [x, y] = self.centro;
            let [a, b] = self.area.map(|n| n / 2.0 - folga);
            [
                [x - a, y - b],
                [x + a, y - b],
                [x + a, y + b],
                [x - a, y + b],
                [x - a, y - b],
            ]
            .map(|p| v.tela(p))
        };
        linha(w, ret(0.0), cor(tema.texto2, 0.85), 1.5, false);
        linha(w, ret(self.folga), cor(tema.texto2, 0.45), 1., true);
        let centro = v.tela(self.centro);
        for eixo in [point(px(6.), px(0.)), point(px(0.), px(6.))] {
            linha(
                w,
                [centro - eixo, centro + eixo],
                cor(tema.texto2, 0.9),
                1.2,
                false,
            );
        }
        for (hex, trilha) in &self.trilhas {
            linha(
                w,
                trilha.iter().copied().map(|p| v.tela(p)),
                cor(*hex, 0.60),
                1.3,
                false,
            );
        }
        if self.centroide.is_empty() {
            linha(
                w,
                std::iter::once(self.origem)
                    .chain(self.pontos.iter().copied())
                    .map(|p| v.tela(p)),
                cor(tema.info, 0.80),
                2.,
                false,
            );
        } else {
            linha(
                w,
                self.centroide.iter().copied().map(|p| v.tela(p)),
                cor(tema.info, 0.9),
                2.,
                false,
            );
        }
        linha(
            w,
            self.traco.iter().copied().map(|p| v.tela(p)),
            cor(tema.info, 1.0),
            2.4,
            false,
        );
        for (i, &p) in self.pontos.iter().enumerate() {
            let p = v.tela(p);
            circulo(
                w,
                p,
                if i == self.selecionado { 6. } else { 4. },
                cor(tema.info, 1.0),
            );
            circulo(w, p, 2., cor(tema.pagina, 1.0));
        }
        for &(p, hex) in &self.marcadores_previa {
            let p = v.tela(p);
            circulo(w, p, 6., cor(hex, 0.85));
            circulo(w, p, 4., cor(tema.pagina, 1.0));
        }
        for (nome, p, hex) in &self.drones {
            let p = v.tela(*p);
            circulo(w, p, 9., cor(tema.pagina, 1.0));
            circulo(w, p, 6., cor(*hex, 1.0));
            texto(
                w,
                cx,
                p + point(px(12.), px(-8.)),
                nome.clone(),
                cor(*hex, 1.0),
            );
        }
    }
}

fn linha(
    w: &mut Window,
    pontos: impl IntoIterator<Item = Point<Pixels>>,
    cor: Hsla,
    largura: f32,
    tracejado: bool,
) {
    let mut pontos = pontos.into_iter();
    let Some(inicio) = pontos.next() else { return };
    let mut traco = PathBuilder::stroke(px(largura));
    if tracejado {
        traco = traco.dash_array(&[px(4.), px(4.)]);
    }
    traco.move_to(inicio);
    for ponto in pontos {
        traco.line_to(ponto);
    }
    if let Ok(traco) = traco.build() {
        w.paint_path(traco, cor);
    }
}

fn circulo(w: &mut Window, p: Point<Pixels>, r: f32, cor: Hsla) {
    let d = px(r * 2.0);
    let b = Bounds::new(p - point(px(r), px(r)), size(d, d));
    w.paint_quad(fill(b, cor).corner_radii(px(r)));
}

fn texto(
    w: &mut Window,
    cx: &mut App,
    p: Point<Pixels>,
    texto: impl Into<SharedString>,
    cor: Hsla,
) {
    let texto = texto.into();
    let run = TextRun {
        len: texto.len(),
        font: font(FONTE),
        color: cor,
        background_color: None,
        underline: None,
        strikethrough: None,
    };
    let linha = w.text_system().shape_line(texto, px(12.), &[run], None);
    let _ = linha.paint(p, px(16.), w, cx);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn planta_mantem_coordenadas_da_sala_com_centro_deslocado() {
        let vista = Planta {
            bounds: Bounds::new(point(px(10.), px(20.)), size(px(800.), px(500.))),
            centro: [0.6, -0.4],
            escala: 200.,
        };
        let p = [0.92, -0.05];
        assert!(distancia(p, vista.mundo(vista.tela(p))) < 1e-6);
        assert!(vista.tela(p).y < vista.tela(vista.centro).y);
    }

    #[test]
    fn amostragem_do_lapis_preserva_extremo_e_limita_pontos() {
        let traco: Vec<_> = (0..=100).map(|i| [f64::from(i) / 100., 0.]).collect();
        let referencias = amostrar_rota(&traco, MAX_PONTOS - 1);
        assert_eq!(referencias.len(), MAX_PONTOS - 1);
        assert_eq!(referencias.last(), traco.last());
        assert_eq!(amostrar_rota(&traco[..3], MAX_PONTOS), traco[1..3]);
    }
}
