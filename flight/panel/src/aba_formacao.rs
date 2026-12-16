//! Aba dedicada de edição de formações multidrones e trajetórias: geometria (forma, tamanho, rotação, altura),
//! trajetória da formação (predefinidas ou waypoints editáveis), área livre e pré-visualização 3D animada.

use crate::interface::*;
use crate::tema::{MONO, Tema, cor};
use crate::{Acao, DicaTexto, Painel};
use gpui::{
    Context, FontWeight, IntoElement, ParentElement, SharedString, Styled, div, prelude::*, px,
    relative,
};

pub(crate) fn nome_trajetoria(t: &str) -> &'static str {
    match t {
        "hover" => "Hover",
        "circulo" => "Círculo",
        "oito" => "Oito",
        "waypoints" => "Waypoints",
        "personalizada" | "editado" => "Personalizada",
        _ => "Trajetória",
    }
}

pub(crate) fn nome_forma(f: &str) -> &'static str {
    match f {
        "posicao_inicial" => "Posição inicial",
        "triangulo" => "Triângulo",
        "v" => "Em V",
        "linha_x" => "Linha X",
        "linha_y" => "Linha Y",
        _ => "Formação",
    }
}

fn cartao_editor(titulo: &'static str, tema: Tema) -> gpui::Div {
    div()
        .flex()
        .flex_col()
        .gap_2()
        .p_3()
        .rounded_md()
        .border_1()
        .border_color(cor(tema.borda, 1.0))
        .bg(cor(tema.painel, 1.0))
        .child(rotulo(titulo, tema))
}

impl Painel {
    pub(crate) fn centro_area_formacao(&self) -> [f64; 2] {
        self.cfg_formacao
            .centro_area
            .or_else(|| {
                self.previa
                    .as_ref()
                    .and_then(|p| p.centro)
                    .map(|[x, y, _]| [x, y])
            })
            .unwrap_or([0.0, 0.0])
    }

    /// Aba completa "Formação": à esquerda, pré-visualização 3D grande + barra de reprodução e validação;
    /// à direita, editor dedicado (geometria, trajetória/waypoints e execução).
    pub(crate) fn aba_formacao(&self, cx: &mut Context<Self>) -> impl IntoElement {
        div()
            .flex_1()
            .min_h_0()
            .flex()
            .gap_2()
            .p_2()
            .child(
                div()
                    .flex_1()
                    .min_w_0()
                    .flex()
                    .flex_col()
                    .gap_2()
                    .child(
                        div().flex().child(
                            trilho(self.tema())
                                .child(self.seg(
                                    "mapa-formacao",
                                    "Mapa 3D",
                                    !self.editor_rota.aberto,
                                    Acao::EditorRota(false),
                                    cx,
                                ))
                                .child(self.seg(
                                    "editor-rota",
                                    "Editor 2D",
                                    self.editor_rota.aberto,
                                    Acao::EditorRota(true),
                                    cx,
                                )),
                        ),
                    )
                    .child(if self.editor_rota.aberto {
                        self.tela_rota(cx).into_any_element()
                    } else {
                        self.mapa(cx).into_any_element()
                    })
                    .child(self.barra_previa(cx)),
            )
            .child(self.coluna_editor_formacao(cx))
    }

    /// Barra abaixo da cena 3D na aba Formação: reprodução animada da prévia, linha do tempo e resumo geométrico.
    fn barra_previa(&self, cx: &mut Context<Self>) -> impl IntoElement {
        let tema = self.tema();
        let texto2 = cor(tema.texto2, 1.0);
        let voando = self.formacao.is_some();
        let previa = self
            .previa
            .as_ref()
            .filter(|p| p.id == self.previa_id && self.editor_rota.arrasto.is_none());
        let tem_previa = previa.is_some_and(|p| !p.trilhas.is_empty());
        let duracao = previa.and_then(|p| p.duracao).unwrap_or(0.0);
        let t_atual = self.animacao_previa * duracao;
        let invalida = previa.is_some_and(|p| p.erro.is_some());

        let mut linha_topo = div().flex().flex_wrap().items_center().gap_2();
        if let Some(p) = previa {
            let (lbl, c) = if p.erro.is_some() {
                ("Rota inválida", tema.perigo)
            } else {
                ("Rota válida", tema.ok)
            };
            linha_topo = linha_topo
                .child(chip(lbl, c, p.erro.is_some(), tema))
                .child(chip(
                    if p.nominal {
                        "posições nominais"
                    } else {
                        "posições medidas"
                    },
                    tema.texto2,
                    false,
                    tema,
                ));
            if let Some(d) = p.duracao {
                linha_topo = linha_topo.child(
                    div()
                        .text_size(px(12.))
                        .font_family(MONO)
                        .text_color(cor(tema.texto, 1.0))
                        .child(format!("Duração {d:.1} s")),
                );
            }
            if let Some(dm) = p.distancia_min {
                let c_dm = if dm < self.limites_formacao.d_seg * 100.0 - 0.1 {
                    tema.perigo
                } else {
                    tema.ok
                };
                linha_topo = linha_topo.child(
                    div()
                        .text_size(px(12.))
                        .font_family(MONO)
                        .text_color(cor(c_dm, 1.0))
                        .child(format!("Dist. mín. {dm:.0} cm")),
                );
            }
            if let Some([ax, ay]) = p.area_usada {
                linha_topo = linha_topo.child(
                    div()
                        .text_size(px(12.))
                        .font_family(MONO)
                        .text_color(texto2)
                        .child(format!("Área ocupada {ax:.0} × {ay:.0} cm")),
                );
            }
        } else {
            linha_topo = linha_topo.child(
                div()
                    .text_size(px(12.))
                    .text_color(texto2)
                    .child("Calculando prévia…"),
            );
        }

        // Controles de reprodução da pré-visualização animada
        let pode_anim = tem_previa && !voando;
        let rot_play = if self.tocando_previa {
            "Pausar"
        } else {
            "Pré-visualizar"
        };
        let mut marcadores = trilho(tema);
        for pct in [0usize, 25, 50, 75, 100] {
            let frac = pct as f64 / 100.0;
            let ativo = (self.animacao_previa - frac).abs() < 0.04;
            marcadores = marcadores.child(
                segmento(
                    ("previa-pct", pct),
                    format!("{pct}%"),
                    ativo,
                    pode_anim,
                    tema,
                )
                .when(pode_anim, |s| {
                    s.on_click(cx.listener(move |this, _, _, cx| {
                        this.acao(Acao::DefinirProgressoPrevia(frac), cx)
                    }))
                }),
            );
        }

        let barra_tempo = div()
            .flex()
            .flex_wrap()
            .items_center()
            .gap_2()
            .child(self.bt(
                "tocar-previa",
                rot_play,
                if self.tocando_previa {
                    "minus"
                } else {
                    "arrow-up"
                },
                if self.tocando_previa {
                    Estilo::Aviso
                } else {
                    Estilo::Normal
                },
                pode_anim,
                Acao::AlternarAnimacaoPrevia,
                cx,
            ))
            .child(self.bt(
                "reiniciar-previa",
                "0%",
                "rotate-ccw",
                Estilo::Normal,
                pode_anim,
                Acao::DefinirProgressoPrevia(0.0),
                cx,
            ))
            .child(
                div()
                    .flex_1()
                    .min_w(px(120.))
                    .h(px(8.))
                    .rounded_full()
                    .bg(cor(tema.grade, 1.0))
                    .child(
                        div()
                            .h_full()
                            .rounded_full()
                            .w(relative(self.animacao_previa.clamp(0.0, 1.0) as f32))
                            .bg(cor(if invalida { tema.perigo } else { tema.info }, 1.0)),
                    ),
            )
            .child(numero(
                format!("{t_atual:4.1} / {duracao:.1} s"),
                86.,
                12.,
                texto2,
            ))
            .child(marcadores);

        div()
            .flex_none()
            .flex()
            .flex_col()
            .gap_2()
            .p_3()
            .rounded_md()
            .border_1()
            .border_color(cor(if invalida { tema.perigo } else { tema.borda }, 1.0))
            .bg(cor(tema.painel, 1.0))
            .child(linha_topo)
            .when_some(previa.and_then(|p| p.erro.clone()), |d, err| {
                d.child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .px_2()
                        .py_1()
                        .rounded_sm()
                        .bg(cor(tema.perigo, tema.tinta()))
                        .text_size(px(12.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(cor(tema.perigo, 1.0))
                        .child(icone("triangle-alert", cor(tema.perigo, 1.0), 14.))
                        .child(err),
                )
            })
            .child(barra_tempo)
    }

    /// Mantém a execução à vista enquanto os ajustes e o registro rolam.
    fn coluna_editor_formacao(&self, cx: &mut Context<Self>) -> impl IntoElement {
        let tema = self.tema();
        div()
            .w(relative(0.37))
            .min_w(px(420.))
            .max_w(px(530.))
            .flex_none()
            .min_h_0()
            .flex()
            .flex_col()
            .gap_2()
            .child(self.card_execucao_formacao(cx).flex_none())
            .child(
                div()
                    .id("editor-formacao")
                    .flex_1()
                    .min_h_0()
                    .overflow_y_scroll()
                    .flex()
                    .flex_col()
                    .gap_2()
                    .child(self.card_trajetoria_formacao(cx).flex_none())
                    .child(self.card_geometria_formacao(cx).flex_none())
                    .child(self.card_controle_formacao().flex_none())
                    .when(self.resultado.is_some(), |d| {
                        d.child(self.card_resultado_formacao(tema))
                    })
                    .children(self.registro_formacao(tema)),
            )
    }

    fn card_execucao_formacao(&self, cx: &mut Context<Self>) -> gpui::Div {
        let tema = self.tema();
        let texto2 = cor(tema.texto2, 1.0);
        let conectados = self.drones_conectados();
        let voando = self.formacao.is_some();
        let livres = conectados
            .iter()
            .all(|&i| self.drones[i].est.tarefa.is_none() && !self.drones[i].est.voando);
        let bloqueado = conectados
            .iter()
            .any(|&i| self.drones[i].est.bloqueio().is_some());
        let previa_atual = self.previa.as_ref().filter(|p| p.id == self.previa_id);
        let calculando =
            self.mostrar_previa && (previa_atual.is_none() || self.editor_rota.arrasto.is_some());
        let rota_ok = !calculando && previa_atual.is_none_or(|p| p.erro.is_none());
        let pronto = !self.trajetorias.is_empty();
        let exigir_tres = self.cfg_formacao.exigir_tres;
        let quantidade_ok = self.quantidade_formacao_valida(conectados.len());
        let pode = pronto
            && self.caiu.is_none()
            && !voando
            && livres
            && !bloqueado
            && quantidade_ok
            && rota_ok;

        let mut drones_chips = div().flex().flex_wrap().items_center().gap_1p5();
        for (i, d) in self.drones.iter().enumerate() {
            let motivo = d.est.bloqueio();
            let travado = motivo.is_some();
            let lbl = match motivo {
                Some(m) => format!("{} ({m})", d.info.nome),
                None => d.info.nome.clone(),
            };
            let c = if travado {
                tema.perigo
            } else if d.est.conectado {
                tema.drone(i)
            } else {
                tema.texto2
            };
            drones_chips = drones_chips.child(chip(lbl, c, travado, tema));
        }

        let n = if exigir_tres {
            3
        } else {
            conectados.len().max(2)
        };
        let rotulo_voar = format!("Voar formação ({n} drones)");
        let mut card = cartao_editor("Execução", tema)
            .when(voando, |d| d.border_color(cor(tema.info, 1.0)))
            .when(bloqueado && !voando, |d| {
                d.border_color(cor(tema.perigo, 1.0))
            })
            .when(!voando, |d| {
                d.child(
                    trilho(tema)
                        .child(self.seg(
                            "ed-drones-auto",
                            "2 ou 3 conectados",
                            !exigir_tres,
                            Acao::ExigirTresDrones(false),
                            cx,
                        ))
                        .child(self.seg(
                            "ed-drones-tres",
                            "3 drones juntos",
                            exigir_tres,
                            Acao::ExigirTresDrones(true),
                            cx,
                        )),
                )
            })
            .child(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .gap_2()
                    .child(drones_chips)
                    .child(self.bt(
                        "ed-voar-formacao",
                        &rotulo_voar,
                        "arrow-up",
                        Estilo::Primario,
                        pode,
                        Acao::VoarFormacao,
                        cx,
                    )),
            );

        if let Some(f) = &self.formacao {
            let fase = format!(
                "{} · {} · {}",
                f.fase.clone().unwrap_or_default(),
                f.forma.as_deref().map_or("", nome_forma),
                f.trajetoria.as_deref().map_or("", nome_trajetoria),
            );
            let progresso = match (f.t, f.duracao) {
                (Some(t), Some(d)) if d > 0.0 => (t / d).clamp(0.0, 1.0) as f32,
                _ => 0.0,
            };
            let tempo = match (f.t, f.duracao) {
                (Some(t), Some(d)) => format!("{t:4.1} / {d:.1} s"),
                _ => String::new(),
            };
            let mut erros = div().flex().flex_wrap().items_center().gap_2();
            for (n, e) in f.drones.iter().zip(f.erros.clone().unwrap_or_default()) {
                let i = self.indice(n).unwrap_or(0);
                erros = erros.child(
                    div()
                        .flex()
                        .items_center()
                        .gap_1()
                        .child(ponto(cor(tema.drone(i), 1.0), 8.))
                        .child(div().text_size(px(12.)).font_family(MONO).child(format!(
                            "{n}: {} cm",
                            e.map_or("—".into(), |v| format!("{:.1}", v * 100.0))
                        ))),
                );
            }
            if let Some(dm) = f.distancia_min {
                erros = erros.child(chip(
                    format!("dist. mín. {dm:.0} cm"),
                    if dm < 35.0 { tema.aviso } else { tema.ok },
                    false,
                    tema,
                ));
            }
            card = card
                .child(
                    div()
                        .text_size(px(13.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(cor(tema.info, 1.0))
                        .child(fase),
                )
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .child(
                            div()
                                .flex_1()
                                .h(px(7.))
                                .rounded_full()
                                .bg(cor(tema.grade, 1.0))
                                .child(
                                    div()
                                        .h_full()
                                        .rounded_full()
                                        .w(relative(progresso))
                                        .bg(cor(tema.info, 1.0)),
                                ),
                        )
                        .child(numero(tempo, 82., 12., texto2)),
                )
                .child(erros);
        } else if bloqueado {
            let aviso = div()
                .flex()
                .items_center()
                .justify_between()
                .gap_2()
                .px_2()
                .py_1p5()
                .rounded_sm()
                .bg(cor(tema.perigo, tema.tinta()))
                .child(
                    div()
                        .flex_1()
                        .min_w_0()
                        .text_size(px(12.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(cor(tema.perigo, 1.0))
                        .child("O supervisor bloqueou o voo. Confira os estados acima."),
                )
                .when(self.modo != crate::Modo::Real, |d| {
                    let rot = if self.modo == crate::Modo::Sim {
                        "Reiniciar simulador"
                    } else {
                        "Reiniciar demo"
                    };
                    d.child(self.bt(
                        "ed-reiniciar-sim",
                        rot,
                        "rotate-ccw",
                        Estilo::Perigo,
                        true,
                        Acao::ReiniciarPonte,
                        cx,
                    ))
                });
            card = card.child(aviso);
        } else if !pode {
            let motivo = if !pronto {
                "Aguardando conexão com a ponte."
            } else if !quantidade_ok && exigir_tres {
                "Conecte os 3 drones na aba Operação."
            } else if !quantidade_ok {
                "Conecte 2 ou 3 drones na aba Operação para voar em formação."
            } else if !livres {
                "Há drones ocupados ou voando."
            } else if calculando {
                "Aguardando a prévia da rota."
            } else if !rota_ok {
                "Ajuste a geometria, área ou waypoints até a prévia ficar válida."
            } else {
                "Ponte indisponível."
            };
            card = card.child(div().text_size(px(12.)).text_color(texto2).child(motivo));
        }

        card
    }

    fn registro_formacao(&self, tema: Tema) -> Option<gpui::Div> {
        let eventos: Vec<_> = self
            .log
            .iter()
            .filter(|l| {
                let t = l.texto.as_str();
                if t.starts_with("enlace carregado") || t.starts_with("ponte:") {
                    return false;
                }
                l.nivel == crate::estado::Nivel::Erro
                    || l.nivel == crate::estado::Nivel::Aviso
                    || t.contains("Pré-voo")
                    || t.contains("Decolando")
                    || t.contains("Formação")
                    || t.contains("formação")
                    || t.contains("FALHOU")
                    || t.contains("REPROV")
                    || t.contains("Motores desligados")
                    || t.contains("Pousando")
                    || t.contains("interrompido")
            })
            .rev()
            .take(5)
            .collect();
        if !eventos.is_empty() {
            let mut reg = cartao_editor("Registro de voo", tema)
                .flex_none()
                .font_family(MONO)
                .text_size(px(11.))
                .line_height(px(15.));
            for l in eventos.into_iter().rev() {
                let c = match l.nivel {
                    crate::estado::Nivel::Erro => tema.perigo,
                    crate::estado::Nivel::Aviso => tema.aviso,
                    crate::estado::Nivel::Info => tema.texto2,
                };
                reg = reg.child(
                    div()
                        .overflow_hidden()
                        .whitespace_nowrap()
                        .text_ellipsis()
                        .text_color(cor(c, 1.0))
                        .child(l.texto.clone()),
                );
            }
            return Some(reg);
        }
        None
    }

    fn card_geometria_formacao(&self, cx: &mut Context<Self>) -> gpui::Div {
        let tema = self.tema();
        let cfg = &self.cfg_formacao;
        let lim = &self.limites_formacao;
        let hab = self.pronto && self.formacao.is_none();

        let forma_medida = cfg.forma == "posicao_inicial";
        let mut formas = trilho(tema).flex_wrap();
        for f in &lim.formas {
            let f_clone = f.clone();
            let sel = cfg.forma == *f;
            formas = formas.child(
                segmento(
                    SharedString::from(format!("forma-{f}")),
                    nome_forma(f),
                    sel,
                    hab,
                    tema,
                )
                .when(hab, |s| {
                    s.on_click(cx.listener(move |this, _, _, cx| {
                        this.acao(Acao::FormaFormacao(f_clone.clone()), cx)
                    }))
                }),
            );
        }

        let stepper = |id_m: &'static str,
                       id_p: &'static str,
                       rot: &str,
                       val: String,
                       pode_m: bool,
                       pode_p: bool,
                       am: Acao,
                       ap: Acao,
                       cx: &mut Context<Self>| {
            div()
                .flex()
                .items_center()
                .justify_between()
                .gap_2()
                .child(
                    div()
                        .text_size(px(13.))
                        .text_color(cor(tema.texto, 1.0))
                        .child(rot.to_string()),
                )
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_1p5()
                        .child(
                            self.bt(id_m, "", "minus", Estilo::Normal, hab && pode_m, am, cx)
                                .px_2(),
                        )
                        .child(numero(val, 68., 13., cor(tema.texto, 1.0)))
                        .child(
                            self.bt(id_p, "", "plus", Estilo::Normal, hab && pode_p, ap, cx)
                                .px_2(),
                        ),
                )
        };

        cartao_editor("Disposição dos drones", tema)
            .child(formas)
            .when(!forma_medida, |d| {
                d.child(stepper(
                    "esp-menos",
                    "esp-mais",
                    "Tamanho (espaçamento entre drones)",
                    format!("{:.0} cm", cfg.espacamento * 100.0),
                    cfg.espacamento > lim.espacamento_min + 1e-4,
                    cfg.espacamento < lim.espacamento_max - 1e-4,
                    Acao::EspacamentoFormacao(-0.05),
                    Acao::EspacamentoFormacao(0.05),
                    cx,
                ))
            })
            .when(!forma_medida, |d| {
                d.child(stepper(
                    "rot-menos",
                    "rot-mais",
                    "Orientação (rotação em Z)",
                    format!("{:.0}°", cfg.rotacao),
                    true,
                    true,
                    Acao::RotacaoFormacao(-15.0),
                    Acao::RotacaoFormacao(15.0),
                    cx,
                ))
            })
            .child(stepper(
                "alt-f-menos",
                "alt-f-mais",
                "Altura da formação",
                format!("{:.0} cm", cfg.altura * 100.0),
                cfg.altura > lim.altura_min + 1e-4,
                cfg.altura < lim.altura_max - 1e-4,
                Acao::AlturaFormacao(-0.05),
                Acao::AlturaFormacao(0.05),
                cx,
            ))
    }

    fn card_controle_formacao(&self) -> gpui::Div {
        let tema = self.tema();
        let lim = &self.limites_formacao;
        cartao_editor("Controle de posição", tema)
            .child(div().text_size(px(13.)).child("Cada Crazyflie controla posição, atitude e empuxo."))
            .child(div().text_size(px(12.)).text_color(cor(tema.texto2, 1.0))
                .child("O painel envia as posições da trajetória e mantém a orientação de decolagem."))
            .child(div().text_size(px(12.)).text_color(cor(tema.texto2, 1.0))
                .child(format!("Separação planejada ≥ {:.0} cm. Pouso abaixo de {:.0} cm.",
                    lim.d_seg * 100.0, lim.distancia_min * 100.0)))
    }

    fn card_trajetoria_formacao(&self, cx: &mut Context<Self>) -> gpui::Div {
        let tema = self.tema();
        let texto2 = cor(tema.texto2, 1.0);
        let cfg = &self.cfg_formacao;
        let lim = &self.limites_formacao;
        let hab = self.pode_editar_rota();

        let mut trajs = trilho(tema).flex_wrap();
        for (i, t) in self.trajetorias.iter().enumerate() {
            let sel = !cfg.personalizada && self.trajetoria == i;
            trajs = trajs.child(
                segmento(("ed-traj", i), nome_trajetoria(t), sel, hab, tema).when(hab, |s| {
                    s.on_click(
                        cx.listener(move |this, _, _, cx| this.acao(Acao::Trajetoria(i), cx)),
                    )
                }),
            );
        }
        trajs = trajs.child(
            segmento(
                "ed-traj-pers",
                "Personalizada",
                cfg.personalizada,
                hab,
                tema,
            )
            .when(hab, |s| {
                s.on_click(cx.listener(|this, _, _, cx| this.acao(Acao::EditarCaminho, cx)))
            }),
        );

        let area_min = ((lim.area_min * 100.0).floor() + 10.0) / 100.0;
        let mut presets_area = trilho(tema).flex_wrap();
        for (i, (area, rotulo)) in [
            ([1.0_f64, 1.0], "1 × 1"),
            ([1.5, 1.5], "1,5 × 1,5"),
            ([2.0, 1.5], "2 × 1,5"),
            ([1.5, 2.0], "1,5 × 2"),
            ([2.0, 2.0], "2 × 2"),
            ([2.5, 2.5], "2,5 × 2,5"),
        ]
        .into_iter()
        .enumerate()
        {
            if area.iter().all(|lado| *lado <= lim.area_max + 1e-6) {
                let sel = cfg
                    .area
                    .iter()
                    .zip(area)
                    .all(|(atual, preset)| (atual - preset).abs() < 0.01);
                presets_area = presets_area.child(
                    segmento(("area-pre", i), rotulo, sel, hab, tema).when(hab, |s| {
                        s.on_click(cx.listener(move |this, _, _, cx| {
                            this.acao(Acao::DefinirAreaFormacao(area), cx)
                        }))
                    }),
                );
            }
        }

        let mut vel_trilho = trilho(tema);
        for (idx, (rot, v)) in [("0,6×", 0.6_f64), ("1,0×", 1.0), ("1,3×", 1.3)]
            .into_iter()
            .enumerate()
        {
            let sel = (cfg.velocidade - v).abs() < 0.05;
            vel_trilho =
                vel_trilho.child(
                    segmento(("vel-f", idx), rot, sel, hab, tema).when(hab, |s| {
                        s.on_click(cx.listener(move |this, _, _, cx| {
                            this.acao(Acao::VelocidadeFormacao(v), cx)
                        }))
                    }),
                );
        }

        let mut card = cartao_editor("Manobra", tema)
            .child(trajs)
            .child(
                div()
                    .text_size(px(12.))
                    .text_color(texto2)
                    .child("Área disponível · X × Y (m)"),
            )
            .child(presets_area)
            .child(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .gap_2()
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .gap_1p5()
                            .child(div().text_size(px(12.)).text_color(texto2).child("X"))
                            .child(
                                self.bt(
                                    "ed-ax-m",
                                    "",
                                    "minus",
                                    Estilo::Normal,
                                    hab && cfg.area[0] > area_min,
                                    Acao::AreaFormacao(0, -0.10),
                                    cx,
                                )
                                .px_2(),
                            )
                            .child(numero(
                                format!("{:.0} cm", cfg.area[0] * 100.0),
                                54.,
                                12.,
                                cor(tema.texto, 1.0),
                            ))
                            .child(
                                self.bt(
                                    "ed-ax-p",
                                    "",
                                    "plus",
                                    Estilo::Normal,
                                    hab && cfg.area[0] < lim.area_max - 1e-4,
                                    Acao::AreaFormacao(0, 0.10),
                                    cx,
                                )
                                .px_2(),
                            ),
                    )
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .gap_1p5()
                            .child(div().text_size(px(12.)).text_color(texto2).child("Y"))
                            .child(
                                self.bt(
                                    "ed-ay-m",
                                    "",
                                    "minus",
                                    Estilo::Normal,
                                    hab && cfg.area[1] > area_min,
                                    Acao::AreaFormacao(1, -0.10),
                                    cx,
                                )
                                .px_2(),
                            )
                            .child(numero(
                                format!("{:.0} cm", cfg.area[1] * 100.0),
                                54.,
                                12.,
                                cor(tema.texto, 1.0),
                            ))
                            .child(
                                self.bt(
                                    "ed-ay-p",
                                    "",
                                    "plus",
                                    Estilo::Normal,
                                    hab && cfg.area[1] < lim.area_max - 1e-4,
                                    Acao::AreaFormacao(1, 0.10),
                                    cx,
                                )
                                .px_2(),
                            ),
                    ),
            )
            .when(!cfg.personalizada, |d| {
                d.child(
                    div()
                        .flex()
                        .items_center()
                        .justify_between()
                        .gap_2()
                        .child(div().text_size(px(13.)).child("Escala da trajetória"))
                        .child(
                            div()
                                .flex()
                                .items_center()
                                .gap_1p5()
                                .child(
                                    self.bt(
                                        "esc-m",
                                        "",
                                        "minus",
                                        Estilo::Normal,
                                        hab && cfg.escala > 0.15,
                                        Acao::EscalaTrajetoria(-0.1),
                                        cx,
                                    )
                                    .px_2(),
                                )
                                .child(numero(
                                    format!("{:.0}%", cfg.escala * 100.0),
                                    54.,
                                    13.,
                                    cor(tema.texto, 1.0),
                                ))
                                .child(
                                    self.bt(
                                        "esc-p",
                                        "",
                                        "plus",
                                        Estilo::Normal,
                                        hab && cfg.escala < 0.99,
                                        Acao::EscalaTrajetoria(0.1),
                                        cx,
                                    )
                                    .px_2(),
                                ),
                        ),
                )
            })
            .child(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .gap_2()
                    .child(div().text_size(px(13.)).child("Velocidade"))
                    .child(vel_trilho),
            );

        card = card
            .child(self.bt(
                "ajustes-waypoints",
                if self.editor_rota.ajustes {
                    "Fechar ajustes de precisão"
                } else {
                    "Ajustes de precisão"
                },
                "chevron-down",
                Estilo::Normal,
                true,
                Acao::AjustesRota,
                cx,
            ))
            .when(self.editor_rota.ajustes, |d| {
                let mut centro = div()
                    .flex()
                    .justify_between()
                    .items_center()
                    .gap_2()
                    .flex_wrap()
                    .child(
                        div()
                            .text_size(px(12.))
                            .text_color(texto2)
                            .child("Centro da área"),
                    );
                for (i, eixo) in ["X", "Y"].into_iter().enumerate() {
                    centro = centro.child(
                        div()
                            .flex()
                            .items_center()
                            .gap_1()
                            .child(div().text_size(px(12.)).text_color(texto2).child(eixo))
                            .child(
                                self.bt(
                                    ("centro-m", i),
                                    "",
                                    "minus",
                                    Estilo::Normal,
                                    hab,
                                    Acao::DeslocarCentroArea(i, -0.10),
                                    cx,
                                )
                                .px_2(),
                            )
                            .child(numero(
                                format!("{:+.0} cm", self.centro_area_formacao()[i] * 100.0),
                                55.,
                                12.,
                                cor(tema.texto, 1.0),
                            ))
                            .child(
                                self.bt(
                                    ("centro-p", i),
                                    "",
                                    "plus",
                                    Estilo::Normal,
                                    hab,
                                    Acao::DeslocarCentroArea(i, 0.10),
                                    cx,
                                )
                                .px_2(),
                            ),
                    );
                }
                d.child(centro).when(cfg.personalizada, |d| {
                    d.child(self.editor_waypoints_formacao(hab, cx))
                })
            });
        card
    }

    /// Editor de waypoints do centroide da formação ([ΔX, ΔY, ΔZ, ΔRot°]): a formação inteira acompanha cada ponto.
    fn editor_waypoints_formacao(&self, hab: bool, cx: &mut Context<Self>) -> gpui::Div {
        let tema = self.tema();
        let texto2 = cor(tema.texto2, 1.0);
        let cfg = &self.cfg_formacao;
        let idx = cfg.ponto_sel.min(cfg.pontos.len().saturating_sub(1));
        let wp = cfg.pontos.get(idx).copied().unwrap_or([0.0; 4]);

        let mut lista = div().flex().flex_wrap().items_center().gap_1();
        for (i, p) in cfg.pontos.iter().enumerate() {
            let lbl = format!("P{}", i + 1);
            let dica = format!(
                "({:+.0}, {:+.0}, {:+.0} cm · {:+.0}°)",
                p[0] * 100.0,
                p[1] * 100.0,
                p[2] * 100.0,
                p[3]
            );
            lista = lista.child(
                segmento(("wp-f", i), lbl, i == idx, hab, tema)
                    .when(hab, |s| {
                        s.on_click(cx.listener(move |this, _, _, cx| {
                            this.acao(Acao::SelecionarPonto(i), cx)
                        }))
                    })
                    .tooltip_texto(match i {
                        0 => "Waypoint 1 da formação",
                        1 => "Waypoint 2 da formação",
                        2 => "Waypoint 3 da formação",
                        _ => "Waypoint da formação",
                    }),
            );
            let _ = dica;
        }

        let passo_trilho = trilho(tema)
            .child(
                segmento(
                    "wp-p5",
                    "5 cm",
                    (cfg.passo_wp - 0.05).abs() < 0.005,
                    hab,
                    tema,
                )
                .when(hab, |s| {
                    s.on_click(
                        cx.listener(|this, _, _, cx| this.acao(Acao::PassoWaypoint(0.05), cx)),
                    )
                }),
            )
            .child(
                segmento(
                    "wp-p10",
                    "10 cm",
                    (cfg.passo_wp - 0.10).abs() < 0.005,
                    hab,
                    tema,
                )
                .when(hab, |s| {
                    s.on_click(
                        cx.listener(|this, _, _, cx| this.acao(Acao::PassoWaypoint(0.10), cx)),
                    )
                }),
            );

        let passo = cfg.passo_wp;
        let ajuste = |id_m: &'static str,
                      id_p: &'static str,
                      nome: &str,
                      val: String,
                      eixo: usize,
                      d: f64,
                      cx: &mut Context<Self>| {
            div()
                .flex()
                .items_center()
                .justify_between()
                .gap_2()
                .child(
                    div()
                        .text_size(px(12.))
                        .text_color(texto2)
                        .child(nome.to_string()),
                )
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_1()
                        .child(
                            self.bt(
                                id_m,
                                "",
                                "minus",
                                Estilo::Normal,
                                hab,
                                Acao::MoverPonto(eixo, -d),
                                cx,
                            )
                            .px_2(),
                        )
                        .child(numero(val, 68., 12., cor(tema.texto, 1.0)))
                        .child(
                            self.bt(
                                id_p,
                                "",
                                "plus",
                                Estilo::Normal,
                                hab,
                                Acao::MoverPonto(eixo, d),
                                cx,
                            )
                            .px_2(),
                        ),
                )
        };

        // Padrões rápidos para facilitar testes multi-waypoint da formação
        let mut padroes = div().flex().flex_wrap().items_center().gap_1p5();
        for (id, rot, chave) in [
            ("pat-ida", "Ida e volta", "ida_volta"),
            ("pat-quad", "Quadrado", "quadrado"),
            ("pat-giro", "Giro 90°", "giro"),
        ] {
            padroes = padroes.child(self.bt(
                id,
                rot,
                "",
                Estilo::Normal,
                hab,
                Acao::PadraoWaypoints(chave),
                cx,
            ));
        }

        div()
            .flex()
            .flex_col()
            .gap_2()
            .pt_2()
            .border_t_1()
            .border_color(cor(tema.borda, 1.0))
            .child(
                div()
                    .text_size(px(12.))
                    .text_color(texto2)
                    .child("Waypoints da formação (o centroide percorre cada ponto e a geometria inteira acompanha e gira junto):"),
            )
            .child(
                div()
                    .flex()
                    .flex_wrap()
                    .items_center()
                    .justify_between()
                    .gap_2()
                    .child(lista)
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .gap_1()
                            .child(self.bt("wp-add", "Adicionar", "plus", Estilo::Normal, hab && cfg.pontos.len() < crate::editor_rota::MAX_PONTOS, Acao::InserirPonto, cx))
                            .child(self.bt("wp-rem", "", "minus", Estilo::Normal, hab && cfg.pontos.len() > 1, Acao::RemoverPonto, cx).px_2().tooltip_texto("Remover waypoint selecionado")),
                    ),
            )
            .child(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .gap_2()
                    .child(rotulo(format!("Editando P{} de {}", idx + 1, cfg.pontos.len()), tema))
                    .child(passo_trilho),
            )
            .child(ajuste("wp-xm", "wp-xp", "Deslocamento X", format!("{:+.0} cm", wp[0] * 100.0), 0, passo, cx))
            .child(ajuste("wp-ym", "wp-yp", "Deslocamento Y", format!("{:+.0} cm", wp[1] * 100.0), 1, passo, cx))
            .child(ajuste("wp-zm", "wp-zp", "Deslocamento Z", format!("{:+.0} cm", wp[2] * 100.0), 2, 0.05, cx))
            .child(ajuste("wp-rm", "wp-rp", "Rotação da formação", format!("{:+.0}°", wp[3]), 3, 15.0, cx))
            .child(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .gap_2()
                    .pt_1()
                    .child(div().text_size(px(11.)).text_color(texto2).child("Modelos"))
                    .child(padroes),
            )
    }

    fn card_resultado_formacao(&self, tema: Tema) -> impl IntoElement {
        let Some(r) = &self.resultado else {
            return div();
        };
        let texto2 = cor(tema.texto2, 1.0);
        let rms: Vec<String> = r
            .drones
            .iter()
            .zip(&r.rms)
            .map(|(n, v)| format!("{n}: {} cm", v.map_or("—".into(), |x| format!("{x:.1}"))))
            .collect();
        cartao_editor("Último voo em formação", tema)
            .child(
                div()
                    .flex()
                    .flex_wrap()
                    .gap_1p5()
                    .child(chip(
                        nome_forma(r.forma.as_deref().unwrap_or("triangulo")),
                        tema.info,
                        false,
                        tema,
                    ))
                    .child(chip(
                        nome_trajetoria(&r.trajetoria),
                        tema.texto2,
                        false,
                        tema,
                    ))
                    .child(chip("Posição pelo firmware", tema.texto2, false, tema)),
            )
            .child(
                div()
                    .text_size(px(12.))
                    .font_family(MONO)
                    .text_color(cor(tema.texto, 1.0))
                    .child(format!("RMS: {}", rms.join(" · "))),
            )
            .child(
                div()
                    .text_size(px(12.))
                    .font_family(MONO)
                    .text_color(cor(tema.texto, 1.0))
                    .child(format!(
                        "Geometria RMS {:.1} cm (máx. {:.1} cm) · dist. mín. {:.0} cm",
                        r.formacao_rms.unwrap_or(f64::NAN),
                        r.formacao_max.unwrap_or(f64::NAN),
                        r.distancia_min.unwrap_or(f64::NAN),
                    )),
            )
            .child(
                div()
                    .text_size(px(11.))
                    .text_color(texto2)
                    .child(format!("{} amostras · {}", r.amostras, r.arquivo)),
            )
    }
}
