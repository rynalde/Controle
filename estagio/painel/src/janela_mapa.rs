//! Janela do mapa da sala: geometria das estações (procedimento da Bitcraze ou simples), conferência com trena e
//! cópia do mapa da sala para os outros drones. Os procedimentos são os de estagio/mapa.py, rodando na ponte; cada
//! pergunta que eles fariam no terminal chega como o passo do drone (`estado.pergunta`) e é respondida aqui.

use crate::estado::*;
use crate::interface::*;
use crate::tema::{MONO, cor};
use crate::{Acao, DicaTexto, Painel};
use gpui::{
    AnyElement, Context, FontWeight, IntoElement, ParentElement, Styled, div, prelude::*, px,
};

/// Tarefas da ponte que são procedimentos do mapa.
pub const TAREFAS_MAPA: [&str; 3] = ["geometria", "conferência", "cópia do mapa"];

/// "2026-12-07T18:40:12+00:00" → "07/12 18:40 UTC"
fn quando_curto(iso: &str) -> String {
    let (data, hora) = iso.split_once('T').unwrap_or((iso, ""));
    let d: Vec<&str> = data.split('-').collect();
    match (d.as_slice(), hora.get(..5)) {
        ([_, m, dia], Some(h)) => format!("{dia}/{m} {h} UTC"),
        _ => iso.to_string(),
    }
}

impl Painel {
    pub(crate) fn passo_numerico(&self) -> bool {
        self.drones
            .get(self.mapa_drone)
            .and_then(|d| d.est.pergunta.as_ref())
            .is_some_and(|p| p.numero)
    }

    pub(crate) fn janela_mapa(&self, cx: &mut Context<Self>) -> AnyElement {
        let tema = self.tema();
        let texto2 = cor(tema.texto2, 1.0);
        let i = self.mapa_drone.min(self.drones.len().saturating_sub(1));
        let Some(d) = self.drones.get(i) else {
            return div().into_any_element();
        };
        let e = &d.est;
        let em_proc = e
            .tarefa
            .as_deref()
            .is_some_and(|t| TAREFAS_MAPA.contains(&t));
        let livre = e.conectado && e.tarefa.is_none() && !e.voando;
        let m = self.mapa_sala.clone().unwrap_or_default();

        // ------------------------------------------------------------ o mapa da sala
        let (t_sala, c_sala, detalhe) = if !m.existe {
            (
                "Sem mapa",
                tema.perigo,
                "Não há mapa da sala: faça a geometria com um drone.".to_string(),
            )
        } else if let Some(p) = &m.pendente {
            (
                "Geometria pendente",
                tema.aviso,
                format!("{p}. Sem isso, o pré-voo recusa (a não ser com “Sem conferência”)."),
            )
        } else {
            let quando = m
                .conferido_em
                .as_deref()
                .map(quando_curto)
                .unwrap_or_default();
            let vale = m
                .validade_h
                .map(|h| format!(" · vale {h:.0} h"))
                .unwrap_or_default();
            let como = match m.metodo.as_deref() {
                Some("trena") | None => "pela conferência com trena".to_string(),
                Some(g) => format!("pela {g}"),
            };
            (
                "Aceito",
                tema.ok,
                format!("Mapa aceito {como} em {quando}{vale}."),
            )
        };
        let sala = div()
            .flex()
            .flex_col()
            .gap_1()
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_2()
                    .child(rotulo("Mapa da sala", tema))
                    .child(chip(t_sala, c_sala, false, tema)),
            )
            .child(div().text_size(px(13.)).text_color(texto2).child(detalhe));

        // ------------------------------------------------------------ o drone
        let mut seletor = div().flex().items_center().gap_1();
        for (j, dj) in self.drones.iter().enumerate() {
            let ok = dj.est.conectado;
            let mut s = segmento(("mapa-drone", j), dj.info.nome.clone(), j == i, ok, tema);
            if ok && !em_proc {
                s = s
                    .on_click(cx.listener(move |this, _, _, cx| this.acao(Acao::MapaDrone(j), cx)));
            }
            seletor = seletor.child(s);
        }
        let (t_drone, c_drone, d_drone) = match (&e.mapa, e.conectado) {
            (_, false) => (
                "desconectado",
                tema.texto2,
                "Conecte o drone no cartão dele.".to_string(),
            ),
            (Some(p), true) if p.is_empty() => ("igual ao da sala", tema.ok, String::new()),
            (Some(p), true) => ("difere da sala", tema.aviso, p.join("; ")),
            (None, true) => ("lendo…", tema.texto2, String::new()),
        };
        let difere = e.mapa.as_ref().is_some_and(|p| !p.is_empty());
        let drone = div()
            .flex()
            .flex_col()
            .gap_2()
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_3()
                    .child(rotulo("Drone", tema))
                    .child(seletor)
                    .child(
                        div()
                            .text_size(px(12.))
                            .font_family(MONO)
                            .text_color(texto2)
                            .child(d.info.uri.clone()),
                    )
                    .child(div().flex_1())
                    .child(chip(format!("mapa {t_drone}"), c_drone, false, tema)),
            )
            .when(!d_drone.is_empty(), |c| {
                c.child(div().text_size(px(13.)).text_color(texto2).child(d_drone))
            })
            .when(difere && m.existe && !em_proc, |c| {
                c.child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .child(self.bt(
                            "copiar-mapa",
                            "Copiar o mapa da sala para este drone",
                            "copy",
                            Estilo::Primario,
                            livre,
                            Acao::CopiarMapa,
                            cx,
                        ))
                        .child(
                            div()
                                .text_size(px(12.))
                                .text_color(texto2)
                                .child("grava e lê de volta; o mapa da sala não muda"),
                        ),
                )
            });

        // ------------------------------------------------------------ procedimentos ou o passo atual
        let corpo = if em_proc {
            self.passo(i, cx)
        } else {
            self.procedimentos(i, livre, m.existe && !difere, cx)
        };

        // ------------------------------------------------------------ registro deste drone
        let linhas: Vec<_> = self
            .log
            .iter()
            .filter(|l| l.drone == Some(i))
            .rev()
            .take(9)
            .collect();
        let mut reg = div()
            .flex()
            .flex_col()
            .gap(px(1.))
            .font_family(MONO)
            .text_size(px(12.))
            .line_height(px(17.));
        for l in linhas.into_iter().rev() {
            let c = match l.nivel {
                Nivel::Info => {
                    if l.texto.starts_with('›') {
                        tema.texto2
                    } else {
                        tema.texto
                    }
                }
                Nivel::Aviso => tema.aviso,
                Nivel::Erro => tema.perigo,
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

        let caixa = div()
            .id("janela-mapa")
            .occlude()
            .w(px(820.))
            .max_h(gpui::relative(0.92))
            .overflow_y_scroll()
            .flex()
            .flex_col()
            .rounded_lg()
            .border_1()
            .border_color(cor(tema.borda, 1.0))
            .bg(cor(tema.painel, 1.0))
            .shadow_lg()
            .child(
                div()
                    .flex()
                    .flex_none()
                    .items_center()
                    .gap_2()
                    .h(px(48.))
                    .px_4()
                    .border_b_1()
                    .border_color(cor(tema.borda, 1.0))
                    .child(icone("map", cor(tema.texto, 1.0), 18.))
                    .child(
                        div()
                            .text_size(px(16.))
                            .font_weight(FontWeight::BOLD)
                            .child("Mapa da sala"),
                    )
                    .child(
                        div()
                            .text_size(px(13.))
                            .text_color(texto2)
                            .child("geometria das estações e conferência com trena"),
                    )
                    .child(div().flex_1())
                    .child(
                        self.bt(
                            "fechar-mapa",
                            "",
                            "x",
                            Estilo::Normal,
                            true,
                            Acao::JanelaMapa(false),
                            cx,
                        )
                        .px_2()
                        .tooltip_texto("Fechar (Esc); um passo novo abre de novo"),
                    ),
            )
            .child(
                div()
                    .flex()
                    .flex_col()
                    .gap_4()
                    .p_4()
                    .child(sala)
                    .child(div().h(px(1.)).bg(cor(tema.borda, 1.0)))
                    .child(drone)
                    .child(corpo)
                    .child(
                        div()
                            .flex()
                            .flex_col()
                            .gap_1()
                            .child(rotulo(format!("Registro · {}", d.info.nome), tema))
                            .child(
                                div()
                                    .p_2()
                                    .rounded_md()
                                    .bg(cor(tema.pagina, 1.0))
                                    .min_h(px(60.))
                                    .child(reg),
                            ),
                    ),
            );
        div()
            .id("fundo-mapa")
            .occlude()
            .absolute()
            .inset_0()
            .flex()
            .items_center()
            .justify_center()
            .bg(gpui::black().opacity(0.45))
            .child(caixa)
            .into_any_element()
    }

    /// Os três procedimentos, com uma linha do que cada um faz.
    fn procedimentos(
        &self,
        i: usize,
        livre: bool,
        mapa_igual: bool,
        cx: &mut Context<Self>,
    ) -> AnyElement {
        let tema = self.tema();
        let texto2 = cor(tema.texto2, 1.0);
        let d = &self.drones[i];
        let explica = |t: String| div().text_size(px(13.)).text_color(texto2).child(t);
        let linha = |bt: AnyElement, extra: Option<AnyElement>, t: String| {
            div()
                .flex()
                .flex_col()
                .gap_1()
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_3()
                        .child(bt)
                        .children(extra),
                )
                .child(explica(t))
        };
        let eixo = div()
            .flex()
            .items_center()
            .gap_2()
            .child(div().text_size(px(12.)).text_color(texto2).child("eixo X"))
            .child(
                trilho(tema)
                    .child(self.seg("eixo-1m", "1 m", !self.mapa_a4, Acao::EixoA4(false), cx))
                    .child(self.seg(
                        "eixo-a4",
                        "folha A4 (0,297 m)",
                        self.mapa_a4,
                        Acao::EixoA4(true),
                        cx,
                    )),
            );
        let motivo = if !d.est.conectado {
            Some("conecte o drone no cartão dele")
        } else if d.est.voando {
            Some("o drone está voando")
        } else if d.est.tarefa.is_some() {
            Some("o drone está ocupado")
        } else {
            None // no cabo USB também dá para medir; só não voa
        };
        let cm = self
            .mapa_sala
            .as_ref()
            .and_then(|m| m.distancia)
            .unwrap_or(0.5)
            * 100.0;
        div()
            .flex()
            .flex_col()
            .gap_3()
            .child(rotulo("Procedimentos", tema))
            .when_some(motivo, |c, t| c.child(div().text_size(px(13.)).text_color(cor(tema.aviso, 1.0)).child(t)))
            .child(linha(
                self.bt("geo", "Geometria (várias amostras)", "map", Estilo::Primario, livre, Acao::Geometria(false), cx).into_any_element(),
                Some(eixo.into_any_element()),
                "Procedimento da Bitcraze: origem, eixo X medido com trena, pontos do chão e, opcional, do espaço. Grava no drone, lê de volta e troca o mapa da sala.".into(),
            ))
            .child(linha(
                self.bt("geo-simples", "Geometria simples", "crosshair", Estilo::Normal, livre, Acao::Geometria(true), cx).into_any_element(),
                None,
                "Uma amostra: o drone no chão define a origem e o nariz o +x. Sem trena, menos precisa (10 a 14 cm nas estações).".into(),
            ))
            .child(linha(
                self.bt("conferir", "Conferir com trena", "ruler", Estilo::Normal, livre && mapa_igual, Acao::Conferir, cx).into_any_element(),
                None,
                format!("O drone parado na origem, a {cm:.0} cm em +x e a {cm:.0} cm em +y (nariz para +x): cada ponto tem de bater com a trena. Opcional: a geometria já aceita o mapa; serve para medir o erro longe da origem."),
            ))
            .into_any_element()
    }

    /// O passo que o procedimento espera: o texto, as opções, o número (altura da caixa) e cancelar.
    fn passo(&self, i: usize, cx: &mut Context<Self>) -> AnyElement {
        let tema = self.tema();
        let texto2 = cor(tema.texto2, 1.0);
        let e = &self.drones[i].est;
        let nome = e.tarefa.clone().unwrap_or_default();
        let titulo = match nome.as_str() {
            "geometria" => "Geometria",
            "conferência" => "Conferência com trena",
            _ => "Cópia do mapa",
        };
        let mut acoes = div().flex().items_center().gap_2();
        let corpo = match &e.pergunta {
            Some(p) => {
                if p.numero {
                    let valido = self
                        .digitado
                        .replace(',', ".")
                        .parse::<f64>()
                        .is_ok_and(|x| x > 0.0);
                    acoes = acoes
                        .child(
                            div()
                                .w(px(110.))
                                .h(px(ALTURA_BOTAO))
                                .px_2()
                                .flex()
                                .items_center()
                                .rounded_md()
                                .border_1()
                                .border_color(cor(tema.info, 1.0))
                                .font_family(MONO)
                                .text_size(px(14.))
                                .child(if self.digitado.is_empty() {
                                    "digite…".to_string()
                                } else {
                                    format!("{} cm", self.digitado)
                                })
                                .when(self.digitado.is_empty(), |d| d.text_color(texto2)),
                        )
                        .child(self.bt(
                            "usar-numero",
                            "Usar (Enter)",
                            "check",
                            Estilo::Primario,
                            valido,
                            Acao::ResponderNumero,
                            cx,
                        ));
                }
                for (k, o) in p.opcoes.iter().enumerate() {
                    let estilo = if o.primario {
                        Estilo::Primario
                    } else {
                        Estilo::Normal
                    };
                    acoes = acoes.child(self.bt(
                        ("opcao", k),
                        &o.rotulo,
                        if o.primario { "check" } else { "x" },
                        estilo,
                        true,
                        Acao::Responder(o.valor.clone()),
                        cx,
                    ));
                }
                div()
                    .flex()
                    .flex_col()
                    .gap_2()
                    .child(div().text_size(px(17.)).font_weight(FontWeight::SEMIBOLD).line_height(px(24.)).child(p.texto.clone()))
                    .when(!p.numero && p.opcoes.iter().any(|o| o.rotulo == "Medir"), |c| {
                        c.child(div().text_size(px(13.)).text_color(texto2).child(
                            "Ponha o drone no lugar, parado e vendo as duas estações; afaste-se (o corpo tapa as estações) e só então Medir.",
                        ))
                    })
                    .when(p.numero, |c| c.child(div().text_size(px(13.)).text_color(texto2).child("Com uma caixa, o último ponto confere também o z. Digite a altura em cm ou pule.")))
            }
            None => div()
                .flex()
                .flex_col()
                .gap_1()
                .child(
                    div()
                        .text_size(px(17.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .child("Medindo…"),
                )
                .child(
                    div()
                        .text_size(px(13.))
                        .text_color(texto2)
                        .child("Não mexa no drone. O passo seguinte aparece aqui."),
                ),
        };
        div()
            .flex()
            .flex_col()
            .gap_3()
            .p_3()
            .rounded_md()
            .border_1()
            .border_color(cor(tema.info, 0.6))
            .bg(cor(tema.info, tema.tinta()))
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_2()
                    .child(rotulo(titulo, tema))
                    .child(chip("em andamento", tema.info, false, tema)),
            )
            .child(corpo)
            .child(
                acoes.child(div().flex_1()).child(
                    self.bt(
                        "cancelar-mapa",
                        "Cancelar",
                        "x",
                        Estilo::Perigo,
                        true,
                        Acao::CancelarMapa,
                        cx,
                    )
                    .tooltip_texto("Interrompe no próximo passo; nada é gravado"),
                ),
            )
            .into_any_element()
    }
}
