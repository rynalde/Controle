//! Cartão de um drone: estado, bateria, pose, Lighthouse, miniatura com a atitude e os comandos. Os três cartões
//! ficam sempre à vista; botão que não vale no estado atual fica apagado no lugar (o leiaute não pula).

use super::*;
use estado::supervisor::*;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Fase {
    Desconectado,
    Conectando,
    EmSolo,
    Prevoo,
    Helices,
    Decolando,
    Voando,
    /// voando a formação da ponte: o alvo é o da trajetória, sem jog
    Formacao,
    Pousando,
    Emergencia,
    Ocupado,
}

/// Fase do drone a partir da telemetria e da tarefa da ponte.
pub(crate) fn fase(e: &DroneEstado) -> Fase {
    let t = e.tarefa.as_deref().unwrap_or("").to_lowercase();
    let conexao = t.contains("conex") || t.contains("conect");
    if !e.conectado {
        return if conexao {
            Fase::Conectando
        } else {
            Fase::Desconectado
        };
    }
    if e.supervisor
        .is_some_and(|s| s & (TRAVADO | ACIDENTADO | TOMBADO) != 0)
    {
        return Fase::Emergencia;
    }
    if t.contains("pous") {
        return Fase::Pousando;
    }
    if e.voando {
        return if t.contains("forma") {
            Fase::Formacao
        } else {
            Fase::Voando
        };
    }
    if t.contains("pré") || t.contains("pre-voo") || t.contains("prevoo") {
        Fase::Prevoo
    } else if t.contains("hélic") || t.contains("helic") {
        Fase::Helices
    } else if t.contains("voo") || t.contains("decol") {
        Fase::Decolando
    } else if conexao {
        Fase::Conectando
    } else if !t.is_empty() {
        Fase::Ocupado
    } else {
        Fase::EmSolo
    }
}

/// Estado do supervisor em palavras (o mais grave primeiro).
pub(crate) fn supervisor_texto(s: u32) -> String {
    let mut v = vec![];
    if s & ACIDENTADO != 0 {
        v.push("acidentado");
    }
    if s & TRAVADO != 0 {
        v.push("travado: reinicie o drone");
    }
    if s & TOMBADO != 0 {
        v.push("tombado");
    }
    if s & VOANDO != 0 {
        v.push("voando");
    } else if s & (ARMADO | AUTO_ARMADO) != 0 {
        v.push("armado");
    }
    if s & (ACIDENTADO | TRAVADO | VOANDO) == 0 {
        v.push(if s & PODE_VOAR != 0 {
            "pode voar"
        } else {
            "não pode voar"
        });
    }
    v.join(" · ")
}

/// Cor da tensão: ok acima do mínimo em solo, aviso até a crítica, perigo abaixo.
pub(crate) fn cor_bateria(v: f64, l: &Limites, tema: Tema) -> u32 {
    if v >= l.bateria_min {
        tema.ok
    } else if v >= l.bateria_critica {
        tema.aviso
    } else {
        tema.perigo
    }
}

fn idade(t: Instant) -> String {
    let s = t.elapsed().as_secs();
    match s {
        0..=59 => format!("lida há {s} s"),
        60..=3599 => format!("lida há {} min", s / 60),
        _ => format!("lida há {} h", s / 3600),
    }
}

const V_MIN: f64 = 3.0; // V, esquerda da barra
const V_MAX: f64 = 4.2; // V, direita da barra

impl Painel {
    pub(crate) fn cartao(&self, i: usize, cx: &mut Context<Self>) -> AnyElement {
        let tema = self.tema();
        let d = &self.drones[i];
        let e = &d.est;
        let l = &self.limites;
        let c_drone = tema.drone(i);
        let f = fase(e);
        let conectado = e.conectado;
        let idade_estado = self.idade_estado();
        let radio_ruim = e.radio_ok == Some(false);
        let velho = conectado && (idade_estado > VELHO_S || radio_ruim);
        // travado (emergência): só desconectar (reiniciar o drone) e cortar
        let livre = conectado
            && e.tarefa.is_none()
            && !e.voando
            && self.caiu.is_none()
            && f != Fase::Emergencia;
        let pode_conexao = self.caiu.is_none() && self.pronto && e.tarefa.is_none() && !e.voando;
        let em_hover = f == Fase::Voando && self.caiu.is_none();
        let pode_pousar = conectado
            && matches!(f, Fase::Voando | Fase::Formacao | Fase::Decolando)
            && self.caiu.is_none();
        let sel = self.sel == Some(i);
        let texto2 = cor(tema.texto2, 1.0);

        // ---------------------------------------------------------------- cabeçalho
        let (t_fase, c_fase, cheio) = match f {
            Fase::Desconectado => ("Desconectado".to_string(), tema.texto2, false),
            Fase::Conectando => ("Conectando".into(), tema.info, false),
            Fase::EmSolo => ("Em solo".into(), tema.texto2, false),
            Fase::Prevoo => ("Pré-voo".into(), tema.info, false),
            Fase::Helices => ("Hélices".into(), tema.info, false),
            Fase::Decolando => ("Decolando".into(), tema.info, true),
            Fase::Voando => ("Voando".into(), tema.ok, true),
            Fase::Formacao => ("Formação".into(), tema.info, true),
            Fase::Pousando => ("Pousando".into(), tema.aviso, true),
            Fase::Emergencia => ("Emergência".into(), tema.perigo, true),
            Fase::Ocupado => (e.tarefa.clone().unwrap_or_default(), tema.info, false),
        };
        let chip_radio = conectado.then(|| {
            if radio_ruim {
                chip("Rádio falhando", tema.aviso, true, tema)
            } else if velho {
                let t = if idade_estado.is_finite() {
                    format!("Sem telemetria {idade_estado:.1} s")
                } else {
                    "Sem telemetria".into()
                };
                chip(t, tema.aviso, true, tema)
            } else {
                chip("Conectado", tema.ok, false, tema)
            }
        });
        let cabecalho = div()
            .flex()
            .items_center()
            .gap_2()
            .h(px(26.))
            .child(
                div()
                    .text_size(px(18.))
                    .font_weight(FontWeight::BOLD)
                    .child(d.info.nome.clone()),
            )
            .child(
                div()
                    .flex_1()
                    .min_w_0()
                    .overflow_hidden()
                    .whitespace_nowrap()
                    .text_ellipsis()
                    .font_family(MONO)
                    .text_size(px(12.))
                    .text_color(texto2)
                    .child(d.info.uri.clone()),
            )
            // no cabo: carrega e não voa (o pré-voo recusa)
            .when(d.info.uri.starts_with("usb://"), |d| {
                d.child(chip("Cabo USB", tema.info, false, tema))
            })
            // o mapa do drone não é o da sala: o pré-voo recusa; a janela do mapa copia
            .when(
                conectado && e.mapa.as_ref().is_some_and(|p| !p.is_empty()),
                |d| d.child(chip("Mapa ≠ sala", tema.aviso, false, tema)),
            )
            .when(conectado && !e.voando && e.motores_girando(), |d| {
                d.child(chip("Motores girando", tema.aviso, true, tema))
            })
            .children(chip_radio)
            .child(chip(t_fase, c_fase, cheio, tema));

        // ---------------------------------------------------------------- miniatura
        let mini = div()
            .w(px(128.))
            .h(px(96.))
            .flex_none()
            .rounded_md()
            .border_1()
            .border_color(cor(tema.borda, 1.0))
            .bg(cor(tema.pagina, 1.0))
            .overflow_hidden()
            .when(!conectado, |d| d.opacity(0.35))
            .child(cena3d::miniatura(
                self.modelo_mini.clone(),
                e.att.unwrap_or_default(),
                d.angulos_helices,
                c_drone,
                tema,
            ));

        // ---------------------------------------------------------------- bateria
        // em solo vale o mínimo de decolagem; em voo (sob carga) só a crítica
        let (v_txt, c_v, frac, status, c_status) = {
            let leitura = if conectado {
                e.vbat
            } else {
                d.vbat.map(|(v, _)| v)
            };
            match leitura {
                Some(v) => {
                    let c = if e.voando {
                        if v >= l.bateria_critica + 0.2 {
                            tema.ok
                        } else if v >= l.bateria_critica {
                            tema.aviso
                        } else {
                            tema.perigo
                        }
                    } else {
                        cor_bateria(v, l, tema)
                    };
                    let (s, cs) = match (e.pm.filter(|_| conectado), conectado) {
                        (Some(1), _) => ("carregando".to_string(), tema.info),
                        (Some(2), _) => ("carregada".into(), tema.info),
                        (Some(3), _) => ("BAIXA".into(), tema.perigo),
                        (_, false) => {
                            (d.vbat.map_or(String::new(), |(_, t)| idade(t)), tema.texto2)
                        }
                        _ if v < l.bateria_critica => ("CRÍTICA".into(), tema.perigo),
                        _ if e.voando => ("em voo, sob carga".into(), tema.texto2),
                        _ if v >= l.bateria_min => ("ok para decolar".into(), tema.texto2),
                        _ => (format!("< {:.2} V: não decola", l.bateria_min), tema.aviso),
                    };
                    let (c, cs) = if conectado {
                        (c, cs)
                    } else {
                        (tema.texto2, tema.texto2)
                    };
                    (
                        format!("{v:.2}"),
                        c,
                        ((v - V_MIN) / (V_MAX - V_MIN)).clamp(0.0, 1.0),
                        s,
                        cs,
                    )
                }
                None => (
                    "–.––".into(),
                    tema.texto2,
                    0.0,
                    "não lida".into(),
                    tema.texto2,
                ),
            }
        };
        let marca = |v: f64, c: u32| {
            let x = ((v - V_MIN) / (V_MAX - V_MIN)).clamp(0.0, 1.0) as f32;
            div()
                .absolute()
                .top(px(-3.))
                .left(relative(x))
                .w(px(2.))
                .h(px(12.))
                .bg(cor(c, 1.0))
        };
        let barra_bat = div()
            .relative()
            .w_full()
            .h(px(6.))
            .rounded_full()
            .bg(cor(tema.grade, 1.0))
            .child(
                div()
                    .h_full()
                    .w(relative(frac as f32))
                    .rounded_full()
                    .bg(cor(c_v, if conectado { 1.0 } else { 0.5 })),
            )
            .child(marca(l.bateria_critica, tema.perigo))
            .child(marca(l.bateria_min, tema.texto2));
        let bateria = div()
            .w(px(120.))
            .flex_none()
            .flex()
            .flex_col()
            .child(rotulo("Bateria", tema))
            .child(
                div()
                    .flex()
                    .items_end()
                    .gap_1()
                    .h(px(28.))
                    .child(
                        numero(v_txt, 58., 22., cor(c_v, 1.0))
                            .line_height(px(26.))
                            .font_weight(FontWeight::BOLD),
                    )
                    .child(
                        div()
                            .pb(px(4.))
                            .text_size(px(13.))
                            .line_height(px(16.))
                            .text_color(texto2)
                            .child("V"),
                    ),
            )
            .child(div().pt(px(5.)).pb(px(5.)).child(barra_bat))
            .child(
                div()
                    .text_size(px(12.))
                    .font_weight(if c_status == tema.texto2 {
                        FontWeight::NORMAL
                    } else {
                        FontWeight::BOLD
                    })
                    .text_color(cor(c_status, 1.0))
                    .whitespace_nowrap()
                    .child(status),
            );

        // ---------------------------------------------------------------- pose
        let c_num = cor(tema.texto, if conectado { 1.0 } else { 0.4 });
        let fmt =
            |v: Option<f64>, k: f64| v.map_or("—".to_string(), |v| format!("{:+.1}", v * k));
        let pos = e.pos.filter(|_| conectado);
        let att = e.att.filter(|_| conectado);
        let linha = |eixo: &str, ang: &str, k: usize| {
            div()
                .flex()
                .items_center()
                .h(px(19.))
                .child(
                    div()
                        .w(px(12.))
                        .text_size(px(13.))
                        .text_color(texto2)
                        .child(eixo.to_string()),
                )
                .child(numero(fmt(pos.map(|p| p[k]), 100.0), 56., 14., c_num))
                .child(div().w(px(18.)))
                .child(
                    div()
                        .w(px(12.))
                        .text_size(px(13.))
                        .text_color(texto2)
                        .child(ang.to_string()),
                )
                .child(numero(
                    fmt(att.map(|a| a[k]), 180.0 / std::f64::consts::PI),
                    50.,
                    14.,
                    c_num,
                ))
        };
        let pose = div()
            .flex_1()
            .min_w(px(148.))
            .flex()
            .flex_col()
            .child(
                div()
                    .flex()
                    .child(rotulo("Posição cm", tema).w(px(86.)))
                    .child(rotulo("Atitude °", tema)),
            )
            .child(
                div()
                    .pt(px(2.))
                    .flex()
                    .flex_col()
                    .child(linha("x", "φ", 0))
                    .child(linha("y", "θ", 1))
                    .child(linha("z", "ψ", 2)),
            );

        // ---------------------------------------------------------------- Lighthouse
        let mascara = e.estacoes.filter(|_| conectado).unwrap_or(0);
        let estacao = |k: usize| {
            let vista = mascara & (1 << k) != 0;
            let taxa = e.taxas.filter(|_| conectado).map(|t| t[k]);
            let c = if !conectado {
                tema.texto2
            } else if vista {
                tema.ok
            } else {
                tema.perigo
            };
            div()
                .flex()
                .items_center()
                .gap_2()
                .h(px(18.))
                .child(
                    div()
                        .size(px(10.))
                        .flex_none()
                        .rounded_full()
                        .border_2()
                        .border_color(cor(c, if conectado { 1.0 } else { 0.5 }))
                        .when(vista, |d| d.bg(cor(c, 1.0))),
                )
                .child(
                    div()
                        .w(px(28.))
                        .text_size(px(13.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .child(format!("LH{}", k + 1)),
                )
                .child(numero(
                    taxa.map_or("—".into(), |t| format!("{t:.0}")),
                    30.,
                    13.,
                    if conectado && !vista {
                        cor(tema.perigo, 1.0)
                    } else {
                        c_num
                    },
                ))
                .child(div().text_size(px(11.)).text_color(texto2).child("/s"))
        };
        let (lh_txt, c_lh) = match e.lh_status.filter(|_| conectado) {
            Some(2) => ("estimando", tema.texto2),
            Some(1) => ("sem posição", tema.aviso),
            Some(0) => ("sem sinal", tema.perigo),
            Some(_) => ("?", tema.texto2),
            None => ("—", tema.texto2),
        };
        let lighthouse = div()
            .w(px(112.))
            .flex_none()
            .flex()
            .flex_col()
            .child(rotulo("Lighthouse", tema))
            .child(
                div()
                    .pt(px(2.))
                    .flex()
                    .flex_col()
                    .child(estacao(0))
                    .child(estacao(1)),
            )
            .child(
                div()
                    .h(px(18.))
                    .flex()
                    .items_center()
                    .text_size(px(12.))
                    .text_color(cor(c_lh, 1.0))
                    .whitespace_nowrap()
                    .child(lh_txt),
            );

        // ---------------------------------------------------------------- linha de estado: supervisor, rapidez, alvo
        let sup = e
            .supervisor
            .filter(|_| conectado)
            .map_or_else(|| "—".to_string(), supervisor_texto);
        let c_sup = match e.supervisor {
            Some(s) if conectado && s & (TRAVADO | ACIDENTADO | TOMBADO) != 0 => tema.perigo,
            _ => tema.texto,
        };
        let item = |rot: &str, val: String, c: gpui::Hsla| {
            div()
                .flex()
                .flex_none()
                .items_center()
                .gap_1()
                .child(
                    div()
                        .text_size(px(11.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(texto2)
                        .child(rot.to_uppercase()),
                )
                .child(
                    div()
                        .text_size(px(12.))
                        .text_color(c)
                        .whitespace_nowrap()
                        .child(val),
                )
        };
        let rapidez = e
            .rapidez()
            .filter(|_| conectado)
            .map_or("—".to_string(), |v| format!("{:.0} cm/s", v * 100.0));
        let alvo = e.alvo.filter(|_| conectado).map_or("—".to_string(), |a| {
            format!(
                "{:+.0} {:+.0} {:+.0} cm",
                a[0] * 100.0,
                a[1] * 100.0,
                a[2] * 100.0
            )
        });
        let linha_estado = div()
            .flex()
            .items_center()
            .gap_4()
            .h(px(18.))
            .overflow_hidden()
            .child(
                item(
                    "supervisor",
                    sup,
                    cor(c_sup, if conectado { 1.0 } else { 0.5 }),
                )
                .when(c_sup == tema.perigo, |d| d.font_weight(FontWeight::BOLD)),
            )
            .child(
                item(
                    "v",
                    rapidez,
                    cor(tema.texto, if conectado { 1.0 } else { 0.5 }),
                )
                .font_family(MONO),
            )
            .child(
                item(
                    "alvo",
                    alvo,
                    cor(tema.texto, if conectado { 1.0 } else { 0.5 }),
                )
                .font_family(MONO),
            );

        let telemetria = div().flex().gap_3().h(px(96.)).child(mini).child(
            div()
                .flex_1()
                .min_w_0()
                .flex()
                .flex_col()
                .justify_between()
                .when(velho, |d| d.opacity(0.45))
                .child(
                    div()
                        .flex()
                        .gap_3()
                        .child(bateria)
                        .child(pose)
                        .child(lighthouse),
                )
                .child(linha_estado),
        );

        // ---------------------------------------------------------------- comandos
        let (r_con, ic_con) = if conectado {
            ("Desconectar", "unplug")
        } else {
            ("Conectar", "plug")
        };
        let altura = div()
            .flex()
            .flex_none()
            .items_center()
            .gap_1()
            .child(
                self.bt(
                    ("alt-", i),
                    "",
                    "minus",
                    Estilo::Normal,
                    livre && d.altura > l.altura_min + 1e-6,
                    Acao::Altura(i, -0.05),
                    cx,
                )
                .w(px(28.))
                .px_0(),
            )
            .child(
                numero(
                    format!("{:.2} m", d.altura),
                    54.,
                    14.,
                    cor(tema.texto, if livre { 1.0 } else { 0.5 }),
                )
                .justify_center(),
            )
            .child(
                self.bt(
                    ("alt+", i),
                    "",
                    "plus",
                    Estilo::Normal,
                    livre && d.altura < l.altura_max - 1e-6,
                    Acao::Altura(i, 0.05),
                    cx,
                )
                .w(px(28.))
                .px_0(),
            );
        let linha1 = div()
            .flex()
            .items_center()
            .gap_2()
            .child(
                self.bt(
                    ("con", i),
                    r_con,
                    ic_con,
                    Estilo::Normal,
                    pode_conexao,
                    Acao::Conexao(i),
                    cx,
                )
                .w(px(116.)),
            )
            .when(self.modo != crate::Modo::Sim, |d| {
                d.child(
                    self.bt(
                        ("prevoo", i),
                        "Pré-voo",
                        "check",
                        Estilo::Normal,
                        livre,
                        Acao::Prevoo(i),
                        cx,
                    )
                    .px_2(),
                )
                .child(
                    self.bt(
                        ("helices", i),
                        "Hélices",
                        "rotate-ccw",
                        Estilo::Normal,
                        livre,
                        Acao::Helices(i),
                        cx,
                    )
                    .px_2(),
                )
            })
            .child(div().flex_1())
            .child(altura)
            .child(
                self.bt(
                    ("decolar", i),
                    "Decolar",
                    "arrow-up",
                    Estilo::Primario,
                    livre,
                    Acao::Decolar(i),
                    cx,
                )
                .w(px(88.)),
            );
        let mut jog = div().flex().flex_none().items_center();
        for (k, eixo) in ["x", "y", "z"].iter().enumerate() {
            jog = jog
                // o eixo dentro do botão: "−X" e "+X" se leem sem o rótulo ao lado
                .child(
                    self.bt(
                        ("jog-", i * 3 + k),
                        &format!("−{}", eixo.to_uppercase()),
                        "",
                        Estilo::Normal,
                        em_hover,
                        Acao::Mover(i, k, -1.0),
                        cx,
                    )
                    .w(px(33.))
                    .px_0()
                    .rounded_r_none(),
                )
                .child(
                    self.bt(
                        ("jog+", i * 3 + k),
                        &format!("+{}", eixo.to_uppercase()),
                        "",
                        Estilo::Normal,
                        em_hover,
                        Acao::Mover(i, k, 1.0),
                        cx,
                    )
                    .w(px(33.))
                    .px_0()
                    .rounded_l_none()
                    .border_l_0(),
                )
                .when(k < 2, |d| d.child(div().w(px(4.))));
        }
        let passo = trilho(tema)
            .child(
                segmento(("passo5", i), "5 cm", self.passo == 0.05, em_hover, tema)
                    .when(em_hover, |s| {
                        s.on_click(cx.listener(|this, _, _, cx| this.acao(Acao::Passo(0.05), cx)))
                    }),
            )
            .child(
                segmento(("passo10", i), "10 cm", self.passo == 0.10, em_hover, tema)
                    .when(em_hover, |s| {
                        s.on_click(cx.listener(|this, _, _, cx| this.acao(Acao::Passo(0.10), cx)))
                    }),
            );
        let linha2 = div()
            .flex()
            .items_center()
            .gap_2()
            .child(jog)
            .child(passo)
            .child(div().flex_1())
            .child(
                self.bt(
                    ("pousar", i),
                    "Pousar",
                    "arrow-down",
                    Estilo::Aviso,
                    pode_pousar,
                    Acao::Pousar(i),
                    cx,
                )
                .w(px(88.)),
            )
            .child(div().w(px(10.))) // Cortar afastado de Pousar: um erro de clique não derruba o drone
            .child(
                self.bt(
                    ("cortar", i),
                    "Cortar",
                    "power",
                    Estilo::Perigo,
                    conectado && self.caiu.is_none(),
                    Acao::Cortar(i),
                    cx,
                )
                .w(px(88.)),
            );

        div()
            .id(("cartao", i))
            .flex_1()
            .min_h_0()
            .flex()
            .rounded_md()
            .border_1()
            .border_color(cor(if sel { c_drone } else { tema.borda }, 1.0))
            .when(sel, |d| d.shadow_md())
            .bg(cor(tema.painel, 1.0))
            .overflow_hidden()
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(move |this, _, _, cx| {
                    if this.sel != Some(i) {
                        this.sel = Some(i);
                        cx.notify();
                    }
                }),
            )
            .child(
                div()
                    .w(px(4.))
                    .h_full()
                    .flex_none()
                    .bg(cor(c_drone, if conectado { 1.0 } else { 0.45 })),
            )
            .child(
                div()
                    .flex_1()
                    .min_w_0()
                    .flex()
                    .flex_col()
                    .justify_between()
                    .gap_2()
                    .px_3()
                    .py_2()
                    .child(
                        div()
                            .flex()
                            .flex_col()
                            .gap_2()
                            .child(cabecalho)
                            .child(telemetria),
                    )
                    .child(
                        div()
                            .flex()
                            .flex_col()
                            .gap_2()
                            .child(div().h(px(1.)).bg(cor(tema.borda, 1.0)))
                            .child(linha1)
                            .child(linha2),
                    ),
            )
            .into_any_element()
    }
}

#[cfg(test)]
mod testes {
    use super::*;

    fn est(conectado: bool, tarefa: Option<&str>, voando: bool, sup: u32) -> DroneEstado {
        DroneEstado {
            conectado,
            tarefa: tarefa.map(Into::into),
            voando,
            supervisor: Some(sup),
            ..Default::default()
        }
    }

    #[test]
    fn fases() {
        assert_eq!(fase(&est(false, None, false, 0)), Fase::Desconectado);
        assert_eq!(
            fase(&est(false, Some("conexão"), false, 0)),
            Fase::Conectando
        );
        assert_eq!(fase(&est(true, None, false, PODE_VOAR)), Fase::EmSolo);
        assert_eq!(fase(&est(true, Some("pré-voo"), false, 0)), Fase::Prevoo);
        assert_eq!(fase(&est(true, Some("voo"), false, 0)), Fase::Decolando);
        assert_eq!(fase(&est(true, Some("voo"), true, VOANDO)), Fase::Voando);
        assert_eq!(
            fase(&est(true, Some("pouso"), true, VOANDO)),
            Fase::Pousando
        );
        assert_eq!(fase(&est(true, None, false, TRAVADO)), Fase::Emergencia);
        assert_eq!(fase(&est(true, Some("geometria"), false, 0)), Fase::Ocupado);
    }

    #[test]
    fn supervisor_em_palavras() {
        assert_eq!(supervisor_texto(PODE_ARMAR | PODE_VOAR), "pode voar");
        assert_eq!(supervisor_texto(PODE_ARMAR), "não pode voar");
        assert_eq!(supervisor_texto(ARMADO | VOANDO | PODE_VOAR), "voando");
        assert_eq!(supervisor_texto(TRAVADO), "travado: reinicie o drone");
    }
}
