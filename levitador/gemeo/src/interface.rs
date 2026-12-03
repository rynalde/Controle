//! Peças da interface: botões, menus, painel de parâmetros e gráficos.

use super::*;

// ---------------------------------------------------------------------------- peças da interface
pub(crate) fn legenda(texto: impl Into<SharedString>, tema: Tema) -> gpui::Div {
    div().text_size(px(14.)).text_color(cor(tema.linha, 1.0)).child(texto.into())
}

pub(crate) fn botao(id: impl Into<SharedString>, ic: &str, texto: &str, ativo: bool, a: Acao, tema: Tema, cx: &mut Context<Levitador>) -> impl IntoElement {
    let c = cor(if ativo { tema.ambar } else { tema.vivo }, 1.0);
    div()
        .id(id.into())
        .flex()
        .items_center()
        .gap_2()
        .px_3()
        .py_1()
        .border_1()
        .rounded_sm()
        .bg(cor(if ativo { tema.ambar } else { tema.painel }, if ativo { if tema.claro { 0.1 } else { 0.14 } } else { 1.0 }))
        .border_color(cor(if ativo { tema.ambar } else { tema.detalhe }, 1.0))
        .text_color(c)
        .text_size(px(14.))
        .when(ativo, |d| d.font_weight(FontWeight::SEMIBOLD))
        .cursor_pointer()
        .hover(|s| s.border_color(cor(tema.vivo, 1.0)))
        .when(!ic.is_empty(), |d| d.child(icone(ic, c)))
        .when(!texto.is_empty(), |d| d.child(texto.to_string()))
        .on_click(cx.listener(move |this, _, _, cx| this.acao(a.clone(), cx)))
}

pub(crate) enum Item {
    Acao(&'static str, String, &'static str, Option<Acao>), // ícone, rótulo, atalho, ação (None = desabilitado)
    Titulo(String),
    Separador,
}

pub(crate) fn item_menu(i: usize, it: Item, tema: Tema, cx: &mut Context<Levitador>) -> AnyElement {
    match it {
        Item::Separador => div().h(px(1.)).my_1().bg(cor(tema.detalhe, 1.0)).into_any_element(),
        Item::Titulo(t) => div().px_3().pt_1().text_size(px(12.)).font_weight(FontWeight::SEMIBOLD).text_color(cor(tema.linha, 0.85)).child(t.to_uppercase()).into_any_element(),
        Item::Acao(ic, rot, atalho, acao) => {
            let ativo = acao.is_some();
            let c = cor(if ativo { tema.vivo } else { tema.linha }, if ativo { 1.0 } else { 0.65 });
            let mut d = div()
                .id(("item", i))
                .flex()
                .items_center()
                .gap_2()
                .px_3()
                .py_1()
                .rounded_sm()
                .text_size(px(14.))
                .text_color(c)
                .child(div().w(px(16.)).child(if ic.is_empty() { div().into_any_element() } else { icone(ic, c).into_any_element() }))
                .child(div().flex_1().child(rot))
                .child(div().text_size(px(12.)).text_color(cor(tema.linha, 0.85)).child(atalho));
            if let Some(a) = acao {
                d = d
                    .cursor_pointer()
                    .hover(|s| s.bg(cor(tema.ambar, if tema.claro { 0.14 } else { 0.12 })))
                    .on_click(cx.listener(move |this, _, _, cx| this.acao(a.clone(), cx)));
            }
            d.into_any_element()
        }
    }
}

impl Levitador {
    pub(crate) fn itens(&self, m: Menu) -> Vec<Item> {
        let tem_planta = self.planta.is_some();
        match m {
            Menu::Arquivo => {
                let mut v = vec![
                    Item::Acao("folder-open", "Abrir log…".into(), "Ctrl+O", Some(Acao::Abrir)),
                    Item::Acao("save", "Salvar gravação (simulação ou Arduino)…".into(), "Ctrl+S", (!self.registro.is_empty()).then_some(Acao::Salvar)),
                    Item::Separador,
                    Item::Titulo("logs da bancada".into()),
                ];
                for p in self.logs_bancada() {
                    let nome = p.file_name().unwrap().to_string_lossy().to_string();
                    v.push(Item::Acao("file-text", nome, "", Some(Acao::AbrirLog(p))));
                }
                v.extend([Item::Separador, Item::Acao("log-out", "Sair".into(), "Ctrl+Q", Some(Acao::Sair))]);
                v
            }
            Menu::Planta => {
                let mut v = vec![Item::Titulo("porta serial · 9600 baud".into())];
                let ps = planta::portas();
                if ps.is_empty() {
                    let dica = if cfg!(target_os = "macos") {
                        "nenhum Arduino em /dev/cu.usb*"
                    } else {
                        "nenhum Arduino em /dev/ttyACM* ou ttyUSB*"
                    };
                    v.push(Item::Acao("plug", dica.into(), "", None));
                }
                for p in ps {
                    let ligada = self.planta.as_ref().is_some_and(|x| x.porta == p);
                    v.push(Item::Acao("plug", format!("Conectar {p}"), if ligada { "ligada" } else { "" }, (!ligada).then(|| Acao::Conectar(p.clone()))));
                }
                v.extend([
                    Item::Acao("unplug", "Desconectar".into(), "", tem_planta.then_some(Acao::Desconectar)),
                    Item::Separador,
                    Item::Acao("arrow-up", "Referência +1 cm".into(), "↑", Some(Acao::Ref(1.0))),
                    Item::Acao("arrow-down", "Referência −1 cm".into(), "↓", Some(Acao::Ref(-1.0))),
                ]);
                v
            }
            Menu::Gemeo => vec![
                Item::Acao("rotate-ccw", "Reiniciar simulação e gravação".into(), "R", Some(Acao::Reiniciar)),
                Item::Acao("sliders-horizontal", "Editar parâmetros…".into(), "P", Some(Acao::Aba(Aba::Parametros))),
            ],
            Menu::Exibir => vec![
                Item::Acao("cpu", "Simulação".into(), "Ctrl+1", Some(Acao::Vista(Vista::Simulacao))),
                Item::Acao("usb", "Arduino (serial)".into(), "Ctrl+2", Some(Acao::Vista(Vista::Arduino))),
                Item::Acao("file-text", "Arquivo".into(), "Ctrl+3", self.replay.is_some().then_some(Acao::Vista(Vista::Replay))),
                Item::Acao(if self.comparar { "check" } else { "" }, "Sobrepor a simulação (Arduino e Arquivo)".into(), "C", Some(Acao::AlternarSim)),
                Item::Separador,
                Item::Acao(if self.claro { "check" } else { "" }, "Tema claro (projetor)".into(), "T", Some(Acao::AlternarTema)),
                Item::Separador,
                Item::Acao(if self.pausado { "play" } else { "pause" }, if self.pausado { "Continuar simulação" } else { "Pausar simulação" }.into(), "Espaço", (!self.planta.is_some()).then_some(Acao::Pausa)),
            ],
        }
    }

    pub(crate) fn barra_menus(&self, cx: &mut Context<Self>) -> impl IntoElement {
        let tema = self.tema();
        let mut menus = div().flex_1().flex().items_center().gap_1();
        for (m, nome) in [(Menu::Arquivo, "Arquivo"), (Menu::Planta, "Levitador"), (Menu::Gemeo, "Simulação"), (Menu::Exibir, "Exibir")] {
            let aberto = self.menu == Some(m);
            let mut t = div()
                .id(SharedString::from(format!("menu-{nome}")))
                .relative()
                .px_2()
                .py_1()
                .rounded_sm()
                .text_size(px(15.))
                .when(aberto, |d| d.font_weight(FontWeight::SEMIBOLD))
                .text_color(cor(if aberto { tema.ambar } else { tema.vivo }, if aberto { 1.0 } else { 0.9 }))
                .cursor_pointer()
                .hover(|s| s.text_color(cor(tema.vivo, 1.0)).bg(cor(tema.selecao, 0.5)))
                .child(nome)
                .on_click(cx.listener(move |this, _, _, cx| {
                    this.menu = if this.menu == Some(m) { None } else { Some(m) };
                    cx.notify();
                }));
            if aberto {
                let mut caixa = div()
                    .id("menu")
                    .absolute()
                    .top(px(36.))
                    .left_0()
                    .min_w(px(340.))
                    .p_1()
                    .flex()
                    .flex_col()
                    .rounded_md()
                    .border_1()
                    .border_color(cor(tema.detalhe, 1.0))
                    .bg(cor(tema.painel, 1.0))
                    .shadow_lg()
                    .occlude();
                for (i, it) in self.itens(m).into_iter().enumerate() {
                    caixa = caixa.child(item_menu(i, it, tema, cx));
                }
                t = t.child(deferred(caixa).with_priority(1));
            }
            menus = menus.child(t);
        }
        // controle segmentado: um trilho com três segmentos, o ativo em relevo
        let seg = |v: Vista, ic: &'static str, nome: &'static str, cx: &mut Context<Self>| {
            let sel = self.vista == v;
            let livre = v != Vista::Replay || self.replay.is_some(); // Arquivo só com log aberto
            let c = cor(if sel { tema.vivo } else { tema.linha }, if sel { 1.0 } else if livre { 0.9 } else { 0.4 });
            let d = div()
                .id(SharedString::from(format!("seg-{nome}"))) // não colidir com o menu "Simulação"/"Arquivo"
                .flex()
                .items_center()
                .gap_2()
                .px_3()
                .py(px(3.))
                .rounded_sm()
                .text_size(px(14.))
                .when(sel, |d| d.font_weight(FontWeight::SEMIBOLD).bg(cor(tema.selecao, 1.0)))
                .text_color(c)
                .child(icone(ic, c))
                .child(nome);
            if sel || !livre {
                d
            } else {
                d.cursor_pointer()
                    .hover(|s| s.text_color(cor(tema.vivo, 1.0)))
                    .on_click(cx.listener(move |this, _, _, cx| this.acao(Acao::Vista(v), cx)))
            }
        };
        let segmentos = div()
            .flex()
            .p(px(2.))
            .gap(px(2.))
            .rounded_md()
            .border_1()
            .border_color(cor(tema.detalhe, 1.0))
            .bg(cor(tema.pagina, 1.0))
            .child(seg(Vista::Simulacao, "cpu", "Simulação", cx))
            .child(seg(Vista::Arduino, "usb", "Arduino", cx))
            .child(seg(Vista::Replay, "file-text", "Arquivo", cx));
        // replay: data e hora do ensaio (do nome levitador_AAAAMMDD_HHMMSS) e duração
        let arquivo = self.replay.as_ref().filter(|_| self.vista == Vista::Replay).map(|r| {
            let n = r.e.nome.as_str();
            let dt = n.strip_prefix("levitador_").filter(|d| d.len() == 15 && d.as_bytes()[8] == b'_').map(|d| {
                format!("{}/{}/{} {}:{}:{}", &d[6..8], &d[4..6], &d[0..4], &d[9..11], &d[11..13], &d[13..15])
            });
            format!("{} · {:.0} s", dt.unwrap_or_else(|| n.to_string()), r.e.duracao())
        });
        let fonte = match &self.planta {
            Some(p) => div()
                .flex()
                .items_center()
                .gap_1()
                .font_weight(FontWeight::SEMIBOLD)
                .text_color(cor(tema.ambar, 1.0))
                .child(icone("plug", cor(tema.ambar, 1.0)))
                .child(format!("levitador em {}", p.porta)),
            None => div(), // desconectada: nada a mostrar
        };
        // aviso some sozinho após 6 s; texto longo é cortado com reticências
        let aviso = self.aviso.as_ref().filter(|(_, t)| t.elapsed().as_secs() < 6).map(|(a, _)| a.clone());
        let btn_tema = div()
            .id("btn-tema")
            .px_3()
            .py(px(3.))
            .rounded_sm()
            .border_1()
            .border_color(cor(tema.detalhe, 1.0))
            .bg(cor(tema.pagina, 1.0))
            .text_size(px(13.))
            .font_weight(FontWeight::SEMIBOLD)
            .text_color(cor(tema.vivo, 0.95))
            .cursor_pointer()
            .hover(|s| s.border_color(cor(tema.vivo, 1.0)))
            .child(if self.claro { "Claro" } else { "Escuro" })
            .on_click(cx.listener(|this, _, _, cx| this.acao(Acao::AlternarTema, cx)));
        div()
            .flex()
            .items_center()
            .gap_3()
            .px_3()
            .h(px(42.))
            .border_b_1()
            .border_color(cor(tema.detalhe, 1.0))
            .bg(cor(tema.painel, 1.0))
            .child(menus)
            .child(segmentos)
            .child(
                div()
                    .flex_1()
                    .min_w_0()
                    .flex()
                    .items_center()
                    .justify_end()
                    .gap_3()
                    .when_some(aviso, |d, a| d.child(legenda(a, tema).font_weight(FontWeight::SEMIBOLD).text_color(cor(tema.ambar, 1.0)).min_w_0().overflow_hidden().whitespace_nowrap().text_ellipsis()))
                    .when_some(arquivo, |d, a| d.child(div().flex().flex_none().items_center().gap_1().child(icone("file-text", cor(tema.linha, 1.0))).child(legenda(a, tema))))
                    .child(fonte.flex_none().text_size(px(13.)))
                    .child(btn_tema.flex_none()),
            )
    }
}

/// desenho isométrico solto na página, só com a leitura atual embaixo
pub(crate) fn prancha(cena: Cena, leitura: AnyElement, tema: Tema) -> impl IntoElement {
    div()
        .flex_1()
        .min_w_0()
        .h_full()
        .flex()
        .flex_col()
        .child(canvas(|_, _, _| {}, move |b, _, w, _| desenhar_cena(w, b, cena, tema)).flex_1().w_full())
        .child(div().flex().justify_center().pt_1().child(leitura))
}

/// item de leitura com valor em caixa de largura fixa (sem flicker quando o número de dígitos muda)
pub(crate) fn item_leitura(rotulo: &str, valor: String, unid: &str, larg_val: f32, cor_val: Hsla, tema: Tema) -> AnyElement {
    div()
        .flex()
        .items_center()
        .gap_1()
        .whitespace_nowrap()
        .text_size(px(15.))
        .child(div().text_color(cor(tema.linha, 1.0)).child(rotulo.to_string()))
        .child(
            div()
                .w(px(larg_val))
                .flex()
                .justify_end()
                .font_weight(FontWeight::BOLD)
                .text_color(cor_val)
                .child(valor),
        )
        .when(!unid.is_empty(), |d| d.child(div().text_color(cor(tema.linha, 1.0)).child(unid.to_string())))
        .into_any_element()
}

pub(crate) fn sep_leitura(tema: Tema) -> AnyElement {
    div().text_size(px(15.)).text_color(cor(tema.detalhe, 1.0)).child("·").into_any_element()
}

/// três gráficos (altura, erro, PWM): simulação em branco, levitador real em âmbar
/// passo de cada clique em −/+
pub(crate) fn passo(p: Param) -> f64 {
    match p {
        Param::Ref => 1.0,
        Param::K => 0.001,
        Param::Tau => 0.05,
        Param::Ruido => 0.1,
        Param::Kp | Param::Ki | Param::Kd => 0.1,
        Param::Ts => 2.0, // múltiplos do passo do MuJoCo
    }
}

impl Levitador {
    pub(crate) fn abas(&self, cx: &mut Context<Self>) -> AnyElement {
        let tema = self.tema();
        let aba = |a: Aba, ic: &'static str, nome: &'static str, cx: &mut Context<Self>| {
            let sel = self.aba == a;
            let c = cor(if sel { tema.vivo } else { tema.linha }, if sel { 1.0 } else { 0.85 });
            div()
                .id(SharedString::from(format!("aba-{nome}")))
                .flex()
                .items_center()
                .gap_2()
                .pb_2()
                .text_size(px(15.))
                .when(sel, |d| d.font_weight(FontWeight::SEMIBOLD).border_b_2().border_color(cor(tema.simulado, 1.0)))
                .text_color(c)
                .when(!sel, |d| d.cursor_pointer().hover(|s| s.text_color(cor(tema.vivo, 1.0))))
                .child(icone(ic, c))
                .child(nome)
                .on_click(cx.listener(move |this, _, _, cx| this.acao(Acao::Aba(a), cx)))
        };
        // abas em texto puro sobre uma divisória, sem caixa
        div()
            .flex()
            .gap_5()
            .border_b_1()
            .border_color(cor(tema.detalhe, 1.0))
            .child(aba(Aba::Graficos, "chart-line", "Gráficos", cx))
            .child(aba(Aba::Parametros, "sliders-horizontal", "Parâmetros", cx))
            .into_any_element()
    }

    pub(crate) fn parametros(&self, cx: &mut Context<Self>) -> AnyElement {
        let tema = self.tema();
        let linha_p = |p: Param, nome: &str, unid: &str, origem: &str, cx: &mut Context<Self>| {
            let casas = casas(p);
            let id = nome.replace(' ', "-");
            div()
                .flex()
                .items_center()
                .gap_2()
                .py_1()
                .child(
                    div()
                        .flex_1()
                        .min_w_0()
                        .flex()
                        .flex_col()
                        .child(div().text_size(px(15.)).font_weight(FontWeight::SEMIBOLD).text_color(cor(tema.vivo, 1.0)).child(nome.to_string()))
                        .child(div().text_size(px(12.)).text_color(cor(tema.linha, 0.9)).child(origem.to_string())),
                )
                .child({
                    // campo numérico: clique para editar, Enter confirma, Esc cancela, ↑↓ ajusta, Tab avança
                    let em_edicao = self.editando.as_ref().filter(|(q, _, _)| *q == p);
                    let texto = match em_edicao {
                        Some((_, t, _)) => t.clone(),
                        None => format!("{:.*}", casas, self.valor(p)),
                    };
                    div()
                        .id(SharedString::from(format!("campo-{id}")))
                        .w(px(124.))
                        .px_2()
                        .py_1()
                        .flex()
                        .items_center()
                        .justify_end()
                        .rounded_sm()
                        .bg(cor(if tema.claro { tema.painel } else { tema.pagina }, 1.0))
                        .border_1()
                        .border_color(cor(if em_edicao.is_some() { tema.simulado } else { tema.detalhe }, 1.0))
                        .text_size(px(15.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(cor(if em_edicao.is_some() { tema.vivo } else { tema.simulado }, 1.0))
                        .cursor_text()
                        .hover(|s| s.border_color(cor(tema.linha, 1.0)))
                        .child(texto)
                        .when(em_edicao.is_some(), |d| d.child(div().w(px(1.5)).h(px(16.)).ml(px(1.)).bg(cor(tema.simulado, 1.0))))
                        .on_click(cx.listener(move |this, _, _, cx| this.acao(Acao::Editar(p), cx)))
                })
                .child(div().w(px(74.)).text_size(px(13.)).text_color(cor(tema.linha, 1.0)).child(unid.to_string()))
        };
        let grupo = |t: &str| div().pt_2().text_size(px(12.)).font_weight(FontWeight::SEMIBOLD).text_color(cor(tema.linha, 0.9)).child(t.to_uppercase());
        div()
            .id("parametros")
            .flex_1()
            .min_h_0()
            .overflow_y_scroll()
            .flex()
            .flex_col()
            .gap_1()
            .child(grupo("referência"))
            .child(linha_p(Param::Ref, "altura da base", "cm", "alvo do controle (↑↓)", cx))
            .child(grupo("ventilador"))
            .child(linha_p(Param::K, "ganho k", "m/s/pwm", "Veq ÷ pwm de pairar 111 (bancada)", cx))
            .child(linha_p(Param::Tau, "constante de tempo τ", "s", "valor de exemplo, não medido", cx))
            .child(grupo("sensor ultrassônico"))
            .child(linha_p(Param::Ruido, "ruído (desvio)", "cm", "valor de exemplo, não medido", cx))
            .child(grupo("controlador PID do firmware"))
            .child(linha_p(Param::Kp, "kp", "", "main.cpp", cx))
            .child(linha_p(Param::Ki, "ki", "", "main.cpp", cx))
            .child(linha_p(Param::Kd, "kd", "", "main.cpp", cx))
            .child(linha_p(Param::Ts, "período de amostragem", "ms", "delay(20) do main.cpp", cx))
            .child(div().pt_3().flex().gap_2().child(botao("padrao", "rotate-ccw", "Restaurar padrão", false, Acao::Padrao, tema, cx)))
            .child(legenda("vale para a simulação e para a comparação no Arquivo", tema).pt_2().text_color(cor(tema.linha, 0.85)))
            .into_any_element()
    }
}

/// painel da direita (gráficos ou parâmetros), com abas opcionais no topo
pub(crate) fn painel(abas: Option<AnyElement>, corpo: impl IntoElement, tema: Tema) -> impl IntoElement {
    // sem card: só uma divisória à esquerda separando da figura
    div()
        .border_l_1()
        .border_color(cor(tema.detalhe, 1.0))
        .w(relative(0.40))
        .min_w(px(380.))
        .flex_none()
        .h_full()
        .flex()
        .flex_col()
        .gap_3()
        .pl_4()
        .children(abas)
        .child(corpo)
}

/// `sim` = false esconde a simulação (replay mostra só o real por padrão)
pub(crate) fn graficos(am: &[Amostra], tj: (f64, f64), cursor: Option<f64>, sim: bool, real: bool, tema: Tema) -> impl IntoElement {
    // sem `real`, esconde os dados do levitador (vista Simulação)
    let am: Vec<Amostra> = am.iter().map(|a| Amostra { hb: a.hb.filter(|_| real), pwmb: a.pwmb.filter(|_| real), ..*a }).collect();
    let am = am.as_slice();
    let serie = |f: &dyn Fn(&Amostra) -> Option<f64>, c: Hsla, tr: bool| Serie {
        pts: am.iter().filter_map(|a| f(a).map(|v| (a.t, v))).collect(),
        cor: c,
        tracejada: tr,
    };
    let e_max = am
        .iter()
        .flat_map(|a| [sim.then(|| a.r - a.h), a.hb.map(|hb| a.r - hb)])
        .flatten()
        .fold(2.0 * TOL_CM, |m, e| m.max(e.abs() * 1.1));
    let rms_g = rms(am.iter().map(|a| a.r - a.h)).filter(|_| sim);
    let rms_p = rms(am.iter().filter_map(|a| a.hb.map(|hb| a.r - hb)));
    let tem_real = rms_p.is_some();

    // Na simulação pura, cada grandeza ganha cor própria para distinção imediata no projetor;
    // quando há dados reais, simulado = azul e real = laranja em todos os gráficos.
    let cor_sim_h = cor(tema.simulado, 1.0);
    let cor_sim_e = cor(if tem_real { tema.simulado } else { tema.erro }, 1.0);
    let cor_sim_u = cor(if tem_real { tema.simulado } else { tema.ambar }, 1.0);
    let cor_real = cor(tema.ambar, if tema.claro { 1.0 } else { 0.95 });
    let cor_ref = cor(tema.referencia, 1.0);

    let ponto_cor = |c: Hsla| div().w(px(10.)).h(px(10.)).rounded_full().bg(c).flex_none();
    let cab = |t: &str, s: String, c: Hsla| {
        div()
            .flex()
            .items_center()
            .justify_between()
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_2()
                    .child(ponto_cor(c))
                    .child(div().text_size(px(15.)).font_weight(FontWeight::BOLD).text_color(cor(tema.vivo, 1.0)).child(t.to_uppercase())),
            )
            .child(div().text_size(px(14.)).text_color(cor(tema.linha, 1.0)).child(s))
    };
    let fmt = |v: Option<f64>| v.map_or("  —  ".into(), |v| format!("{v:5.2}"));
    div()
        .flex_1()
        .min_h_0()
        .flex()
        .flex_col()
        .gap_2()
        .child(cab("altura da base [cm]", format!("0–{ALTURA_MAX:.0}"), if sim { cor_sim_h } else { cor_real }))
        .child(grafico(
            // referência desenhada por último (por cima) para ficar sempre visível mesmo quando h ≈ ref
            vec![serie(&|a| a.hb, cor_real, false), serie(&|a| sim.then_some(a.h), cor_sim_h, false), serie(&|a| Some(a.r), cor_ref, true)],
            (0.0, ALTURA_MAX),
            tj,
            None,
            cursor,
            tema,
        ))
        .child(cab("erro e = ref − h [cm]", format!("±{e_max:.1} · faixa ±{TOL_CM:.0}"), if sim { cor_sim_e } else { cor_real }))
        .child(grafico(
            vec![serie(&|a| a.hb.map(|hb| a.r - hb), cor_real, false), serie(&|a| sim.then(|| a.r - a.h), cor_sim_e, false)],
            (-e_max, e_max),
            tj,
            Some(TOL_CM),
            cursor,
            tema,
        ))
        .child(cab("pwm", "0–255".into(), if sim { cor_sim_u } else { cor_real }))
        .child(grafico(
            vec![serie(&|a| a.pwmb, cor_real, false), serie(&|a| sim.then_some(a.pwm), cor_sim_u, false)],
            (0.0, 255.0),
            tj,
            None,
            cursor,
            tema,
        ))
        .child(
            div()
                .flex()
                .flex_wrap()
                .gap_4()
                .pt_1()
                .when(sim && !tem_real, |d| {
                    d.child(legenda("— altura", tema).font_weight(FontWeight::BOLD).text_color(cor_sim_h))
                        .child(legenda("— erro", tema).font_weight(FontWeight::BOLD).text_color(cor_sim_e))
                        .child(legenda("— pwm", tema).font_weight(FontWeight::BOLD).text_color(cor_sim_u))
                })
                .when(sim && tem_real, |d| d.child(legenda("— simulado", tema).font_weight(FontWeight::BOLD).text_color(cor_sim_h)))
                .when(tem_real, |d| d.child(legenda("— real (Arduino)", tema).font_weight(FontWeight::BOLD).text_color(cor_real)))
                .child(legenda("- - ref", tema).font_weight(FontWeight::BOLD).text_color(cor_ref))
                .child(legenda("■ faixa ±1 cm", tema).font_weight(FontWeight::SEMIBOLD).text_color(cor(tema.ok, 1.0))),
        )
        .child(
            div()
                .text_size(px(14.))
                .font_weight(FontWeight::SEMIBOLD)
                .text_color(cor(tema.vivo, 1.0))
                .child({
                    let partes: Vec<String> = [("simulado", rms_g), ("real", rms_p)]
                        .iter()
                        .filter(|(_, v)| v.is_some())
                        .map(|(n, v)| format!("{n} {} cm", fmt(*v)))
                        .collect();
                    format!("erro rms · {}", partes.join(" · "))
                }),
        )
}
