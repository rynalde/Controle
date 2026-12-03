//! As três vistas por fonte de dados: Simulação, Arduino e Arquivo (replay).

use super::*;

impl Levitador {
    /// Simulação (`arduino` = false): só a simulada. Arduino: dados da serial, simulação sobreposta se `comparar`.
    pub(crate) fn vista_ao_vivo(&mut self, arduino: bool, cx: &mut Context<Self>) -> AnyElement {
        if arduino && self.planta.is_none() {
            return self.sem_arduino(cx);
        }
        let (h, _) = self.g.estado();
        let real = self.hist.back().and_then(|a| a.hb);
        let sim = !arduino || self.comparar;
        let (hb_cena, h_cena, pwm_cena) = match (arduino, sim) {
            (false, _) => (None, h, self.g.pwm as f64),
            (true, true) => (real, h, self.g.pwm as f64),
            (true, false) => (None, real.unwrap_or(0.0), self.hist.back().and_then(|a| a.pwmb).unwrap_or(0.0)),
        };
        let cena = Cena {
            h: h_cena as f32,
            hb: hb_cena.map(|v| v as f32),
            r: self.r_livre as f32,
            pwm: pwm_cena as f32,
            medida: if arduino { real.unwrap_or(0.0) } else { self.g.medida } as f32,
            fase_ar: self.fase_ar as f32,
            fase_helice: self.fase_helice as f32,
            t: self.g.t as f32,
        };
        let tema = self.tema();
        let cor_vivo = cor(tema.vivo, 1.0);
        let cor_ref = cor(tema.referencia, 1.0);
        let cor_sim = cor(tema.simulado, 1.0);
        let cor_real = cor(tema.ambar, 1.0);
        let leitura = if !arduino {
            let mut row = div()
                .flex()
                .items_center()
                .gap_3()
                .child(item_leitura("t", format!("{:.1}", self.g.t), "s", 60., cor_vivo, tema))
                .child(sep_leitura(tema))
                .child(item_leitura("referência", format!("{:.1}", self.r_livre), "cm", 44., cor_ref, tema))
                .child(sep_leitura(tema))
                .child(item_leitura("altura", format!("{h:.1}"), "cm", 44., cor_sim, tema))
                .child(sep_leitura(tema))
                .child(item_leitura("pwm", format!("{}", self.g.pwm), "", 34., cor_real, tema));
            if self.pausado && self.planta.is_none() {
                row = row
                    .child(sep_leitura(tema))
                    .child(div().text_size(px(15.)).font_weight(FontWeight::BOLD).text_color(cor_ref).child("pausado"));
            }
            row.into_any_element()
        } else {
            let pwmb = self.hist.back().and_then(|a| a.pwmb).unwrap_or(0.0);
            let rv = real.unwrap_or(f64::NAN);
            if sim {
                div()
                    .flex()
                    .items_center()
                    .gap_2()
                    .child(item_leitura("t", format!("{:.1}", self.g.t), "s", 56., cor_vivo, tema))
                    .child(sep_leitura(tema))
                    .child(item_leitura("ref", format!("{:.1}", self.r_livre), "cm", 44., cor_ref, tema))
                    .child(sep_leitura(tema))
                    .child(item_leitura("real", format!("{rv:.1}"), "cm", 44., cor_real, tema))
                    .child(sep_leitura(tema))
                    .child(item_leitura("sim", format!("{h:.1}"), "cm", 44., cor_sim, tema))
                    .child(sep_leitura(tema))
                    .child(item_leitura("pwm", format!("{pwmb:.0}"), "", 34., cor_real, tema))
                    .child(div().text_size(px(15.)).text_color(cor(tema.linha, 1.0)).child("/"))
                    .child(div().w(px(34.)).flex().justify_end().text_size(px(15.)).font_weight(FontWeight::BOLD).text_color(cor_sim).child(format!("{}", self.g.pwm)))
                    .into_any_element()
            } else {
                div()
                    .flex()
                    .items_center()
                    .gap_3()
                    .child(item_leitura("t", format!("{:.1}", self.g.t), "s", 60., cor_vivo, tema))
                    .child(sep_leitura(tema))
                    .child(item_leitura("referência", format!("{:.1}", self.r_livre), "cm", 44., cor_ref, tema))
                    .child(sep_leitura(tema))
                    .child(item_leitura("altura", format!("{rv:.1}"), "cm", 44., cor_real, tema))
                    .child(sep_leitura(tema))
                    .child(item_leitura("pwm", format!("{pwmb:.0}"), "", 34., cor_real, tema))
                    .into_any_element()
            }
        };
        let t1 = self.hist.back().map_or(0.0, |a| a.t).max(JANELA_S);
        let am: Vec<Amostra> = self.hist.iter().copied().collect();
        div()
            .flex_1()
            .min_w_0()
            .flex()
            .gap_4()
            .p_4()
            .child(prancha(cena, leitura, tema))
            .child(if arduino {
                painel(None, graficos(&am, (t1 - JANELA_S, t1), None, sim, true, tema).into_any_element(), tema)
            } else {
                let corpo = match self.aba {
                    Aba::Graficos => graficos(&am, (t1 - JANELA_S, t1), None, true, false, tema).into_any_element(),
                    Aba::Parametros => self.parametros(cx),
                };
                painel(Some(self.abas(cx)), corpo, tema)
            })
            .into_any_element()
    }

    /// vista Arduino sem conexão: portas encontradas para conectar
    pub(crate) fn sem_arduino(&mut self, cx: &mut Context<Self>) -> AnyElement {
        let tema = self.tema();
        let dica = if cfg!(target_os = "macos") {
            "nenhuma porta /dev/cu.usb*: ligue o cabo USB"
        } else {
            "nenhuma porta /dev/ttyACM* ou /dev/ttyUSB*: ligue o cabo USB"
        };
        let mut col = div()
            .flex_1()
            .flex()
            .flex_col()
            .items_center()
            .justify_center()
            .gap_3()
            .child(icone("unplug", cor(tema.linha, 1.0)))
            .child(legenda("Nenhum Arduino conectado", tema).font_weight(FontWeight::SEMIBOLD).text_color(cor(tema.vivo, 1.0)));
        let ps = planta::portas();
        if ps.is_empty() {
            col = col.child(legenda(dica, tema).text_color(cor(tema.linha, 0.85)));
        }
        for (i, p) in ps.into_iter().enumerate() {
            col = col.child(botao(format!("porta{i}"), "plug", &format!("Conectar {p}"), false, Acao::Conectar(p), tema, cx));
        }
        col.into_any_element()
    }

    pub(crate) fn vista_replay(&mut self, cx: &mut Context<Self>) -> AnyElement {
        let Some(r) = self.replay.as_ref() else {
            return div().flex_1().into_any_element();
        };
        let dur = r.e.duracao();
        let a = r.amostras[r.e.em(r.cursor)];
        let sim = self.comparar;
        let real = a.hb.unwrap_or(a.h);
        // sem comparação: a bola é a real; com comparação: bola simulada e contorno tracejado da real
        let cena = Cena {
            h: if sim { a.h } else { real } as f32,
            hb: if sim { a.hb.map(|v| v as f32) } else { None },
            r: a.r as f32,
            pwm: if sim { a.pwm } else { a.pwmb.unwrap_or(a.pwm) } as f32,
            medida: real as f32,
            fase_ar: self.fase_ar as f32,
            fase_helice: self.fase_helice as f32,
            t: r.cursor as f32,
        };
        let (cursor, tocando, vel) = (r.cursor, r.tocando, r.vel);
        let tema = self.tema();
        let cor_ref = cor(tema.referencia, 1.0);
        let cor_sim = cor(tema.simulado, 1.0);
        let cor_real = cor(tema.ambar, 1.0);
        // tempo já está na timeline
        let leitura = if sim {
            div()
                .flex()
                .items_center()
                .gap_2()
                .child(item_leitura("ref", format!("{:.1}", a.r), "cm", 44., cor_ref, tema))
                .child(sep_leitura(tema))
                .child(item_leitura("real", format!("{real:.1}"), "cm", 44., cor_real, tema))
                .child(sep_leitura(tema))
                .child(item_leitura("sim", format!("{:.1}", a.h), "cm", 44., cor_sim, tema))
                .child(sep_leitura(tema))
                .child(item_leitura("pwm", format!("{:.0}", a.pwmb.unwrap_or(f64::NAN)), "", 34., cor_real, tema))
                .child(div().text_size(px(15.)).text_color(cor(tema.linha, 1.0)).child("/"))
                .child(div().w(px(34.)).flex().justify_end().text_size(px(15.)).font_weight(FontWeight::BOLD).text_color(cor_sim).child(format!("{:.0}", a.pwm)))
                .into_any_element()
        } else {
            div()
                .flex()
                .items_center()
                .gap_3()
                .child(item_leitura("referência", format!("{:.1}", a.r), "cm", 44., cor_ref, tema))
                .child(sep_leitura(tema))
                .child(item_leitura("altura", format!("{real:.1}"), "cm", 44., cor_real, tema))
                .child(sep_leitura(tema))
                .child(item_leitura("pwm", format!("{:.0}", a.pwmb.unwrap_or(f64::NAN)), "", 34., cor_real, tema))
                .into_any_element()
        };

        // timeline: altura real (âmbar) e, se comparando, a simulada (vivo) ao longo do ensaio, cursor arrastável
        let pts_log: Vec<(f64, f64)> = r.amostras.iter().map(|a| (a.t, a.hb.unwrap_or(0.0))).collect();
        let pts_gem: Vec<(f64, f64)> = if sim { r.amostras.iter().map(|a| (a.t, a.h)).collect() } else { vec![] };
        let celula = self.trilha.clone();
        let trilha = canvas(
            move |b, _, _| celula.set(Some(b)),
            move |b, _, w, _| {
                let (x, y) = (b.origin.x / px(1.), b.origin.y / px(1.));
                let (lw, lh) = (b.size.width / px(1.), b.size.height / px(1.));
                let map = |t: f64, v: f64| point(px(x + (t / dur) as f32 * lw), px(y + lh - 4.0 - (v / ALTURA_MAX) as f32 * (lh - 8.0)));
                let xc = x + (cursor / dur) as f32 * lw;
                poligono(w, &[point(px(x), px(y)), point(px(xc), px(y)), point(px(xc), px(y + lh)), point(px(x), px(y + lh))], Some(cor(tema.ambar, if tema.claro { 0.12 } else { 0.06 })), None);
                let esp_curva = if tema.claro { 2.4 } else { 1.6 };
                linha_esp(w, &pts_gem.iter().map(|&(t, v)| map(t, v)).collect::<Vec<_>>(), cor(tema.simulado, if tema.claro { 0.9 } else { 0.8 }), false, esp_curva);
                linha_esp(w, &pts_log.iter().map(|&(t, v)| map(t, v)).collect::<Vec<_>>(), cor(tema.ambar, if tema.claro { 1.0 } else { 0.9 }), false, esp_curva);
                for s in 0..=(dur as i32) {
                    let xs = x + (s as f64 / dur) as f32 * lw;
                    let alto = if s % 5 == 0 { 6.0 } else { 3.0 };
                    linha(w, &[point(px(xs), px(y + lh)), point(px(xs), px(y + lh - alto))], cor(tema.linha, if tema.claro { 0.75 } else { 0.6 }), false);
                }
                linha_esp(w, &[point(px(xc), px(y)), point(px(xc), px(y + lh))], cor(tema.vivo, 1.0), false, if tema.claro { 2.2 } else { 1.4 });
                poligono(w, &[point(px(xc - 5.0), px(y)), point(px(xc + 5.0), px(y)), point(px(xc), px(y + 6.0))], Some(cor(tema.vivo, 1.0)), None);
            },
        )
        .size_full();

        let timeline = div()
            .border_t_1()
            .border_color(cor(tema.detalhe, 1.0))
            .bg(cor(tema.painel, 1.0))
            .h(px(82.))
            .flex()
            .items_center()
            .gap_3()
            .px_4()
            .child(botao("ini", "skip-back", "", false, Acao::Inicio, tema, cx))
            .child(botao("play", if tocando { "pause" } else { "play" }, "", tocando, Acao::Pausa, tema, cx))
            .child(legenda(format!("{cursor:6.2} / {dur:.2} s"), tema).font_weight(FontWeight::SEMIBOLD).text_color(cor(tema.vivo, 1.0)).w(px(156.)))
            .child(
                div()
                    .id("trilha")
                    .flex_1()
                    .h(px(48.))
                    .cursor_pointer()
                    .child(trilha)
                    .on_mouse_down(
                        MouseButton::Left,
                        cx.listener(|this, ev: &MouseDownEvent, _, cx| {
                            this.arrastando = true;
                            this.buscar(ev.position.x);
                            cx.notify();
                        }),
                    )
                    .on_mouse_move(cx.listener(|this, ev: &MouseMoveEvent, _, cx| {
                        if this.arrastando && ev.pressed_button == Some(MouseButton::Left) {
                            this.buscar(ev.position.x);
                            cx.notify();
                        }
                    })),
            )
            .child(botao("vel", "", &format!("{vel}×"), false, Acao::Vel, tema, cx));

        let am = &self.replay.as_ref().unwrap().amostras;
        div()
            .flex_1()
            .min_w_0()
            .flex()
            .flex_col()
            .child(
                div()
                    .flex_1()
                    .min_w_0()
                    .flex()
                    .gap_4()
                    .p_4()
                    .child(prancha(cena, leitura, tema))
                    .child(painel(None, graficos(am, (0.0, dur), Some(cursor), self.comparar, true, tema), tema)),
            )
            .child(timeline)
            .into_any_element()
    }
}
