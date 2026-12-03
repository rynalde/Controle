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
        let leitura = if !arduino {
            format!(
                "t {:.1} s · referência {:.1} cm · altura {h:.1} cm · pwm {}{}",
                self.g.t,
                self.r_livre,
                self.g.pwm,
                if self.pausado && self.planta.is_none() { " · pausado" } else { "" }
            )
        } else {
            let pwmb = self.hist.back().and_then(|a| a.pwmb).unwrap_or(0.0);
            let rv = real.unwrap_or(f64::NAN);
            if sim {
                format!("t {:.1} s · referência {:.1} cm · altura real {rv:.1} cm · simulada {h:.1} cm · pwm real {pwmb:.0} · simulado {}", self.g.t, self.r_livre, self.g.pwm)
            } else {
                format!("t {:.1} s · referência {:.1} cm · altura {rv:.1} cm · pwm {pwmb:.0}", self.g.t, self.r_livre)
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
            .child(prancha(cena, leitura))
            .child(if arduino {
                painel(None, graficos(&am, (t1 - JANELA_S, t1), None, sim, true).into_any_element())
            } else {
                let corpo = match self.aba {
                    Aba::Graficos => graficos(&am, (t1 - JANELA_S, t1), None, true, false).into_any_element(),
                    Aba::Parametros => self.parametros(cx),
                };
                painel(Some(self.abas(cx)), corpo)
            })
            .into_any_element()
    }

    /// vista Arduino sem conexão: portas encontradas para conectar
    pub(crate) fn sem_arduino(&mut self, cx: &mut Context<Self>) -> AnyElement {
        let mut col = div()
            .flex_1()
            .flex()
            .flex_col()
            .items_center()
            .justify_center()
            .gap_3()
            .child(icone("unplug", cor(LINHA, 1.0)))
            .child(legenda("Nenhum Arduino conectado"));
        let ps = planta::portas();
        if ps.is_empty() {
            col = col.child(legenda("nenhuma porta /dev/ttyACM* ou /dev/ttyUSB*: ligue o cabo USB").text_color(cor(LINHA, 0.7)));
        }
        for (i, p) in ps.into_iter().enumerate() {
            col = col.child(botao(format!("porta{i}"), "plug", &format!("Conectar {p}"), false, Acao::Conectar(p), cx));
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
        // tempo já está na timeline
        let leitura = if sim {
            format!(
                "referência {:.1} cm · altura real {real:.1} cm · simulada {:.1} cm · pwm real {:.0} · simulado {:.0}",
                a.r,
                a.h,
                a.pwmb.unwrap_or(f64::NAN),
                a.pwm
            )
        } else {
            format!("referência {:.1} cm · altura {real:.1} cm · pwm {:.0}", a.r, a.pwmb.unwrap_or(f64::NAN))
        };
        let (cursor, tocando, vel) = (r.cursor, r.tocando, r.vel);

        // timeline: altura real (âmbar) e, se comparando, a simulada (branco) ao longo do ensaio, cursor arrastável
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
                poligono(w, &[point(px(x), px(y)), point(px(xc), px(y)), point(px(xc), px(y + lh)), point(px(x), px(y + lh))], Some(cor(AMBAR, 0.06)), None);
                linha(w, &pts_gem.iter().map(|&(t, v)| map(t, v)).collect::<Vec<_>>(), cor(VIVO, 0.5), false);
                linha(w, &pts_log.iter().map(|&(t, v)| map(t, v)).collect::<Vec<_>>(), cor(AMBAR, 0.8), false);
                for s in 0..=(dur as i32) {
                    let xs = x + (s as f64 / dur) as f32 * lw;
                    let alto = if s % 5 == 0 { 6.0 } else { 3.0 };
                    linha(w, &[point(px(xs), px(y + lh)), point(px(xs), px(y + lh - alto))], cor(LINHA, 0.6), false);
                }
                linha(w, &[point(px(xc), px(y)), point(px(xc), px(y + lh))], cor(VIVO, 1.0), false);
                poligono(w, &[point(px(xc - 5.0), px(y)), point(px(xc + 5.0), px(y)), point(px(xc), px(y + 6.0))], Some(cor(VIVO, 1.0)), None);
            },
        )
        .size_full();

        let timeline = div()
            .border_t_1()
            .border_color(cor(DETALHE, 1.0))
            .h(px(76.))
            .flex()
            .items_center()
            .gap_3()
            .px_4()
            .child(botao("ini", "skip-back", "", false, Acao::Inicio, cx))
            .child(botao("play", if tocando { "pause" } else { "play" }, "", tocando, Acao::Pausa, cx))
            .child(legenda(format!("{cursor:6.2} / {dur:.2} s")).w(px(120.)))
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
            .child(botao("vel", "", &format!("{vel}×"), false, Acao::Vel, cx));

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
                    .child(prancha(cena, leitura))
                    .child(painel(None, graficos(am, (0.0, dur), Some(cursor), self.comparar, true))),
            )
            .child(timeline)
            .into_any_element()
    }
}
