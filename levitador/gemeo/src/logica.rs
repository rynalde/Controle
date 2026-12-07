//! Estado e lógica do Levitador: parâmetros, simulação, replay, ações e teclado.

use super::*;

impl Levitador {
    pub(crate) fn novo(cx: &mut Context<Self>) -> Self {
        let raiz = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        // pacote do Windows: levitador.xml ao lado do .exe; senão, o da árvore do repositório
        let xml = std::env::current_exe()
            .ok()
            .and_then(|e| Some(e.parent()?.join("levitador.xml")))
            .filter(|p| p.exists())
            .unwrap_or_else(|| raiz.join("levitador.xml"));
        let mut v = Self {
            dados: raiz.join("../dados").canonicalize().unwrap_or(raiz.clone()),
            g: Gemeo::novo(&xml),
            g_rep: Gemeo::novo(&xml),
            planta: None,
            t0_planta: None,
            desloc: 0.0,
            t_ult: 0.0,
            r_livre: 20.0,
            pausado: false,
            ultimo: Instant::now(),
            acum: 0.0,
            fase_ar: 0.0,
            fase_helice: 0.0,
            hb_vis: None,
            hist: VecDeque::new(),
            registro: vec![],
            vista: Vista::Simulacao,
            menu: None,
            replay: None,
            aba: Aba::Graficos,
            editando: None,
            comparar: false,
            claro: true,
            trilha: Rc::new(Cell::new(None)),
            arrastando: false,
            aviso: None,
            foco: cx.focus_handle(),
        };
        if let Some(p) = std::env::args().nth(1) {
            v.carregar(Path::new(&p));
        }
        v
    }

    pub(crate) fn logs_bancada(&self) -> Vec<PathBuf> {
        let mut v: Vec<PathBuf> = walk(&self.dados);
        v.retain(|p| p.extension().is_some_and(|e| e == "csv"));
        v.sort();
        v
    }

    pub(crate) fn carregar(&mut self, p: &Path) {
        match Ensaio::ler(p) {
            Some(e) if e.t.len() > 1 => {
                let mut r = Replay { e, amostras: vec![], cursor: 0.0, tocando: true, vel: 1.0 };
                self.simular_replay(&mut r);
                self.replay = Some(r);
                self.vista = Vista::Replay;
                self.aviso = None;
            }
            _ => self.avisar(format!("{} não é log Tempo;Referencia;Altura;PWM", p.file_name().map_or("arquivo".into(), |n| n.to_string_lossy()))),
        }
    }

    pub(crate) fn avisar(&mut self, s: impl Into<String>) {
        self.aviso = Some((s.into(), Instant::now()));
    }

    /// aplica o texto do campo em edição (vírgula ou ponto); texto inválido é descartado
    pub(crate) fn confirmar(&mut self) {
        if let Some((p, txt, _)) = self.editando.take()
            && let Ok(v) = txt.replace(',', ".").parse::<f64>()
        {
            self.definir(p, v);
            self.ressimular_replay();
        }
    }

    /// teclas enquanto um campo está em edição; true = tecla consumida
    pub(crate) fn tecla_campo(&mut self, k: &str, shift: bool) -> bool {
        let Some((p, txt, novo)) = self.editando.as_mut() else { return false };
        let p = *p;
        match k {
            "enter" => self.confirmar(),
            "escape" => self.editando = None,
            "tab" => {
                self.confirmar();
                let i = ORDEM.iter().position(|&x| x == p).unwrap_or(0);
                let j = if shift { (i + ORDEM.len() - 1) % ORDEM.len() } else { (i + 1) % ORDEM.len() };
                let q = ORDEM[j];
                self.editando = Some((q, format!("{:.*}", casas(q), self.valor(q)), true));
            }
            "up" | "down" => {
                let base = txt.replace(',', ".").parse::<f64>().unwrap_or(self.valor(p));
                let v = base + if k == "up" { passo(p) } else { -passo(p) };
                self.definir(p, v);
                self.ressimular_replay();
                self.editando = Some((p, format!("{:.*}", casas(p), self.valor(p)), true));
            }
            "backspace" => {
                if *novo {
                    txt.clear();
                } else {
                    txt.pop();
                }
                *novo = false;
            }
            c if c.len() == 1 && (c.as_bytes()[0].is_ascii_digit() || c == "." || c == "," || c == "-") => {
                if *novo {
                    txt.clear();
                    *novo = false;
                }
                if txt.len() < 12 {
                    txt.push_str(c);
                }
            }
            _ => {}
        }
        true
    }

    pub(crate) fn ressimular_replay(&mut self) {
        if let Some(mut r) = self.replay.take() {
            self.simular_replay(&mut r);
            self.replay = Some(r);
        }
    }

    pub(crate) fn valor(&self, p: Param) -> f64 {
        let (g, fw) = (&self.g, &self.g.fw);
        match p {
            Param::Ref => self.r_livre,
            Param::K => g.p.k,
            Param::Tau => g.p.tau,
            Param::Ruido => g.p.ruido_cm,
            Param::Kp => fw.kp,
            Param::Ki => fw.ki,
            Param::Kd => fw.kd,
            Param::Ts => g.ts * 1e3,
        }
    }

    pub(crate) fn definir(&mut self, p: Param, v: f64) {
        let v = (v * 1e6).round() / 1e6; // sem resíduo de soma em ponto flutuante
        match p {
            Param::Ref => {
                self.r_livre = v.clamp(0.0, ALTURA_MAX);
                if let Some(pl) = self.planta.as_mut() {
                    pl.enviar(&format!("SET REF={:.2}", self.r_livre));
                }
            }
            Param::K => self.g.p.k = v.max(0.001),
            Param::Tau => self.g.p.tau = v.max(0.05),
            Param::Ruido => self.g.p.ruido_cm = v.max(0.0),
            Param::Kp => self.g.fw.kp = v.max(0.0),
            Param::Ki => self.g.fw.ki = v.max(0.0),
            Param::Kd => self.g.fw.kd = v.max(0.0),
            Param::Ts => self.g.ts = v.clamp(2.0, 100.0) / 1e3,
        }
    }

    pub(crate) fn simular_replay(&mut self, r: &mut Replay) {
        self.g_rep.p = self.g.p;
        self.g_rep.ts = self.g.ts;
        (self.g_rep.fw.kp, self.g_rep.fw.ki, self.g_rep.fw.kd) = (self.g.fw.kp, self.g.fw.ki, self.g.fw.kd);
        let gem = r.e.simular(&mut self.g_rep);
        r.amostras = (0..r.e.t.len())
            .map(|k| Amostra {
                t: r.e.t[k],
                r: r.e.r[k],
                h: gem[k].0,
                pwm: gem[k].1,
                hb: Some(r.e.h[k]),
                pwmb: Some(r.e.pwm[k]),
            })
            .collect();
    }

    /// Só visual: a altura do ultrassônico pula de amostra em amostra e a bola tremia na cena.
    /// Mediana das últimas leituras (corta os picos) e filtro de 1ª ordem por quadro.
    /// Gráficos, leituras e log continuam com o dado bruto.
    pub(crate) fn suavizar_bola(&mut self, dt: f64) {
        let mut ult: Vec<f64> = self.hist.iter().rev().filter_map(|a| a.hb).take(MEDIANA_N).collect();
        if ult.is_empty() {
            self.hb_vis = None;
            return;
        }
        ult.sort_by(f64::total_cmp);
        let alvo = ult[ult.len() / 2];
        let a = 1.0 - (-dt / TAU_BOLA_S).exp();
        self.hb_vis = Some(self.hb_vis.map_or(alvo, |v| v + a * (alvo - v)));
    }

    pub(crate) fn reiniciar_ao_vivo(&mut self) {
        self.hb_vis = None;
        self.g.reiniciar();
        self.hist.clear();
        self.registro.clear();
        (self.acum, self.t0_planta, self.desloc, self.t_ult) = (0.0, None, 0.0, 0.0);
    }

    pub(crate) fn empurrar(&mut self, a: Amostra) {
        self.hist.push_back(a);
        while self.hist.front().is_some_and(|x| x.t < a.t - JANELA_S) {
            self.hist.pop_front();
        }
    }

    pub(crate) fn amostra_planta(&mut self, [t, r, h, pwm]: [f64; 4]) {
        let t0 = *self.t0_planta.get_or_insert(t);
        let mut tp = t - t0 + self.desloc;
        if tp < self.t_ult - 0.5 {
            // millis() recomeçou: o Arduino reiniciou; o eixo de tempo continua
            self.desloc = self.t_ult - (t - t0);
            tp = self.t_ult;
        }
        self.t_ult = tp;
        while self.g.t < tp {
            self.g.passo(r);
        }
        let (hg, _) = self.g.estado();
        self.empurrar(Amostra { t: tp, r, h: hg, pwm: self.g.pwm as f64, hb: Some(h), pwmb: Some(pwm) });
        self.registro.push([tp, r, h, pwm]);
        self.r_livre = r;
    }

    pub(crate) fn avancar(&mut self) {
        let agora = Instant::now();
        let dt = (agora - self.ultimo).as_secs_f64().min(0.1);
        self.ultimo = agora;

        // tempo real roda sempre, também com o replay aberto, para não perder dados da planta
        let linhas = self.planta.as_ref().map(|p| p.receber());
        match linhas {
            Some(ls) => {
                for l in ls {
                    match l {
                        Linha::Amostra(a) => self.amostra_planta(a),
                        Linha::Texto(s) => self.avisar(format!("arduino: {s}")),
                        Linha::Fim(e) => {
                            self.avisar(format!("levitador desconectado: {e}"));
                            self.planta = None;
                        }
                    }
                }
            }
            None if !self.pausado => {
                self.acum += dt;
                while self.acum >= self.g.ts {
                    self.acum -= self.g.ts;
                    self.g.passo(self.r_livre);
                    let (h, _) = self.g.estado();
                    let a = Amostra { t: self.g.t, r: self.r_livre, h, pwm: self.g.pwm as f64, hb: None, pwmb: None };
                    self.empurrar(a);
                    self.registro.push([a.t, a.r, a.h, a.pwm]);
                }
            }
            None => {}
        }

        let mut pwm = self.g.pwm as f64;
        if let Some(r) = self.replay.as_mut() {
            let dur = r.e.duracao();
            if r.tocando {
                r.cursor = (r.cursor + dt * r.vel).min(dur);
                r.tocando = r.cursor < dur;
            }
            if self.vista == Vista::Replay {
                let a = r.amostras[r.e.em(r.cursor)];
                pwm = if !r.tocando { 0.0 } else if self.comparar { a.pwm } else { a.pwmb.unwrap_or(a.pwm) };
            }
        }
        self.suavizar_bola(dt);
        self.fase_ar += dt * pwm / 255.0 * 30.0; // escala só visual
        self.fase_helice += dt * pwm * 0.15;
    }

    pub(crate) fn acao(&mut self, a: Acao, cx: &mut Context<Self>) {
        self.menu = None;
        match a {
            Acao::Abrir => {
                let rx = cx.prompt_for_paths(PathPromptOptions {
                    files: true,
                    directories: false,
                    multiple: false,
                    prompt: Some("Abrir log".into()),
                });
                cx.spawn(async move |this, cx| {
                    if let Ok(Ok(Some(ps))) = rx.await
                        && let Some(p) = ps.into_iter().next()
                    {
                        this.update(cx, |v, cx| {
                            v.carregar(&p);
                            cx.notify();
                        })
                        .ok();
                    }
                })
                .detach();
            }
            Acao::Salvar => {
                let fonte = if self.registro.is_empty() { None } else { Some(self.csv()) };
                let Some(texto) = fonte else {
                    self.avisar("nada gravado ainda");
                    return;
                };
                let rx = cx.prompt_for_new_path(&self.dados, Some(&nome_log()));
                cx.spawn(async move |this, cx| {
                    if let Ok(Ok(Some(p))) = rx.await {
                        let r = std::fs::write(&p, texto);
                        this.update(cx, |v, cx| {
                            v.avisar(match r {
                                Ok(()) => format!("salvo em {}", p.display()),
                                Err(e) => format!("erro ao salvar: {e}"),
                            });
                            cx.notify();
                        })
                        .ok();
                    }
                })
                .detach();
            }
            Acao::AbrirLog(p) => self.carregar(&p),
            Acao::Sair => cx.quit(),
            Acao::Conectar(porta) => match Planta::conectar(&porta) {
                Ok(p) => {
                    self.planta = Some(p);
                    self.reiniciar_ao_vivo();
                    self.vista = Vista::Arduino;
                    self.avisar(format!("conectado em {porta}; aguardando o Arduino"));
                }
                Err(e) => self.avisar(e),
            },
            Acao::Desconectar => {
                self.planta = None;
                self.avisar("levitador desconectado; só simulação");
            }
            Acao::Ref(d) => self.definir(Param::Ref, self.r_livre + d),
            Acao::Reiniciar => self.reiniciar_ao_vivo(),
            Acao::Ajustar(p, n) => {
                let v = self.valor(p) + n * passo(p);
                self.definir(p, v);
                self.ressimular_replay();
            }
            Acao::Editar(p) => {
                self.confirmar();
                self.editando = Some((p, format!("{:.*}", casas(p), self.valor(p)), true));
            }
            Acao::Padrao => {
                let (ts, r) = (gemeo::TS, self.r_livre);
                self.g.p = gemeo::Parametros::novos(self.g.massa());
                let f = gemeo::Firmware::novo();
                (self.g.fw.kp, self.g.fw.ki, self.g.fw.kd, self.g.ts) = (f.kp, f.ki, f.kd, ts);
                self.r_livre = r;
                self.ressimular_replay();
            }
            Acao::Aba(a) => {
                self.aba = a;
                self.vista = Vista::Simulacao;
            }
            Acao::Vista(v) => {
                if v != Vista::Replay || self.replay.is_some() {
                    self.vista = v;
                }
            }
            Acao::Pausa => match (self.vista, self.replay.as_mut()) {
                (Vista::Replay, Some(r)) => {
                    if r.cursor >= r.e.duracao() {
                        r.cursor = 0.0;
                    }
                    r.tocando = !r.tocando;
                }
                _ => self.pausado = !self.pausado,
            },
            Acao::Pular(d) => {
                if let Some(r) = self.replay.as_mut() {
                    r.cursor = (r.cursor + d).clamp(0.0, r.e.duracao());
                }
            }
            Acao::Inicio => {
                if let Some(r) = self.replay.as_mut() {
                    r.cursor = 0.0;
                }
            }
            Acao::AlternarSim => self.comparar = !self.comparar,
            Acao::AlternarTema => self.claro = !self.claro,
            Acao::Vel => {
                // um botão só: 0,25× → 0,5× → 1× → 2× → 4× → 0,25×
                if let Some(r) = self.replay.as_mut() {
                    r.vel = if r.vel >= 4.0 { 0.25 } else { r.vel * 2.0 };
                }
            }
        }
        cx.notify();
    }

    pub(crate) fn csv(&self) -> String {
        let mut s = String::from("Tempo;Referencia;Altura;PWM\n");
        for [t, r, h, u] in &self.registro {
            s += &format!("{t:.3};{r:.2};{h:.2};{u:.0}\n");
        }
        s
    }

    pub(crate) fn buscar(&mut self, x: Pixels) {
        if let (Some(b), Some(r)) = (self.trilha.get(), self.replay.as_mut()) {
            let f = ((x - b.origin.x) / b.size.width).clamp(0.0, 1.0) as f64;
            r.cursor = f * r.e.duracao();
        }
    }

    pub(crate) fn tecla(&mut self, ev: &KeyDownEvent, cx: &mut Context<Self>) {
        let k = ev.keystroke.key.as_str();
        if !ev.keystroke.modifiers.control && self.tecla_campo(k, ev.keystroke.modifiers.shift) {
            cx.notify();
            return;
        }
        let ctrl = ev.keystroke.modifiers.control;
        let replay = self.vista == Vista::Replay;
        if ev.keystroke.modifiers.alt {
            let m = match k {
                "a" => Some(Menu::Arquivo),
                "l" => Some(Menu::Planta),
                "s" => Some(Menu::Gemeo),
                "e" => Some(Menu::Exibir),
                _ => None,
            };
            if m.is_some() {
                self.menu = if self.menu == m { None } else { m };
                cx.notify();
            }
            return;
        }
        let a = match (ctrl, k) {
            (true, "o") => Acao::Abrir,
            (true, "s") => Acao::Salvar,
            (true, "q") => Acao::Sair,
            (true, "1") => Acao::Vista(Vista::Simulacao),
            (true, "2") => Acao::Vista(Vista::Arduino),
            (true, "3") => Acao::Vista(Vista::Replay),
            (_, "escape") => {
                self.menu = None;
                cx.notify();
                return;
            }
            (_, "space") => Acao::Pausa,
            (_, "[") => Acao::Ajustar(Param::Tau, -1.0),
            (_, "]") => Acao::Ajustar(Param::Tau, 1.0),
            (_, "up") if !replay => Acao::Ref(1.0),
            (_, "down") if !replay => Acao::Ref(-1.0),
            (_, "r") if !replay => Acao::Reiniciar,
            (_, "tab") if self.vista == Vista::Simulacao && self.aba == Aba::Parametros => Acao::Editar(Param::Ref),
            (_, "p") if self.vista == Vista::Simulacao => Acao::Aba(if self.aba == Aba::Parametros { Aba::Graficos } else { Aba::Parametros }),
            (_, "left") if replay => Acao::Pular(-1.0),
            (_, "right") if replay => Acao::Pular(1.0),
            (_, "home") if replay => Acao::Inicio,
            (_, "c") if self.vista != Vista::Simulacao => Acao::AlternarSim,
            (_, "t") => Acao::AlternarTema,
            _ => return,
        };
        self.acao(a, cx);
    }
}

pub(crate) fn walk(d: &Path) -> Vec<PathBuf> {
    let Ok(rd) = std::fs::read_dir(d) else { return vec![] };
    rd.filter_map(|e| e.ok())
        .flat_map(|e| {
            let p = e.path();
            if p.is_dir() { walk(&p) } else { vec![p] }
        })
        .collect()
}

pub(crate) fn nome_log() -> String {
    std::process::Command::new("date")
        .arg("+levitador_%Y%m%d_%H%M%S.csv")
        .output()
        .ok()
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .map(|s| s.trim().to_string())
        .unwrap_or_else(|| "levitador.csv".into())
}
