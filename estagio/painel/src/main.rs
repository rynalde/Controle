//! Painel dos Crazyflies (GPUI): os 3 drones ao mesmo tempo, comandos individuais, baterias e o mapa 3D da sala com
//! as estações Lighthouse. A ponte Python (estagio/ponte.py) é dona dos drones; ver PROTOCOLO.md.
//! Rodar da raiz: cargo run --release --manifest-path estagio/painel/Cargo.toml [-- --sim | --demo [--roteiro]] [--claro]
//!
//! Sem argumento: drones reais pela ponte. `--sim`: ponte com o CrazySim. `--demo`: drones fictícios em processo
//! (demo.rs), sem Python; `--roteiro` decola o cf1 sozinho. `--claro`: abre no tema claro (projetor).
//! `--foto <png> [--foto-em <s>]` fotografa a janela e fecha; `--janela 1100x800` muda o tamanho inicial; `--relaxado` liga "sem conferência" e "sem bateria".
//! Espaço = pousar todos. Fechar a janela pede `sair` à ponte e espera até 15 s o pouso antes de matá-la.

mod cartao;
mod cena3d;
mod demo;
mod estado;
mod foto;
mod interface;
mod malha;
mod ponte;
mod tema;

use cena3d::{Camera, DroneCena, FormacaoCena, OpcoesCena};
use estado::*;
use gpui::{
    AnyElement, App, Application, Bounds, Context, DispatchPhase, FocusHandle, FontWeight, KeyDownEvent, MouseButton,
    MouseDownEvent, MouseMoveEvent, MouseUpEvent, Pixels, Point, Render, ScrollHandle, ScrollWheelEvent, SharedString,
    TitlebarOptions, Window, WindowBounds, WindowOptions, canvas, div, prelude::*, px, relative, size,
};
use interface::*;
use malha::Modelo;
use ponte::{Entrada, Fonte, Ponte};
use std::collections::VecDeque;
use std::rc::Rc;
use std::time::{Duration, Instant};
use tema::{FONTE, MONO, Tema, cor};

const RASTRO_S: f64 = 10.0; // s de rastro no mapa
const VELHO_S: f64 = 0.5; // s sem `estado` = telemetria velha
const LOG_MAX: usize = 500;
const ESPERA_SAIR_S: f64 = 15.0; // s esperando a ponte pousar e encerrar ao fechar
const MODELO: &str = "simulador/modelos/bitcraze_crazyflie_2";

#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Modo {
    Real,
    Sim,
    Demo,
}

#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Vista {
    Iso,
    Topo,
    Frente,
    Lado,
    Livre,
}

pub(crate) struct Drone {
    pub info: DroneInfo,
    pub est: DroneEstado,
    /// (t da ponte, posição), últimos RASTRO_S
    pub rastro: VecDeque<(f64, V3)>,
    /// última tensão lida e quando
    pub vbat: Option<(f64, Instant)>,
    /// altura de decolagem escolhida no cartão
    pub altura: f64,
}

pub(crate) struct LinhaLog {
    t: f64,
    drone: Option<usize>,
    nivel: Nivel,
    texto: String,
}

#[derive(Clone)]
pub(crate) enum Acao {
    Enviar(Comando),
    /// conecta ou desconecta, conforme o estado
    Conexao(usize),
    Prevoo(usize),
    Helices(usize),
    Decolar(usize),
    Pousar(usize),
    Cortar(usize),
    Altura(usize, f64),
    /// drone, eixo (0 x, 1 y, 2 z), sinal
    Mover(usize, usize, f64),
    Passo(f64),
    Selecionar(usize),
    Filtro(Option<usize>),
    Vista(Vista),
    Escala(f32),
    Rastro,
    Raios,
    Tema,
    SemConferencia,
    SemBateria,
    ReiniciarPonte,
    /// índice em `trajetorias`
    Trajetoria(usize),
    Integral,
    VoarFormacao,
}

pub(crate) struct Painel {
    modo: Modo,
    roteiro: bool,
    fonte: Option<Box<dyn Fonte>>,
    /// motivo, se a ponte parou sem a gente pedir
    caiu: Option<String>,
    pronto: bool,
    limites: Limites,
    estacoes: Vec<Estacao>,
    drones: Vec<Drone>,
    t_estado: Option<Instant>,
    inicio: Instant,
    log: VecDeque<LinhaLog>,
    filtro: Option<usize>,
    rolagem: ScrollHandle,
    /// o registro acompanha as linhas novas até o operador rolar para cima
    seguir_log: bool,
    sel: Option<usize>,
    camera: Camera,
    vista: Vista,
    escala: f32,
    rastro: bool,
    raios: bool,
    claro: bool,
    sem_conferencia: bool,
    sem_bateria: bool,
    /// passo do jog, m
    passo: f64,
    /// arrasto no mapa: (deslocar em vez de girar, última posição)
    arrasto: Option<(bool, Point<Pixels>)>,
    fechando: Option<Instant>,
    fechar_ok: bool,
    modelo_mapa: Rc<Modelo>,
    modelo_mini: Rc<Modelo>,
    foco: FocusHandle,
    ult_quadro: Instant,
    /// `--foto`: arquivo e segundos depois de abrir
    foto: Option<(String, f64)>,
    /// foto da formação já tirada: fecha quando chegar o resultado (ou a formação acabar sem ele)
    fechar_no_fim: Option<Option<Instant>>,
    /// roteiro, formação ou foto pela linha de comando: o registro também sai no stderr
    espelhar: bool,
    /// `--sim --roteiro`: ações dos botões em segundos depois que os 3 drones ficam livres em solo (teste da interface
    /// contra o CrazySim, sem clicar). O instante zero e a fila.
    cenas: (Option<Instant>, VecDeque<(f64, Acao)>),
    /// formação: as trajetórias que a ponte conhece, a escolhida, com integrador (LQI) ou não
    trajetorias: Vec<String>,
    trajetoria: usize,
    integral: bool,
    /// a formação em voo (do `estado`), o caminho de referência do centroide e o resultado do último voo
    formacao: Option<FormacaoEstado>,
    caminho: Vec<V3>,
    resultado: Option<ResultadoFormacao>,
    /// `--formacao <trajetória>`: voa a formação assim que os drones ficam livres (teste contra o CrazySim)
    formacao_roteiro: Option<String>,
}

fn abrir_fonte(modo: Modo, roteiro: bool) -> Result<Box<dyn Fonte>, String> {
    match modo {
        Modo::Demo => Ok(Box::new(demo::Demo::novo(roteiro))),
        Modo::Sim => Ok(Box::new(Ponte::abrir(true)?)),
        Modo::Real => Ok(Box::new(Ponte::abrir(false)?)),
    }
}

impl Painel {
    fn novo(modo: Modo, roteiro: bool, claro: bool, cx: &mut Context<Self>) -> Self {
        let mut p = Painel {
            modo,
            roteiro,
            fonte: None,
            caiu: None,
            pronto: false,
            limites: demo::LIMITES,
            estacoes: vec![],
            drones: vec![],
            t_estado: None,
            inicio: Instant::now(),
            log: VecDeque::new(),
            filtro: None,
            rolagem: ScrollHandle::new(),
            seguir_log: true,
            sel: None,
            camera: Camera::iso(),
            vista: Vista::Iso,
            escala: 4.0,
            rastro: true,
            raios: true,
            claro,
            sem_conferencia: false,
            sem_bateria: false,
            passo: 0.05,
            arrasto: None,
            fechando: None,
            fechar_ok: false,
            modelo_mapa: Rc::new(Modelo::default()),
            modelo_mini: Rc::new(Modelo::default()),
            foco: cx.focus_handle(),
            ult_quadro: Instant::now(),
            foto: None,
            fechar_no_fim: None,
            espelhar: false,
            cenas: (None, VecDeque::new()),
            trajetorias: vec![],
            trajetoria: 0,
            integral: true,
            formacao: None,
            caminho: vec![],
            resultado: None,
            formacao_roteiro: None,
        };
        if roteiro && modo == Modo::Sim {
            p.cenas.1 = VecDeque::from([
                (0.0, Acao::Passo(0.1)),
                (0.0, Acao::Decolar(0)),
                (3.0, Acao::Decolar(1)),
                (6.0, Acao::Decolar(2)),
                (24.0, Acao::Mover(0, 0, 1.0)),
                (25.0, Acao::Mover(0, 1, 1.0)),
                (26.0, Acao::Mover(1, 2, 1.0)),
                (27.0, Acao::Mover(2, 0, -1.0)),
                (45.0, Acao::Pousar(0)),
                (50.0, Acao::Enviar(Comando::PousarTodos)),
            ]);
        }
        match Modelo::carregar(&ponte::raiz().join(MODELO)) {
            Ok(m) => {
                p.modelo_mapa = Rc::new(m.simplificado(malha::TRIS_MAPA));
                p.modelo_mini = Rc::new(m.simplificado(malha::TRIS_MINIATURA));
            }
            Err(e) => p.registrar(None, Nivel::Erro, format!("modelo do Crazyflie não carregado ({MODELO}): {e}")),
        }
        p.ligar_fonte();
        // esvazia a fonte ~30 vezes por segundo; redesenha quando chega algo (estado a 20 Hz)
        cx.spawn(async move |this, cx| {
            loop {
                cx.background_executor().timer(Duration::from_millis(33)).await;
                if this.update(cx, |p, cx| p.tique(cx)).is_err() {
                    break;
                }
            }
        })
        .detach();
        p
    }

    pub(crate) fn tema(&self) -> Tema {
        if self.claro { Tema::claro() } else { Tema::escuro() }
    }

    fn ligar_fonte(&mut self) {
        self.fonte = None; // a antiga (já morta) sai antes
        self.caiu = None;
        self.pronto = false;
        match abrir_fonte(self.modo, self.roteiro) {
            Ok(f) => {
                self.fonte = Some(f);
                if self.modo != Modo::Demo {
                    let sim = if self.modo == Modo::Sim { " --sim" } else { "" };
                    self.registrar(None, Nivel::Info, format!("abrindo a ponte: uv run python -m estagio ponte{sim}"));
                }
            }
            Err(e) => {
                self.registrar(None, Nivel::Erro, e.clone());
                self.caiu = Some(e);
            }
        }
    }

    // ------------------------------------------------------------------------ entrada
    fn tique(&mut self, cx: &mut Context<Self>) {
        let chegou = self.drenar();
        self.encenar(cx);
        if let Some(t0) = self.fechando {
            let acabou = self.fonte.as_mut().is_none_or(|f| f.encerrada().is_some());
            if acabou || t0.elapsed().as_secs_f64() > ESPERA_SAIR_S {
                if !acabou {
                    if let Some(f) = self.fonte.as_mut() {
                        f.matar();
                    }
                }
                self.fechar_ok = true;
                cx.quit();
                return;
            }
        }
        // sem eventos ainda redesenha a 5 Hz: idade da telemetria, bateria lida há…
        if chegou || self.ult_quadro.elapsed() > Duration::from_millis(200) {
            self.ult_quadro = Instant::now();
            cx.notify();
        }
    }

    fn encenar(&mut self, cx: &mut Context<Self>) {
        let livres = self.pronto
            && !self.drones.is_empty()
            && self.drones.iter().all(|d| d.est.conectado && d.est.tarefa.is_none());
        if livres && let Some(t) = self.formacao_roteiro.take() {
            match self.trajetorias.iter().position(|x| *x == t) {
                Some(i) => {
                    self.acao(Acao::Trajetoria(i), cx);
                    self.acao(Acao::VoarFormacao, cx);
                }
                None => self.registrar(None, Nivel::Erro, format!("--formacao: trajetória desconhecida {t}")),
            }
        }
        if self.cenas.1.is_empty() {
            return;
        }
        let t0 = match self.cenas.0 {
            Some(t0) => t0,
            None if livres => *self.cenas.0.insert(Instant::now()),
            None => return,
        };
        while self.cenas.1.front().is_some_and(|(t, _)| t0.elapsed().as_secs_f64() >= *t) {
            let (_, a) = self.cenas.1.pop_front().unwrap();
            self.acao(a, cx);
        }
    }

    fn drenar(&mut self) -> bool {
        let Some(f) = self.fonte.as_mut() else { return false };
        let entradas = f.receber();
        let fim = if self.caiu.is_none() && self.fechando.is_none() { f.encerrada() } else { None };
        let chegou = !entradas.is_empty() || fim.is_some();
        let n0 = self.log.len();
        for e in entradas {
            self.aplicar(e);
        }
        if let Some(m) = fim {
            self.registrar(None, Nivel::Erro, format!("{m}: os drones estão sem comando do painel"));
            self.caiu = Some(m);
            for d in &mut self.drones {
                d.est = DroneEstado { nome: d.info.nome.clone(), ..Default::default() };
            }
        }
        if self.seguir_log && self.log.len() != n0 {
            self.rolagem.scroll_to_bottom();
        }
        chegou
    }

    fn log_no_fim(&self) -> bool {
        let (o, m) = (self.rolagem.offset().y / px(1.), self.rolagem.max_offset().height / px(1.));
        o + m < 8.0
    }

    fn indice(&self, nome: &str) -> Option<usize> {
        self.drones.iter().position(|d| d.info.nome == nome)
    }

    fn aplicar(&mut self, e: Entrada) {
        match e {
            Entrada::Texto { nivel, texto } => self.registrar(None, nivel, texto),
            Entrada::Ev(Evento::Pronto { modo, drones, limites, trajetorias }) => {
                self.limites = limites;
                // "circulo" de partida, como o `formacao` da linha de comando
                self.trajetoria = trajetorias.iter().position(|t| t == "circulo").unwrap_or(0);
                self.trajetorias = trajetorias;
                let velhos = std::mem::take(&mut self.drones);
                self.drones = drones
                    .into_iter()
                    .map(|info| {
                        let antigo = velhos.iter().find(|d| d.info.nome == info.nome);
                        Drone {
                            est: DroneEstado { nome: info.nome.clone(), ..Default::default() },
                            rastro: VecDeque::new(),
                            vbat: antigo.and_then(|d| d.vbat),
                            altura: limites.altura,
                            info,
                        }
                    })
                    .collect();
                self.pronto = true;
                let nomes: Vec<&str> = self.drones.iter().map(|d| d.info.nome.as_str()).collect();
                self.registrar(None, Nivel::Info, format!("ponte pronta ({modo}): {}", nomes.join(", ")));
            }
            Entrada::Ev(Evento::Estacoes { estacoes }) => self.estacoes = estacoes,
            Entrada::Ev(Evento::Estado { t, drones, formacao }) => {
                self.formacao = formacao;
                let agora = Instant::now();
                self.t_estado = Some(agora);
                for e in drones {
                    let Some(i) = self.indice(&e.nome) else { continue };
                    let d = &mut self.drones[i];
                    if let Some(v) = e.vbat {
                        d.vbat = Some((v, agora));
                    }
                    if d.rastro.back().is_some_and(|(t0, _)| *t0 > t) {
                        d.rastro.clear(); // a ponte recomeçou o relógio
                    }
                    if let (true, Some(p)) = (e.conectado, e.pos) {
                        d.rastro.push_back((t, p));
                    }
                    while d.rastro.front().is_some_and(|(t0, _)| *t0 < t - RASTRO_S) {
                        d.rastro.pop_front();
                    }
                    d.est = e;
                }
            }
            Entrada::Ev(Evento::Enlace { drone, uri }) => {
                if let Some(i) = self.indice(&drone) {
                    self.drones[i].info.uri = uri;
                }
            }
            Entrada::Ev(Evento::Bateria { drone, vbat }) => {
                if let (Some(i), Some(v)) = (self.indice(&drone), vbat) {
                    self.drones[i].vbat = Some((v, Instant::now()));
                }
            }
            Entrada::Ev(Evento::Log { drone, nivel, texto }) => {
                let i = drone.as_deref().and_then(|n| self.indice(n));
                let texto = match (i, drone) {
                    (None, Some(n)) => format!("{n}: {texto}"), // drone fora da configuração
                    _ => texto,
                };
                self.registrar(i, nivel, texto);
            }
            Entrada::Ev(Evento::Referencia { caminho }) => self.caminho = caminho,
            Entrada::Ev(Evento::Formacao(r)) => {
                let rms: Vec<String> = r
                    .drones
                    .iter()
                    .zip(&r.rms)
                    .map(|(n, v)| format!("{n} {}", v.map_or("—".into(), |v| format!("{v:.1}"))))
                    .collect();
                self.registrar(
                    None,
                    Nivel::Info,
                    format!(
                        "formação '{}' ({}): RMS {} cm · geometria RMS {:.1} cm, máx. {:.1} cm · menor distância {:.0} cm",
                        r.trajetoria,
                        if r.integral { "LQI" } else { "LQR" },
                        rms.join(", "),
                        r.formacao_rms.unwrap_or(f64::NAN),
                        r.formacao_max.unwrap_or(f64::NAN),
                        r.distancia_min.unwrap_or(f64::NAN)
                    ),
                );
                self.registrar(None, Nivel::Info, format!("formação: {} amostras a 50 Hz em {}", r.amostras, r.arquivo));
                if let Some(a) = r.atraso_ms.filter(|a| *a >= 50.0) {
                    self.registrar(None, Nivel::Aviso, format!("a física do CrazySim atrasou {a:.0} ms: este voo simulado não vale"));
                }
                self.resultado = Some(r);
            }
            Entrada::Ev(Evento::Fim) => self.registrar(None, Nivel::Info, "ponte: fim"),
        }
    }

    pub(crate) fn registrar(&mut self, drone: Option<usize>, nivel: Nivel, texto: impl Into<String>) {
        let t = self.inicio.elapsed().as_secs_f64();
        for l in texto.into().lines().filter(|l| !l.trim().is_empty()) {
            if self.espelhar {
                let quem = drone.and_then(|i| self.drones.get(i)).map_or("—", |d| d.info.nome.as_str());
                eprintln!("{t:7.2} {quem:>4} {nivel:?}: {l}");
            }
            self.log.push_back(LinhaLog { t, drone, nivel, texto: l.to_string() });
        }
        while self.log.len() > LOG_MAX {
            self.log.pop_front();
        }
    }

    // ------------------------------------------------------------------------ ações
    fn enviar(&mut self, c: Comando) {
        let r = match self.fonte.as_mut() {
            Some(f) if self.caiu.is_none() => f.enviar(&c),
            _ => Err("ponte parada: comando não enviado".into()),
        };
        if let Err(e) = r {
            self.registrar(None, Nivel::Erro, e);
        }
    }

    /// Eco no registro do que foi pedido, com o drone.
    fn eco(&mut self, i: Option<usize>, texto: impl Into<String>) {
        self.registrar(i, Nivel::Info, format!("› {}", texto.into()));
    }

    pub(crate) fn acao(&mut self, a: Acao, cx: &mut Context<Self>) {
        let nome = |p: &Self, i: usize| p.drones[i].info.nome.clone();
        match a {
            Acao::Enviar(c) => {
                match &c {
                    Comando::PousarTodos => self.eco(None, "POUSAR TODOS"),
                    Comando::CortarTodos => self.eco(None, "CORTAR TODOS"),
                    Comando::Baterias => self.eco(None, "ler baterias"),
                    _ => {}
                }
                self.enviar(c);
            }
            Acao::Conexao(i) => {
                let drone = nome(self, i);
                if self.drones[i].est.conectado {
                    self.eco(Some(i), "desconectar");
                    self.enviar(Comando::Desconectar { drone });
                } else {
                    self.eco(Some(i), "conectar");
                    self.enviar(Comando::Conectar { drone });
                }
            }
            Acao::Prevoo(i) => {
                self.eco(Some(i), "pré-voo");
                let (sem_conferencia, sem_bateria) = (self.sem_conferencia, self.sem_bateria);
                self.enviar(Comando::Prevoo { drone: nome(self, i), sem_conferencia, sem_bateria });
            }
            Acao::Helices(i) => {
                self.eco(Some(i), "teste das hélices");
                self.enviar(Comando::Helices { drone: nome(self, i) });
            }
            Acao::Decolar(i) => {
                let altura = self.drones[i].altura;
                self.eco(Some(i), format!("decolar a {altura:.2} m"));
                let (sem_conferencia, sem_bateria) = (self.sem_conferencia, self.sem_bateria);
                self.enviar(Comando::Decolar { drone: nome(self, i), altura, sem_conferencia, sem_bateria });
            }
            Acao::Pousar(i) => {
                self.eco(Some(i), "pousar");
                self.enviar(Comando::Pousar { drone: nome(self, i) });
            }
            Acao::Cortar(i) => {
                self.eco(Some(i), "CORTAR");
                self.enviar(Comando::Cortar { drone: nome(self, i) });
            }
            Acao::Altura(i, delta) => {
                let l = self.limites;
                let h = ((self.drones[i].altura + delta) / 0.05).round() * 0.05;
                self.drones[i].altura = h.clamp(l.altura_min, l.altura_max);
            }
            Acao::Mover(i, eixo, sinal) => {
                let mut d = [0.0; 3];
                d[eixo] = sinal * self.passo;
                self.enviar(Comando::Mover { drone: nome(self, i), dx: d[0], dy: d[1], dz: d[2] });
            }
            Acao::Passo(p) => self.passo = p,
            Acao::Selecionar(i) => self.sel = if self.sel == Some(i) { None } else { Some(i) },
            Acao::Filtro(f) => {
                self.filtro = f;
                self.seguir_log = true;
                self.rolagem.scroll_to_bottom();
            }
            Acao::Vista(v) => {
                self.vista = v;
                self.camera = match v {
                    Vista::Topo => Camera::topo(),
                    Vista::Frente => Camera::frente(),
                    Vista::Lado => Camera::lado(),
                    _ => Camera::iso(),
                };
            }
            Acao::Escala(e) => self.escala = e,
            Acao::Rastro => self.rastro = !self.rastro,
            Acao::Raios => self.raios = !self.raios,
            Acao::Tema => self.claro = !self.claro,
            Acao::SemConferencia => self.sem_conferencia = !self.sem_conferencia,
            Acao::SemBateria => self.sem_bateria = !self.sem_bateria,
            Acao::ReiniciarPonte => self.ligar_fonte(),
            Acao::Trajetoria(i) => self.trajetoria = i,
            Acao::Integral => self.integral = !self.integral,
            Acao::VoarFormacao => {
                if let Some(t) = self.trajetorias.get(self.trajetoria).cloned() {
                    self.caminho.clear();
                    self.resultado = None;
                    self.enviar(Comando::Formacao {
                        trajetoria: t,
                        integral: self.integral,
                        sem_conferencia: self.sem_conferencia,
                        sem_bateria: self.sem_bateria,
                    });
                }
            }
        }
        cx.notify();
    }

    /// Botão com ação; desabilitado não recebe clique.
    pub(crate) fn bt(
        &self,
        id: impl Into<gpui::ElementId>,
        rotulo: &str,
        ic: &str,
        estilo: Estilo,
        habilitado: bool,
        a: Acao,
        cx: &mut Context<Self>,
    ) -> gpui::Stateful<gpui::Div> {
        let b = botao(id, rotulo, ic, estilo, habilitado, self.tema());
        if habilitado { b.on_click(cx.listener(move |this, _, _, cx| this.acao(a.clone(), cx))) } else { b }
    }

    fn seg(&self, id: impl Into<gpui::ElementId>, t: impl Into<SharedString>, sel: bool, a: Acao, cx: &mut Context<Self>) -> AnyElement {
        segmento(id, t, sel, true, self.tema())
            .on_click(cx.listener(move |this, _, _, cx| this.acao(a.clone(), cx)))
            .into_any_element()
    }

    fn algum_conectado(&self) -> bool {
        self.drones.iter().any(|d| d.est.conectado)
    }

    pub(crate) fn idade_estado(&self) -> f64 {
        self.t_estado.map_or(f64::INFINITY, |t| t.elapsed().as_secs_f64())
    }

    fn tecla(&mut self, ev: &KeyDownEvent, window: &mut Window, cx: &mut Context<Self>) {
        let m = ev.keystroke.modifiers;
        match ev.keystroke.key.as_str() {
            // não há campo de texto no painel: o espaço é sempre o pousar todos
            "space" if !m.modified() => {
                if self.algum_conectado() {
                    self.acao(Acao::Enviar(Comando::PousarTodos), cx);
                }
            }
            "q" | "w" if m.platform || m.control => {
                if self.pedir_fechar(cx) {
                    window.remove_window();
                }
            }
            _ => {}
        }
    }

    /// Fechar: pede `sair` à ponte e espera (tique) até ela encerrar ou ESPERA_SAIR_S. true = pode fechar já.
    fn pedir_fechar(&mut self, cx: &mut Context<Self>) -> bool {
        if self.fechar_ok {
            return true;
        }
        let viva = self.fonte.as_mut().is_some_and(|f| f.encerrada().is_none());
        if !viva {
            return true;
        }
        if self.fechando.is_none() {
            self.fechando = Some(Instant::now());
            self.registrar(None, Nivel::Info, "encerrando: a ponte pousa quem estiver voando e fecha");
            if let Some(f) = self.fonte.as_mut() {
                f.sair();
            }
        }
        cx.notify();
        false
    }

    // ------------------------------------------------------------------------ barra de cima
    /// `estreito`: janela estreita; encurta o que não é segurança para os botões globais nunca saírem da tela.
    fn barra(&self, estreito: bool, cx: &mut Context<Self>) -> impl IntoElement {
        let tema = self.tema();
        let (modo, c_modo) = match self.modo {
            Modo::Real => ("REAL", tema.perigo),
            Modo::Sim => ("CRAZYSIM", tema.info),
            Modo::Demo => ("DEMO", tema.texto2),
        };
        let idade = self.idade_estado();
        let (c_ponte, t_ponte) = if self.caiu.is_some() {
            (tema.perigo, "ponte parada".to_string())
        } else if self.fechando.is_some() {
            (tema.aviso, "encerrando…".into())
        } else if !self.pronto {
            (tema.aviso, "iniciando a ponte…".into())
        } else if idade > 1.0 {
            (tema.aviso, if idade.is_finite() { format!("sem dados há {idade:.0} s") } else { "sem dados".into() })
        } else if self.modo == Modo::Demo {
            (tema.ok, "demonstração".into())
        } else {
            (tema.ok, "ponte ok".into())
        };
        let alternador = |id: &'static str, rot: &'static str, ligado: bool, a: Acao, cx: &mut Context<Self>| {
            let c = if ligado { tema.aviso } else { tema.texto2 };
            div()
                .id(id)
                .flex()
                .flex_none()
                .items_center()
                .gap_2()
                .h(px(ALTURA_BOTAO))
                .px_2()
                .rounded_md()
                .border_1()
                .border_color(cor(if ligado { tema.aviso } else { tema.borda }, if ligado { 0.8 } else { 1.0 }))
                .bg(cor(if ligado { tema.aviso } else { tema.painel }, if ligado { tema.tinta() } else { 1.0 }))
                .text_size(px(13.))
                .text_color(cor(if ligado { tema.aviso } else { tema.texto }, 1.0))
                .when(ligado, |d| d.font_weight(FontWeight::SEMIBOLD))
                .cursor_pointer()
                .hover(|s| s.border_color(cor(if ligado { tema.aviso } else { tema.texto2 }, 1.0)))
                .child(
                    div()
                        .size(px(14.))
                        .flex()
                        .items_center()
                        .justify_center()
                        .rounded_sm()
                        .border_1()
                        .border_color(cor(c, 1.0))
                        .when(ligado, |d| d.bg(cor(tema.aviso, 1.0)))
                        .when(ligado, |d| d.child(icone("check", cor(if tema.claro { 0xffffff } else { tema.pagina }, 1.0), 12.))),
                )
                .child(rot)
                .on_click(cx.listener(move |this, _, _, cx| this.acao(a.clone(), cx)))
        };
        let conectado = self.algum_conectado();
        let ponte_ok = self.fonte.is_some() && self.caiu.is_none();
        div()
            .flex()
            .flex_none()
            .items_center()
            .gap_3()
            .h(px(52.))
            .px_4()
            .border_b_1()
            .border_color(cor(tema.borda, 1.0))
            .bg(cor(tema.painel, 1.0))
            .child(
                div()
                    .text_size(px(16.))
                    .font_weight(FontWeight::BOLD)
                    .whitespace_nowrap()
                    .child(if estreito { "Crazyflies" } else { "Crazyflies · Lighthouse" }),
            )
            .child(chip(modo, c_modo, self.modo == Modo::Real, tema))
            .child(
                div()
                    .flex()
                    .flex_none()
                    .items_center()
                    .gap_2()
                    .text_size(px(13.))
                    .text_color(cor(tema.texto2, 1.0))
                    .child(ponto(cor(c_ponte, 1.0), 8.))
                    .when(!estreito, |d| d.child(t_ponte)),
            )
            .child(div().flex_1())
            .child(alternador("sem-conf", "Sem conferência", self.sem_conferencia, Acao::SemConferencia, cx))
            .child(alternador("sem-bat", "Sem bateria", self.sem_bateria, Acao::SemBateria, cx))
            .child(
                self.bt("baterias", if estreito { "" } else { "Ler baterias" }, "gauge", Estilo::Normal, ponte_ok && self.pronto, Acao::Enviar(Comando::Baterias), cx)
                    .when(estreito, |b| b.px_2())
                    .tooltip_texto("Ler as baterias de todos os drones"),
            )
            .child(
                self.bt("tema", "", if self.claro { "moon" } else { "sun" }, Estilo::Normal, true, Acao::Tema, cx)
                    .px_2()
                    .tooltip_texto(if self.claro { "Tema escuro" } else { "Tema claro (projetor)" }),
            )
            .child(divisoria_v(tema))
            .child(
                self.bt("pousar-todos", "Pousar todos", "arrow-down", Estilo::Aviso, ponte_ok && conectado, Acao::Enviar(Comando::PousarTodos), cx)
                    .child(
                        div()
                            .ml_1()
                            .px_1()
                            .rounded_sm()
                            .border_1()
                            .border_color(cor(tema.aviso, 0.5))
                            .text_size(px(11.))
                            .font_weight(FontWeight::NORMAL)
                            .child("Espaço"),
                    ),
            )
            .child(
                self.bt("cortar-todos", "CORTAR TODOS", "power", Estilo::PerigoCheio, ponte_ok && conectado, Acao::Enviar(Comando::CortarTodos), cx)
                    .px_4()
                    .font_weight(FontWeight::BOLD),
            )
    }

    /// Faixas sob a barra: ponte parada, encerrando, checagens relaxadas.
    fn faixas(&self, cx: &mut Context<Self>) -> Vec<AnyElement> {
        let tema = self.tema();
        let faixa = |c: u32| {
            div()
                .flex()
                .flex_none()
                .items_center()
                .gap_3()
                .min_h(px(40.))
                .px_4()
                .py_1()
                .border_b_1()
                .border_color(cor(c, 0.6))
                .bg(cor(c, tema.tinta() + 0.04))
                .text_size(px(14.))
                .text_color(cor(tema.texto, 1.0))
        };
        let mut v = vec![];
        if let Some(m) = &self.caiu {
            v.push(
                faixa(tema.perigo)
                    .child(icone("triangle-alert", cor(tema.perigo, 1.0), 18.))
                    .child(div().font_weight(FontWeight::BOLD).text_color(cor(tema.perigo, 1.0)).child("Ponte parada"))
                    .child(div().flex_1().min_w_0().child(format!("{m}. O painel não comanda os drones até reiniciar.")))
                    .child(self.bt("reiniciar", "Reiniciar ponte", "rotate-ccw", Estilo::Normal, true, Acao::ReiniciarPonte, cx))
                    .into_any_element(),
            );
        }
        if let Some(t0) = self.fechando {
            v.push(
                faixa(tema.info)
                    .child(div().font_weight(FontWeight::BOLD).child("Encerrando"))
                    .child(format!(
                        "a ponte pousa quem estiver voando e fecha ({:.0} s de {ESPERA_SAIR_S:.0} s)",
                        t0.elapsed().as_secs_f64()
                    ))
                    .into_any_element(),
            );
        }
        if self.sem_conferencia || self.sem_bateria {
            let mut o = vec![];
            if self.sem_conferencia {
                o.push("sem conferência com trena");
            }
            if self.sem_bateria {
                o.push("sem bateria mínima");
            }
            v.push(
                faixa(tema.aviso)
                    .child(icone("triangle-alert", cor(tema.aviso, 1.0), 18.))
                    .child(div().font_weight(FontWeight::BOLD).text_color(cor(tema.aviso, 1.0)).child("Checagens relaxadas"))
                    .child(format!("{}: valem para Pré-voo e Decolar de todos os drones", o.join(" · ")))
                    .into_any_element(),
            );
        }
        v
    }

    // ------------------------------------------------------------------------ mapa
    fn mapa(&self, cx: &mut Context<Self>) -> impl IntoElement {
        let tema = self.tema();
        let drones: Vec<DroneCena> = self
            .drones
            .iter()
            .enumerate()
            .filter_map(|(i, d)| {
                let pos = d.est.pos.filter(|_| d.est.conectado)?;
                Some(DroneCena {
                    nome: d.info.nome.clone(),
                    cor: tema.drone(i),
                    pos,
                    att: d.est.att.unwrap_or_default(),
                    rastro: if self.rastro { d.rastro.iter().map(|(_, p)| *p).collect() } else { vec![] },
                    alvo: d.est.alvo,
                    estacoes_vistas: d.est.estacoes.unwrap_or(0),
                    selecionado: self.sel == Some(i),
                    voando: d.est.voando,
                })
            })
            .collect();
        let opcoes = OpcoesCena { escala_drone: self.escala, raios: self.raios, rastro: self.rastro };
        let formacao = (!self.caminho.is_empty() || self.formacao.is_some()).then(|| FormacaoCena {
            caminho: self.caminho.clone(),
            referencia: self.formacao.as_ref().and_then(|f| f.referencia),
            vertices: self.formacao.as_ref().map_or(vec![], |f| {
                f.drones.iter().filter_map(|n| self.indice(n).and_then(|i| self.drones[i].est.pos)).collect()
            }),
        });
        let caixa = |tema: Tema| {
            div()
                .flex()
                .items_center()
                .gap_2()
                .p_1()
                .rounded_md()
                .bg(cor(tema.painel, 0.92))
                .border_1()
                .border_color(cor(tema.borda, 1.0))
                .occlude()
        };
        let mut vistas = trilho(tema);
        for (v, n) in [(Vista::Iso, "Iso"), (Vista::Topo, "Topo"), (Vista::Frente, "Frente"), (Vista::Lado, "Lado")] {
            vistas = vistas.child(self.seg(SharedString::from(format!("vista-{n}")), n, self.vista == v, Acao::Vista(v), cx));
        }
        let mut escalas = trilho(tema);
        for e in [1.0, 4.0, 8.0] {
            escalas = escalas.child(self.seg(("escala", e as usize), format!("{e:.0}×"), self.escala == e, Acao::Escala(e), cx));
        }
        let camadas = trilho(tema)
            .child(self.seg("rastro", "Rastro", self.rastro, Acao::Rastro, cx))
            .child(self.seg("raios", "Visadas", self.raios, Acao::Raios, cx));
        let barra = caixa(tema)
            .absolute()
            .flex_wrap()
            .max_w(relative(0.96))
            .top_2()
            .left_2()
            .child(vistas)
            .child(div().pl_1().text_size(px(12.)).text_color(cor(tema.texto2, 1.0)).child("drone"))
            .child(escalas)
            .child(camadas);
        let mut legenda = caixa(tema).absolute().bottom_2().right_2().gap_1();
        for (i, d) in self.drones.iter().enumerate() {
            let sel = self.sel == Some(i);
            let ativo = d.est.conectado;
            legenda = legenda.child(
                div()
                    .id(("legenda", i))
                    .flex()
                    .items_center()
                    .gap_1()
                    .h(px(24.))
                    .px_2()
                    .rounded_sm()
                    .text_size(px(13.))
                    .font_weight(FontWeight::SEMIBOLD)
                    .text_color(cor(tema.texto, if ativo { 1.0 } else { 0.5 }))
                    .when(sel, |d| d.bg(cor(tema.drone(i), tema.tinta())))
                    .cursor_pointer()
                    .hover(|s| s.bg(cor(tema.painel2, 1.0)))
                    .child(ponto(cor(tema.drone(i), if ativo { 1.0 } else { 0.4 }), 10.))
                    .child(d.info.nome.clone())
                    .on_click(cx.listener(move |this, _, _, cx| this.acao(Acao::Selecionar(i), cx))),
            );
        }
        let dica = div()
            .absolute()
            .bottom_2()
            .left_2()
            .px_2()
            .py_1()
            .rounded_sm()
            .bg(cor(tema.painel, 0.8))
            .text_size(px(12.))
            .text_color(cor(tema.texto2, 1.0))
            .child("arrastar gira · direito ou shift desloca · roda aproxima");
        div()
            .id("mapa")
            .relative()
            .flex_1()
            .min_h_0()
            .rounded_md()
            .border_1()
            .border_color(cor(tema.borda, 1.0))
            .bg(cor(tema.pagina, 1.0))
            .overflow_hidden()
            .cursor(if self.arrasto.is_some() { gpui::CursorStyle::ClosedHand } else { gpui::CursorStyle::Arrow })
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(|this, ev: &MouseDownEvent, _, _| this.arrasto = Some((ev.modifiers.shift, ev.position))),
            )
            .on_mouse_down(MouseButton::Right, cx.listener(|this, ev: &MouseDownEvent, _, _| this.arrasto = Some((true, ev.position))))
            .on_scroll_wheel(cx.listener(|this, ev: &ScrollWheelEvent, _, cx| {
                let dy = ev.delta.pixel_delta(px(18.)).y / px(1.);
                this.camera.zoom((dy * 0.01).exp());
                cx.notify();
            }))
            .child(cena3d::mapa(self.modelo_mapa.clone(), self.camera, self.estacoes.clone(), drones, opcoes, formacao, tema))
            .child(barra)
            .when(!self.drones.is_empty(), |d| d.child(legenda))
            .child(dica)
    }

    /// Arrasto do mapa: ouvido na janela toda, para seguir o mouse fora do mapa e sobre as sobreposições.
    fn arrastar(&mut self, ev: &MouseMoveEvent, cx: &mut Context<Self>) {
        let Some((deslocar, p0)) = self.arrasto else { return };
        if ev.pressed_button.is_none() {
            self.arrasto = None;
            return;
        }
        let (dx, dy) = ((ev.position.x - p0.x) / px(1.), (ev.position.y - p0.y) / px(1.));
        if deslocar || ev.modifiers.shift || ev.pressed_button == Some(MouseButton::Right) {
            self.camera.deslocar(dx, dy);
        } else {
            self.camera.orbitar(dx, dy);
            self.vista = Vista::Livre;
        }
        self.arrasto = Some((deslocar, ev.position));
        cx.notify();
    }

    // ------------------------------------------------------------------------ registro
    /// Formação: trajetória do centroide, LQI ou LQR, o botão de voar e, em voo, a fase, o tempo e o erro composto
    /// de cada drone; depois, o resultado.
    fn faixa_formacao(&self, cx: &mut Context<Self>) -> impl IntoElement {
        let tema = self.tema();
        let texto2 = cor(tema.texto2, 1.0);
        let conectados: Vec<&Drone> = self.drones.iter().filter(|d| d.est.conectado).collect();
        let voando = self.formacao.is_some();
        let livres = conectados.iter().all(|d| d.est.tarefa.is_none() && !d.est.voando);
        let pode = self.caiu.is_none() && !voando && livres && (2..=3).contains(&conectados.len());
        let nome_traj = |t: &str| match t {
            "circulo" => "Círculo".to_string(),
            "oito" => "Oito".to_string(),
            "hover" => "Hover".to_string(),
            "waypoints" => "Waypoints".to_string(),
            o => o.to_string(),
        };
        let mut trajs = trilho(tema);
        for (i, t) in self.trajetorias.iter().enumerate() {
            let a = Acao::Trajetoria(i);
            trajs = trajs.child(
                segmento(("traj", i), nome_traj(t), self.trajetoria == i, !voando, tema)
                    .when(!voando, |s| s.on_click(cx.listener(move |this, _, _, cx| this.acao(a.clone(), cx)))),
            );
        }
        let lei = trilho(tema)
            .child(segmento("lqi", "LQI", self.integral, !voando, tema).when(!voando && !self.integral, |s| {
                s.on_click(cx.listener(|this, _, _, cx| this.acao(Acao::Integral, cx)))
            }))
            .child(segmento("lqr", "LQR", !self.integral, !voando, tema).when(!voando && self.integral, |s| {
                s.on_click(cx.listener(|this, _, _, cx| this.acao(Acao::Integral, cx)))
            }));
        let rotulo_bt = format!("Voar formação ({})", conectados.len().max(2));
        let mut linha = div()
            .flex()
            .items_center()
            .gap_3()
            .child(rotulo("Formação", tema))
            .child(trajs)
            .child(lei)
            .child(self.bt("voar-formacao", &rotulo_bt, "arrow-up", Estilo::Primario, pode, Acao::VoarFormacao, cx));
        // estado à direita: em voo, fase, tempo e erros; senão, o último resultado ou por que não dá para voar
        if let Some(f) = &self.formacao {
            let fase = format!(
                "{} · {} {}",
                f.fase.clone().unwrap_or_default(),
                f.trajetoria.as_deref().map_or(String::new(), nome_traj),
                if f.integral { "LQI" } else { "LQR" }
            );
            let tempo = match (f.t, f.duracao) {
                (Some(t), Some(d)) if f.fase.as_deref() == Some("trajetória") => format!("{t:4.1} / {d:.0} s"),
                _ => String::new(),
            };
            let mut erros = div().flex().gap_2();
            for (n, e) in f.drones.iter().zip(f.erros.clone().unwrap_or_default()) {
                let i = self.indice(n).unwrap_or(0);
                erros = erros.child(
                    div()
                        .flex()
                        .gap_1()
                        .items_center()
                        .child(div().size(px(8.)).rounded_full().bg(cor(tema.drone(i), 1.0)))
                        .child(numero(e.map_or("—".into(), |e| format!("{:4.1}", e * 100.0)), 34., 12., cor(tema.texto, 1.0))),
                );
            }
            let progresso = match (f.t, f.duracao) {
                (Some(t), Some(d)) if d > 0.0 => (t / d).clamp(0.0, 1.0) as f32,
                _ => 0.0,
            };
            // um bloco só: numa coluna estreita ele desce inteiro para a segunda linha
            let estado = div()
                .flex()
                .items_center()
                .gap_3()
                .child(div().text_size(px(13.)).font_weight(FontWeight::SEMIBOLD).text_color(cor(tema.info, 1.0)).child(fase))
                .child(
                    div()
                        .w(px(90.))
                        .h(px(6.))
                        .rounded_full()
                        .bg(cor(tema.grade, 1.0))
                        .child(div().h_full().rounded_full().w(relative(progresso)).bg(cor(tema.info, 1.0))),
                )
                .child(numero(tempo, 76., 12., texto2))
                .child(div().text_size(px(11.)).text_color(texto2).child("erro cm"))
                .child(erros);
            linha = linha.child(estado);
        } else if let Some(r) = &self.resultado {
            let rms: Vec<String> = r.rms.iter().map(|v| v.map_or("—".into(), |v| format!("{v:.1}"))).collect();
            linha = linha.child(
                div()
                    .text_size(px(12.))
                    .font_family(MONO)
                    .text_color(cor(tema.texto, 1.0))
                    .child(format!(
                        "RMS {} cm · geometria {:.1} cm · dist. mín. {:.0} cm",
                        rms.join("/"),
                        r.formacao_rms.unwrap_or(f64::NAN),
                        r.distancia_min.unwrap_or(f64::NAN)
                    )),
            );
        } else if !pode && self.formacao.is_none() {
            let motivo = if self.trajetorias.is_empty() {
                "sem trajetórias da ponte"
            } else if !(2..=3).contains(&conectados.len()) {
                "conecte 2 ou 3 drones"
            } else {
                "drones ocupados ou voando"
            };
            linha = linha.child(div().text_size(px(12.)).text_color(texto2).child(motivo));
        }
        div()
            .flex_none()
            .min_h(px(48.))
            .px_3()
            .py_1p5()
            .flex()
            .items_center()
            .rounded_md()
            .border_1()
            .border_color(cor(if voando { tema.info } else { tema.borda }, 1.0))
            .bg(cor(tema.painel, 1.0))
            .child(linha.w_full().flex_wrap().gap_y_2())
    }

    fn registro(&self, cx: &mut Context<Self>) -> impl IntoElement {
        let tema = self.tema();
        let mut filtros = trilho(tema).child(self.seg("filtro-todos", "Todos", self.filtro.is_none(), Acao::Filtro(None), cx));
        for (i, d) in self.drones.iter().enumerate() {
            filtros = filtros.child(
                segmento(("filtro", i), d.info.nome.clone(), self.filtro == Some(i), true, tema)
                    .child(ponto(cor(tema.drone(i), 1.0), 8.))
                    .flex_row_reverse()
                    .on_click(cx.listener(move |this, _, _, cx| this.acao(Acao::Filtro(Some(i)), cx))),
            );
        }
        let linhas = self.log.iter().filter(|l| self.filtro.is_none() || l.drone == self.filtro).map(|l| {
            let (s, m) = (l.t as u64 % 60, l.t as u64 / 60);
            let (c_texto, nivel) = match l.nivel {
                Nivel::Info => (if l.texto.starts_with('›') { tema.texto2 } else { tema.texto }, ""),
                Nivel::Aviso => (tema.aviso, "AVISO"),
                Nivel::Erro => (tema.perigo, "ERRO"),
            };
            let (tag, c_tag) = match l.drone {
                Some(i) => (self.drones.get(i).map_or("?".into(), |d| d.info.nome.clone()), tema.drone(i)),
                None => ("—".to_string(), tema.texto2),
            };
            div()
                .flex()
                .items_start()
                .gap_2()
                .py(px(1.))
                .text_size(px(13.))
                .line_height(px(18.))
                .child(div().w(px(40.)).flex_none().font_family(MONO).text_size(px(12.)).text_color(cor(tema.texto2, 1.0)).child(format!("{m:02}:{s:02}")))
                .child(div().w(px(28.)).flex_none().font_weight(FontWeight::BOLD).text_color(cor(c_tag, 1.0)).child(tag))
                .child(
                    div()
                        .w(px(40.))
                        .flex_none()
                        .text_size(px(11.))
                        .font_weight(FontWeight::BOLD)
                        .text_color(cor(c_texto, 1.0))
                        .child(nivel),
                )
                .child(
                    div()
                        .flex_1()
                        .min_w_0()
                        .text_color(cor(c_texto, 1.0))
                        .when(l.nivel == Nivel::Erro, |d| d.font_weight(FontWeight::SEMIBOLD))
                        .child(l.texto.clone()),
                )
        });
        div()
            .flex()
            .flex_col()
            .flex_none()
            .h(px(200.))
            .rounded_md()
            .border_1()
            .border_color(cor(tema.borda, 1.0))
            .bg(cor(tema.painel, 1.0))
            .child(
                div()
                    .flex()
                    .flex_none()
                    .items_center()
                    .gap_3()
                    .h(px(40.))
                    .px_3()
                    .border_b_1()
                    .border_color(cor(tema.borda, 1.0))
                    .child(rotulo("Registro", tema))
                    .child(filtros)
                    .when(!self.seguir_log, |d| {
                        d.child(div().flex_1()).child(
                            div()
                                .id("seguir-log")
                                .px_2()
                                .py_0p5()
                                .rounded_md()
                                .cursor_pointer()
                                .bg(cor(tema.info, 0.18))
                                .text_color(cor(tema.info, 1.0))
                                .text_size(px(12.))
                                .child("↓ ir para o fim")
                                .on_click(cx.listener(|this, _, _, cx| {
                                    this.seguir_log = true;
                                    this.rolagem.scroll_to_bottom();
                                    cx.notify();
                                })),
                        )
                    }),
            )
            .child(
                div()
                    .id("linhas")
                    .flex_1()
                    .min_h_0()
                    .overflow_y_scroll()
                    .track_scroll(&self.rolagem)
                    .on_scroll_wheel(cx.listener(|this, ev: &ScrollWheelEvent, _, cx| {
                        // decide pelo gesto, não pelo deslocamento: com linhas chegando a 20 Hz o fim "anda"
                        let dy = ev.delta.pixel_delta(px(18.)).y / px(1.);
                        if dy > 0.0 {
                            this.seguir_log = false;
                        } else if this.log_no_fim() {
                            this.seguir_log = true;
                        }
                        cx.notify();
                    }))
                    .px_3()
                    .py_1()
                    .flex()
                    .flex_col()
                    .children(linhas),
            )
    }

    // ------------------------------------------------------------------------ drones
    fn coluna_drones(&self, cx: &mut Context<Self>) -> impl IntoElement {
        let tema = self.tema();
        let col = div().w(relative(0.4)).min_w(px(560.)).flex_none().flex().flex_col().gap_2();
        if self.drones.is_empty() {
            let msg = if self.caiu.is_some() { "Sem ponte: nenhum drone." } else { "Aguardando a ponte…" };
            return col.child(
                div()
                    .flex_1()
                    .flex()
                    .items_center()
                    .justify_center()
                    .rounded_md()
                    .border_1()
                    .border_color(cor(tema.borda, 1.0))
                    .bg(cor(tema.painel, 1.0))
                    .text_size(px(15.))
                    .text_color(cor(tema.texto2, 1.0))
                    .child(msg),
            );
        }
        col.children((0..self.drones.len()).map(|i| self.cartao(i, cx)))
    }
}

/// Dica ao passar o mouse, só texto.
trait DicaTexto {
    fn tooltip_texto(self, t: &'static str) -> Self;
}

impl DicaTexto for gpui::Stateful<gpui::Div> {
    fn tooltip_texto(self, t: &'static str) -> Self {
        self.tooltip(move |_, cx| cx.new(|_| Dica(t)).into())
    }
}

struct Dica(&'static str);

impl Render for Dica {
    fn render(&mut self, _: &mut Window, _: &mut Context<Self>) -> impl IntoElement {
        div()
            .px_2()
            .py_1()
            .rounded_sm()
            .bg(cor(0x1c1e20, 1.0))
            .text_color(cor(0xf1f1ee, 1.0))
            .text_size(px(12.))
            .font_family(FONTE)
            .child(self.0)
    }
}

impl Render for Painel {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let tema = self.tema();
        let ent = cx.entity().downgrade();
        // ouvintes da janela toda para o arrasto do mapa (o mouse pode sair do mapa ou passar sobre a barra dele)
        let ouvinte = canvas(
            |_, _, _| {},
            move |_, _, window, _| {
                let e = ent.clone();
                window.on_mouse_event(move |ev: &MouseMoveEvent, fase, _, cx| {
                    if fase == DispatchPhase::Bubble {
                        e.update(cx, |p, cx| p.arrastar(ev, cx)).ok();
                    }
                });
                let e = ent.clone();
                window.on_mouse_event(move |_: &MouseUpEvent, fase, _, cx| {
                    if fase == DispatchPhase::Bubble {
                        e.update(cx, |p, cx| {
                            if p.arrasto.take().is_some() {
                                cx.notify();
                            }
                        })
                        .ok();
                    }
                });
            },
        )
        .absolute()
        .size_0();
        // `--foto-em` negativo: a fração da trajetória da formação (−0.6 = 60 % do caminho) em vez de segundos
        let hora_da_foto = |em: f64| match &self.formacao {
            _ if em >= 0.0 => self.inicio.elapsed().as_secs_f64() > em,
            Some(f) => f.fase.as_deref() == Some("trajetória") && f.t.zip(f.duracao).is_some_and(|(t, d)| t >= -em * d),
            // janela escondida não redesenha: se perdeu o instante, fotografa o resultado
            None => self.resultado.is_some(),
        };
        let mut fechar = false;
        if let Some((arq, em)) = self.foto.clone().filter(|(_, em)| hora_da_foto(*em)) {
            self.foto = None;
            match foto::fotografar(window.bounds(), &arq) {
                Ok(()) => eprintln!("foto: {arq}"),
                Err(e) => eprintln!("foto: {e}"),
            }
            // na formação, a foto sai no meio do caminho mas o voo vai até o fim: o resultado é o que se testa
            if em < 0.0 && self.resultado.is_none() {
                self.fechar_no_fim = Some(None);
            } else {
                fechar = true;
            }
        }
        if let Some(fim) = self.fechar_no_fim {
            if self.resultado.is_some() {
                fechar = true;
            } else if self.formacao.is_none() {
                // a formação acabou: o resultado sai logo depois do último estado; sem ele em 5 s, fecha assim mesmo
                let fim = *self.fechar_no_fim.insert(Some(fim.unwrap_or_else(Instant::now))).as_ref().unwrap();
                fechar = fim.elapsed().as_secs_f64() > 5.0;
                cx.notify();
            }
        }
        // o mesmo caminho de fechar a janela: `sair`, a ponte pousa e fecha o simulador
        if fechar {
            self.fechar_no_fim = None;
            if self.pedir_fechar(cx) {
                cx.quit();
            }
        }
        if !self.foco.is_focused(window) && self.fechando.is_none() {
            window.focus(&self.foco);
        }
        div()
            .id("raiz")
            .track_focus(&self.foco)
            .on_key_down(cx.listener(|this, ev: &KeyDownEvent, window, cx| this.tecla(ev, window, cx)))
            .size_full()
            .relative()
            .bg(cor(tema.pagina, 1.0))
            .font_family(FONTE)
            .text_color(cor(tema.texto, 1.0))
            .flex()
            .flex_col()
            .child(ouvinte)
            .child(self.barra(window.viewport_size().width < px(1320.), cx))
            .children(self.faixas(cx))
            .child(
                div()
                    .flex_1()
                    .min_h_0()
                    .flex()
                    .gap_2()
                    .p_2()
                    .child(div().flex_1().min_w_0().flex().flex_col().gap_2().child(self.mapa(cx)).child(self.faixa_formacao(cx)).child(self.registro(cx)))
                    .child(self.coluna_drones(cx)),
            )
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let tem = |a: &str| args.iter().any(|x| x == a);
    let modo = if tem("--demo") {
        Modo::Demo
    } else if tem("--sim") {
        Modo::Sim
    } else {
        Modo::Real
    };
    let (roteiro, claro) = (tem("--roteiro"), tem("--claro"));
    let valor = |a: &str| args.iter().position(|x| x == a).and_then(|i| args.get(i + 1)).cloned();
    let foto = valor("--foto").map(|f| (f, valor("--foto-em").and_then(|s| s.parse().ok()).unwrap_or(3.0)));
    let relaxado = tem("--relaxado");
    let formacao_roteiro = valor("--formacao");
    let janela = valor("--janela")
        .and_then(|j| j.split_once('x').and_then(|(l, a)| Some((l.parse::<f32>().ok()?, a.parse::<f32>().ok()?))))
        .unwrap_or((1440., 900.));
    Application::new().with_assets(Icones).run(move |cx: &mut App| {
        let b = Bounds::centered(None, size(px(janela.0), px(janela.1)), cx);
        cx.open_window(
            WindowOptions {
                window_bounds: Some(WindowBounds::Windowed(b)),
                window_min_size: Some(size(px(1100.), px(800.))),
                titlebar: Some(TitlebarOptions { title: Some("Crazyflies · Lighthouse".into()), ..Default::default() }),
                focus: true,
                ..Default::default()
            },
            |window, cx| {
                let foto = foto.clone();
                let v = cx.new(|cx| {
                    let mut p = Painel::novo(modo, roteiro, claro, cx);
                    p.espelhar = foto.is_some() || roteiro || formacao_roteiro.is_some();
                    p.foto = foto;
                    p.formacao_roteiro = formacao_roteiro.clone();
                    if roteiro {
                        p.sel = Some(0);
                    }
                    (p.sem_conferencia, p.sem_bateria) = (relaxado, relaxado);
                    p
                });
                window.focus(&v.read(cx).foco);
                let fechar = v.clone();
                window.on_window_should_close(cx, move |_, cx| fechar.update(cx, |p, cx| p.pedir_fechar(cx)));
                v
            },
        )
        .unwrap();
        cx.on_window_closed(|cx| cx.quit()).detach();
        cx.activate(true);
    });
}
