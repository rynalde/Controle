//! Painel dos Crazyflies (GPUI): os 3 drones ao mesmo tempo, comandos individuais, baterias e o mapa 3D da sala com
//! as estações Lighthouse. A ponte Python (estagio/ponte.py) é dona dos drones; ver PROTOCOLO.md.
//! Rodar da raiz: cargo run --release --manifest-path estagio/painel/Cargo.toml [-- --sim | --demo [--roteiro]] [--claro]
//!
//! Sem argumento: drones reais pela ponte. `--sim`: ponte com o CrazySim. `--demo`: drones fictícios em processo
//! (demo.rs), sem Python; `--roteiro` decola o cf1 sozinho. `--claro`: abre no tema claro (projetor).
//! `--foto <png> [--foto-em <s>]` fotografa a janela e fecha; `--janela 1100x800` muda o tamanho inicial; `--relaxado` liga "sem conferência" e "sem bateria"; `--mapa abrir|geometria|simples|conferir` abre a janela do mapa da sala no primeiro drone conectado e começa o procedimento.
//! Espaço = pousar todos. Fechar a janela pede `sair` à ponte e espera até 15 s o pouso antes de matá-la.

mod aba_formacao;
mod cartao;
mod cena3d;
mod demo;
mod editor_rota;
mod estado;
mod foto;
mod interface;
mod janela_mapa;
mod malha;
mod ponte;
mod tema;

use cena3d::{Camera, DroneCena, FormacaoCena, OpcoesCena};
use editor_rota::{EditorRota, Ferramenta};
use estado::*;
use gpui::{
    AnyElement, App, Application, Bounds, Context, DispatchPhase, FocusHandle, FontWeight,
    KeyDownEvent, MouseButton, MouseDownEvent, MouseMoveEvent, MouseUpEvent, Pixels, Point, Render,
    ScrollHandle, ScrollWheelEvent, SharedString, TitlebarOptions, Window, WindowBounds,
    WindowOptions, canvas, div, prelude::*, px, relative, size,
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

const CHECAGENS_REAIS: [(&str, &str); 9] = [
    ("bateria", "Bateria em solo"),
    ("mapa", "Mapa gravado no drone"),
    ("conferencia", "Aceite do mapa"),
    ("helices", "Ciclo de hélices"),
    ("carga", "Bateria sob carga"),
    ("kalman", "Convergência do Kalman"),
    ("estacoes", "Estações Lighthouse"),
    ("pose", "Pose de decolagem"),
    ("supervisor", "Estado do supervisor"),
];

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

#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Aba {
    Operacao,
    Formacao,
}

pub(crate) struct ConfigFormacao {
    pub exigir_tres: bool,
    pub forma: String,
    pub espacamento: f64,
    pub rotacao: f64,
    pub altura: f64,
    pub personalizada: bool,
    pub area: [f64; 2],
    pub centro_area: Option<[f64; 2]>,
    pub escala: f64,
    pub velocidade: f64,
    /// Waypoints da formação: [ΔX, ΔY, ΔZ, ΔRot°] do centroide a partir da decolagem
    pub pontos: Vec<[f64; 4]>,
    pub ponto_sel: usize,
    pub passo_wp: f64,
}

impl Default for ConfigFormacao {
    fn default() -> Self {
        let lim = LimitesFormacao::default();
        Self {
            exigir_tres: false,
            forma: "posicao_inicial".into(),
            espacamento: lim.espacamento,
            rotacao: 0.0,
            altura: lim.altura,
            personalizada: false,
            area: lim.area,
            centro_area: None,
            escala: 1.0,
            velocidade: 1.0,
            pontos: vec![
                [0.25, 0.0, 0.0, 0.0],
                [0.25, 0.25, 0.0, 45.0],
                [0.0, 0.0, 0.0, 0.0],
            ],
            ponto_sel: 0,
            passo_wp: 0.10,
        }
    }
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
    pub angulos_helices: [f32; 4],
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
    MenuChecagens,
    TestesMotorizadosSolo,
    AlternarChecagem(&'static str),
    EditorRota(bool),
    FerramentaRota(Ferramenta),
    EditarPredefinida,
    CentralizarRota,
    DesfazerRota,
    AjustesRota,
    ReiniciarPonte,
    /// índice em `trajetorias`
    Trajetoria(usize),
    Aba(Aba),
    ExigirTresDrones(bool),
    FormaFormacao(String),
    EspacamentoFormacao(f64),
    RotacaoFormacao(f64),
    AlturaFormacao(f64),
    AreaFormacao(usize, f64),
    DefinirAreaFormacao([f64; 2]),
    DeslocarCentroArea(usize, f64),
    DefinirCentroArea(Option<[f64; 2]>),
    EscalaTrajetoria(f64),
    VelocidadeFormacao(f64),
    EditarCaminho,
    MostrarPrevia,
    EnquadrarPrevia,
    AlternarAnimacaoPrevia,
    DefinirProgressoPrevia(f64),
    PassoWaypoint(f64),
    PadraoWaypoints(&'static str),
    MoverPonto(usize, f64),
    SelecionarPonto(usize),
    InserirPonto,
    RemoverPonto,
    VoarFormacao,
    /// janela do mapa da sala: abrir/fechar, drone escolhido, eixo X numa folha A4
    JanelaMapa(bool),
    MapaDrone(usize),
    EixoA4(bool),
    /// geometria (true = simples), conferência com trena, cópia do mapa da sala, no drone escolhido
    Geometria(bool),
    Conferir,
    CopiarMapa,
    /// resposta ao passo do drone escolhido; a numérica usa o que foi digitado
    Responder(String),
    ResponderNumero,
    CancelarMapa,
}

pub(crate) struct Painel {
    modo: Modo,
    aba: Aba,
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
    menu_checagens: bool,
    testes_motorizados_solo: bool,
    pular_checagens: Vec<&'static str>,
    editor_rota: EditorRota,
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
    /// formação: trajetórias, configuração completa (geometria, área, waypoints) e prévia animada
    pub(crate) trajetorias: Vec<String>,
    pub(crate) trajetoria: usize,
    pub(crate) limites_formacao: LimitesFormacao,
    pub(crate) cfg_formacao: ConfigFormacao,
    pub(crate) mostrar_previa: bool,
    pub(crate) previa: Option<PreviaFormacao>,
    previa_id: u64,
    previa_partida: Vec<(usize, Option<V3>)>,
    pub(crate) tocando_previa: bool,
    pub(crate) animacao_previa: f64,
    ult_animacao: Instant,
    ult_helices: Instant,
    /// a formação em voo (do `estado`), o caminho de referência do centroide e o resultado do último voo
    pub(crate) formacao: Option<FormacaoEstado>,
    caminho: Vec<V3>,
    pub(crate) resultado: Option<ResultadoFormacao>,
    /// `--formacao <trajetória>`: voa a formação assim que os drones ficam livres (teste contra o CrazySim)
    formacao_roteiro: Option<String>,
    /// o mapa da sala e a conferência com trena (evento `mapa`)
    mapa_sala: Option<MapaSala>,
    /// janela do mapa da sala aberta, o drone dela, eixo X numa folha A4 (0,297 m) e o número digitado no passo
    janela_mapa: bool,
    mapa_drone: usize,
    mapa_a4: bool,
    digitado: String,
    /// id do último passo visto de cada drone: um passo novo abre a janela
    passos_vistos: Vec<u64>,
    /// `--mapa abrir|geometria|simples|conferir`: abre a janela do mapa no primeiro drone conectado e, se pedido,
    /// começa o procedimento (teste e fotos da janela)
    mapa_roteiro: Option<String>,
    /// a ponte pediu reinício automático depois do crash do rádio pós-pouso
    reiniciar_auto: Option<Instant>,
    /// fila e backoff da reconexão após reinício automático
    reconexao_auto: ReconexaoPosReinicio,
    /// cooldown e limite de reinícios automáticos na janela deslizante
    controle_reinicio: ControleReinicioAuto,
    /// presença de Crazyradio reportada pela ponte (`None` em `--sim`/`--demo` ou pontes antigas)
    radio_presente: Option<bool>,
    /// seriais dos dongles Crazyradio detectados pela ponte
    radios: Vec<String>,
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
            aba: Aba::Operacao,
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
            menu_checagens: false,
            testes_motorizados_solo: false,
            pular_checagens: vec![],
            editor_rota: EditorRota::default(),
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
            limites_formacao: LimitesFormacao::default(),
            cfg_formacao: ConfigFormacao::default(),
            mostrar_previa: true,
            previa: None,
            previa_id: 0,
            previa_partida: vec![],
            tocando_previa: false,
            animacao_previa: 0.0,
            ult_animacao: Instant::now(),
            ult_helices: Instant::now(),
            formacao: None,
            caminho: vec![],
            resultado: None,
            formacao_roteiro: None,
            mapa_sala: None,
            janela_mapa: false,
            mapa_drone: 0,
            mapa_a4: false,
            digitado: String::new(),
            passos_vistos: Vec::new(),
            mapa_roteiro: None,
            reiniciar_auto: None,
            reconexao_auto: ReconexaoPosReinicio::default(),
            controle_reinicio: ControleReinicioAuto::default(),
            radio_presente: None,
            radios: Vec::new(),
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
            Err(e) => p.registrar(
                None,
                Nivel::Erro,
                format!("modelo do Crazyflie não carregado ({MODELO}): {e}"),
            ),
        }
        p.ligar_fonte();
        // esvazia a fonte ~30 vezes por segundo; redesenha quando chega algo (estado a 20 Hz)
        cx.spawn(async move |this, cx| {
            loop {
                cx.background_executor()
                    .timer(Duration::from_millis(33))
                    .await;
                if this.update(cx, |p, cx| p.tique(cx)).is_err() {
                    break;
                }
            }
        })
        .detach();
        p
    }

    pub(crate) fn tema(&self) -> Tema {
        if self.claro {
            Tema::claro()
        } else {
            Tema::escuro()
        }
    }

    fn ligar_fonte(&mut self) {
        self.fonte = None; // a antiga (já morta) sai antes
        self.caiu = None;
        self.reiniciar_auto = None;
        self.reconexao_auto.limpar();
        self.radio_presente = None;
        self.radios.clear();
        self.pronto = false;
        self.formacao = None;
        self.resultado = None;
        self.caminho.clear();
        self.previa = None;
        self.previa_partida.clear();
        match abrir_fonte(self.modo, self.roteiro) {
            Ok(f) => {
                self.fonte = Some(f);
                if self.modo != Modo::Demo {
                    let sim = if self.modo == Modo::Sim { " --sim" } else { "" };
                    self.registrar(
                        None,
                        Nivel::Info,
                        format!("abrindo a ponte: uv run python -m estagio ponte{sim}"),
                    );
                }
            }
            Err(e) => {
                self.registrar(None, Nivel::Erro, e.clone());
                self.caiu = Some(e);
            }
        }
    }

    fn disparar_reconexao_pendente(&mut self, agora: Instant) {
        if !self.pronto || self.caiu.is_some() || self.fechando.is_some() {
            return;
        }
        match self.reconexao_auto.proximo_lote(agora, self.radio_presente) {
            Ok(lote) if !lote.is_empty() => {
                self.registrar(
                    None,
                    Nivel::Info,
                    format!("reconectando após o reinício: {}", lote.join(", ")),
                );
                for nome in lote {
                    if let Some(i) = self.indice(&nome) {
                        self.eco(Some(i), "conectar");
                        self.enviar(Comando::Conectar { drone: nome });
                    }
                }
            }
            Ok(_) => {}
            Err(Some(aviso)) => {
                self.registrar(None, Nivel::Aviso, aviso);
            }
            Err(None) => {}
        }
    }

    // ------------------------------------------------------------------------ entrada
    fn tique(&mut self, cx: &mut Context<Self>) {
        let chegou = self.drenar();
        let agora = Instant::now();
        self.controle_reinicio.expirar(agora);
        if self.fechando.is_none()
            && let Some(t0) = self.reiniciar_auto
        {
            let acabou = self.fonte.as_mut().is_none_or(|f| f.encerrada().is_some());
            if acabou || t0.elapsed().as_secs_f64() > 5.0 {
                if !acabou && let Some(f) = self.fonte.as_mut() {
                    f.matar();
                }
                let drones = std::mem::take(&mut self.reconexao_auto.drones);
                self.registrar(
                    None,
                    Nivel::Info,
                    "reabrindo a ponte após o reinício automático",
                );
                self.ligar_fonte();
                self.reconexao_auto.agendar(drones);
            }
        }
        self.disparar_reconexao_pendente(agora);
        self.encenar(cx);
        let agora = Instant::now();
        let dt = agora
            .duration_since(self.ult_helices)
            .as_secs_f32()
            .min(0.1);
        self.ult_helices = agora;
        let mut animou = false;
        let telemetria_atual = self.idade_estado() <= VELHO_S;
        for drone in &mut self.drones {
            let est = &drone.est;
            if !est.conectado || !telemetria_atual {
                continue;
            }
            let empuxo = est
                .empuxo
                .unwrap_or(if est.voando { 40_000.0 } else { 0.0 });
            let pwm = est
                .motores
                .unwrap_or_default()
                .map(|motor| motor.unwrap_or(empuxo));
            let moveu = cena3d::girar_helices(&mut drone.angulos_helices, pwm, dt);
            animou |= moveu && (self.aba == Aba::Operacao || !self.editor_rota.aberto);
        }
        if self.tocando_previa && self.formacao.is_none() {
            let dt = self.ult_animacao.elapsed().as_secs_f64().min(0.2);
            self.ult_animacao = Instant::now();
            let dur = self
                .previa
                .as_ref()
                .and_then(|p| p.duracao)
                .unwrap_or(10.0)
                .max(2.0);
            self.animacao_previa = (self.animacao_previa + dt / dur) % 1.0;
            animou = true;
        }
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
        if chegou || animou || self.ult_quadro.elapsed() > Duration::from_millis(200) {
            self.ult_quadro = Instant::now();
            cx.notify();
        }
    }

    fn encenar(&mut self, cx: &mut Context<Self>) {
        let livres = self.pronto
            && !self.drones.is_empty()
            && self
                .drones
                .iter()
                .all(|d| d.est.conectado && d.est.tarefa.is_none());
        if livres && let Some(t) = self.formacao_roteiro.take() {
            match self.trajetorias.iter().position(|x| *x == t) {
                Some(i) => {
                    self.acao(Acao::Trajetoria(i), cx);
                    self.acao(Acao::VoarFormacao, cx);
                }
                None => self.registrar(
                    None,
                    Nivel::Erro,
                    format!("--formacao: trajetória desconhecida {t}"),
                ),
            }
        }
        if let Some(i) = self
            .drones
            .iter()
            .position(|d| d.est.conectado && d.est.tarefa.is_none())
            && self.pronto
            && self.mapa_sala.is_some()
            && let Some(m) = self.mapa_roteiro.take()
        {
            self.mapa_drone = i;
            self.acao(Acao::JanelaMapa(true), cx);
            match m.as_str() {
                "geometria" => self.acao(Acao::Geometria(false), cx),
                "simples" => self.acao(Acao::Geometria(true), cx),
                "conferir" => self.acao(Acao::Conferir, cx),
                _ => {}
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
        while self
            .cenas
            .1
            .front()
            .is_some_and(|(t, _)| t0.elapsed().as_secs_f64() >= *t)
        {
            let (_, a) = self.cenas.1.pop_front().unwrap();
            self.acao(a, cx);
        }
    }

    fn drenar(&mut self) -> bool {
        let Some(f) = self.fonte.as_mut() else {
            return false;
        };
        let entradas = f.receber();
        let fim = if self.caiu.is_none() && self.fechando.is_none() {
            f.encerrada()
        } else {
            None
        };
        let chegou = !entradas.is_empty() || fim.is_some();
        let n0 = self.log.len();
        for e in entradas {
            self.aplicar(e);
        }
        if let Some(m) = fim {
            if self.reiniciar_auto.is_some() {
                // encerramento pedido pela própria ponte para reiniciar; o tique reabre a fonte
            } else {
                self.registrar(
                    None,
                    Nivel::Erro,
                    format!("{m}: os drones estão sem comando do painel"),
                );
                self.caiu = Some(m);
                for d in &mut self.drones {
                    d.est = DroneEstado {
                        nome: d.info.nome.clone(),
                        ..Default::default()
                    };
                }
            }
        }
        if self.seguir_log && self.log.len() != n0 {
            self.rolagem.scroll_to_bottom();
        }
        chegou
    }

    fn log_no_fim(&self) -> bool {
        let (o, m) = (
            self.rolagem.offset().y / px(1.),
            self.rolagem.max_offset().height / px(1.),
        );
        o + m < 8.0
    }

    fn indice(&self, nome: &str) -> Option<usize> {
        self.drones.iter().position(|d| d.info.nome == nome)
    }

    fn aplicar(&mut self, e: Entrada) {
        match e {
            Entrada::Texto { nivel, texto } => self.registrar(None, nivel, texto),
            Entrada::Ev(Evento::Pronto {
                modo,
                drones,
                limites,
                limites_formacao,
                trajetorias,
                radio_presente,
                radios,
            }) => {
                self.limites = limites;
                self.cfg_formacao.area = limites_formacao.area;
                self.cfg_formacao.altura = limites_formacao.altura;
                self.cfg_formacao.espacamento = limites_formacao.espacamento;
                self.limites_formacao = limites_formacao;
                // "circulo" de partida, como o `formacao` da linha de comando
                self.trajetoria = trajetorias.iter().position(|t| t == "circulo").unwrap_or(0);
                self.trajetorias = trajetorias;
                self.radio_presente = radio_presente;
                self.radios = radios;
                let velhos = std::mem::take(&mut self.drones);
                self.drones = drones
                    .into_iter()
                    .map(|info| {
                        let antigo = velhos.iter().find(|d| d.info.nome == info.nome);
                        Drone {
                            est: DroneEstado {
                                nome: info.nome.clone(),
                                ..Default::default()
                            },
                            rastro: VecDeque::new(),
                            vbat: antigo.and_then(|d| d.vbat),
                            altura: limites.altura,
                            angulos_helices: [0.0; 4],
                            info,
                        }
                    })
                    .collect();
                self.pronto = true;
                let nomes_validos: Vec<String> =
                    self.drones.iter().map(|d| d.info.nome.clone()).collect();
                self.registrar(
                    None,
                    Nivel::Info,
                    format!("ponte pronta ({modo}): {}", nomes_validos.join(", ")),
                );
                let agora = Instant::now();
                if let Some(aviso) = self.reconexao_auto.ao_pronto(
                    agora,
                    &nomes_validos,
                    self.radio_presente,
                    &self.radios,
                ) {
                    self.registrar(None, Nivel::Aviso, aviso);
                } else {
                    self.disparar_reconexao_pendente(agora);
                }
                self.atualizar_previa(true);
            }
            Entrada::Ev(Evento::Estacoes { estacoes }) => self.estacoes = estacoes,
            Entrada::Ev(Evento::Estado {
                t,
                drones,
                formacao,
                radio_presente,
                radios,
            }) => {
                let acabou = self.formacao.is_some() && formacao.is_none();
                self.formacao = formacao;
                let agora = Instant::now();
                self.t_estado = Some(agora);
                if radio_presente.is_some() {
                    self.radio_presente = radio_presente;
                }
                if !radios.is_empty() || radio_presente == Some(false) {
                    self.radios = radios;
                }
                if let Some(msg) = self.reconexao_auto.atualizar_radio(
                    agora,
                    self.radio_presente,
                    &self.radios,
                ) {
                    let nivel = if self.reconexao_auto.radio_ausente {
                        Nivel::Aviso
                    } else {
                        Nivel::Info
                    };
                    self.registrar(None, nivel, msg);
                }
                for e in drones {
                    let Some(i) = self.indice(&e.nome) else {
                        continue;
                    };
                    if e.conectado {
                        self.reconexao_auto.marcar_conectado(&e.nome);
                    }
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
                    // um passo novo da geometria/conferência (mesmo vindo de outro drone) abre a janela nele
                    if self.passos_vistos.len() < self.drones.len() {
                        self.passos_vistos.resize(self.drones.len(), 0);
                    }
                    if let Some(p) = e.pergunta.as_ref().filter(|p| p.id > self.passos_vistos[i]) {
                        self.passos_vistos[i] = p.id;
                        if !self.janela_mapa || self.mapa_drone != i {
                            self.janela_mapa = true;
                            self.mapa_drone = i;
                        }
                        self.digitado.clear();
                    }
                    let d = &mut self.drones[i];
                    d.est = e;
                }
                self.atualizar_previa(acabou);
            }
            Entrada::Ev(Evento::Mapa(m)) => self.mapa_sala = Some(m),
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
            Entrada::Ev(Evento::Reiniciar {
                motivo,
                arquivo,
                drones,
            }) => {
                let agora = Instant::now();
                match self.controle_reinicio.tentar_registrar(agora) {
                    Ok(n) => {
                        let max = self.controle_reinicio.max_reinicios;
                        let min = (self.controle_reinicio.janela.as_secs() / 60).max(1);
                        self.registrar(
                            None,
                            Nivel::Aviso,
                            format!(
                                "reinício automático {n}/{max} (janela de {min} min) agendado: {motivo} (log: {arquivo})"
                            ),
                        );
                        self.reconexao_auto.agendar(drones);
                        self.reiniciar_auto = Some(agora);
                    }
                    Err(bloqueio) => {
                        self.reconexao_auto.limpar();
                        self.reiniciar_auto = None;
                        self.registrar(
                            None,
                            Nivel::Erro,
                            format!(
                                "reinício automático bloqueado ({}): {motivo} (log: {arquivo})",
                                bloqueio.mensagem()
                            ),
                        );
                    }
                }
            }
            Entrada::Ev(Evento::Log {
                drone,
                nivel,
                texto,
            }) => {
                let i = drone.as_deref().and_then(|n| self.indice(n));
                if self.reconexao_auto.pendente() {
                    if erro_de_radio_ausente(&texto) {
                        let agora = Instant::now();
                        if let Some(aviso) = self
                            .reconexao_auto
                            .registrar_falha_radio(agora, drone.as_deref())
                        {
                            self.registrar(None, Nivel::Aviso, aviso);
                        }
                    } else if nivel == Nivel::Erro
                        && let Some(nome) = drone.as_deref()
                    {
                        self.reconexao_auto.descartar_em_curso(nome);
                    }
                }
                let texto = match (i, drone) {
                    (None, Some(n)) => format!("{n}: {texto}"), // drone fora da configuração
                    _ => texto,
                };
                self.registrar(i, nivel, texto);
            }
            Entrada::Ev(Evento::Referencia { caminho }) => self.caminho = caminho,
            Entrada::Ev(Evento::PreviaFormacao(p)) => {
                if self.mostrar_previa && p.id == self.previa_id {
                    self.previa = Some(p);
                }
            }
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
                        "formação '{}' (firmware): RMS {} cm · geometria RMS {:.1} cm, máx. {:.1} cm · menor distância {:.0} cm",
                        r.trajetoria,
                        rms.join(", "),
                        r.formacao_rms.unwrap_or(f64::NAN),
                        r.formacao_max.unwrap_or(f64::NAN),
                        r.distancia_min.unwrap_or(f64::NAN)
                    ),
                );
                self.registrar(
                    None,
                    Nivel::Info,
                    format!("formação: {} amostras a 50 Hz em {}", r.amostras, r.arquivo),
                );
                if let Some(a) = r.atraso_ms.filter(|a| *a >= 50.0) {
                    self.registrar(
                        None,
                        Nivel::Aviso,
                        format!(
                            "a física do CrazySim atrasou {a:.0} ms: este voo simulado não vale"
                        ),
                    );
                }
                self.resultado = Some(r);
            }
            Entrada::Ev(Evento::Fim) => self.registrar(None, Nivel::Info, "ponte: fim"),
        }
    }

    pub(crate) fn registrar(
        &mut self,
        drone: Option<usize>,
        nivel: Nivel,
        texto: impl Into<String>,
    ) {
        let t = self.inicio.elapsed().as_secs_f64();
        for l in texto.into().lines().filter(|l| !l.trim().is_empty()) {
            if self.espelhar {
                let quem = drone
                    .and_then(|i| self.drones.get(i))
                    .map_or("—", |d| d.info.nome.as_str());
                eprintln!("{t:7.2} {quem:>4} {nivel:?}: {l}");
            }
            self.log.push_back(LinhaLog {
                t,
                drone,
                nivel,
                texto: l.to_string(),
            });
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

    pub(crate) fn drones_conectados(&self) -> Vec<usize> {
        self.drones
            .iter()
            .enumerate()
            .filter_map(|(i, d)| d.est.conectado.then_some(i))
            .collect()
    }

    fn quantidade_formacao_valida(&self, n: usize) -> bool {
        n == 3 || (n == 2 && !self.cfg_formacao.exigir_tres)
    }

    fn atualizar_previa(&mut self, forcar: bool) {
        if !self.pronto
            || !self.mostrar_previa
            || self.caiu.is_some()
            || self.formacao.is_some()
            || self.drones.iter().any(|d| d.est.voando)
            || self.editor_rota.arrasto.is_some()
        {
            return;
        }
        let Some(trajetoria) = self.trajetorias.get(self.trajetoria).cloned() else {
            return;
        };
        let conectados = self.drones_conectados();
        let medidos = self.quantidade_formacao_valida(conectados.len());
        let indices = if medidos {
            conectados
        } else {
            (0..self.drones.len()).collect()
        };
        if !(2..=3).contains(&indices.len()) {
            return;
        }
        let partida: Vec<_> = indices
            .iter()
            .map(|&i| {
                (
                    i,
                    if medidos {
                        self.drones[i].est.pos
                    } else {
                        None
                    },
                )
            })
            .collect();
        let passo_xy = if self.previa.as_ref().is_some_and(|p| p.erro.is_some()) {
            0.005
        } else {
            0.02
        };
        let mudou = partida.len() != self.previa_partida.len()
            || partida
                .iter()
                .zip(&self.previa_partida)
                .any(|((i, p), (j, q))| {
                    i != j
                        || match (p, q) {
                            (Some(p), Some(q)) => (p[0] - q[0]).hypot(p[1] - q[1]) >= passo_xy,
                            _ => p.is_some() != q.is_some(),
                        }
                });
        if !forcar && !mudou {
            return;
        }
        self.previa_partida = partida;
        self.previa_id += 1;
        let cfg = &self.cfg_formacao;
        let pontos_formacao = cfg.personalizada.then(|| cfg.pontos.clone());
        let traj = if cfg.personalizada {
            "personalizada".into()
        } else {
            trajetoria
        };
        self.enviar(Comando::PreviaFormacao {
            id: self.previa_id,
            trajetoria: traj,
            forma: cfg.forma.clone(),
            espacamento: cfg.espacamento,
            rotacao: cfg.rotacao,
            altura: cfg.altura,
            escala: cfg.escala,
            velocidade: cfg.velocidade,
            area: cfg.area,
            centro_area: cfg.centro_area,
            drones: indices
                .iter()
                .map(|&i| self.drones[i].info.nome.clone())
                .collect(),
            pontos_formacao,
            pontos: None,
        });
    }

    /// Eco no registro do que foi pedido, com o drone.
    fn eco(&mut self, i: Option<usize>, texto: impl Into<String>) {
        self.registrar(i, Nivel::Info, format!("› {}", texto.into()));
    }

    pub(crate) fn acao(&mut self, a: Acao, cx: &mut Context<Self>) {
        let nome = |p: &Self, i: usize| p.drones[i].info.nome.clone();
        let atualiza_previa = matches!(
            &a,
            Acao::Trajetoria(_)
                | Acao::FormaFormacao(_)
                | Acao::ExigirTresDrones(_)
                | Acao::EspacamentoFormacao(_)
                | Acao::RotacaoFormacao(_)
                | Acao::AlturaFormacao(_)
                | Acao::AreaFormacao(_, _)
                | Acao::DefinirAreaFormacao(_)
                | Acao::DeslocarCentroArea(_, _)
                | Acao::DefinirCentroArea(_)
                | Acao::EscalaTrajetoria(_)
                | Acao::VelocidadeFormacao(_)
                | Acao::EditarCaminho
                | Acao::MostrarPrevia
                | Acao::MoverPonto(_, _)
                | Acao::InserirPonto
                | Acao::RemoverPonto
                | Acao::PadraoWaypoints(_)
        );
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
                    self.reconexao_auto.marcar_conectado(&drone);
                    self.eco(Some(i), "desconectar");
                    self.enviar(Comando::Desconectar { drone });
                } else {
                    self.controle_reinicio.resetar();
                    self.reconexao_auto.marcar_conectado(&drone);
                    self.eco(Some(i), "conectar");
                    self.enviar(Comando::Conectar { drone });
                }
            }
            Acao::Prevoo(i) => {
                self.eco(Some(i), "pré-voo");
                self.enviar(Comando::Prevoo {
                    drone: nome(self, i),
                    sem_conferencia: false,
                    sem_bateria: false,
                    pular_checagens: self.pular_checagens.clone(),
                });
            }
            Acao::Helices(i) => {
                self.eco(Some(i), "teste das hélices");
                self.enviar(Comando::Helices {
                    drone: nome(self, i),
                });
            }
            Acao::Decolar(i) => {
                let altura = self.drones[i].altura;
                self.eco(Some(i), format!("decolar a {altura:.2} m"));
                self.enviar(Comando::Decolar {
                    drone: nome(self, i),
                    altura,
                    testar_helices: self.testes_motorizados_solo,
                    sem_conferencia: false,
                    sem_bateria: false,
                    pular_checagens: self.pular_checagens.clone(),
                });
            }
            Acao::Pousar(i) => {
                self.eco(Some(i), "pousar");
                self.enviar(Comando::Pousar {
                    drone: nome(self, i),
                });
            }
            Acao::Cortar(i) => {
                self.eco(Some(i), "CORTAR");
                self.enviar(Comando::Cortar {
                    drone: nome(self, i),
                });
            }
            Acao::Altura(i, delta) => {
                let l = self.limites;
                let h = ((self.drones[i].altura + delta) / 0.05).round() * 0.05;
                self.drones[i].altura = h.clamp(l.altura_min, l.altura_max);
            }
            Acao::Mover(i, eixo, sinal) => {
                let mut d = [0.0; 3];
                d[eixo] = sinal * self.passo;
                self.enviar(Comando::Mover {
                    drone: nome(self, i),
                    dx: d[0],
                    dy: d[1],
                    dz: d[2],
                });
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
            Acao::MenuChecagens => self.menu_checagens = !self.menu_checagens,
            Acao::TestesMotorizadosSolo => {
                self.testes_motorizados_solo = !self.testes_motorizados_solo
            }
            Acao::AlternarChecagem(id) => {
                if let Some(i) = self.pular_checagens.iter().position(|&opcao| opcao == id) {
                    self.pular_checagens.remove(i);
                } else {
                    self.pular_checagens.push(id);
                }
            }
            Acao::EditorRota(abrir) => {
                self.editor_rota.aberto = abrir;
                if abrir {
                    self.mostrar_previa = true;
                    self.atualizar_previa(true);
                }
            }
            Acao::FerramentaRota(ferramenta) => self.editor_rota.ferramenta = ferramenta,
            Acao::EditarPredefinida => self.editar_predefinida(),
            Acao::CentralizarRota => self.centralizar_rota(),
            Acao::DesfazerRota => self.desfazer_rota(),
            Acao::AjustesRota => self.editor_rota.ajustes = !self.editor_rota.ajustes,
            Acao::ReiniciarPonte => {
                self.controle_reinicio.resetar();
                self.ligar_fonte();
            }
            Acao::Aba(aba) => {
                self.aba = aba;
                if aba == Aba::Formacao {
                    self.mostrar_previa = true;
                    self.atualizar_previa(true);
                }
            }
            Acao::Trajetoria(i) => {
                if i != self.trajetoria || self.cfg_formacao.personalizada {
                    self.salvar_estado_rota();
                }
                self.trajetoria = i;
                self.cfg_formacao.personalizada = false;
            }
            Acao::ExigirTresDrones(exigir) => {
                self.cfg_formacao.exigir_tres = exigir;
                self.previa = None;
            }
            Acao::FormaFormacao(f) => self.cfg_formacao.forma = f,
            Acao::EspacamentoFormacao(delta) => {
                let lim = &self.limites_formacao;
                let v = ((self.cfg_formacao.espacamento + delta) * 100.0).round() / 100.0;
                self.cfg_formacao.espacamento = v.clamp(lim.espacamento_min, lim.espacamento_max);
            }
            Acao::RotacaoFormacao(delta) => {
                self.cfg_formacao.rotacao = (self.cfg_formacao.rotacao + delta).rem_euclid(360.0);
            }
            Acao::AlturaFormacao(delta) => {
                let lim = &self.limites_formacao;
                let v = ((self.cfg_formacao.altura + delta) * 100.0).round() / 100.0;
                self.cfg_formacao.altura = v.clamp(lim.altura_min, lim.altura_max);
            }
            Acao::AreaFormacao(eixo, delta) => {
                let lim = &self.limites_formacao;
                let minimo = ((lim.area_min * 100.0).floor() + 10.0) / 100.0;
                let valor = ((self.cfg_formacao.area[eixo] + delta) * 100.0).round() / 100.0;
                self.cfg_formacao.area[eixo] = valor.clamp(minimo, lim.area_max);
            }
            Acao::DefinirAreaFormacao(area) => {
                let lim = &self.limites_formacao;
                let minimo = ((lim.area_min * 100.0).floor() + 10.0) / 100.0;
                self.cfg_formacao.area = [
                    area[0].clamp(minimo, lim.area_max),
                    area[1].clamp(minimo, lim.area_max),
                ];
            }
            Acao::DeslocarCentroArea(eixo, delta) => {
                self.salvar_estado_rota();
                let mut centro = self.centro_area_formacao();
                centro[eixo] = ((centro[eixo] + delta) * 100.0).round() / 100.0;
                self.cfg_formacao.centro_area = Some(centro);
                self.previa = None;
            }
            Acao::DefinirCentroArea(centro) => {
                self.salvar_estado_rota();
                self.cfg_formacao.centro_area = centro;
                self.previa = None;
            }
            Acao::EscalaTrajetoria(delta) => {
                let v = ((self.cfg_formacao.escala + delta) * 10.0).round() / 10.0;
                self.cfg_formacao.escala = v.clamp(0.1, 1.0);
            }
            Acao::VelocidadeFormacao(v) => self.cfg_formacao.velocidade = v.clamp(0.4, 1.6),
            Acao::EditarCaminho => {
                if !self.cfg_formacao.personalizada {
                    self.salvar_estado_rota();
                }
                self.cfg_formacao.personalizada = true;
                self.editor_rota.aberto = true;
                self.mostrar_previa = true;
            }
            Acao::MostrarPrevia => self.mostrar_previa = !self.mostrar_previa,
            Acao::EnquadrarPrevia => {
                if let Some([x, y, _]) = self.previa.as_ref().and_then(|p| p.centro) {
                    self.camera.alvo = [x as f32, y as f32, self.cfg_formacao.altura as f32 / 2.0];
                    let largura = self.cfg_formacao.area[0].max(self.cfg_formacao.area[1]) as f32;
                    let distancia = largura * if self.camera.ortho { 1.05 } else { 2.3 };
                    self.camera.zoom(self.camera.distancia / distancia);
                }
            }
            Acao::AlternarAnimacaoPrevia => {
                self.tocando_previa = !self.tocando_previa;
                self.ult_animacao = Instant::now();
            }
            Acao::DefinirProgressoPrevia(p) => {
                self.animacao_previa = p.clamp(0.0, 1.0);
                self.tocando_previa = false;
            }
            Acao::PassoWaypoint(p) => self.cfg_formacao.passo_wp = p,
            Acao::PadraoWaypoints(chave) => {
                self.salvar_estado_rota();
                self.cfg_formacao.personalizada = true;
                self.cfg_formacao.pontos = match chave {
                    "quadrado" => vec![
                        [0.30, 0.0, 0.0, 0.0],
                        [0.30, 0.30, 0.0, 0.0],
                        [0.0, 0.30, 0.0, 0.0],
                        [0.0, 0.0, 0.0, 0.0],
                    ],
                    "giro" => vec![
                        [0.20, 0.0, 0.0, 90.0],
                        [0.20, 0.20, 0.05, 180.0],
                        [0.0, 0.0, 0.0, 0.0],
                    ],
                    _ => vec![[0.35, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0]],
                };
                self.cfg_formacao.ponto_sel = 0;
            }
            Acao::MoverPonto(eixo, delta) => {
                self.salvar_estado_rota();
                let c = &mut self.cfg_formacao;
                if let Some(wp) = c.pontos.get_mut(c.ponto_sel) {
                    if eixo == 3 {
                        wp[3] = ((wp[3] + delta) / 5.0).round() * 5.0;
                    } else {
                        wp[eixo] = ((wp[eixo] + delta) * 100.0).round() / 100.0;
                    }
                }
            }
            Acao::SelecionarPonto(i) => {
                self.cfg_formacao.ponto_sel =
                    i.min(self.cfg_formacao.pontos.len().saturating_sub(1));
            }
            Acao::InserirPonto => {
                if self.cfg_formacao.pontos.len() >= editor_rota::MAX_PONTOS {
                    return;
                }
                self.salvar_estado_rota();
                let c = &mut self.cfg_formacao;
                let base = c.pontos.get(c.ponto_sel).copied().unwrap_or([0.0; 4]);
                c.ponto_sel = (c.ponto_sel + 1).min(c.pontos.len());
                c.pontos.insert(c.ponto_sel, base);
            }
            Acao::RemoverPonto => {
                self.salvar_estado_rota();
                let c = &mut self.cfg_formacao;
                if c.pontos.len() > 1 {
                    c.pontos.remove(c.ponto_sel);
                    c.ponto_sel = c.ponto_sel.min(c.pontos.len() - 1);
                }
            }
            Acao::VoarFormacao => {
                if self.editor_rota.arrasto.is_some() {
                    return;
                }
                let conectados = self.drones_conectados();
                if !self.quantidade_formacao_valida(conectados.len()) {
                    self.registrar(
                        None,
                        Nivel::Aviso,
                        "Conecte os drones da formação antes de voar.",
                    );
                    cx.notify();
                    return;
                }
                let cfg = &self.cfg_formacao;
                let pontos_formacao = cfg.personalizada.then(|| cfg.pontos.clone());
                let drones = Some(
                    conectados
                        .iter()
                        .map(|&i| self.drones[i].info.nome.clone())
                        .collect(),
                );
                let trajetoria = if cfg.personalizada {
                    Some("personalizada".into())
                } else {
                    self.trajetorias.get(self.trajetoria).cloned()
                };
                if let Some(t) = trajetoria {
                    self.caminho.clear();
                    self.resultado = None;
                    self.tocando_previa = false;
                    self.enviar(Comando::Formacao {
                        trajetoria: t,
                        forma: cfg.forma.clone(),
                        espacamento: cfg.espacamento,
                        rotacao: cfg.rotacao,
                        altura: cfg.altura,
                        escala: cfg.escala,
                        velocidade: cfg.velocidade,
                        sem_conferencia: false,
                        sem_bateria: false,
                        pular_checagens: self.pular_checagens.clone(),
                        area: cfg.area,
                        centro_area: cfg.centro_area,
                        pontos_formacao,
                        pontos: None,
                        drones,
                    });
                }
            }
            Acao::JanelaMapa(abrir) => {
                if abrir
                    && !self
                        .drones
                        .get(self.mapa_drone)
                        .is_some_and(|d| d.est.conectado)
                {
                    // abre no primeiro drone conectado, se o escolhido não está
                    if let Some(i) = self.drones.iter().position(|d| d.est.conectado) {
                        self.mapa_drone = i;
                    }
                }
                self.janela_mapa = abrir;
            }
            Acao::MapaDrone(i) => {
                self.mapa_drone = i;
                self.digitado.clear();
            }
            Acao::EixoA4(a4) => self.mapa_a4 = a4,
            Acao::Geometria(simples) => {
                let (i, drone) = (self.mapa_drone, nome(self, self.mapa_drone));
                let eixo_x = if self.mapa_a4 {
                    0.297
                } else {
                    self.mapa_sala
                        .as_ref()
                        .and_then(|m| m.eixo_x)
                        .unwrap_or(1.0)
                };
                self.eco(
                    Some(i),
                    if simples {
                        "geometria simples".to_string()
                    } else {
                        format!("geometria (eixo X a {eixo_x:.3} m)")
                    },
                );
                self.enviar(Comando::Geometria {
                    drone,
                    simples,
                    eixo_x,
                });
            }
            Acao::Conferir => {
                let (i, drone) = (self.mapa_drone, nome(self, self.mapa_drone));
                self.eco(Some(i), "conferência com trena");
                self.enviar(Comando::Conferir { drone });
            }
            Acao::CopiarMapa => {
                let (i, drone) = (self.mapa_drone, nome(self, self.mapa_drone));
                self.eco(Some(i), "copiar o mapa da sala para o drone");
                self.enviar(Comando::CopiarMapa { drone });
            }
            Acao::Responder(valor) => self.responder(valor),
            Acao::ResponderNumero => {
                let v = self.digitado.replace(',', ".");
                if v.parse::<f64>().is_ok_and(|x| x > 0.0) {
                    self.responder(v);
                }
            }
            Acao::CancelarMapa => {
                let (i, drone) = (self.mapa_drone, nome(self, self.mapa_drone));
                self.eco(Some(i), "cancelar");
                self.enviar(Comando::Cancelar { drone });
            }
        }
        if atualiza_previa {
            self.atualizar_previa(true);
        }
        cx.notify();
    }

    /// Responde ao passo que o drone da janela do mapa espera.
    fn responder(&mut self, valor: String) {
        let i = self.mapa_drone;
        let Some(p) = self.drones.get(i).and_then(|d| d.est.pergunta.clone()) else {
            return;
        };
        let rotulo = p
            .opcoes
            .iter()
            .find(|o| o.valor == valor)
            .map_or(valor.clone(), |o| o.rotulo.clone());
        self.eco(
            Some(i),
            format!(
                "{} → {}",
                p.texto,
                if rotulo.is_empty() {
                    "ok".into()
                } else {
                    rotulo
                }
            ),
        );
        let drone = self.drones[i].info.nome.clone();
        self.enviar(Comando::Responder {
            drone,
            id: p.id,
            valor,
        });
        self.digitado.clear();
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
        if habilitado {
            b.on_click(cx.listener(move |this, _, _, cx| this.acao(a.clone(), cx)))
        } else {
            b
        }
    }

    fn seg(
        &self,
        id: impl Into<gpui::ElementId>,
        t: impl Into<SharedString>,
        sel: bool,
        a: Acao,
        cx: &mut Context<Self>,
    ) -> AnyElement {
        segmento(id, t, sel, true, self.tema())
            .on_click(cx.listener(move |this, _, _, cx| this.acao(a.clone(), cx)))
            .into_any_element()
    }

    fn algum_conectado(&self) -> bool {
        self.drones.iter().any(|d| d.est.conectado)
    }

    pub(crate) fn idade_estado(&self) -> f64 {
        self.t_estado
            .map_or(f64::INFINITY, |t| t.elapsed().as_secs_f64())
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
            // passo numérico da conferência (altura da caixa): dígitos, vírgula, apagar, Enter
            k if self.janela_mapa
                && self.passo_numerico()
                && !m.modified()
                && (k.len() == 1 && "0123456789,.".contains(k)) =>
            {
                if self.digitado.len() < 6 {
                    self.digitado.push_str(k);
                    cx.notify();
                }
            }
            "backspace" if self.janela_mapa && self.passo_numerico() => {
                self.digitado.pop();
                cx.notify();
            }
            "enter" if self.janela_mapa && self.passo_numerico() => {
                self.acao(Acao::ResponderNumero, cx)
            }
            "escape" if self.janela_mapa => self.acao(Acao::JanelaMapa(false), cx),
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
            self.reiniciar_auto = None;
            self.reconexao_auto.limpar();
            self.registrar(
                None,
                Nivel::Info,
                "encerrando: a ponte pousa quem estiver voando e fecha",
            );
            if let Some(f) = self.fonte.as_mut() {
                f.sair();
            }
        }
        cx.notify();
        false
    }

    // ------------------------------------------------------------------------ barra de cima
    /// `estreito`: janela estreita; encurta o que não é segurança para os botões globais nunca saírem da tela.
    fn menu_pre_voo(&self, cx: &mut Context<Self>) -> impl IntoElement {
        let tema = self.tema();
        let alternador =
            |id: &'static str, rot: &'static str, ligado: bool, a: Acao, cx: &mut Context<Self>| {
                let c = if ligado { tema.info } else { tema.texto2 };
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
                    .border_color(cor(
                        if ligado { tema.info } else { tema.borda },
                        if ligado { 0.8 } else { 1.0 },
                    ))
                    .bg(cor(
                        if ligado { tema.info } else { tema.painel },
                        if ligado { tema.tinta() } else { 1.0 },
                    ))
                    .text_size(px(13.))
                    .text_color(cor(if ligado { tema.info } else { tema.texto }, 1.0))
                    .when(ligado, |d| d.font_weight(FontWeight::SEMIBOLD))
                    .cursor_pointer()
                    .hover(|s| {
                        s.border_color(cor(if ligado { tema.info } else { tema.texto2 }, 1.0))
                    })
                    .child(
                        div()
                            .size(px(14.))
                            .flex()
                            .items_center()
                            .justify_center()
                            .rounded_sm()
                            .border_1()
                            .border_color(cor(c, 1.0))
                            .when(ligado, |d| d.bg(cor(tema.info, 1.0)))
                            .when(ligado, |d| {
                                d.child(icone(
                                    "check",
                                    cor(if tema.claro { 0xffffff } else { tema.pagina }, 1.0),
                                    12.,
                                ))
                            }),
                    )
                    .child(rot)
                    .on_click(cx.listener(move |this, _, _, cx| this.acao(a.clone(), cx)))
            };
        let mut opcoes = div().flex().flex_wrap().gap_2();
        for (id, nome) in CHECAGENS_REAIS {
            opcoes = opcoes.child(alternador(
                id,
                nome,
                !self.pular_checagens.contains(&id),
                Acao::AlternarChecagem(id),
                cx,
            ));
        }
        div().mx_2().mt_2().p_3().rounded_md().border_1().border_color(cor(tema.borda, 1.0))
            .bg(cor(tema.painel, 1.0)).flex().flex_col().gap_2()
            .child(div().flex().items_center().justify_between()
                .child(rotulo("Verificações do voo real", tema))
                .child(self.bt("fechar-checagens", "", "x", Estilo::Normal, true, Acao::MenuChecagens, cx)
                    .tooltip_texto("Fechar verificações")))
            .child(opcoes)
            .child(div().flex().flex_wrap().items_center().gap_2()
                .child(alternador("testes-motores-solo", "Testes com motores no voo individual",
                    self.testes_motorizados_solo, Acao::TestesMotorizadosSolo, cx))
                .child(div().text_size(px(12.)).text_color(cor(tema.texto2, 1.0))
                    .child("Hélices e bateria sob carga podem girar os motores antes de decolar.")))
    }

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
            (
                tema.aviso,
                if idade.is_finite() {
                    format!("sem dados há {idade:.0} s")
                } else {
                    "sem dados".into()
                },
            )
        } else if self.modo == Modo::Real && self.radio_presente == Some(false) {
            (tema.aviso, "sem Crazyradio".into())
        } else if self.modo == Modo::Demo {
            (tema.ok, "demonstração".into())
        } else {
            (tema.ok, "ponte ok".into())
        };

        let conectado = self.algum_conectado();
        let ponte_ok = self.fonte.is_some() && self.caiu.is_none();
        div()
            .flex()
            .flex_none()
            .items_center()
            .gap(if estreito { px(8.) } else { px(12.) })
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
                    .child(if estreito {
                        "Crazyflies"
                    } else {
                        "Crazyflies · Lighthouse"
                    }),
            )
            .child(chip(modo, c_modo, self.modo == Modo::Real, tema))
            .child(
                trilho(tema)
                    .child(self.seg(
                        "aba-operacao",
                        "Operação",
                        self.aba == Aba::Operacao,
                        Acao::Aba(Aba::Operacao),
                        cx,
                    ))
                    .child(self.seg(
                        "aba-formacao",
                        "Formação",
                        self.aba == Aba::Formacao,
                        Acao::Aba(Aba::Formacao),
                        cx,
                    )),
            )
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
            .when(self.modo == Modo::Real, |d| {
                d.child(self.bt(
                    "verificacoes",
                    "Pré-voo",
                    "check",
                    if self.pular_checagens.is_empty() {
                        Estilo::Normal
                    } else {
                        Estilo::Aviso
                    },
                    true,
                    Acao::MenuChecagens,
                    cx,
                ))
                .child({
                    // âmbar enquanto falta conferir o mapa da sala com trena (o pré-voo recusaria)
                    let pendente = self
                        .mapa_sala
                        .as_ref()
                        .is_some_and(|m| m.pendente.is_some());
                    self.bt(
                        "mapa-sala",
                        if estreito { "" } else { "Mapa da sala" },
                        "map",
                        if pendente {
                            Estilo::Aviso
                        } else {
                            Estilo::Normal
                        },
                        ponte_ok && self.pronto,
                        Acao::JanelaMapa(!self.janela_mapa),
                        cx,
                    )
                    .when(estreito, |b| b.px_2())
                    .tooltip_texto("Geometria das estações e conferência com trena")
                })
                .child(
                    self.bt(
                        "baterias",
                        if estreito { "" } else { "Ler baterias" },
                        "gauge",
                        Estilo::Normal,
                        ponte_ok && self.pronto,
                        Acao::Enviar(Comando::Baterias),
                        cx,
                    )
                    .when(estreito, |b| b.px_2())
                    .tooltip_texto("Ler as baterias de todos os drones"),
                )
            })
            .child(
                self.bt(
                    "tema",
                    "",
                    if self.claro { "moon" } else { "sun" },
                    Estilo::Normal,
                    true,
                    Acao::Tema,
                    cx,
                )
                .px_2()
                .tooltip_texto(if self.claro {
                    "Tema escuro"
                } else {
                    "Tema claro (projetor)"
                }),
            )
            .child(divisoria_v(tema))
            .child(
                self.bt(
                    "pousar-todos",
                    "Pousar todos",
                    "arrow-down",
                    Estilo::Aviso,
                    ponte_ok && conectado,
                    Acao::Enviar(Comando::PousarTodos),
                    cx,
                )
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
                self.bt(
                    "cortar-todos",
                    "CORTAR TODOS",
                    "power",
                    Estilo::PerigoCheio,
                    ponte_ok && conectado,
                    Acao::Enviar(Comando::CortarTodos),
                    cx,
                )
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
                    .child(
                        div()
                            .font_weight(FontWeight::BOLD)
                            .text_color(cor(tema.perigo, 1.0))
                            .child("Ponte parada"),
                    )
                    .child(div().flex_1().min_w_0().child(format!(
                        "{m}. O painel não comanda os drones até reiniciar."
                    )))
                    .child(self.bt(
                        "reiniciar",
                        "Reiniciar ponte",
                        "rotate-ccw",
                        Estilo::Normal,
                        true,
                        Acao::ReiniciarPonte,
                        cx,
                    ))
                    .into_any_element(),
            );
        }
        if let Some(bloqueio) = &self.controle_reinicio.bloqueio_ativo {
            v.push(
                faixa(tema.perigo)
                    .child(icone("triangle-alert", cor(tema.perigo, 1.0), 18.))
                    .child(
                        div()
                            .font_weight(FontWeight::BOLD)
                            .text_color(cor(tema.perigo, 1.0))
                            .child("Reinício automático bloqueado"),
                    )
                    .child(div().flex_1().min_w_0().child(bloqueio.mensagem()))
                    .child(self.bt(
                        "reiniciar-bloqueio",
                        "Reiniciar ponte",
                        "rotate-ccw",
                        Estilo::Normal,
                        true,
                        Acao::ReiniciarPonte,
                        cx,
                    ))
                    .into_any_element(),
            );
        }
        if self.caiu.is_none()
            && self.fechando.is_none()
            && self.modo == Modo::Real
            && (self.reconexao_auto.radio_ausente || self.radio_presente == Some(false))
        {
            let agora = Instant::now();
            let msg = if self.reconexao_auto.pendente() {
                let drones = self.reconexao_auto.drones_pendentes().join(", ");
                match self.reconexao_auto.segundos_restantes(agora) {
                    Some(s) if s > 0 => format!(
                        "Reconecte o dongle USB. Aguardando rádio para reconectar {drones} (próxima checagem em {s} s)."
                    ),
                    _ => format!(
                        "Reconecte o dongle USB. Aguardando rádio para reconectar {drones}."
                    ),
                }
            } else {
                "Nenhum Crazyradio detectado no USB. Reconecte o dongle antes de conectar drones pelo rádio."
                    .to_string()
            };
            v.push(
                faixa(tema.aviso)
                    .child(icone("triangle-alert", cor(tema.aviso, 1.0), 18.))
                    .child(
                        div()
                            .font_weight(FontWeight::BOLD)
                            .text_color(cor(tema.aviso, 1.0))
                            .child("Crazyradio ausente"),
                    )
                    .child(div().flex_1().min_w_0().child(msg))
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
        let bloqueios: Vec<String> = self
            .drones
            .iter()
            .filter_map(|d| d.est.bloqueio().map(|m| format!("{} ({m})", d.info.nome)))
            .collect();
        if !bloqueios.is_empty() && self.caiu.is_none() && self.fechando.is_none() {
            let mut msg = bloqueios.join(", ");
            if self.modo == Modo::Real
                && self.drones.iter().any(|d| {
                    d.est.conectado
                        && d.est
                            .supervisor
                            .is_some_and(|s| s & supervisor::TRAVADO != 0)
                })
            {
                msg.push_str(". Reinicie os drones com estado travado.");
            }
            let mut f = faixa(tema.perigo)
                .child(icone("triangle-alert", cor(tema.perigo, 1.0), 18.))
                .child(
                    div()
                        .font_weight(FontWeight::BOLD)
                        .text_color(cor(tema.perigo, 1.0))
                        .child("Voo bloqueado pelo supervisor"),
                )
                .child(div().flex_1().min_w_0().child(msg));
            if self.modo != Modo::Real {
                let rot = if self.modo == Modo::Sim {
                    "Reiniciar simulador"
                } else {
                    "Reiniciar demo"
                };
                f = f.child(self.bt(
                    "reiniciar-travado",
                    rot,
                    "rotate-ccw",
                    Estilo::Perigo,
                    true,
                    Acao::ReiniciarPonte,
                    cx,
                ));
            }
            v.push(f.into_any_element());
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
                    rastro: if self.rastro {
                        d.rastro.iter().map(|(_, p)| *p).collect()
                    } else {
                        vec![]
                    },
                    alvo: d.est.alvo,
                    estacoes_vistas: d.est.estacoes.unwrap_or(0),
                    selecionado: self.sel == Some(i),
                    voando: d.est.voando,
                    angulos_helices: d.angulos_helices,
                })
            })
            .collect();
        let opcoes = OpcoesCena {
            escala_drone: self.escala,
            raios: self.modo == Modo::Real && self.raios,
            rastro: self.rastro,
        };
        let previa = self.previa.as_ref().filter(|_| {
            (self.mostrar_previa || self.aba == Aba::Formacao)
                && self.formacao.is_none()
                && drones.iter().all(|d| !d.voando)
        });
        let formacao = (previa.is_some() || !self.caminho.is_empty() || self.formacao.is_some())
            .then(|| {
                let retangulo = |centro: [f64; 3], a: f64, b: f64| {
                    [
                        [centro[0] - a, centro[1] - b, 0.003],
                        [centro[0] + a, centro[1] - b, 0.003],
                        [centro[0] + a, centro[1] + b, 0.003],
                        [centro[0] - a, centro[1] + b, 0.003],
                    ]
                };
                let folga = self.limites_formacao.folga_borda;
                let area = self
                    .formacao
                    .as_ref()
                    .and_then(|f| f.centro_area.zip(f.area))
                    .or_else(|| {
                        previa
                            .and_then(|p| p.centro)
                            .map(|c| (c, self.cfg_formacao.area))
                    });
                let fantasmas = previa.map_or_else(Vec::new, |p| {
                    p.drones
                        .iter()
                        .zip(&p.trilhas)
                        .filter_map(|(nome, trilha)| {
                            if trilha.is_empty() {
                                return None;
                            }
                            let i = self.indice(nome)?;
                            let pos = demo::amostrar_trilha(trilha, self.animacao_previa);
                            Some((nome.clone(), tema.drone(i), pos))
                        })
                        .collect()
                });
                let ref_previa = previa
                    .filter(|p| !p.centroide.is_empty())
                    .map(|p| demo::amostrar_trilha(&p.centroide, self.animacao_previa));
                FormacaoCena {
                    caminho: previa.map_or_else(|| self.caminho.clone(), |p| p.centroide.clone()),
                    referencia: self
                        .formacao
                        .as_ref()
                        .and_then(|f| f.referencia)
                        .or(ref_previa),
                    vertices: self.formacao.as_ref().map_or(vec![], |f| {
                        f.drones
                            .iter()
                            .filter_map(|n| self.indice(n).and_then(|i| self.drones[i].est.pos))
                            .collect()
                    }),
                    area: area.map(|(c, [x, y])| retangulo(c, x / 2.0, y / 2.0)),
                    area_util: area.and_then(|(c, [x, y])| {
                        let ax = x / 2.0 - folga;
                        let ay = y / 2.0 - folga;
                        (ax > 0.01 && ay > 0.01).then(|| retangulo(c, ax, ay))
                    }),
                    trilhas: previa.map_or_else(Vec::new, |p| {
                        p.drones
                            .iter()
                            .zip(&p.trilhas)
                            .filter_map(|(nome, trilha)| {
                                self.indice(nome).map(|i| (tema.drone(i), trilha.clone()))
                            })
                            .collect()
                    }),
                    waypoints: previa.map_or_else(Vec::new, |p| p.waypoints.clone()),
                    previa_invalida: previa.is_some_and(|p| p.erro.is_some()),
                    ponto_editado: self
                        .cfg_formacao
                        .personalizada
                        .then_some(self.cfg_formacao.ponto_sel + 1),
                    fantasmas,
                }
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
        for (v, n) in [
            (Vista::Iso, "Iso"),
            (Vista::Topo, "Topo"),
            (Vista::Frente, "Frente"),
            (Vista::Lado, "Lado"),
        ] {
            vistas = vistas.child(self.seg(
                SharedString::from(format!("vista-{n}")),
                n,
                self.vista == v,
                Acao::Vista(v),
                cx,
            ));
        }
        let mut escalas = trilho(tema);
        for e in [1.0, 4.0, 8.0] {
            escalas = escalas.child(self.seg(
                ("escala", e as usize),
                format!("{e:.0}×"),
                self.escala == e,
                Acao::Escala(e),
                cx,
            ));
        }
        let camadas = trilho(tema)
            .child(self.seg("rastro", "Rastro", self.rastro, Acao::Rastro, cx))
            .when(self.modo == Modo::Real, |d| {
                d.child(self.seg("raios", "Visadas", self.raios, Acao::Raios, cx))
            })
            .when(self.pronto && !self.trajetorias.is_empty(), |d| {
                d.child(self.seg(
                    "previa-rota",
                    "Prévia da rota",
                    self.mostrar_previa,
                    Acao::MostrarPrevia,
                    cx,
                ))
            });
        let barra = caixa(tema)
            .absolute()
            .flex_wrap()
            .max_w(relative(0.96))
            .top_2()
            .left_2()
            .child(vistas)
            .child(
                div()
                    .pl_1()
                    .text_size(px(12.))
                    .text_color(cor(tema.texto2, 1.0))
                    .child("drone"),
            )
            .child(escalas)
            .child(camadas)
            .when(previa.and_then(|p| p.centro).is_some(), |d| {
                d.child(self.bt(
                    "enquadrar-rota",
                    "Enquadrar rota",
                    "crosshair",
                    Estilo::Normal,
                    true,
                    Acao::EnquadrarPrevia,
                    cx,
                ))
            });
        let mut legenda = caixa(tema).absolute().bottom_2().right_2().gap_1();
        for (i, d) in self.drones.iter().enumerate() {
            let sel = self.sel == Some(i);
            let ativo = d.est.conectado || previa.is_some_and(|p| p.drones.contains(&d.info.nome));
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
                    .child(ponto(
                        cor(tema.drone(i), if ativo { 1.0 } else { 0.4 }),
                        10.,
                    ))
                    .child(d.info.nome.clone())
                    .on_click(
                        cx.listener(move |this, _, _, cx| this.acao(Acao::Selecionar(i), cx)),
                    ),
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
            .cursor(if self.arrasto.is_some() {
                gpui::CursorStyle::ClosedHand
            } else {
                gpui::CursorStyle::Arrow
            })
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(|this, ev: &MouseDownEvent, _, _| {
                    this.arrasto = Some((ev.modifiers.shift, ev.position))
                }),
            )
            .on_mouse_down(
                MouseButton::Right,
                cx.listener(|this, ev: &MouseDownEvent, _, _| {
                    this.arrasto = Some((true, ev.position))
                }),
            )
            .on_scroll_wheel(cx.listener(|this, ev: &ScrollWheelEvent, _, cx| {
                let dy = ev.delta.pixel_delta(px(18.)).y / px(1.);
                this.camera.zoom((dy * 0.01).exp());
                cx.notify();
            }))
            .child(cena3d::mapa(
                self.modelo_mapa.clone(),
                self.camera,
                self.estacoes.clone(),
                drones,
                opcoes,
                formacao,
                tema,
            ))
            .child(barra)
            .when(!self.drones.is_empty(), |d| d.child(legenda))
            .child(dica)
    }

    /// Arrasto do mapa: ouvido na janela toda, para seguir o mouse fora do mapa e sobre as sobreposições.
    fn arrastar(&mut self, ev: &MouseMoveEvent, cx: &mut Context<Self>) {
        let Some((deslocar, p0)) = self.arrasto else {
            return;
        };
        if ev.pressed_button.is_none() {
            self.arrasto = None;
            return;
        }
        let (dx, dy) = (
            (ev.position.x - p0.x) / px(1.),
            (ev.position.y - p0.y) / px(1.),
        );
        if deslocar || ev.modifiers.shift || ev.pressed_button == Some(MouseButton::Right) {
            self.camera.deslocar(dx, dy);
        } else {
            self.camera.orbitar(dx, dy);
            self.vista = Vista::Livre;
        }
        self.arrasto = Some((deslocar, ev.position));
        cx.notify();
    }

    // ------------------------------------------------------------------------ faixa compacta (aba Operação)
    /// Resumo da formação na aba Operação: mostra a configuração ativa, atalho para a aba Formação,
    /// botão de voo e telemetria/resultado em tempo real.
    fn faixa_formacao(&self, cx: &mut Context<Self>) -> impl IntoElement {
        let tema = self.tema();
        let texto2 = cor(tema.texto2, 1.0);
        let conectados: Vec<&Drone> = self.drones.iter().filter(|d| d.est.conectado).collect();
        let voando = self.formacao.is_some();
        let livres = conectados
            .iter()
            .all(|d| d.est.tarefa.is_none() && !d.est.voando);
        let pronto = !self.trajetorias.is_empty();
        let rota_ok = self.previa.as_ref().is_none_or(|p| p.erro.is_none());
        let quantidade_ok = self.quantidade_formacao_valida(conectados.len());
        let pode = pronto && self.caiu.is_none() && !voando && livres && quantidade_ok && rota_ok;
        let cfg = &self.cfg_formacao;
        let traj_nome = if cfg.personalizada {
            format!("Personalizada ({} pts)", cfg.pontos.len())
        } else {
            self.trajetorias
                .get(self.trajetoria)
                .map_or("—", |t| aba_formacao::nome_trajetoria(t))
                .to_string()
        };
        let n = if cfg.exigir_tres {
            3
        } else {
            conectados.len().max(2)
        };
        let rotulo_bt = format!("Voar formação ({n})");
        let mut linha = div()
            .flex()
            .flex_wrap()
            .items_center()
            .gap_2()
            .child(rotulo("Formação", tema))
            .child(chip(
                if cfg.forma == "posicao_inicial" {
                    aba_formacao::nome_forma(&cfg.forma).to_string()
                } else {
                    format!(
                        "{} {:.0} cm",
                        aba_formacao::nome_forma(&cfg.forma),
                        cfg.espacamento * 100.0
                    )
                },
                tema.info,
                false,
                tema,
            ))
            .child(chip("Posição pelo firmware", tema.info, false, tema))
            .child(chip(traj_nome, tema.texto2, false, tema))
            .child(self.bt(
                "abrir-editor-formacao",
                "Editar formação",
                "ruler",
                Estilo::Normal,
                true,
                Acao::Aba(Aba::Formacao),
                cx,
            ))
            .child(self.bt(
                "voar-formacao",
                &rotulo_bt,
                "arrow-up",
                Estilo::Primario,
                pode,
                Acao::VoarFormacao,
                cx,
            ));

        if let Some(f) = &self.formacao {
            let fase = f.fase.clone().unwrap_or_default();
            let tempo = match (f.t, f.duracao) {
                (Some(t), Some(d))
                    if matches!(f.fase.as_deref(), Some("trajetória" | "retorno")) =>
                {
                    format!("{t:4.1} / {d:.0} s")
                }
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
                        .child(
                            div()
                                .size(px(8.))
                                .rounded_full()
                                .bg(cor(tema.drone(i), 1.0)),
                        )
                        .child(numero(
                            e.map_or("—".into(), |e| format!("{:4.1}", e * 100.0)),
                            34.,
                            12.,
                            cor(tema.texto, 1.0),
                        )),
                );
            }
            let progresso = match (f.t, f.duracao) {
                (Some(t), Some(d)) if d > 0.0 => (t / d).clamp(0.0, 1.0) as f32,
                _ => 0.0,
            };
            let estado = div()
                .flex()
                .items_center()
                .gap_3()
                .child(
                    div()
                        .text_size(px(13.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(cor(tema.info, 1.0))
                        .child(fase),
                )
                .child(
                    div()
                        .w(px(90.))
                        .h(px(6.))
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
                .child(numero(tempo, 76., 12., texto2))
                .child(div().text_size(px(11.)).text_color(texto2).child("erro cm"))
                .child(erros);
            linha = linha.child(estado);
        } else if let Some(r) = &self.resultado {
            let rms: Vec<String> = r
                .rms
                .iter()
                .map(|v| v.map_or("—".into(), |v| format!("{v:.1}")))
                .collect();
            linha = linha.child(
                div()
                    .text_size(px(12.))
                    .font_family(MONO)
                    .text_color(cor(tema.texto, 1.0))
                    .child(format!(
                        "RMS {} cm · geo {:.1} cm · dist. mín. {:.0} cm",
                        rms.join("/"),
                        r.formacao_rms.unwrap_or(f64::NAN),
                        r.distancia_min.unwrap_or(f64::NAN)
                    )),
            );
        } else if let Some(err) = self.previa.as_ref().and_then(|p| p.erro.as_deref()) {
            linha = linha.child(
                div()
                    .text_size(px(12.))
                    .text_color(cor(tema.perigo, 1.0))
                    .child(err.to_string()),
            );
        } else if !pode {
            let motivo = if self.trajetorias.is_empty() {
                "sem trajetórias da ponte"
            } else if !quantidade_ok && cfg.exigir_tres {
                "conecte os 3 drones"
            } else if !quantidade_ok {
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
            .py_2()
            .rounded_md()
            .border_1()
            .border_color(cor(if voando { tema.info } else { tema.borda }, 1.0))
            .bg(cor(tema.painel, 1.0))
            .child(linha)
    }

    fn registro(&self, cx: &mut Context<Self>) -> impl IntoElement {
        let tema = self.tema();
        let mut filtros = trilho(tema).child(self.seg(
            "filtro-todos",
            "Todos",
            self.filtro.is_none(),
            Acao::Filtro(None),
            cx,
        ));
        for (i, d) in self.drones.iter().enumerate() {
            filtros = filtros.child(
                segmento(
                    ("filtro", i),
                    d.info.nome.clone(),
                    self.filtro == Some(i),
                    true,
                    tema,
                )
                .child(ponto(cor(tema.drone(i), 1.0), 8.))
                .flex_row_reverse()
                .on_click(cx.listener(move |this, _, _, cx| this.acao(Acao::Filtro(Some(i)), cx))),
            );
        }
        let linhas = self
            .log
            .iter()
            .filter(|l| self.filtro.is_none() || l.drone == self.filtro)
            .map(|l| {
                let (s, m) = (l.t as u64 % 60, l.t as u64 / 60);
                let (c_texto, nivel) = match l.nivel {
                    Nivel::Info => (
                        if l.texto.starts_with('›') {
                            tema.texto2
                        } else {
                            tema.texto
                        },
                        "",
                    ),
                    Nivel::Aviso => (tema.aviso, "AVISO"),
                    Nivel::Erro => (tema.perigo, "ERRO"),
                };
                let (tag, c_tag) = match l.drone {
                    Some(i) => (
                        self.drones
                            .get(i)
                            .map_or("?".into(), |d| d.info.nome.clone()),
                        tema.drone(i),
                    ),
                    None => ("—".to_string(), tema.texto2),
                };
                div()
                    .flex()
                    .items_start()
                    .gap_2()
                    .py(px(1.))
                    .text_size(px(13.))
                    .line_height(px(18.))
                    .child(
                        div()
                            .w(px(40.))
                            .flex_none()
                            .font_family(MONO)
                            .text_size(px(12.))
                            .text_color(cor(tema.texto2, 1.0))
                            .child(format!("{m:02}:{s:02}")),
                    )
                    .child(
                        div()
                            .w(px(28.))
                            .flex_none()
                            .font_weight(FontWeight::BOLD)
                            .text_color(cor(c_tag, 1.0))
                            .child(tag),
                    )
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
                            .when(l.nivel == Nivel::Erro, |d| {
                                d.font_weight(FontWeight::SEMIBOLD)
                            })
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
        let col = div()
            .w(relative(0.4))
            .min_w(px(560.))
            .flex_none()
            .flex()
            .flex_col()
            .gap_2();
        if self.drones.is_empty() {
            let msg = if self.caiu.is_some() {
                "Sem ponte: nenhum drone."
            } else {
                "Aguardando a ponte…"
            };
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
pub(crate) trait DicaTexto {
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
                        e.update(cx, |p, cx| {
                            if p.editor_rota.arrasto.is_some() {
                                p.arrastar_rota(ev.position, cx);
                            } else {
                                p.arrastar(ev, cx);
                            }
                        })
                        .ok();
                    }
                });
                let e = ent.clone();
                window.on_mouse_event(move |ev: &MouseUpEvent, fase, _, cx| {
                    if fase == DispatchPhase::Bubble {
                        e.update(cx, |p, cx| {
                            if ev.button == MouseButton::Left {
                                p.finalizar_arrasto_rota(cx);
                            }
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
            Some(f) => {
                f.fase.as_deref() == Some("trajetória")
                    && f.t.zip(f.duracao).is_some_and(|(t, d)| t >= -em * d)
            }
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
                let fim = *self
                    .fechar_no_fim
                    .insert(Some(fim.unwrap_or_else(Instant::now)))
                    .as_ref()
                    .unwrap();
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
            .on_key_down(
                cx.listener(|this, ev: &KeyDownEvent, window, cx| this.tecla(ev, window, cx)),
            )
            .size_full()
            .relative()
            .bg(cor(tema.pagina, 1.0))
            .font_family(FONTE)
            .text_color(cor(tema.texto, 1.0))
            .flex()
            .flex_col()
            .child(ouvinte)
            .child(self.barra(window.viewport_size().width < px(1560.), cx))
            .children(self.faixas(cx))
            .when(self.menu_checagens && self.modo == Modo::Real, |d| {
                d.child(self.menu_pre_voo(cx))
            })
            .child(match self.aba {
                Aba::Operacao => div()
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
                            .child(self.mapa(cx))
                            .child(self.faixa_formacao(cx))
                            .child(self.registro(cx)),
                    )
                    .child(self.coluna_drones(cx))
                    .into_any_element(),
                Aba::Formacao => self.aba_formacao(cx).into_any_element(),
            })
            .when(self.janela_mapa && self.pronto, |d| {
                d.child(self.janela_mapa(cx))
            })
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
    let valor = |a: &str| {
        args.iter()
            .position(|x| x == a)
            .and_then(|i| args.get(i + 1))
            .cloned()
    };
    let foto = valor("--foto").map(|f| {
        (
            f,
            valor("--foto-em")
                .and_then(|s| s.parse().ok())
                .unwrap_or(3.0),
        )
    });
    let relaxado = tem("--relaxado");
    let formacao_roteiro = valor("--formacao");
    let mapa_roteiro = valor("--mapa");
    let aba_inicial = if valor("--aba").as_deref() == Some("formacao") {
        Aba::Formacao
    } else {
        Aba::Operacao
    };
    let janela = valor("--janela")
        .and_then(|j| {
            j.split_once('x')
                .and_then(|(l, a)| Some((l.parse::<f32>().ok()?, a.parse::<f32>().ok()?)))
        })
        .unwrap_or((1440., 900.));
    Application::new()
        .with_assets(Icones)
        .run(move |cx: &mut App| {
            let b = Bounds::centered(None, size(px(janela.0), px(janela.1)), cx);
            cx.open_window(
                WindowOptions {
                    window_bounds: Some(WindowBounds::Windowed(b)),
                    window_min_size: Some(size(px(1100.), px(800.))),
                    titlebar: Some(TitlebarOptions {
                        title: Some("Crazyflies · Lighthouse".into()),
                        ..Default::default()
                    }),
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
                        p.mapa_roteiro = mapa_roteiro.clone();
                        p.aba = aba_inicial;
                        if aba_inicial == Aba::Formacao {
                            p.animacao_previa = 0.25;
                        }
                        if roteiro {
                            p.sel = Some(0);
                        }
                        if relaxado {
                            p.pular_checagens = vec!["conferencia", "bateria", "carga"];
                        }
                        p
                    });
                    window.focus(&v.read(cx).foco);
                    let fechar = v.clone();
                    window.on_window_should_close(cx, move |_, cx| {
                        fechar.update(cx, |p, cx| p.pedir_fechar(cx))
                    });
                    v
                },
            )
            .unwrap();
            cx.on_window_closed(|cx| cx.quit()).detach();
            cx.activate(true);
        });
}
