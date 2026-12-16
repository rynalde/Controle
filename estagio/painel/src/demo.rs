//! Fonte de demonstração (`--demo`): três drones fictícios com os mesmos eventos da ponte, para montar e fotografar o
//! painel sem Python. Modelo cinemático simples (o alvo puxa a posição; a inclinação segue a aceleração), baterias
//! descarregando, o cf2 perdendo a estação 2 de vez em quando. Nada aqui é dado: valores de exemplo.

use crate::estado::*;
use crate::ponte::{Entrada, Fonte};
use std::collections::VecDeque;
use std::time::Instant;

const DT: f64 = 0.01; // s, passo do modelo
const PERIODO_ESTADO: f64 = 0.05; // s, 20 Hz como a ponte
const G: f64 = 9.81;

pub const LIMITES: Limites = Limites {
    altura: 0.5,
    altura_min: 0.2,
    altura_max: 0.7,
    desvio_max: 0.2,
    bateria_min: 3.8,
    bateria_critica: 3.15,
};

#[derive(Clone, Copy, Debug, PartialEq)]
enum Tarefa {
    Conexao {
        fim: f64,
    },
    Prevoo {
        fim: f64,
    },
    Helices {
        ini: f64,
    },
    /// pré-voo até `decola`, depois subida e hover até `pousar`
    Voo {
        decola: f64,
    },
    Formacao,
    Pouso,
    /// geometria, conferência: os passos esperam o painel responder
    Mapa(&'static str),
}

impl Tarefa {
    fn nome(&self) -> &'static str {
        match self {
            Tarefa::Conexao { .. } => "conexão",
            Tarefa::Prevoo { .. } => "pré-voo",
            Tarefa::Helices { .. } => "hélices",
            Tarefa::Voo { .. } => "voo",
            Tarefa::Formacao => "formação",
            Tarefa::Pouso => "pouso",
            Tarefa::Mapa(n) => n,
        }
    }
}

struct FormacaoDemo {
    trajetoria: String,
    forma: String,
    indices: Vec<usize>,
    trilhas: Vec<Vec<V3>>,
    centroide: Vec<V3>,
    centro_area: Option<V3>,
    area: [f64; 2],
    duracao: f64,
    inicio: f64,
    decolagem_fim: f64,
    fase: &'static str,
    altura: f64,
    /// acumuladores para métricas finais
    soma_err2: Vec<f64>,
    soma_geo2: f64,
    max_geo: f64,
    min_dist: f64,
    amostras: usize,
}

struct D {
    nome: String,
    uri: String,
    conectado: bool,
    tarefa: Option<Tarefa>,
    pos: V3,
    vel: V3,
    att: V3,
    alvo: Option<V3>,
    origem: V3,
    altura: f64,
    sem_bateria: bool,
    /// tensão em repouso; a leitura cai sob carga
    base: f64,
    voando: bool,
    travado: bool,
    motores: [f64; 4],
    /// problemas do mapa do drone frente ao da sala
    mapa: Vec<String>,
    /// passos que faltam (texto, opções, número) e o que espera resposta
    passos: VecDeque<(String, Vec<Opcao>, bool)>,
    pergunta: Option<Pergunta>,
    n_pergunta: u64,
}

fn op(valor: &str, rotulo: &str, primario: bool) -> Opcao {
    Opcao {
        valor: valor.into(),
        rotulo: rotulo.into(),
        primario,
    }
}

pub struct Demo {
    t: f64,
    relogio: Instant,
    prox_estado: f64,
    fila: VecDeque<Entrada>,
    d: Vec<D>,
    roteiro: VecDeque<(f64, Comando)>,
    semente: u64,
    saindo: bool,
    acabou: bool,
    mapa_sala: MapaSala,
    formacao: Option<FormacaoDemo>,
}

impl Demo {
    /// `roteiro`: uma sessão encenada para fotografar o painel: o cf1 decola, anda e pousa, o cf2 faz o pré-voo, o cf3
    /// conecta, testa as hélices e leva um corte.
    pub fn novo(roteiro: bool) -> Self {
        let spawn = [[0.4, 0.0, 0.0], [-0.2, 0.35, 0.0], [-0.2, -0.35, 0.0]];
        let base = [4.06, 3.93, 3.84];
        let d: Vec<D> = (0..3)
            .map(|i| D {
                nome: format!("cf{}", i + 1),
                uri: format!("radio://0/80/2M/E7E7E7E70{}", [2, 3, 1][i]),
                conectado: i < 2,
                tarefa: None,
                pos: spawn[i],
                vel: [0.0; 3],
                att: [0.0, 0.0, [0.02, -0.04, 0.05][i]],
                alvo: None,
                origem: spawn[i],
                altura: LIMITES.altura,
                sem_bateria: false,
                base: base[i],
                voando: false,
                travado: false,
                motores: [0.0; 4],
                mapa: if i == 2 {
                    vec!["a geometria no drone difere do mapa_sala.yaml".into()]
                } else {
                    vec![]
                },
                passos: VecDeque::new(),
                pergunta: None,
                n_pergunta: 0,
            })
            .collect();
        let mut s = Demo {
            t: 0.0,
            relogio: Instant::now(),
            prox_estado: 0.0,
            fila: VecDeque::new(),
            d,
            roteiro: VecDeque::new(),
            semente: 0x2545_f491_4f6c_dd1d,
            saindo: false,
            acabou: false,
            mapa_sala: MapaSala {
                existe: true,
                pendente: Some(
                    "o mapa tem 39 h (vale 12 h): refaça a geometria (ou confira com trena)".into(),
                ),
                conferido_em: None,
                metodo: None,
                validade_h: Some(12.0),
                eixo_x: Some(1.0),
                distancia: Some(0.5),
            },
            formacao: None,
        };
        let drones =
            s.d.iter()
                .map(|d| DroneInfo {
                    nome: d.nome.clone(),
                    uri: d.uri.clone(),
                })
                .collect();
        s.ev(Evento::Pronto {
            modo: "demo".into(),
            drones,
            limites: LIMITES,
            limites_formacao: LimitesFormacao::default(),
            trajetorias: ["hover", "circulo", "oito", "waypoints"]
                .into_iter()
                .map(String::from)
                .collect(),
            radio_presente: None,
            radios: vec![],
        });
        s.ev(Evento::Estacoes {
            estacoes: estacoes_da_sala(),
        });
        s.log(
            None,
            Nivel::Info,
            "demonstração: drones fictícios, nada sai pelo rádio",
        );
        s.ev(Evento::Bateria {
            drone: "cf3".into(),
            vbat: Some(3.84),
        });
        let m = s.mapa_sala.clone();
        s.ev(Evento::Mapa(m));
        if roteiro {
            let cf = |n: &str| n.to_string();
            s.roteiro = VecDeque::from([
                (
                    0.3,
                    Comando::Decolar {
                        drone: cf("cf1"),
                        altura: 0.5,
                        testar_helices: false,
                        sem_conferencia: false,
                        sem_bateria: false,
                        pular_checagens: vec![],
                    },
                ),
                (
                    6.5,
                    Comando::Mover {
                        drone: cf("cf1"),
                        dx: 0.1,
                        dy: 0.0,
                        dz: 0.0,
                    },
                ),
                (
                    8.0,
                    Comando::Mover {
                        drone: cf("cf1"),
                        dx: 0.0,
                        dy: 0.1,
                        dz: 0.0,
                    },
                ),
                (
                    9.0,
                    Comando::Prevoo {
                        drone: cf("cf2"),
                        sem_conferencia: false,
                        sem_bateria: false,
                        pular_checagens: vec![],
                    },
                ),
                (4.0, Comando::Conectar { drone: cf("cf3") }),
                (8.5, Comando::Helices { drone: cf("cf3") }),
                (18.0, Comando::Pousar { drone: cf("cf1") }),
                (26.0, Comando::Cortar { drone: cf("cf3") }),
            ]);
            s.roteiro
                .make_contiguous()
                .sort_by(|a, b| a.0.total_cmp(&b.0));
        }
        s
    }

    fn ev(&mut self, e: Evento) {
        self.fila.push_back(Entrada::Ev(e));
    }

    fn log(&mut self, drone: Option<usize>, nivel: Nivel, texto: impl Into<String>) {
        let drone = drone.map(|i| self.d[i].nome.clone());
        self.ev(Evento::Log {
            drone,
            nivel,
            texto: texto.into(),
        });
    }

    fn ruido(&mut self) -> f64 {
        // xorshift, −1..1
        self.semente ^= self.semente << 13;
        self.semente ^= self.semente >> 7;
        self.semente ^= self.semente << 17;
        (self.semente >> 11) as f64 / (1u64 << 52) as f64 - 1.0
    }

    fn indice(&mut self, nome: &str) -> Option<usize> {
        let i = self.d.iter().position(|d| d.nome == nome);
        if i.is_none() {
            self.log(None, Nivel::Erro, format!("drone desconhecido: {nome}"));
        }
        i
    }

    /// Recusa com aviso se o drone não está conectado e livre.
    fn livre(&mut self, i: usize) -> bool {
        if !self.d[i].conectado {
            self.log(Some(i), Nivel::Aviso, "não está conectado");
            return false;
        }
        if let Some(t) = self.d[i].tarefa {
            self.log(
                Some(i),
                Nivel::Aviso,
                format!("ocupado ({}): comando recusado", t.nome()),
            );
            return false;
        }
        true
    }

    fn comecar_mapa(
        &mut self,
        i: usize,
        nome: &'static str,
        passos: Vec<(String, Vec<Opcao>, bool)>,
    ) {
        let d = &mut self.d[i];
        d.tarefa = Some(Tarefa::Mapa(nome));
        d.passos = passos.into();
        self.proxima_pergunta(i);
    }

    fn proxima_pergunta(&mut self, i: usize) {
        let d = &mut self.d[i];
        d.pergunta = d.passos.pop_front().map(|(texto, opcoes, numero)| {
            d.n_pergunta += 1;
            Pergunta {
                id: d.n_pergunta,
                texto,
                opcoes,
                numero,
            }
        });
        if d.pergunta.is_none() {
            let nome = d.tarefa.map(|t| t.nome());
            d.tarefa = None;
            if nome == Some("conferência") {
                self.mapa_sala.pendente = None;
                self.mapa_sala.conferido_em = Some("2026-12-07T18:40:00+00:00".into());
                self.mapa_sala.metodo = Some("trena".into());
                let m = self.mapa_sala.clone();
                self.ev(Evento::Mapa(m));
                self.log(
                    Some(i),
                    Nivel::Info,
                    "conferência aprovada: o mapa da sala vale para voar por 12 h",
                );
            }
        }
    }

    fn responder_mapa(&mut self, i: usize, valor: String) {
        let Some(p) = self.d[i].pergunta.clone() else {
            return;
        };
        if p.texto.starts_with("Gravar") {
            if valor != "s" {
                self.d[i].passos.clear();
                self.d[i].pergunta = None;
                self.d[i].tarefa = None;
                self.log(Some(i), Nivel::Erro, "Nada foi gravado.");
                return;
            }
            self.log(
                Some(i),
                Nivel::Info,
                "   estação 1: (+0.68, +0.72, +2.63) m",
            );
            self.log(
                Some(i),
                Nivel::Info,
                "   estação 2: (-0.75, -0.69, +2.60) m",
            );
            self.log(Some(i), Nivel::Info, "Geometria gravada no drone, conferida e salva em mapa_sala.yaml. Mapa aceito pelo pré-voo por 12 h (a conferência com trena é opcional).");
            for (j, d) in self.d.iter_mut().enumerate() {
                d.mapa = if j == i {
                    vec![]
                } else {
                    vec!["a geometria no drone difere do mapa_sala.yaml".into()]
                };
            }
            self.mapa_sala.pendente = None;
            self.mapa_sala.conferido_em = Some("2026-12-07T18:30:00+00:00".into());
            self.mapa_sala.metodo = Some("geometria simples".into());
            let m = self.mapa_sala.clone();
            self.ev(Evento::Mapa(m));
        } else if p.numero {
            if !valor.is_empty() {
                self.log(
                    Some(i),
                    Nivel::Info,
                    format!("caixa de {valor} cm: o z também é conferido"),
                );
            }
        } else if valor == "f" {
            let grupo = p.texto.split(',').next().unwrap_or("").to_string();
            self.d[i].passos.retain(|(t, _, _)| !t.starts_with(&grupo));
        } else if p.texto.contains("parado") {
            let e = 0.8 + 0.6 * self.ruido().abs();
            self.log(
                Some(i),
                Nivel::Info,
                format!("    erro {e:.1} cm  variação 0.2 cm  2 estações  ok"),
            );
        } else {
            self.log(
                Some(i),
                Nivel::Info,
                "    ok: estação 1 (50 amostras), estação 2 (50 amostras)",
            );
        }
        self.proxima_pergunta(i);
    }

    fn vbat(&self, i: usize) -> f64 {
        let d = &self.d[i];
        let carga = if d.voando {
            0.22
        } else {
            d.motores.iter().sum::<f64>() * 0.1
        };
        d.base - carga
    }

    pub fn comando(&mut self, c: &Comando) {
        match c {
            Comando::Conectar { drone } => {
                let Some(i) = self.indice(drone) else { return };
                if self.d[i].conectado {
                    self.log(Some(i), Nivel::Aviso, "já está conectado");
                } else if self.d[i].tarefa.is_none() {
                    self.d[i].tarefa = Some(Tarefa::Conexao { fim: self.t + 1.2 });
                    let uri = self.d[i].uri.clone();
                    self.log(Some(i), Nivel::Info, format!("conectando em {uri}"));
                }
            }
            Comando::Desconectar { drone } => {
                let Some(i) = self.indice(drone) else { return };
                if self.livre(i) && !self.d[i].voando {
                    let d = &mut self.d[i];
                    d.conectado = false;
                    d.travado = false; // na demo, desconectar faz as vezes de reiniciar o drone
                    self.log(Some(i), Nivel::Info, "desconectado");
                }
            }
            Comando::Baterias => {
                for i in 0..self.d.len() {
                    let v = self.vbat(i);
                    let nome = self.d[i].nome.clone();
                    self.ev(Evento::Bateria {
                        drone: nome,
                        vbat: Some(v),
                    });
                    self.log(Some(i), Nivel::Info, format!("bateria {v:.2} V"));
                }
            }
            Comando::Prevoo {
                drone, sem_bateria, ..
            } => {
                let Some(i) = self.indice(drone) else { return };
                if self.livre(i) {
                    self.d[i].sem_bateria = *sem_bateria;
                    self.d[i].tarefa = Some(Tarefa::Prevoo { fim: self.t + 2.5 });
                    self.log(Some(i), Nivel::Info, "-- pré-voo (motores desligados)");
                }
            }
            Comando::Helices { drone } => {
                let Some(i) = self.indice(drone) else { return };
                if self.livre(i) {
                    self.d[i].tarefa = Some(Tarefa::Helices { ini: self.t });
                    self.log(
                        Some(i),
                        Nivel::Info,
                        "girando os motores um a um (mãos longe) ...",
                    );
                }
            }
            Comando::Decolar {
                drone,
                altura,
                sem_bateria,
                ..
            } => {
                let Some(i) = self.indice(drone) else { return };
                if !self.livre(i) {
                    return;
                }
                if self.d[i].travado {
                    self.log(
                        Some(i),
                        Nivel::Erro,
                        "travado depois do corte: reinicie o drone (desconectar e conectar)",
                    );
                    return;
                }
                let d = &mut self.d[i];
                d.altura = altura.clamp(LIMITES.altura_min, LIMITES.altura_max);
                d.sem_bateria = *sem_bateria;
                d.origem = d.pos;
                d.tarefa = Some(Tarefa::Voo {
                    decola: self.t + 2.0,
                });
                let h = d.altura;
                self.log(
                    Some(i),
                    Nivel::Info,
                    format!("-- hover a {h:.2} m: pré-voo"),
                );
            }
            Comando::Mover { drone, dx, dy, dz } => {
                let Some(i) = self.indice(drone) else { return };
                let d = &mut self.d[i];
                let (Some(a), true) = (
                    d.alvo,
                    d.voando && matches!(d.tarefa, Some(Tarefa::Voo { .. })),
                ) else {
                    self.log(Some(i), Nivel::Aviso, "não está em hover: mover recusado");
                    return;
                };
                let mut n = [a[0] + dx, a[1] + dy, a[2] + dz];
                let o = d.origem;
                let (ex, ey) = (n[0] - o[0], n[1] - o[1]);
                let r = ex.hypot(ey);
                let mut limitou = false;
                if r > LIMITES.desvio_max {
                    n[0] = o[0] + ex * LIMITES.desvio_max / r;
                    n[1] = o[1] + ey * LIMITES.desvio_max / r;
                    limitou = true;
                }
                let z = n[2].clamp(o[2] + LIMITES.altura_min, o[2] + LIMITES.altura_max);
                limitou |= z != n[2];
                n[2] = z;
                d.alvo = Some(n);
                if limitou {
                    self.log(Some(i), Nivel::Aviso, "alvo limitado ao envelope");
                }
            }
            Comando::Pousar { drone } => {
                let Some(i) = self.indice(drone) else { return };
                self.pousar(i);
            }
            Comando::Cortar { drone } => {
                let Some(i) = self.indice(drone) else { return };
                self.cortar(i);
            }
            Comando::PousarTodos => {
                let voando: Vec<usize> = (0..self.d.len()).filter(|&i| self.em_voo(i)).collect();
                if voando.is_empty() {
                    self.log(None, Nivel::Info, "pousar todos: nenhum drone em voo");
                }
                for i in voando {
                    self.pousar(i);
                }
            }
            Comando::CortarTodos => {
                for i in 0..self.d.len() {
                    if self.d[i].conectado {
                        self.cortar(i);
                    }
                }
            }
            Comando::Geometria {
                drone,
                simples,
                eixo_x,
            } => {
                let Some(i) = self.indice(drone) else { return };
                if !self.livre(i) {
                    return;
                }
                let medir = || vec![op("", "Medir", true)];
                let ou_terminar = || vec![op("", "Medir", true), op("f", "Terminar", false)];
                let gravar = (
                    String::from("Gravar no drone e como mapa da sala?"),
                    vec![op("s", "Gravar", true), op("n", "Não gravar", false)],
                    false,
                );
                let passos: Vec<(String, Vec<Opcao>, bool)> = if *simples {
                    self.log(Some(i), Nivel::Info, "Geometria simples: o drone na origem define a sala (onde ele está é (0, 0, 0), o nariz é o +x).");
                    vec![
                        ("Drone na origem, nariz para +x".into(), medir(), false),
                        gravar,
                    ]
                } else {
                    self.log(Some(i), Nivel::Info, format!("Marque no chão, com trena: a ORIGEM e um ponto a {eixo_x:.2} m em +x (o +x da sala)."));
                    vec![
                        ("[1/4] Drone na ORIGEM".into(), medir(), false),
                        (format!("[2/4] Drone a {eixo_x:.2} m em +x"), medir(), false),
                        ("[3/4] Plano do chão, ponto 1 no chão: fora do eixo X (ex.: em +y e em −y, longe da origem)".into(), medir(), false),
                        ("[3/4] Plano do chão, ponto 2 no chão: fora do eixo X (ex.: em +y e em −y, longe da origem)".into(), ou_terminar(), false),
                        ("[3/4] Plano do chão, ponto 3 no chão: fora do eixo X (ex.: em +y e em −y, longe da origem)".into(), ou_terminar(), false),
                        ("[4/4] Opcional, ponto 1 no espaço: drone parado acima do chão (caixa, suporte), em lugares variados".into(), ou_terminar(), false),
                        ("[4/4] Opcional, ponto 2 no espaço: drone parado acima do chão (caixa, suporte), em lugares variados".into(), ou_terminar(), false),
                        gravar,
                    ]
                };
                self.comecar_mapa(i, "geometria", passos);
            }
            Comando::Conferir { drone } => {
                let Some(i) = self.indice(drone) else { return };
                if !self.livre(i) {
                    return;
                }
                if !self.d[i].mapa.is_empty() {
                    self.log(
                        Some(i),
                        Nivel::Erro,
                        "O mapa do drone não é o da sala; conferir não adianta.",
                    );
                    return;
                }
                self.log(Some(i), Nivel::Info, "Marque no chão, com trena: a origem, 50 cm em +x e 50 cm em +y. Motores desligados.");
                let medir = || vec![op("", "Medir", true)];
                self.comecar_mapa(
                    i,
                    "conferência",
                    vec![
                        (
                            "Altura de uma caixa em cm, para conferir o z (opcional)".into(),
                            vec![op("", "Pular", false)],
                            true,
                        ),
                        (
                            "[1/3] Drone na origem, nariz para +x, parado".into(),
                            medir(),
                            false,
                        ),
                        (
                            "[2/3] Drone a 50 cm em +x, nariz para +x, parado".into(),
                            medir(),
                            false,
                        ),
                        (
                            "[3/3] Drone a 50 cm em +y, nariz para +x, parado".into(),
                            medir(),
                            false,
                        ),
                    ],
                );
            }
            Comando::CopiarMapa { drone } => {
                let Some(i) = self.indice(drone) else { return };
                if self.livre(i) {
                    self.d[i].mapa.clear();
                    self.log(Some(i), Nivel::Info, "   mapa da sala gravado e conferido.");
                }
            }
            Comando::Responder { drone, id, valor } => {
                let Some(i) = self.indice(drone) else { return };
                if self.d[i].pergunta.as_ref().is_none_or(|p| p.id != *id) {
                    self.log(
                        Some(i),
                        Nivel::Aviso,
                        "resposta para um passo que já passou",
                    );
                    return;
                }
                self.responder_mapa(i, valor.clone());
            }
            Comando::Cancelar { drone } => {
                let Some(i) = self.indice(drone) else { return };
                if matches!(self.d[i].tarefa, Some(Tarefa::Mapa(_))) {
                    let d = &mut self.d[i];
                    d.tarefa = None;
                    d.passos.clear();
                    d.pergunta = None;
                    self.log(
                        Some(i),
                        Nivel::Erro,
                        "cancelado no painel; nada foi gravado",
                    );
                }
            }
            Comando::PreviaFormacao {
                id,
                trajetoria,
                forma,
                espacamento,
                rotacao,
                altura,
                escala,
                velocidade,
                area,
                centro_area,
                drones,
                pontos_formacao,
                ..
            } => {
                let p = self.calcular_previa(
                    *id,
                    trajetoria,
                    forma,
                    *espacamento,
                    *rotacao,
                    *altura,
                    *escala,
                    *velocidade,
                    *area,
                    *centro_area,
                    drones,
                    pontos_formacao.as_deref(),
                );
                self.ev(Evento::PreviaFormacao(p));
            }
            Comando::Formacao {
                trajetoria,
                forma,
                espacamento,
                rotacao,
                altura,
                escala,
                velocidade,
                area,
                centro_area,
                pontos_formacao,
                drones,
                ..
            } => {
                self.iniciar_formacao(
                    trajetoria,
                    forma,
                    *espacamento,
                    *rotacao,
                    *altura,
                    *escala,
                    *velocidade,
                    *area,
                    *centro_area,
                    pontos_formacao.as_deref(),
                    drones.as_deref(),
                );
            }
            Comando::Sair => {
                self.saindo = true;
                self.log(None, Nivel::Info, "encerrando: pousa quem estiver voando");
                for i in 0..self.d.len() {
                    if self.em_voo(i) {
                        self.pousar(i);
                    }
                }
            }
        }
    }

    fn em_voo(&self, i: usize) -> bool {
        matches!(
            self.d[i].tarefa,
            Some(Tarefa::Voo { .. } | Tarefa::Formacao)
        ) || self.d[i].voando
    }

    fn pousar(&mut self, i: usize) {
        if let Some(f) = &self.formacao {
            if f.indices.contains(&i) {
                let indices = f.indices.clone();
                self.formacao = None;
                for j in indices {
                    if self.d[j].voando {
                        self.d[j].tarefa = Some(Tarefa::Pouso);
                    } else {
                        self.d[j].tarefa = None;
                    }
                }
                self.log(
                    None,
                    Nivel::Info,
                    "formação interrompida: pousando todos os drones",
                );
                return;
            }
        }
        let d = &mut self.d[i];
        let tarefa = d.tarefa;
        match tarefa {
            Some(Tarefa::Voo { .. }) if d.voando => {
                d.tarefa = Some(Tarefa::Pouso);
                self.log(Some(i), Nivel::Info, "POUSAR pedido");
            }
            Some(Tarefa::Voo { .. }) => {
                d.tarefa = None;
                self.log(Some(i), Nivel::Info, "decolagem cancelada no pré-voo");
            }
            Some(Tarefa::Pouso) => {}
            _ => self.log(Some(i), Nivel::Aviso, "não está voando"),
        }
    }

    fn cortar(&mut self, i: usize) {
        if let Some(f) = &self.formacao {
            if f.indices.contains(&i) {
                let outros: Vec<usize> = f.indices.iter().copied().filter(|&j| j != i).collect();
                self.formacao = None;
                for j in outros {
                    if self.d[j].voando {
                        self.d[j].tarefa = Some(Tarefa::Pouso);
                    } else {
                        self.d[j].tarefa = None;
                    }
                }
            }
        }
        let d = &mut self.d[i];
        if !d.conectado {
            self.log(Some(i), Nivel::Aviso, "não está conectado");
            return;
        }
        let no_ar = d.voando || d.motores.iter().any(|&m| m > 0.0);
        d.voando = false;
        d.alvo = None;
        d.motores = [0.0; 4];
        if !matches!(d.tarefa, Some(Tarefa::Conexao { .. })) {
            d.tarefa = None;
        }
        d.travado = true;
        let texto = if no_ar {
            "MOTORES CORTADOS (parada de emergência)"
        } else {
            "parada de emergência (motores já parados)"
        };
        self.log(Some(i), Nivel::Erro, texto);
    }

    // ------------------------------------------------------------------------ formação (prévia + voo demo)
    #[allow(clippy::too_many_arguments)]
    fn calcular_previa(
        &self,
        id: u64,
        trajetoria: &str,
        forma: &str,
        espacamento: f64,
        rotacao: f64,
        altura: f64,
        escala: f64,
        velocidade: f64,
        area: [f64; 2],
        centro_area: Option<[f64; 2]>,
        nomes: &[String],
        pontos_formacao: Option<&[[f64; 4]]>,
    ) -> PreviaFormacao {
        let mut resp = PreviaFormacao {
            id,
            nominal: true,
            centro: None,
            partida: None,
            drones: nomes.to_vec(),
            trilhas: vec![],
            centroide: vec![],
            waypoints: vec![],
            duracao: None,
            distancia_min: None,
            area_usada: None,
            erro: None,
        };
        let n = nomes.len();
        if !(2..=3).contains(&n) {
            resp.erro = Some("A prévia precisa de dois ou três drones.".into());
            return resp;
        }
        let forma_medida = forma == "posicao_inicial";
        let d_nominal = if forma_medida {
            deslocamentos_demo(n, "triangulo", LimitesFormacao::default().espacamento, 0.0)
        } else {
            deslocamentos_demo(n, forma, espacamento, rotacao)
        };
        let indices: Vec<Option<usize>> = nomes
            .iter()
            .map(|nm| self.d.iter().position(|x| x.nome == *nm))
            .collect();
        let todos_conectados = indices
            .iter()
            .all(|o| o.is_some_and(|i| self.d[i].conectado && !self.d[i].voando));
        let p_ini: Vec<V3> = if todos_conectados {
            resp.nominal = false;
            indices.iter().map(|o| self.d[o.unwrap()].pos).collect()
        } else {
            d_nominal.clone()
        };
        let centro = media_v3(&p_ini);
        resp.partida = Some(centro);
        let area_xy = centro_area.unwrap_or([centro[0], centro[1]]);
        let d_alvo = if forma_medida {
            p_ini
                .iter()
                .map(|p| [p[0] - centro[0], p[1] - centro[1], 0.0])
                .collect()
        } else {
            d_nominal
        };
        resp.centro = Some([area_xy[0], area_xy[1], centro[2]]);

        let lim = LimitesFormacao::default();
        let semieixos = [area[0] / 2.0, area[1] / 2.0];
        let limites = [
            semieixos[0] - lim.folga_borda,
            semieixos[1] - lim.folga_borda,
        ];
        let mut erro: Option<String> = None;
        if area[0] <= lim.area_min
            || area[1] <= lim.area_min
            || area[0] > lim.area_max + 1e-9
            || area[1] > lim.area_max + 1e-9
        {
            erro = Some(format!(
                "Cada dimensão deve ficar entre {:.0} e {:.0} cm.",
                lim.area_min * 100.0,
                lim.area_max * 100.0
            ));
        }
        if erro.is_none() && (altura < lim.altura_min - 1e-9 || altura > lim.altura_max + 1e-9) {
            erro = Some(format!(
                "Altura deve ficar entre {:.0} e {:.0} cm.",
                lim.altura_min * 100.0,
                lim.altura_max * 100.0
            ));
        }
        let mut separacao_solo = f64::INFINITY;
        let mut par = (0, 1);
        for i in 0..n {
            for j in (i + 1)..n {
                let dist = (p_ini[i][0] - p_ini[j][0]).hypot(p_ini[i][1] - p_ini[j][1]);
                if dist < separacao_solo {
                    separacao_solo = dist;
                    par = (i, j);
                }
            }
        }
        if erro.is_none() && separacao_solo < lim.d_seg - 1e-6 {
            erro = Some(format!(
                "{} e {} a {:.0} cm no chão. Afaste-os para pelo menos {:.0} cm.",
                nomes[par.0],
                nomes[par.1],
                separacao_solo * 100.0,
                lim.d_seg * 100.0
            ));
        }
        if erro.is_none() && dist_min_slice(&d_alvo) < lim.d_seg - 1e-6 {
            erro = Some(format!(
                "Espaçamento abaixo do mínimo de segurança ({:.0} cm).",
                lim.d_seg * 100.0
            ));
        }

        let vel = velocidade.clamp(0.4, 1.6);
        let (trilhas, centroide, wps, duracao) = if let Some(pts) = pontos_formacao {
            if pts.is_empty() {
                erro = Some("Informe ao menos um waypoint da formação.".into());
                (vec![], vec![], vec![], 0.0)
            } else {
                gerar_pontos_formacao_demo(&p_ini, &d_alvo, centro, altura, vel, pts)
            }
        } else {
            let (base, dur) = trajetoria_centroide_demo(trajetoria, vel);
            let deslocamentos = d_alvo.iter().fold(
                [[f64::INFINITY, f64::NEG_INFINITY]; 2],
                |mut extremos, p| {
                    for k in 0..2 {
                        extremos[k][0] = extremos[k][0].min(p[k]);
                        extremos[k][1] = extremos[k][1].max(p[k]);
                    }
                    extremos
                },
            );
            let folga =
                [0, 1].map(|k| 2.0 * limites[k] - (deslocamentos[k][1] - deslocamentos[k][0]));
            let mut melhor = (base.clone(), 0.0, f64::INFINITY);
            for giro in 0..4 {
                let mut candidato: Vec<_> = base
                    .iter()
                    .map(|&[x, y]| match giro {
                        0 => [x, y],
                        1 => [y, -x],
                        2 => [-y, x],
                        _ => [-x, -y],
                    })
                    .collect();
                let mut limites_base = [[f64::INFINITY, f64::NEG_INFINITY]; 2];
                for p in &candidato {
                    for k in 0..2 {
                        limites_base[k][0] = limites_base[k][0].min(p[k]);
                        limites_base[k][1] = limites_base[k][1].max(p[k]);
                    }
                }
                let mut fator = 1.0_f64;
                for k in 0..2 {
                    let largura = limites_base[k][1] - limites_base[k][0];
                    if largura > 1e-9 {
                        fator = fator.min(folga[k] / largura);
                    }
                }
                if trajetoria != "hover" {
                    for p in &mut candidato {
                        for k in 0..2 {
                            let meio_rota = (limites_base[k][0] + limites_base[k][1]) / 2.0;
                            let meio_drones = (deslocamentos[k][0] + deslocamentos[k][1]) / 2.0;
                            p[k] = area_xy[k] - centro[k] - meio_drones
                                + (p[k] - meio_rota) * fator * escala.clamp(0.1, 1.0);
                        }
                    }
                }
                let distancia = candidato.first().map_or(0.0, |p| p[0].hypot(p[1]));
                if fator > melhor.1 + 1e-9
                    || ((fator - melhor.1).abs() <= 1e-9 && distancia < melhor.2 - 1e-9)
                {
                    melhor = (candidato, fator, distancia);
                }
            }
            if erro.is_none() && (melhor.1 == 0.0 || folga.iter().any(|&m| m < -1e-9)) {
                erro = Some(
                    "A área livre é pequena demais para esta formação com a folga de borda.".into(),
                );
            }
            gerar_preset_demo(&p_ini, &d_alvo, centro, altura, &melhor.0, dur)
        };

        if !trilhas.is_empty() && !trilhas[0].is_empty() {
            let m = trilhas[0].len();
            let mut dmin = separacao_solo;
            let mut xmin = f64::INFINITY;
            let mut xmax = f64::NEG_INFINITY;
            let mut ymin = f64::INFINITY;
            let mut ymax = f64::NEG_INFINITY;
            let mut fora = false;
            for k in 0..m {
                for i in 0..n {
                    let p = trilhas[i][k];
                    xmin = xmin.min(p[0]);
                    xmax = xmax.max(p[0]);
                    ymin = ymin.min(p[1]);
                    ymax = ymax.max(p[1]);
                    if (p[0] - area_xy[0]).abs() > limites[0] + 1e-6
                        || (p[1] - area_xy[1]).abs() > limites[1] + 1e-6
                    {
                        fora = true;
                    }
                    for j in (i + 1)..n {
                        let q = trilhas[j][k];
                        let dist =
                            ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2))
                                .sqrt();
                        dmin = dmin.min(dist);
                    }
                }
            }
            resp.distancia_min = Some(dmin * 100.0);
            resp.area_usada = Some([(xmax - xmin) * 100.0, (ymax - ymin) * 100.0]);
            if erro.is_none() && fora {
                erro = Some("A trajetória ultrapassa a área livre com a folga de borda.".into());
            }
            if erro.is_none() && dmin < lim.d_seg - 1e-4 {
                erro = Some(format!(
                    "A trajetória aproxima os drones a {:.0} cm (mínimo {:.0} cm).",
                    dmin * 100.0,
                    lim.d_seg * 100.0
                ));
            }
        }
        resp.trilhas = trilhas;
        resp.centroide = centroide;
        resp.waypoints = wps;
        resp.duracao = Some(duracao);
        resp.erro = erro;
        resp
    }

    #[allow(clippy::too_many_arguments)]
    fn iniciar_formacao(
        &mut self,
        trajetoria: &str,
        forma: &str,
        espacamento: f64,
        rotacao: f64,
        altura: f64,
        escala: f64,
        velocidade: f64,
        area: [f64; 2],
        centro_area: Option<[f64; 2]>,
        pontos_formacao: Option<&[[f64; 4]]>,
        drones: Option<&[String]>,
    ) {
        if self.formacao.is_some() {
            self.log(None, Nivel::Aviso, "formação: já voando");
            return;
        }
        let indices: Vec<usize> = (0..self.d.len()).filter(|&i| self.d[i].conectado).collect();
        if !(2..=3).contains(&indices.len()) {
            self.log(None, Nivel::Aviso, "formação: conecte 2 ou 3 drones livres");
            return;
        }
        if indices
            .iter()
            .any(|&i| self.d[i].tarefa.is_some() || self.d[i].voando || self.d[i].travado)
        {
            self.log(
                None,
                Nivel::Aviso,
                "formação: há drones ocupados ou travados",
            );
            return;
        }
        let nomes: Vec<String> = indices.iter().map(|&i| self.d[i].nome.clone()).collect();
        if drones.is_some_and(|esperados| esperados != nomes) {
            self.log(
                None,
                Nivel::Aviso,
                "formação: os drones selecionados precisam estar conectados e livres",
            );
            return;
        }
        let prev = self.calcular_previa(
            0,
            trajetoria,
            forma,
            espacamento,
            rotacao,
            altura,
            escala,
            velocidade,
            area,
            centro_area,
            &nomes,
            pontos_formacao,
        );
        if let Some(e) = prev.erro {
            self.log(None, Nivel::Erro, format!("formação recusada: {e}"));
            return;
        }
        for &i in &indices {
            self.d[i].origem = self.d[i].pos;
            self.d[i].tarefa = Some(Tarefa::Formacao);
            self.d[i].voando = true;
            self.d[i].alvo = Some([self.d[i].pos[0], self.d[i].pos[1], altura]);
        }
        let duracao = prev.duracao.unwrap_or(8.0).max(1.0);
        self.ev(Evento::Referencia {
            caminho: prev.centroide.clone(),
        });
        let n = indices.len();
        self.formacao = Some(FormacaoDemo {
            trajetoria: trajetoria.into(),
            forma: forma.into(),
            indices,
            trilhas: prev.trilhas,
            centroide: prev.centroide,
            centro_area: prev.centro,
            area,
            duracao,
            inicio: self.t,
            decolagem_fim: self.t + 2.2,
            fase: "decolagem",
            altura,
            soma_err2: vec![0.0; n],
            soma_geo2: 0.0,
            max_geo: 0.0,
            min_dist: f64::INFINITY,
            amostras: 0,
        });
        self.log(
            None,
            Nivel::Info,
            format!("formação demo '{forma}' · trajetória '{trajetoria}' ({duracao:.1} s)"),
        );
    }

    fn passo_formacao(&mut self) {
        let Some(mut f) = self.formacao.take() else {
            return;
        };
        if self.t < f.decolagem_fim {
            f.fase = "decolagem";
            for &i in &f.indices {
                self.d[i].alvo = Some([self.d[i].origem[0], self.d[i].origem[1], f.altura]);
            }
            self.formacao = Some(f);
            return;
        }
        let tau = self.t - f.decolagem_fim;
        if tau >= f.duracao {
            // concluiu a trajetória: emite resultado e pousa todos
            let n = f.indices.len();
            let am = f.amostras.max(1) as f64;
            let n_pares = (n * (n - 1) / 2).max(1) as f64;
            let rms: Vec<Option<f64>> = f
                .soma_err2
                .iter()
                .map(|&s| Some((s / am).sqrt() * 100.0))
                .collect();
            let formacao_rms = (f.soma_geo2 / (am * n_pares)).sqrt() * 100.0;
            let formacao_max = f.max_geo * 100.0;
            let distancia_min = f.min_dist * 100.0;
            let drones: Vec<String> = f.indices.iter().map(|&i| self.d[i].nome.clone()).collect();
            for &i in &f.indices {
                self.d[i].tarefa = Some(Tarefa::Pouso);
            }
            self.ev(Evento::Formacao(ResultadoFormacao {
                trajetoria: f.trajetoria,
                forma: Some(f.forma),
                drones,
                rms,
                formacao_rms: Some(formacao_rms),
                formacao_max: Some(formacao_max),
                distancia_min: Some(distancia_min),
                amostras: f.amostras,
                atraso_ms: None,
                arquivo: "demo (simulação cinemática)".into(),
            }));
            return;
        }
        f.fase = "trajetória";
        let frac = (tau / f.duracao).clamp(0.0, 1.0);
        let n = f.indices.len();
        let refs: Vec<V3> = (0..n)
            .map(|k| amostrar_trilha(&f.trilhas[k], frac))
            .collect();
        let pos: Vec<V3> = f.indices.iter().map(|&i| self.d[i].pos).collect();
        for a in 0..n {
            self.d[f.indices[a]].alvo = Some(refs[a]);
            let e2 = (pos[a][0] - refs[a][0]).powi(2)
                + (pos[a][1] - refs[a][1]).powi(2)
                + (pos[a][2] - refs[a][2]).powi(2);
            f.soma_err2[a] += e2;
        }
        for a in 0..n {
            for b in (a + 1)..n {
                let d_ab = ((pos[a][0] - pos[b][0]).powi(2)
                    + (pos[a][1] - pos[b][1]).powi(2)
                    + (pos[a][2] - pos[b][2]).powi(2))
                .sqrt();
                f.min_dist = f.min_dist.min(d_ab);
                let g = ((pos[a][0] - pos[b][0] - (refs[a][0] - refs[b][0])).powi(2)
                    + (pos[a][1] - pos[b][1] - (refs[a][1] - refs[b][1])).powi(2)
                    + (pos[a][2] - pos[b][2] - (refs[a][2] - refs[b][2])).powi(2))
                .sqrt();
                f.soma_geo2 += g * g;
                f.max_geo = f.max_geo.max(g);
            }
        }
        f.amostras += 1;
        let _ = f.inicio;
        self.formacao = Some(f);
    }

    fn estado_formacao(&self) -> Option<FormacaoEstado> {
        let f = self.formacao.as_ref()?;
        let tau = (self.t - f.decolagem_fim).max(0.0);
        let frac = (tau / f.duracao).clamp(0.0, 1.0);
        let pos: Vec<V3> = f.indices.iter().map(|&i| self.d[i].pos).collect();
        let ref_c = amostrar_trilha(&f.centroide, frac);
        let erros: Vec<Option<f64>> = f
            .indices
            .iter()
            .enumerate()
            .map(|(k, &i)| {
                let r = amostrar_trilha(&f.trilhas[k], frac);
                let p = self.d[i].pos;
                Some(((p[0] - r[0]).powi(2) + (p[1] - r[1]).powi(2) + (p[2] - r[2]).powi(2)).sqrt())
            })
            .collect();
        Some(FormacaoEstado {
            trajetoria: Some(f.trajetoria.clone()),
            forma: Some(f.forma.clone()),
            fase: Some(f.fase.into()),
            drones: f.indices.iter().map(|&i| self.d[i].nome.clone()).collect(),
            t: Some(tau),
            duracao: Some(f.duracao),
            referencia: Some(ref_c),
            centro_area: f.centro_area,
            area: Some(f.area),
            erros: Some(erros),
            distancia_min: Some(dist_min_slice(&pos) * 100.0),
        })
    }

    /// Avança o modelo `dt` segundos (os testes chamam direto; `receber` usa o relógio).
    pub fn avancar(&mut self, dt: f64) {
        let mut r = dt;
        while r > 1e-9 {
            let h = r.min(DT);
            self.passo(h);
            r -= h;
        }
    }

    fn passo(&mut self, h: f64) {
        self.t += h;
        while self.roteiro.front().is_some_and(|(t, _)| *t <= self.t) {
            let (_, c) = self.roteiro.pop_front().unwrap();
            self.comando(&c);
        }
        self.passo_formacao();
        for i in 0..self.d.len() {
            self.passo_drone(i, h);
        }
        if self.saindo
            && !self.acabou
            && (0..self.d.len()).all(|i| !self.em_voo(i) && self.d[i].tarefa != Some(Tarefa::Pouso))
        {
            self.acabou = true;
            self.log(None, Nivel::Info, "ponte encerrada");
            self.ev(Evento::Fim);
        }
        if self.t >= self.prox_estado && !self.acabou {
            self.prox_estado = self.t + PERIODO_ESTADO;
            let drones = (0..self.d.len()).map(|i| self.estado(i)).collect();
            let formacao = self.estado_formacao();
            self.ev(Evento::Estado {
                t: self.t,
                drones,
                formacao,
                radio_presente: None,
                radios: vec![],
            });
        }
    }

    fn passo_drone(&mut self, i: usize, h: f64) {
        let t = self.t;
        // tarefas que acabam por tempo
        let tarefa = self.d[i].tarefa;
        match tarefa {
            Some(Tarefa::Conexao { fim }) if t >= fim => {
                let d = &mut self.d[i];
                d.tarefa = None;
                d.conectado = true;
                d.travado = false;
                d.pos = [d.pos[0], d.pos[1], 0.0];
                self.log(Some(i), Nivel::Info, "conectado; estimador reiniciado");
            }
            Some(Tarefa::Prevoo { fim }) if t >= fim => {
                self.d[i].tarefa = None;
                if self.bateria_ok(i) {
                    self.log(Some(i), Nivel::Info, "Tudo certo para voar.");
                } else {
                    self.log(
                        Some(i),
                        Nivel::Erro,
                        "NÃO voe até resolver os problemas acima.",
                    );
                }
            }
            Some(Tarefa::Helices { ini }) => {
                let k = ((t - ini) / 1.0) as usize;
                let d = &mut self.d[i];
                d.motores = [0.0; 4];
                if k < 4 {
                    d.motores[k] = 0.25;
                } else {
                    d.tarefa = None;
                    self.log(Some(i), Nivel::Info, "hélices: ok (4 de 4 giraram)");
                }
            }
            Some(Tarefa::Voo { decola }) if t >= decola && !self.d[i].voando => {
                if self.bateria_ok(i) {
                    let d = &mut self.d[i];
                    d.voando = true;
                    d.alvo = Some([d.origem[0], d.origem[1], d.origem[2] + d.altura]);
                    self.log(Some(i), Nivel::Info, "pré-voo ok: decolando");
                } else {
                    self.d[i].tarefa = None;
                    self.log(Some(i), Nivel::Erro, "decolagem abortada no pré-voo");
                }
            }
            _ => {}
        }
        // bateria
        let d = &mut self.d[i];
        if d.conectado {
            d.base -= h * if d.voando { 0.004 } else { 0.0005 };
        }
        // cinemática
        let pousando = d.tarefa == Some(Tarefa::Pouso);
        if pousando {
            if let Some(a) = d.alvo.as_mut() {
                a[2] = d.origem[2];
            }
        }
        let mut acel = [0.0; 3];
        if d.voando {
            let a = d.alvo.unwrap_or(d.pos);
            let vmax = [0.3, 0.3, if pousando { 0.17 } else { 0.25 }];
            for k in 0..3 {
                let vd = ((a[k] - d.pos[k]) * 1.5).clamp(-vmax[k], vmax[k]);
                acel[k] = (vd - d.vel[k]) * 4.0;
                d.vel[k] += acel[k] * h;
                d.pos[k] += d.vel[k] * h;
            }
            d.motores = [0.62; 4];
            if pousando && d.pos[2] - d.origem[2] < 0.02 {
                d.voando = false;
                d.tarefa = None;
                d.alvo = None;
                d.vel = [0.0; 3];
                d.motores = [0.0; 4];
                d.pos[2] = 0.0;
                self.log(Some(i), Nivel::Info, "pousou");
            }
        } else if d.pos[2] > 0.0 {
            // cortado no ar: queda livre até o chão
            d.vel[2] -= G * h;
            d.pos[2] = (d.pos[2] + d.vel[2] * h).max(0.0);
            if d.pos[2] == 0.0 {
                d.vel = [0.0; 3];
            }
        }
        let d = &mut self.d[i];
        let oscila = if d.voando {
            0.004 * (7.0 * t + i as f64).sin()
        } else {
            0.0
        };
        d.att[0] = -(acel[1] / G).atan() + oscila;
        d.att[1] = (acel[0] / G).atan() + oscila * 0.7;
    }

    fn bateria_ok(&mut self, i: usize) -> bool {
        let v = self.vbat(i);
        if v >= LIMITES.bateria_min || self.d[i].sem_bateria {
            if self.d[i].sem_bateria && v < LIMITES.bateria_min {
                self.log(
                    Some(i),
                    Nivel::Aviso,
                    format!("bateria {v:.2} V abaixo do mínimo, ignorada (sem bateria)"),
                );
            }
            true
        } else {
            self.log(
                Some(i),
                Nivel::Aviso,
                format!(
                    "bateria {v:.2} V < {:.2} V (mínimo em solo)",
                    LIMITES.bateria_min
                ),
            );
            false
        }
    }

    fn estado(&mut self, i: usize) -> DroneEstado {
        let (r0, r1, r2, r3) = (self.ruido(), self.ruido(), self.ruido(), self.ruido());
        let v = self.vbat(i) + 0.004 * r0;
        let t = self.t;
        let d = &self.d[i];
        if !d.conectado {
            return DroneEstado {
                nome: d.nome.clone(),
                tarefa: d.tarefa.map(|t| t.nome().to_string()),
                ..Default::default()
            };
        }
        // o cf2 perde a estação 2 por 0,8 s a cada 14 s
        let perde = i == 1 && (t % 14.0) > 9.0 && (t % 14.0) < 9.8;
        let mascara = if perde { 0b01 } else { 0b11 };
        let ruido_pos = 0.0008;
        let pos = [
            d.pos[0] + ruido_pos * r1,
            d.pos[1] + ruido_pos * r2,
            d.pos[2].max(0.0) + ruido_pos * r3,
        ];
        use supervisor::*;
        let mut sup = PODE_ARMAR;
        if !d.travado && mascara == 0b11 {
            sup |= PODE_VOAR;
        }
        if d.voando {
            sup |= VOANDO | ARMADO;
        }
        if d.travado {
            sup = TRAVADO;
        }
        DroneEstado {
            nome: d.nome.clone(),
            conectado: true,
            tarefa: d.tarefa.map(|t| t.nome().to_string()),
            voando: d.voando,
            pos: Some(pos),
            vel: Some(d.vel),
            att: Some(d.att),
            alvo: d.alvo,
            vbat: Some(v),
            pm: Some(if v < 3.2 { 3 } else { 0 }),
            estacoes: Some(mascara),
            taxas: Some([120.0 + 2.0 * r1, if perde { 0.0 } else { 118.0 + 2.0 * r2 }]),
            lh_status: Some(2),
            supervisor: Some(sup),
            empuxo: Some(if d.voando { 42000.0 } else { 0.0 }),
            motores: Some(d.motores.map(|m| Some(m * 65535.0))),
            radio_ok: Some(true),
            mapa: Some(d.mapa.clone()),
            pergunta: d.pergunta.clone(),
        }
    }
}

/// As duas estações do estagio/mapa_sala.yaml (geos 0 e 1), copiadas.
fn estacoes_da_sala() -> Vec<Estacao> {
    vec![
        Estacao {
            id: 0,
            origem: [0.6838982701301575, 0.721947193145752, 2.632249593734741],
            rot: [
                [-0.2543328106403351, 0.6708083152770996, -0.6966570019721985],
                [-0.3039725124835968, -0.739284873008728, -0.6008814573287964],
                [
                    -0.9181042909622192,
                    0.058940693736076355,
                    0.3919317126274109,
                ],
            ],
        },
        Estacao {
            id: 1,
            origem: [-1.0271053314208984, -0.8653643131256104, 2.4576616287231445],
            rot: [
                [0.5094879865646362, -0.6756772994995117, 0.5328059792518616],
                [0.3571488559246063, 0.7293944954872131, 0.5834624171257019],
                [
                    -0.7828580141067505,
                    -0.10697604715824127,
                    0.6129350662231445,
                ],
            ],
        },
    ]
}

impl Fonte for Demo {
    fn receber(&mut self) -> Vec<Entrada> {
        let agora = Instant::now();
        let dt = (agora - self.relogio).as_secs_f64().min(0.5);
        self.relogio = agora;
        if !self.acabou {
            self.avancar(dt);
        }
        self.fila.drain(..).collect()
    }

    fn enviar(&mut self, c: &Comando) -> Result<(), String> {
        if self.acabou {
            return Err("demonstração encerrada".into());
        }
        self.comando(c);
        Ok(())
    }

    fn encerrada(&mut self) -> Option<String> {
        self.acabou.then(|| "demonstração encerrada".into())
    }

    fn sair(&mut self) {
        if !self.saindo {
            self.comando(&Comando::Sair);
        }
    }

    fn matar(&mut self) {
        self.acabou = true;
    }
}

fn suave7(s: f64) -> f64 {
    let s = s.clamp(0.0, 1.0);
    s.powi(4) * (35.0 + s * (-84.0 + s * (70.0 - 20.0 * s)))
}

fn rot_z_v3(v: V3, deg: f64) -> V3 {
    let r = deg.to_radians();
    let (s, c) = r.sin_cos();
    [c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]]
}

fn deslocamentos_demo(n: usize, forma: &str, esp: f64, rot_deg: f64) -> Vec<V3> {
    let mut d = if n == 2 {
        if forma == "linha_x" {
            vec![[esp / 2.0, 0.0, 0.0], [-esp / 2.0, 0.0, 0.0]]
        } else {
            vec![[0.0, esp / 2.0, 0.0], [0.0, -esp / 2.0, 0.0]]
        }
    } else {
        match forma {
            "v" => {
                let l = esp / 2.0_f64.sqrt();
                vec![
                    [2.0 / 3.0 * l, 0.0, 0.0],
                    [-1.0 / 3.0 * l, l, 0.0],
                    [-1.0 / 3.0 * l, -l, 0.0],
                ]
            }
            "linha_x" => vec![[esp, 0.0, 0.0], [0.0, 0.0, 0.0], [-esp, 0.0, 0.0]],
            "linha_y" => vec![[0.0, 0.0, 0.0], [0.0, esp, 0.0], [0.0, -esp, 0.0]],
            _ => {
                let r = esp / 3.0_f64.sqrt();
                [0.0_f64, 120.0, 240.0]
                    .into_iter()
                    .map(|a| {
                        let rad = a.to_radians();
                        [r * rad.cos(), r * rad.sin(), 0.0]
                    })
                    .collect()
            }
        }
    };
    if rot_deg.abs() > 1e-9 {
        for v in &mut d {
            *v = rot_z_v3(*v, rot_deg);
        }
    }
    d
}

fn media_v3(pts: &[V3]) -> V3 {
    let n = pts.len().max(1) as f64;
    let mut s = [0.0; 3];
    for p in pts {
        for k in 0..3 {
            s[k] += p[k];
        }
    }
    [s[0] / n, s[1] / n, s[2] / n]
}

fn dist_min_slice(pts: &[V3]) -> f64 {
    let mut m = f64::INFINITY;
    for i in 0..pts.len() {
        for j in (i + 1)..pts.len() {
            let d = ((pts[i][0] - pts[j][0]).powi(2)
                + (pts[i][1] - pts[j][1]).powi(2)
                + (pts[i][2] - pts[j][2]).powi(2))
            .sqrt();
            m = m.min(d);
        }
    }
    m
}

pub(crate) fn amostrar_trilha(trilha: &[V3], frac: f64) -> V3 {
    if trilha.is_empty() {
        return [0.0; 3];
    }
    if trilha.len() == 1 {
        return trilha[0];
    }
    let idx = frac.clamp(0.0, 1.0) * (trilha.len() - 1) as f64;
    let i0 = (idx.floor() as usize).min(trilha.len() - 1);
    let i1 = (i0 + 1).min(trilha.len() - 1);
    let a = idx - i0 as f64;
    [
        trilha[i0][0] + (trilha[i1][0] - trilha[i0][0]) * a,
        trilha[i0][1] + (trilha[i1][1] - trilha[i0][1]) * a,
        trilha[i0][2] + (trilha[i1][2] - trilha[i0][2]) * a,
    ]
}

fn transicao_demo(
    p_ini: &[V3],
    d_alvo: &[V3],
    centro: V3,
    altura: f64,
) -> (Vec<Vec<V3>>, Vec<V3>, f64) {
    let n = p_ini.len();
    let d_ini: Vec<V3> = p_ini
        .iter()
        .map(|p| [p[0] - centro[0], p[1] - centro[1], 0.0])
        .collect();
    let max_diff = d_ini
        .iter()
        .zip(d_alvo)
        .map(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1]))
        .fold(0.0_f64, f64::max);
    if max_diff < 1e-6 {
        return (vec![vec![]; n], vec![], 0.0);
    }
    let cross: f64 = d_ini
        .iter()
        .zip(d_alvo)
        .map(|(a, b)| a[0] * b[1] - a[1] * b[0])
        .sum();
    let dot: f64 = d_ini
        .iter()
        .zip(d_alvo)
        .map(|(a, b)| a[0] * b[0] + a[1] * b[1])
        .sum();
    let ang = cross.atan2(dot);
    let d_alin: Vec<V3> = d_alvo
        .iter()
        .map(|v| rot_z_v3(*v, -ang.to_degrees()))
        .collect();
    let passos = 25;
    let mut trilhas = vec![Vec::with_capacity(passos); n];
    let mut c = Vec::with_capacity(passos);
    for k in 0..passos {
        let s = suave7(k as f64 / passos as f64);
        let th_deg = (s * ang).to_degrees();
        for i in 0..n {
            let lin = [
                d_ini[i][0] + (d_alin[i][0] - d_ini[i][0]) * s,
                d_ini[i][1] + (d_alin[i][1] - d_ini[i][1]) * s,
                0.0,
            ];
            let dk = rot_z_v3(lin, th_deg);
            trilhas[i].push([centro[0] + dk[0], centro[1] + dk[1], altura]);
        }
        c.push([centro[0], centro[1], altura]);
    }
    (trilhas, c, 2.5)
}

fn trajetoria_centroide_demo(nome: &str, vel: f64) -> (Vec<[f64; 2]>, f64) {
    let m = 120usize;
    let (dur, pts) = match nome {
        "hover" => (6.0 / vel, vec![[0.0, 0.0]; 30]),
        "oito" => {
            let mut v = Vec::with_capacity(m);
            for k in 0..m {
                let f = k as f64 / (m - 1) as f64 * std::f64::consts::TAU * 1.5;
                v.push([0.6 * f.sin(), 0.3 * (2.0 * f).sin()]);
            }
            (15.0 / vel, v)
        }
        "waypoints" => {
            let wp = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0], [0.0, 0.0]];
            let mut v = Vec::new();
            for s in 0..4 {
                for k in 0..24 {
                    let a = suave7(k as f64 / 24.0);
                    v.push([
                        wp[s][0] + (wp[s + 1][0] - wp[s][0]) * a,
                        wp[s][1] + (wp[s + 1][1] - wp[s][1]) * a,
                    ]);
                }
            }
            v.push([0.0, 0.0]);
            (12.0 / vel, v)
        }
        _ => {
            let mut v = Vec::with_capacity(m);
            for k in 0..m {
                let a = k as f64 / (m - 1) as f64 * std::f64::consts::TAU * 2.0;
                v.push([0.5 * a.sin(), 0.5 * (1.0 - a.cos())]);
            }
            (13.0 / vel, v)
        }
    };
    (pts, dur)
}

fn gerar_preset_demo(
    p_ini: &[V3],
    d_alvo: &[V3],
    centro: V3,
    altura: f64,
    base: &[[f64; 2]],
    dur_base: f64,
) -> (Vec<Vec<V3>>, Vec<V3>, Vec<V3>, f64) {
    let n = p_ini.len();
    let (mut trilhas, mut c_pts, t_trans) = transicao_demo(p_ini, d_alvo, centro, altura);
    let mut entrada = Vec::new();
    let mut t_entrada = 0.0;
    if let Some(&[x, y]) = base.first() {
        let distancia = x.hypot(y);
        if distancia > 1e-6 {
            t_entrada = (distancia * 35.0 / 4.0).max(2.5);
            for k in 0..25 {
                let s = suave7(k as f64 / 25.0);
                entrada.push([s * x, s * y]);
            }
        }
    }
    for xy in entrada.iter().chain(base) {
        let c = [centro[0] + xy[0], centro[1] + xy[1], altura];
        c_pts.push(c);
        for i in 0..n {
            trilhas[i].push([c[0] + d_alvo[i][0], c[1] + d_alvo[i][1], altura]);
        }
    }
    (trilhas, c_pts, vec![], t_trans + t_entrada + dur_base)
}

fn gerar_pontos_formacao_demo(
    p_ini: &[V3],
    d_alvo: &[V3],
    centro: V3,
    altura: f64,
    vel: f64,
    pts: &[[f64; 4]],
) -> (Vec<Vec<V3>>, Vec<V3>, Vec<V3>, f64) {
    let n = p_ini.len();
    let (mut trilhas, mut c_pts, t_trans) = transicao_demo(p_ini, d_alvo, centro, altura);
    let mut seq = Vec::with_capacity(pts.len() + 1);
    seq.push([0.0, 0.0, 0.0, 0.0]);
    seq.extend_from_slice(pts);
    let seg_dur = (2.5 / vel).max(0.8);
    let passos = 25usize;
    let mut wps = Vec::with_capacity(seq.len());
    for w in &seq {
        wps.push([centro[0] + w[0], centro[1] + w[1], altura + w[2]]);
    }
    for s in 0..(seq.len() - 1) {
        let (a, b) = (seq[s], seq[s + 1]);
        for k in 0..passos {
            let f = suave7(k as f64 / passos as f64);
            let c = [
                centro[0] + a[0] + (b[0] - a[0]) * f,
                centro[1] + a[1] + (b[1] - a[1]) * f,
                altura + a[2] + (b[2] - a[2]) * f,
            ];
            let rot = a[3] + (b[3] - a[3]) * f;
            c_pts.push(c);
            for i in 0..n {
                let d = rot_z_v3(d_alvo[i], rot);
                trilhas[i].push([c[0] + d[0], c[1] + d[1], c[2]]);
            }
        }
    }
    let fim = seq.last().copied().unwrap_or([0.0; 4]);
    let c_fim = [centro[0] + fim[0], centro[1] + fim[1], altura + fim[2]];
    c_pts.push(c_fim);
    for i in 0..n {
        let d = rot_z_v3(d_alvo[i], fim[3]);
        trilhas[i].push([c_fim[0] + d[0], c_fim[1] + d[1], c_fim[2]]);
    }
    let dur = t_trans + (seq.len() - 1) as f64 * seg_dur + 1.5;
    (trilhas, c_pts, wps, dur)
}

#[cfg(test)]
mod testes {
    use super::*;

    fn eventos(d: &mut Demo) -> Vec<Evento> {
        d.fila
            .drain(..)
            .filter_map(|e| {
                if let Entrada::Ev(e) = e {
                    Some(e)
                } else {
                    None
                }
            })
            .collect()
    }

    fn ultimo(d: &mut Demo, nome: &str) -> DroneEstado {
        let mut fim = None;
        for e in eventos(d) {
            if let Evento::Estado { drones, .. } = e {
                fim = drones.into_iter().find(|x| x.nome == nome);
            }
        }
        fim.expect("sem estado")
    }

    fn avisos(ev: &[Evento], drone: &str, nivel: Nivel) -> usize {
        ev.iter()
            .filter(|e| matches!(e, Evento::Log { drone: Some(d), nivel: n, .. } if d == drone && *n == nivel))
            .count()
    }

    #[test]
    fn comeca_como_a_ponte() {
        let mut d = Demo::novo(false);
        let ev = eventos(&mut d);
        assert!(
            matches!(&ev[0], Evento::Pronto { drones, limites, .. } if drones.len() == 3 && limites.bateria_min == 3.8)
        );
        assert!(matches!(&ev[1], Evento::Estacoes { estacoes } if estacoes.len() == 2));
        d.avancar(0.2);
        let e = ultimo(&mut d, "cf3");
        assert!(!e.conectado && e.pos.is_none() && e.vbat.is_none());
    }

    #[test]
    fn decola_move_no_envelope_e_pousa() {
        let mut d = Demo::novo(false);
        d.comando(&Comando::Decolar {
            drone: "cf1".into(),
            altura: 0.5,
            testar_helices: false,
            sem_conferencia: false,
            sem_bateria: false,
            pular_checagens: vec![],
        });
        d.avancar(7.0);
        let e = ultimo(&mut d, "cf1");
        assert!(e.voando && e.tarefa.as_deref() == Some("voo"));
        assert!((e.pos.unwrap()[2] - 0.5).abs() < 0.02, "z = {:?}", e.pos);
        // 0,5 m em x passa do desvio_max (0,2 m): o alvo fica na borda e vem um aviso
        d.comando(&Comando::Mover {
            drone: "cf1".into(),
            dx: 0.5,
            dy: 0.0,
            dz: 0.0,
        });
        let ev = eventos(&mut d);
        assert_eq!(avisos(&ev, "cf1", Nivel::Aviso), 1);
        d.avancar(4.0);
        let e = ultimo(&mut d, "cf1");
        assert!((e.alvo.unwrap()[0] - (0.4 + LIMITES.desvio_max)).abs() < 1e-9);
        d.comando(&Comando::Pousar {
            drone: "cf1".into(),
        });
        d.avancar(1.0);
        assert_eq!(ultimo(&mut d, "cf1").tarefa.as_deref(), Some("pouso"));
        d.avancar(6.0);
        let e = ultimo(&mut d, "cf1");
        assert!(!e.voando && e.tarefa.is_none() && e.pos.unwrap()[2].abs() < 0.01);
    }

    #[test]
    fn recusa_drone_ocupado_ou_desconectado() {
        let mut d = Demo::novo(false);
        d.comando(&Comando::Prevoo {
            drone: "cf2".into(),
            sem_conferencia: false,
            sem_bateria: false,
            pular_checagens: vec![],
        });
        d.comando(&Comando::Helices {
            drone: "cf2".into(),
        });
        d.comando(&Comando::Decolar {
            drone: "cf3".into(),
            altura: 0.5,
            testar_helices: false,
            sem_conferencia: false,
            sem_bateria: false,
            pular_checagens: vec![],
        });
        let ev = eventos(&mut d);
        assert_eq!(avisos(&ev, "cf2", Nivel::Aviso), 1);
        assert_eq!(avisos(&ev, "cf3", Nivel::Aviso), 1);
        d.avancar(3.0);
        let ev = eventos(&mut d);
        assert!(
            ev.iter().any(
                |e| matches!(e, Evento::Log { texto, .. } if texto == "Tudo certo para voar.")
            )
        );
    }

    #[test]
    fn bateria_baixa_barra_a_decolagem_salvo_sem_bateria() {
        let mut d = Demo::novo(false);
        d.comando(&Comando::Conectar {
            drone: "cf3".into(),
        });
        d.avancar(1.5);
        d.d[2].base = 3.7;
        d.comando(&Comando::Decolar {
            drone: "cf3".into(),
            altura: 0.5,
            testar_helices: false,
            sem_conferencia: false,
            sem_bateria: false,
            pular_checagens: vec![],
        });
        d.avancar(3.0);
        assert!(!ultimo(&mut d, "cf3").voando);
        d.comando(&Comando::Decolar {
            drone: "cf3".into(),
            altura: 0.5,
            testar_helices: false,
            sem_conferencia: false,
            sem_bateria: true,
            pular_checagens: vec![],
        });
        d.avancar(3.0);
        assert!(ultimo(&mut d, "cf3").voando);
    }

    #[test]
    fn cortar_todos_trava_e_derruba() {
        let mut d = Demo::novo(false);
        d.comando(&Comando::Decolar {
            drone: "cf1".into(),
            altura: 0.5,
            testar_helices: false,
            sem_conferencia: false,
            sem_bateria: false,
            pular_checagens: vec![],
        });
        d.avancar(6.0);
        d.comando(&Comando::CortarTodos);
        let ev = eventos(&mut d);
        assert_eq!(avisos(&ev, "cf1", Nivel::Erro), 1);
        assert_eq!(avisos(&ev, "cf2", Nivel::Erro), 1);
        d.avancar(1.0);
        let e = ultimo(&mut d, "cf1");
        assert!(!e.voando && e.pos.unwrap()[2] < 0.01);
        assert_eq!(
            e.supervisor.unwrap() & supervisor::TRAVADO,
            supervisor::TRAVADO
        );
        d.comando(&Comando::Decolar {
            drone: "cf1".into(),
            altura: 0.5,
            testar_helices: false,
            sem_conferencia: false,
            sem_bateria: false,
            pular_checagens: vec![],
        });
        let ev = eventos(&mut d);
        assert_eq!(avisos(&ev, "cf1", Nivel::Erro), 1);
    }

    #[test]
    fn sair_pousa_e_encerra() {
        let mut d = Demo::novo(false);
        d.comando(&Comando::Decolar {
            drone: "cf2".into(),
            altura: 0.6,
            testar_helices: false,
            sem_conferencia: false,
            sem_bateria: false,
            pular_checagens: vec![],
        });
        d.avancar(6.0);
        d.sair();
        assert!(d.encerrada().is_none());
        d.avancar(8.0);
        assert!(eventos(&mut d).iter().any(|e| matches!(e, Evento::Fim)));
        assert!(d.encerrada().is_some());
        assert!(d.enviar(&Comando::Baterias).is_err());
    }

    #[test]
    fn previa_formacao_valida_geometrias_e_erros() {
        let mut d = Demo::novo(false);
        let _ = eventos(&mut d);
        // Prévia nominal de 3 drones em V com waypoints da formação
        d.comando(&Comando::PreviaFormacao {
            id: 7,
            trajetoria: "personalizada".into(),
            forma: "v".into(),
            espacamento: 0.50,
            rotacao: 15.0,
            altura: 0.50,
            escala: 1.0,
            velocidade: 1.0,
            area: [1.8, 1.8],
            centro_area: Some([0.05, -0.05]),
            drones: vec!["cf1".into(), "cf2".into(), "cf3".into()],
            pontos_formacao: Some(vec![[0.25, 0.0, 0.0, 45.0], [0.0, 0.0, 0.0, 0.0]]),
            pontos: None,
        });
        let ev = eventos(&mut d);
        let prev = ev
            .iter()
            .find_map(|e| match e {
                Evento::PreviaFormacao(p) => Some(p),
                _ => None,
            })
            .expect("esperava PreviaFormacao");
        assert_eq!(prev.id, 7);
        assert_eq!(prev.centro, Some([0.05, -0.05, 0.0]));
        assert!(prev.erro.is_none(), "erro inesperado: {:?}", prev.erro);
        assert_eq!(prev.trilhas.len(), 3);
        assert!(!prev.centroide.is_empty());
        assert_eq!(prev.waypoints.len(), 3);
        assert!(prev.distancia_min.unwrap() >= 35.0);

        // Waypoint fora da área livre deve reprovar
        d.comando(&Comando::PreviaFormacao {
            id: 8,
            trajetoria: "personalizada".into(),
            forma: "triangulo".into(),
            espacamento: 0.50,
            rotacao: 0.0,
            altura: 0.50,
            escala: 1.0,
            velocidade: 1.0,
            area: [1.0, 1.0],
            centro_area: None,
            drones: vec!["cf1".into(), "cf2".into(), "cf3".into()],
            pontos_formacao: Some(vec![[0.80, 0.0, 0.0, 0.0]]),
            pontos: None,
        });
        let ev = eventos(&mut d);
        let prev = ev
            .iter()
            .find_map(|e| match e {
                Evento::PreviaFormacao(p) => Some(p),
                _ => None,
            })
            .expect("esperava PreviaFormacao");
        assert!(prev.erro.is_some());
    }

    #[test]
    fn voa_formacao_por_setpoints() {
        for forma in ["triangulo", "v", "posicao_inicial"] {
            let mut d = Demo::novo(false);
            d.comando(&Comando::Conectar {
                drone: "cf3".into(),
            });
            d.avancar(1.5);
            let _ = eventos(&mut d);
            d.comando(&Comando::Formacao {
                trajetoria: "hover".into(),
                forma: forma.into(),
                espacamento: 0.50,
                rotacao: 0.0,
                altura: 0.50,
                escala: 1.0,
                velocidade: 1.5,
                sem_conferencia: true,
                sem_bateria: true,
                pular_checagens: vec![],
                area: [1.5, 1.5],
                centro_area: None,
                pontos_formacao: None,
                pontos: None,
                drones: Some(vec!["cf1".into(), "cf2".into(), "cf3".into()]),
            });
            d.avancar(12.0);
            let ev = eventos(&mut d);
            let res = ev
                .iter()
                .find_map(|e| match e {
                    Evento::Formacao(r) => Some(r),
                    _ => None,
                })
                .unwrap_or_else(|| panic!("esperava Evento::Formacao para {forma}"));
            assert_eq!(res.forma.as_deref(), Some(forma));
            assert_eq!(res.drones.len(), 3);
            assert!(res.distancia_min.unwrap() > 30.0);
        }
    }
}
