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
    Conexao { fim: f64 },
    Prevoo { fim: f64 },
    Helices { ini: f64 },
    /// pré-voo até `decola`, depois subida e hover até `pousar`
    Voo { decola: f64 },
    Pouso,
}

impl Tarefa {
    fn nome(&self) -> &'static str {
        match self {
            Tarefa::Conexao { .. } => "conexão",
            Tarefa::Prevoo { .. } => "pré-voo",
            Tarefa::Helices { .. } => "hélices",
            Tarefa::Voo { .. } => "voo",
            Tarefa::Pouso => "pouso",
        }
    }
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
        };
        let drones = s.d.iter().map(|d| DroneInfo { nome: d.nome.clone(), uri: d.uri.clone() }).collect();
        s.ev(Evento::Pronto { modo: "demo".into(), drones, limites: LIMITES, trajetorias: vec![] });
        s.ev(Evento::Estacoes { estacoes: estacoes_da_sala() });
        s.log(None, Nivel::Info, "demonstração: drones fictícios, nada sai pelo rádio");
        s.ev(Evento::Bateria { drone: "cf3".into(), vbat: Some(3.84) });
        if roteiro {
            let cf = |n: &str| n.to_string();
            s.roteiro = VecDeque::from([
                (0.3, Comando::Decolar { drone: cf("cf1"), altura: 0.5, sem_conferencia: false, sem_bateria: false }),
                (6.5, Comando::Mover { drone: cf("cf1"), dx: 0.1, dy: 0.0, dz: 0.0 }),
                (8.0, Comando::Mover { drone: cf("cf1"), dx: 0.0, dy: 0.1, dz: 0.0 }),
                (9.0, Comando::Prevoo { drone: cf("cf2"), sem_conferencia: false, sem_bateria: false }),
                (4.0, Comando::Conectar { drone: cf("cf3") }),
                (8.5, Comando::Helices { drone: cf("cf3") }),
                (18.0, Comando::Pousar { drone: cf("cf1") }),
                (26.0, Comando::Cortar { drone: cf("cf3") }),
            ]);
            s.roteiro.make_contiguous().sort_by(|a, b| a.0.total_cmp(&b.0));
        }
        s
    }

    fn ev(&mut self, e: Evento) {
        self.fila.push_back(Entrada::Ev(e));
    }

    fn log(&mut self, drone: Option<usize>, nivel: Nivel, texto: impl Into<String>) {
        let drone = drone.map(|i| self.d[i].nome.clone());
        self.ev(Evento::Log { drone, nivel, texto: texto.into() });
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
            self.log(Some(i), Nivel::Aviso, format!("ocupado ({}): comando recusado", t.nome()));
            return false;
        }
        true
    }

    fn vbat(&self, i: usize) -> f64 {
        let d = &self.d[i];
        let carga = if d.voando { 0.22 } else { d.motores.iter().sum::<f64>() * 0.1 };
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
                    self.ev(Evento::Bateria { drone: nome, vbat: Some(v) });
                    self.log(Some(i), Nivel::Info, format!("bateria {v:.2} V"));
                }
            }
            Comando::Prevoo { drone, sem_bateria, .. } => {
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
                    self.log(Some(i), Nivel::Info, "girando os motores um a um (mãos longe) ...");
                }
            }
            Comando::Decolar { drone, altura, sem_bateria, .. } => {
                let Some(i) = self.indice(drone) else { return };
                if !self.livre(i) {
                    return;
                }
                if self.d[i].travado {
                    self.log(Some(i), Nivel::Erro, "travado depois do corte: reinicie o drone (desconectar e conectar)");
                    return;
                }
                let d = &mut self.d[i];
                d.altura = altura.clamp(LIMITES.altura_min, LIMITES.altura_max);
                d.sem_bateria = *sem_bateria;
                d.origem = d.pos;
                d.tarefa = Some(Tarefa::Voo { decola: self.t + 2.0 });
                let h = d.altura;
                self.log(Some(i), Nivel::Info, format!("-- hover a {h:.2} m: pré-voo"));
            }
            Comando::Mover { drone, dx, dy, dz } => {
                let Some(i) = self.indice(drone) else { return };
                let d = &mut self.d[i];
                let (Some(a), true) = (d.alvo, d.voando && matches!(d.tarefa, Some(Tarefa::Voo { .. }))) else {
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
            Comando::Formacao { .. } => {
                self.log(None, Nivel::Aviso, "formação: só com a ponte (--sim ou drones reais), não na demonstração");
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
        matches!(self.d[i].tarefa, Some(Tarefa::Voo { .. })) || self.d[i].voando
    }

    fn pousar(&mut self, i: usize) {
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
        let texto = if no_ar { "MOTORES CORTADOS (parada de emergência)" } else { "parada de emergência (motores já parados)" };
        self.log(Some(i), Nivel::Erro, texto);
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
        for i in 0..self.d.len() {
            self.passo_drone(i, h);
        }
        if self.saindo && !self.acabou && (0..self.d.len()).all(|i| !self.em_voo(i) && self.d[i].tarefa != Some(Tarefa::Pouso)) {
            self.acabou = true;
            self.log(None, Nivel::Info, "ponte encerrada");
            self.ev(Evento::Fim);
        }
        if self.t >= self.prox_estado && !self.acabou {
            self.prox_estado = self.t + PERIODO_ESTADO;
            let drones = (0..self.d.len()).map(|i| self.estado(i)).collect();
            self.ev(Evento::Estado { t: self.t, drones, formacao: None });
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
                    self.log(Some(i), Nivel::Erro, "NÃO voe até resolver os problemas acima.");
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
        let oscila = if d.voando { 0.004 * (7.0 * t + i as f64).sin() } else { 0.0 };
        d.att[0] = -(acel[1] / G).atan() + oscila;
        d.att[1] = (acel[0] / G).atan() + oscila * 0.7;
    }

    fn bateria_ok(&mut self, i: usize) -> bool {
        let v = self.vbat(i);
        if v >= LIMITES.bateria_min || self.d[i].sem_bateria {
            if self.d[i].sem_bateria && v < LIMITES.bateria_min {
                self.log(Some(i), Nivel::Aviso, format!("bateria {v:.2} V abaixo do mínimo, ignorada (sem bateria)"));
            }
            true
        } else {
            self.log(Some(i), Nivel::Aviso, format!("bateria {v:.2} V < {:.2} V (mínimo em solo)", LIMITES.bateria_min));
            false
        }
    }

    fn estado(&mut self, i: usize) -> DroneEstado {
        let (r0, r1, r2, r3) = (self.ruido(), self.ruido(), self.ruido(), self.ruido());
        let v = self.vbat(i) + 0.004 * r0;
        let t = self.t;
        let d = &self.d[i];
        if !d.conectado {
            return DroneEstado { nome: d.nome.clone(), tarefa: d.tarefa.map(|t| t.nome().to_string()), ..Default::default() };
        }
        // o cf2 perde a estação 2 por 0,8 s a cada 14 s
        let perde = i == 1 && (t % 14.0) > 9.0 && (t % 14.0) < 9.8;
        let mascara = if perde { 0b01 } else { 0b11 };
        let ruido_pos = 0.0008;
        let pos = [d.pos[0] + ruido_pos * r1, d.pos[1] + ruido_pos * r2, d.pos[2].max(0.0) + ruido_pos * r3];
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
            motores: Some(d.motores.map(|m| m * 65535.0)),
            radio_ok: Some(true),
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
                [-0.9181042909622192, 0.058940693736076355, 0.3919317126274109],
            ],
        },
        Estacao {
            id: 1,
            origem: [-1.0271053314208984, -0.8653643131256104, 2.4576616287231445],
            rot: [
                [0.5094879865646362, -0.6756772994995117, 0.5328059792518616],
                [0.3571488559246063, 0.7293944954872131, 0.5834624171257019],
                [-0.7828580141067505, -0.10697604715824127, 0.6129350662231445],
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

#[cfg(test)]
mod testes {
    use super::*;

    fn eventos(d: &mut Demo) -> Vec<Evento> {
        d.fila.drain(..).filter_map(|e| if let Entrada::Ev(e) = e { Some(e) } else { None }).collect()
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
        assert!(matches!(&ev[0], Evento::Pronto { drones, limites, .. } if drones.len() == 3 && limites.bateria_min == 3.8));
        assert!(matches!(&ev[1], Evento::Estacoes { estacoes } if estacoes.len() == 2));
        d.avancar(0.2);
        let e = ultimo(&mut d, "cf3");
        assert!(!e.conectado && e.pos.is_none() && e.vbat.is_none());
    }

    #[test]
    fn decola_move_no_envelope_e_pousa() {
        let mut d = Demo::novo(false);
        d.comando(&Comando::Decolar { drone: "cf1".into(), altura: 0.5, sem_conferencia: false, sem_bateria: false });
        d.avancar(7.0);
        let e = ultimo(&mut d, "cf1");
        assert!(e.voando && e.tarefa.as_deref() == Some("voo"));
        assert!((e.pos.unwrap()[2] - 0.5).abs() < 0.02, "z = {:?}", e.pos);
        // 0,5 m em x passa do desvio_max (0,2 m): o alvo fica na borda e vem um aviso
        d.comando(&Comando::Mover { drone: "cf1".into(), dx: 0.5, dy: 0.0, dz: 0.0 });
        let ev = eventos(&mut d);
        assert_eq!(avisos(&ev, "cf1", Nivel::Aviso), 1);
        d.avancar(4.0);
        let e = ultimo(&mut d, "cf1");
        assert!((e.alvo.unwrap()[0] - (0.4 + LIMITES.desvio_max)).abs() < 1e-9);
        d.comando(&Comando::Pousar { drone: "cf1".into() });
        d.avancar(1.0);
        assert_eq!(ultimo(&mut d, "cf1").tarefa.as_deref(), Some("pouso"));
        d.avancar(6.0);
        let e = ultimo(&mut d, "cf1");
        assert!(!e.voando && e.tarefa.is_none() && e.pos.unwrap()[2].abs() < 0.01);
    }

    #[test]
    fn recusa_drone_ocupado_ou_desconectado() {
        let mut d = Demo::novo(false);
        d.comando(&Comando::Prevoo { drone: "cf2".into(), sem_conferencia: false, sem_bateria: false });
        d.comando(&Comando::Helices { drone: "cf2".into() });
        d.comando(&Comando::Decolar { drone: "cf3".into(), altura: 0.5, sem_conferencia: false, sem_bateria: false });
        let ev = eventos(&mut d);
        assert_eq!(avisos(&ev, "cf2", Nivel::Aviso), 1);
        assert_eq!(avisos(&ev, "cf3", Nivel::Aviso), 1);
        d.avancar(3.0);
        let ev = eventos(&mut d);
        assert!(ev.iter().any(|e| matches!(e, Evento::Log { texto, .. } if texto == "Tudo certo para voar.")));
    }

    #[test]
    fn bateria_baixa_barra_a_decolagem_salvo_sem_bateria() {
        let mut d = Demo::novo(false);
        d.comando(&Comando::Conectar { drone: "cf3".into() });
        d.avancar(1.5);
        d.d[2].base = 3.7;
        d.comando(&Comando::Decolar { drone: "cf3".into(), altura: 0.5, sem_conferencia: false, sem_bateria: false });
        d.avancar(3.0);
        assert!(!ultimo(&mut d, "cf3").voando);
        d.comando(&Comando::Decolar { drone: "cf3".into(), altura: 0.5, sem_conferencia: false, sem_bateria: true });
        d.avancar(3.0);
        assert!(ultimo(&mut d, "cf3").voando);
    }

    #[test]
    fn cortar_todos_trava_e_derruba() {
        let mut d = Demo::novo(false);
        d.comando(&Comando::Decolar { drone: "cf1".into(), altura: 0.5, sem_conferencia: false, sem_bateria: false });
        d.avancar(6.0);
        d.comando(&Comando::CortarTodos);
        let ev = eventos(&mut d);
        assert_eq!(avisos(&ev, "cf1", Nivel::Erro), 1);
        assert_eq!(avisos(&ev, "cf2", Nivel::Erro), 1);
        d.avancar(1.0);
        let e = ultimo(&mut d, "cf1");
        assert!(!e.voando && e.pos.unwrap()[2] < 0.01);
        assert_eq!(e.supervisor.unwrap() & supervisor::TRAVADO, supervisor::TRAVADO);
        d.comando(&Comando::Decolar { drone: "cf1".into(), altura: 0.5, sem_conferencia: false, sem_bateria: false });
        let ev = eventos(&mut d);
        assert_eq!(avisos(&ev, "cf1", Nivel::Erro), 1);
    }

    #[test]
    fn sair_pousa_e_encerra() {
        let mut d = Demo::novo(false);
        d.comando(&Comando::Decolar { drone: "cf2".into(), altura: 0.6, sem_conferencia: false, sem_bateria: false });
        d.avancar(6.0);
        d.sair();
        assert!(d.encerrada().is_none());
        d.avancar(8.0);
        assert!(eventos(&mut d).iter().any(|e| matches!(e, Evento::Fim)));
        assert!(d.encerrada().is_some());
        assert!(d.enviar(&Comando::Baterias).is_err());
    }
}
