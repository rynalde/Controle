//! Tipos do protocolo painel ↔ ponte (PROTOCOLO.md). Comum à interface e à cena 3D.

use serde::{Deserialize, Serialize};

pub type V3 = [f64; 3];

#[derive(Clone, Debug, Deserialize)]
pub struct DroneInfo {
    pub nome: String,
    pub uri: String,
}

#[derive(Clone, Copy, Debug, Default, Deserialize)]
pub struct Limites {
    pub altura: f64,
    pub altura_min: f64,
    pub altura_max: f64,
    pub desvio_max: f64,
    pub bateria_min: f64,
    pub bateria_critica: f64,
}

#[derive(Clone, Debug, Deserialize)]
pub struct Estacao {
    pub id: usize,
    pub origem: V3,
    /// Matriz de rotação da estação (colunas = eixos da estação no mundo, como na cflib).
    pub rot: [V3; 3],
}

/// Telemetria de um drone. Desconectado: `conectado = false` e o resto `None`.
#[derive(Clone, Debug, Default, Deserialize)]
pub struct DroneEstado {
    pub nome: String,
    pub conectado: bool,
    pub tarefa: Option<String>,
    #[serde(default)]
    pub voando: bool,
    pub pos: Option<V3>,
    pub vel: Option<V3>,
    /// [φ, θ, ψ] em rad, θ > 0 nariz para baixo; corpo → mundo = Rz(ψ) Ry(θ) Rx(φ).
    pub att: Option<V3>,
    pub alvo: Option<V3>,
    pub vbat: Option<f64>,
    pub pm: Option<i64>,
    /// Máscara de bits das estações vistas (bit 0 = estação 1).
    pub estacoes: Option<u32>,
    pub taxas: Option<[f64; 2]>,
    pub lh_status: Option<i64>,
    pub supervisor: Option<u32>,
    pub empuxo: Option<f64>,
    pub motores: Option<[f64; 4]>,
    pub radio_ok: Option<bool>,
}

/// A formação em voo (estagio/formacao.py pela ponte).
#[derive(Clone, Debug, Default, Deserialize)]
pub struct FormacaoEstado {
    pub trajetoria: Option<String>,
    #[serde(default)]
    pub integral: bool,
    /// "pré-voo", "decolagem", "trajetória", "pouso", "fim"
    pub fase: Option<String>,
    #[serde(default)]
    pub drones: Vec<String>,
    pub t: Option<f64>,
    pub duracao: Option<f64>,
    /// onde o centroide deveria estar agora
    #[serde(rename = "ref")]
    pub referencia: Option<V3>,
    /// ‖erro composto‖ de cada drone, m (Eq. 6)
    pub erros: Option<Vec<Option<f64>>>,
}

/// O resultado de uma formação: erros RMS (cm), como estagio.formacao.metricas.
#[derive(Clone, Debug, Deserialize)]
pub struct ResultadoFormacao {
    pub trajetoria: String,
    pub integral: bool,
    pub drones: Vec<String>,
    pub rms: Vec<Option<f64>>,
    pub formacao_rms: Option<f64>,
    pub formacao_max: Option<f64>,
    pub distancia_min: Option<f64>,
    pub amostras: usize,
    pub atraso_ms: Option<f64>,
    pub arquivo: String,
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Nivel {
    Info,
    Aviso,
    Erro,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(tag = "ev", rename_all = "lowercase")]
pub enum Evento {
    Pronto {
        modo: String,
        drones: Vec<DroneInfo>,
        limites: Limites,
        #[serde(default)]
        trajetorias: Vec<String>,
    },
    Estacoes { estacoes: Vec<Estacao> },
    Estado {
        t: f64,
        drones: Vec<DroneEstado>,
        #[serde(default)]
        formacao: Option<FormacaoEstado>,
    },
    /// o caminho de referência do centroide da formação, uma vez por voo
    Referencia { caminho: Vec<V3> },
    Formacao(ResultadoFormacao),
    Bateria { drone: String, vbat: Option<f64> },
    /// drone real que passou para o cabo USB ou voltou ao Crazyradio
    Enlace { drone: String, uri: String },
    Log { drone: Option<String>, nivel: Nivel, texto: String },
    Fim,
}

#[derive(Clone, Debug, Serialize)]
#[serde(tag = "cmd", rename_all = "snake_case")]
pub enum Comando {
    Conectar { drone: String },
    Desconectar { drone: String },
    Baterias,
    Prevoo { drone: String, sem_conferencia: bool, sem_bateria: bool },
    Helices { drone: String },
    Decolar { drone: String, altura: f64, sem_conferencia: bool, sem_bateria: bool },
    Mover { drone: String, dx: f64, dy: f64, dz: f64 },
    Pousar { drone: String },
    Cortar { drone: String },
    PousarTodos,
    CortarTodos,
    Formacao { trajetoria: String, integral: bool, sem_conferencia: bool, sem_bateria: bool },
    Sair,
}

/// Bits de supervisor.info (cflib.crazyflie.supervisor), os mesmos de estagio/drone.py.
pub mod supervisor {
    pub const PODE_ARMAR: u32 = 1 << 0;
    pub const ARMADO: u32 = 1 << 1;
    pub const AUTO_ARMADO: u32 = 1 << 2;
    pub const PODE_VOAR: u32 = 1 << 3;
    pub const VOANDO: u32 = 1 << 4;
    pub const TOMBADO: u32 = 1 << 5;
    pub const TRAVADO: u32 = 1 << 6;
    pub const ACIDENTADO: u32 = 1 << 7;
}

#[cfg(test)]
mod testes {
    use super::*;

    #[test]
    fn le_eventos_do_protocolo() {
        let e: Evento = serde_json::from_str(
            r#"{"ev":"estado","t":1.0,"drones":[{"nome":"cf1","conectado":false,"tarefa":null,"pos":null}]}"#,
        )
        .unwrap();
        assert!(matches!(e, Evento::Estado { .. }));
        let e: Evento = serde_json::from_str(r#"{"ev":"log","drone":null,"nivel":"aviso","texto":"x"}"#).unwrap();
        assert!(matches!(e, Evento::Log { nivel: Nivel::Aviso, .. }));
    }

    #[test]
    fn escreve_comandos_do_protocolo() {
        let s = serde_json::to_string(&Comando::PousarTodos).unwrap();
        assert_eq!(s, r#"{"cmd":"pousar_todos"}"#);
        let s = serde_json::to_string(&Comando::Mover { drone: "cf1".into(), dx: 0.1, dy: 0.0, dz: 0.0 }).unwrap();
        assert!(s.starts_with(r#"{"cmd":"mover","drone":"cf1""#));
    }
}

/// Auxiliares da interface.
impl DroneEstado {
    /// Algum motor girando (teste de hélices, voo): mãos longe.
    pub fn motores_girando(&self) -> bool {
        self.motores.is_some_and(|m| m.iter().any(|&x| x > 0.0)) || self.empuxo.is_some_and(|e| e > 0.0)
    }

    /// Módulo da velocidade, m/s.
    pub fn rapidez(&self) -> Option<f64> {
        self.vel.map(|v| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt())
    }
}
