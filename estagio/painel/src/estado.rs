//! Tipos do protocolo painel ↔ ponte (PROTOCOLO.md). Comum à interface e à cena 3D.

use serde::{Deserialize, Deserializer, Serialize};
use std::collections::VecDeque;
use std::time::{Duration, Instant};

pub type V3 = [f64; 3];

/// Desserializa `[f64; N]` opcional tolerando elementos `null` (ex.: NaN/Inf sanitizado):
/// se qualquer componente vier `null` ou fora do tamanho esperado, devolve `Ok(None)` em vez de derrubar o evento `estado`.
fn de_array_opt<'de, D, const N: usize>(deserializer: D) -> Result<Option<[f64; N]>, D::Error>
where
    D: Deserializer<'de>,
{
    let opt = Option::<Vec<Option<f64>>>::deserialize(deserializer)?;
    let Some(vec) = opt else {
        return Ok(None);
    };
    if vec.len() != N {
        return Ok(None);
    }
    let mut out = [0.0; N];
    for (i, item) in vec.into_iter().enumerate() {
        let Some(v) = item else {
            return Ok(None);
        };
        if !v.is_finite() {
            return Ok(None);
        }
        out[i] = v;
    }
    Ok(Some(out))
}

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

fn def_folga_borda() -> f64 {
    0.15
}
fn def_altura_min() -> f64 {
    0.30
}
fn def_altura_max() -> f64 {
    0.70
}
fn def_espacamento() -> f64 {
    0.50
}
fn def_espacamento_min() -> f64 {
    0.35
}
fn def_espacamento_max() -> f64 {
    0.90
}
fn def_d_seg() -> f64 {
    0.35
}
fn def_distancia_min() -> f64 {
    0.25
}
fn def_formas() -> Vec<String> {
    ["posicao_inicial", "triangulo", "v", "linha_x", "linha_y"]
        .into_iter()
        .map(String::from)
        .collect()
}
#[derive(Clone, Debug, Deserialize)]
pub struct LimitesFormacao {
    pub area: [f64; 2],
    pub area_min: f64,
    pub area_max: f64,
    #[serde(default = "def_folga_borda")]
    pub folga_borda: f64,
    pub altura: f64,
    #[serde(default = "def_altura_min")]
    pub altura_min: f64,
    #[serde(default = "def_altura_max")]
    pub altura_max: f64,
    #[serde(default = "def_espacamento")]
    pub espacamento: f64,
    #[serde(default = "def_espacamento_min")]
    pub espacamento_min: f64,
    #[serde(default = "def_espacamento_max")]
    pub espacamento_max: f64,
    #[serde(default = "def_d_seg")]
    pub d_seg: f64,
    #[serde(default = "def_distancia_min")]
    pub distancia_min: f64,
    #[serde(default = "def_formas")]
    pub formas: Vec<String>,
}

impl Default for LimitesFormacao {
    fn default() -> Self {
        Self {
            area: [1.5, 1.5],
            area_min: 0.30,
            area_max: 2.5,
            folga_borda: def_folga_borda(),
            altura: 0.50,
            altura_min: def_altura_min(),
            altura_max: def_altura_max(),
            espacamento: def_espacamento(),
            espacamento_min: def_espacamento_min(),
            espacamento_max: def_espacamento_max(),
            d_seg: def_d_seg(),
            formas: def_formas(),
            distancia_min: def_distancia_min(),
        }
    }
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
    #[serde(default, deserialize_with = "de_array_opt")]
    pub pos: Option<V3>,
    #[serde(default, deserialize_with = "de_array_opt")]
    pub vel: Option<V3>,
    /// [φ, θ, ψ] em rad, θ > 0 nariz para baixo; corpo → mundo = Rz(ψ) Ry(θ) Rx(φ).
    #[serde(default, deserialize_with = "de_array_opt")]
    pub att: Option<V3>,
    #[serde(default, deserialize_with = "de_array_opt")]
    pub alvo: Option<V3>,
    pub vbat: Option<f64>,
    pub pm: Option<i64>,
    /// Máscara de bits das estações vistas (bit 0 = estação 1).
    pub estacoes: Option<u32>,
    #[serde(default, deserialize_with = "de_array_opt")]
    pub taxas: Option<[f64; 2]>,
    pub lh_status: Option<i64>,
    pub supervisor: Option<u32>,
    pub empuxo: Option<f64>,
    pub motores: Option<[Option<f64>; 4]>,
    pub radio_ok: Option<bool>,
    /// problemas do mapa do drone frente ao mapa da sala (vazio = igual); null desconectado
    #[serde(default)]
    pub mapa: Option<Vec<String>>,
    /// o passo da geometria/conferência que espera resposta
    #[serde(default)]
    pub pergunta: Option<Pergunta>,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
pub struct Pergunta {
    pub id: u64,
    pub texto: String,
    pub opcoes: Vec<Opcao>,
    /// pede um número (a altura da caixa da conferência)
    #[serde(default)]
    pub numero: bool,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
pub struct Opcao {
    pub valor: String,
    pub rotulo: String,
    #[serde(default)]
    pub primario: bool,
}

/// O mapa da sala (mapa_sala.yaml) e a conferência com trena.
#[derive(Clone, Debug, Default, Deserialize)]
pub struct MapaSala {
    pub existe: bool,
    /// motivo para refazer a geometria (ou conferir), ou null se o aceite vale
    pub pendente: Option<String>,
    /// ISO 8601 do aceite deste mapa (a geometria gravada ou a conferência com trena aprovada)
    pub conferido_em: Option<String>,
    /// como foi aceito: "geometria simples", "geometria da Bitcraze" ou "trena"
    #[serde(default)]
    pub metodo: Option<String>,
    pub validade_h: Option<f64>,
    pub eixo_x: Option<f64>,
    pub distancia: Option<f64>,
}

/// A formação em voo (estagio/formacao.py pela ponte).
#[derive(Clone, Debug, Default, Deserialize)]
pub struct FormacaoEstado {
    pub trajetoria: Option<String>,
    #[serde(default)]
    pub forma: Option<String>,
    /// "pré-voo", "decolagem", "trajetória", "retorno", "pouso", "fim"
    pub fase: Option<String>,
    #[serde(default)]
    pub drones: Vec<String>,
    pub t: Option<f64>,
    pub duracao: Option<f64>,
    /// onde o centroide deveria estar agora
    #[serde(default, rename = "ref", deserialize_with = "de_array_opt")]
    pub referencia: Option<V3>,
    #[serde(default, deserialize_with = "de_array_opt")]
    pub centro_area: Option<V3>,
    #[serde(default, deserialize_with = "de_array_opt")]
    pub area: Option<[f64; 2]>,
    /// Erro de posição na ida e distância horizontal à partida na volta, em metros
    pub erros: Option<Vec<Option<f64>>>,
    /// menor distância instantânea entre drones, cm
    #[serde(default)]
    pub distancia_min: Option<f64>,
}

#[derive(Clone, Debug, Deserialize)]
pub struct PreviaFormacao {
    pub id: u64,
    pub nominal: bool,
    pub centro: Option<V3>,
    #[serde(default)]
    pub partida: Option<V3>,
    pub drones: Vec<String>,
    pub trilhas: Vec<Vec<V3>>,
    #[serde(default)]
    pub centroide: Vec<V3>,
    #[serde(default)]
    pub waypoints: Vec<V3>,
    #[serde(default)]
    pub duracao: Option<f64>,
    #[serde(default)]
    pub distancia_min: Option<f64>,
    #[serde(default)]
    pub area_usada: Option<[f64; 2]>,
    pub erro: Option<String>,
}

/// O resultado de uma formação: erros RMS (cm), como estagio.formacao.metricas.
#[derive(Clone, Debug, Deserialize)]
pub struct ResultadoFormacao {
    pub trajetoria: String,
    #[serde(default)]
    pub forma: Option<String>,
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
        limites_formacao: LimitesFormacao,
        #[serde(default)]
        trajetorias: Vec<String>,
        #[serde(default)]
        radio_presente: Option<bool>,
        #[serde(default)]
        radios: Vec<String>,
    },
    Estacoes {
        estacoes: Vec<Estacao>,
    },
    Estado {
        t: f64,
        drones: Vec<DroneEstado>,
        #[serde(default)]
        formacao: Option<FormacaoEstado>,
        #[serde(default)]
        radio_presente: Option<bool>,
        #[serde(default)]
        radios: Vec<String>,
    },
    /// o caminho de referência do centroide da formação, uma vez por voo
    Referencia {
        caminho: Vec<V3>,
    },
    PreviaFormacao(PreviaFormacao),
    Formacao(ResultadoFormacao),
    Bateria {
        drone: String,
        vbat: Option<f64>,
    },
    Mapa(MapaSala),
    /// drone real que passou para o cabo USB ou voltou ao Crazyradio
    Enlace {
        drone: String,
        uri: String,
    },
    /// o rádio caiu depois do pouso e a ponte pediu reinício automático
    Reiniciar {
        motivo: String,
        arquivo: String,
        #[serde(default)]
        drones: Vec<String>,
    },
    Log {
        drone: Option<String>,
        nivel: Nivel,
        texto: String,
    },
    Fim,
}

#[derive(Clone, Debug, Serialize)]
#[serde(tag = "cmd", rename_all = "snake_case")]
pub enum Comando {
    Conectar {
        drone: String,
    },
    Desconectar {
        drone: String,
    },
    Baterias,
    Prevoo {
        drone: String,
        sem_conferencia: bool,
        sem_bateria: bool,
        pular_checagens: Vec<&'static str>,
    },
    Helices {
        drone: String,
    },
    Decolar {
        drone: String,
        altura: f64,
        testar_helices: bool,
        sem_conferencia: bool,
        sem_bateria: bool,
        pular_checagens: Vec<&'static str>,
    },
    Mover {
        drone: String,
        dx: f64,
        dy: f64,
        dz: f64,
    },
    Pousar {
        drone: String,
    },
    Cortar {
        drone: String,
    },
    PousarTodos,
    CortarTodos,
    Formacao {
        trajetoria: String,
        forma: String,
        espacamento: f64,
        rotacao: f64,
        altura: f64,
        escala: f64,
        velocidade: f64,
        sem_conferencia: bool,
        sem_bateria: bool,
        pular_checagens: Vec<&'static str>,
        area: [f64; 2],
        #[serde(skip_serializing_if = "Option::is_none")]
        centro_area: Option<[f64; 2]>,
        #[serde(skip_serializing_if = "Option::is_none")]
        pontos_formacao: Option<Vec<[f64; 4]>>,
        #[serde(skip_serializing_if = "Option::is_none")]
        pontos: Option<Vec<Vec<[f64; 2]>>>,
        #[serde(skip_serializing_if = "Option::is_none")]
        drones: Option<Vec<String>>,
    },
    PreviaFormacao {
        id: u64,
        trajetoria: String,
        forma: String,
        espacamento: f64,
        rotacao: f64,
        altura: f64,
        escala: f64,
        velocidade: f64,
        area: [f64; 2],
        #[serde(skip_serializing_if = "Option::is_none")]
        centro_area: Option<[f64; 2]>,
        drones: Vec<String>,
        #[serde(skip_serializing_if = "Option::is_none")]
        pontos_formacao: Option<Vec<[f64; 4]>>,
        #[serde(skip_serializing_if = "Option::is_none")]
        pontos: Option<Vec<Vec<[f64; 2]>>>,
    },
    Geometria {
        drone: String,
        simples: bool,
        eixo_x: f64,
    },
    Conferir {
        drone: String,
    },
    CopiarMapa {
        drone: String,
    },
    Responder {
        drone: String,
        id: u64,
        valor: String,
    },
    Cancelar {
        drone: String,
    },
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

    /// Os bits descrevem o estado atual. Não indicam quem pediu uma parada.
    pub fn bloqueio(s: u32) -> Option<String> {
        let mut motivos = Vec::new();
        if s & TRAVADO != 0 {
            motivos.push("travado");
        }
        if s & TOMBADO != 0 {
            motivos.push("tombado");
        }
        if s & ACIDENTADO != 0 {
            motivos.push("acidentado");
        }
        (!motivos.is_empty()).then(|| motivos.join(" + "))
    }
}

impl DroneEstado {
    pub fn bloqueio(&self) -> Option<String> {
        if !self.conectado {
            return None;
        }
        self.supervisor.and_then(supervisor::bloqueio)
    }
}

#[cfg(test)]
mod testes {
    use super::*;

    #[test]
    fn identifica_os_bits_do_supervisor_sem_inferir_a_causa() {
        use supervisor::*;
        assert_eq!(bloqueio(PODE_VOAR | ARMADO), None);
        assert_eq!(bloqueio(TRAVADO).as_deref(), Some("travado"));
        assert_eq!(
            bloqueio(TOMBADO | ACIDENTADO).as_deref(),
            Some("tombado + acidentado")
        );
    }

    #[test]
    fn le_eventos_do_protocolo() {
        let e: Evento = serde_json::from_str(
            r#"{"ev":"estado","t":1.0,"drones":[{"nome":"cf1","conectado":false,"tarefa":null,"pos":null}]}"#,
        )
        .unwrap();
        assert!(matches!(e, Evento::Estado { .. }));
        // o estado real traz campos que o painel ainda não usa (ex.: enlace); não pode virar "fora do protocolo"
        let e: Evento = serde_json::from_str(r#"{"ev":"estado","t":1.0,"drones":[{"nome":"cf1","conectado":true,"tarefa":null,"voando":false,"pos":[0,0,0],"vel":[0,0,0],"att":[0,0,0],"alvo":null,"vbat":3.9,"pm":0,"estacoes":3,"taxas":[176.0,240.0],"lh_status":2,"supervisor":14,"empuxo":0.0,"motores":[0.0,0.0,0.0,0.0],"radio_ok":true,"mapa":[],"pergunta":null,"enlace":{"latencia_ms":16.3,"atraso_ms":10.1,"registros":0.98,"ritmo":1.0,"congestao":0.16,"qualidade":96.5}}],"formacao":null}"#).unwrap();
        assert!(matches!(e, Evento::Estado { .. }));
        let e: Evento =
            serde_json::from_str(r#"{"ev":"log","drone":null,"nivel":"aviso","texto":"x"}"#)
                .unwrap();
        assert!(matches!(
            e,
            Evento::Log {
                nivel: Nivel::Aviso,
                ..
            }
        ));
        let e: Evento = serde_json::from_str(
            r#"{"ev":"reiniciar","motivo":"Crazyradio 0 falhou","arquivo":"out/voo_real/incidentes_radio.log","drones":["cf1","cf2"]}"#,
        )
        .unwrap();
        assert!(
            matches!(e, Evento::Reiniciar { ref motivo, ref drones, .. } if motivo == "Crazyradio 0 falhou" && drones.len() == 2)
        );
        let e: Evento = serde_json::from_value(serde_json::json!({
            "ev": "previaformacao", "id": 2, "nominal": true, "centro": [0, 0, 0],
            "drones": ["cf1", "cf2"], "trilhas": [[[0, 0.25, 0.5]], [[0, -0.25, 0.5]]], "erro": null,
        })).unwrap();
        assert!(
            matches!(e, Evento::PreviaFormacao(p) if p.id == 2 && p.nominal && p.trilhas.len() == 2)
        );
    }

    #[test]
    fn le_radio_presente_e_tolera_null_em_vetores_fixos() {
        let e: Evento = serde_json::from_str(
            r#"{"ev":"pronto","modo":"real","drones":[{"nome":"cf1","uri":"radio://0/80/2M/E7E7E7E701"}],
                "limites":{"altura":0.5,"altura_min":0.2,"altura_max":0.7,"desvio_max":0.2,"bateria_min":3.8,"bateria_critica":3.15},
                "radio_presente":false,"radios":[]}"#,
        )
        .unwrap();
        assert!(matches!(
            e,
            Evento::Pronto {
                radio_presente: Some(false),
                ref radios,
                ..
            } if radios.is_empty()
        ));

        let e: Evento = serde_json::from_str(
            r#"{"ev":"estado","t":2.5,"radio_presente":true,"radios":["1234","5678"],
                "drones":[{"nome":"cf1","conectado":true,"tarefa":null,"voando":false,
                "pos":[0.1,null,0.5],"vel":[0.0,0.0,0.0],"att":null,"alvo":[0.0,0.0,0.5],
                "taxas":[120.0,null]}],
                "formacao":{"trajetoria":"oito","fase":"trajetória","ref":[0.1,null,0.5],"area":[1.5,1.5]}}"#,
        )
        .unwrap();
        match e {
            Evento::Estado {
                radio_presente,
                radios,
                drones,
                formacao,
                ..
            } => {
                assert_eq!(radio_presente, Some(true));
                assert_eq!(radios, vec!["1234", "5678"]);
                assert_eq!(drones[0].pos, None);
                assert_eq!(drones[0].vel, Some([0.0, 0.0, 0.0]));
                assert_eq!(drones[0].taxas, None);
                let f = formacao.unwrap();
                assert_eq!(f.referencia, None);
                assert_eq!(f.area, Some([1.5, 1.5]));
            }
            _ => panic!("esperava Evento::Estado"),
        }
    }

    #[test]
    fn controle_reinicio_aplica_cooldown_janela_e_reset() {
        let t0 = Instant::now();
        let mut c = ControleReinicioAuto::novo(
            Duration::from_secs(600),
            3,
            Duration::from_secs(30),
        );

        // 1º reinício passa
        assert_eq!(c.tentar_registrar(t0), Ok(1));
        assert!(c.bloqueio_ativo.is_none());

        // dentro do cooldown (10 s) bloqueia
        assert_eq!(
            c.tentar_registrar(t0 + Duration::from_secs(10)),
            Err(BloqueioReinicio::Cooldown { restante_s: 20 })
        );
        assert!(matches!(
            c.bloqueio_ativo,
            Some(BloqueioReinicio::Cooldown { .. })
        ));

        // após o cooldown (35 s) passa o 2º e depois o 3º (70 s)
        assert_eq!(c.tentar_registrar(t0 + Duration::from_secs(35)), Ok(2));
        assert_eq!(c.tentar_registrar(t0 + Duration::from_secs(70)), Ok(3));

        // 4º dentro de 10 min bloqueia por limite da janela
        assert_eq!(
            c.tentar_registrar(t0 + Duration::from_secs(120)),
            Err(BloqueioReinicio::LimiteJanela {
                contagem: 3,
                maximo: 3,
                janela_min: 10
            })
        );
        assert!(matches!(
            c.bloqueio_ativo,
            Some(BloqueioReinicio::LimiteJanela { .. })
        ));

        // expiração da janela libera novamente (601 s após o 1º)
        c.expirar(t0 + Duration::from_secs(601));
        assert!(c.bloqueio_ativo.is_none());
        assert_eq!(c.contagem_ativa(t0 + Duration::from_secs(601)), 2);
        assert_eq!(c.tentar_registrar(t0 + Duration::from_secs(601)), Ok(3));

        // reset manual limpa contador e bloqueio
        let _ = c.tentar_registrar(t0 + Duration::from_secs(605));
        assert!(c.bloqueio_ativo.is_some());
        c.resetar();
        assert!(c.bloqueio_ativo.is_none());
        assert_eq!(c.tentar_registrar(t0 + Duration::from_secs(606)), Ok(1));
    }

    #[test]
    fn reconexao_pos_reinicio_nao_dispara_sem_radio_e_aplica_backoff() {
        let t0 = Instant::now();
        let validos = vec!["cf1".into(), "cf2".into(), "cf3".into()];
        let mut r = ReconexaoPosReinicio::default();
        r.agendar(vec!["cf1".into(), "cf2".into()]);

        // ponte fica pronta sem Crazyradio: não dispara conectar, gera aviso e agenda backoff
        let aviso = r.ao_pronto(t0, &validos, Some(false), &[]);
        assert!(aviso.as_deref().is_some_and(|s| s.contains("Crazyradio ausente")));
        assert!(r.radio_ausente);
        assert!(r.proximo_lote(t0, Some(false)).unwrap().is_empty());

        // após 2 s ainda sem rádio: não dispara conectar, avança backoff (4 s)
        let res = r.proximo_lote(t0 + Duration::from_secs(2), Some(false));
        assert!(res.is_err());
        assert_eq!(r.espera_atual(), Duration::from_secs(4));

        // dongle volta: retoma imediatamente
        let seriais = vec!["SER-0".to_string()];
        let voltou = r.atualizar_radio(t0 + Duration::from_secs(3), Some(true), &seriais);
        assert!(voltou.as_deref().is_some_and(|s| s.contains("detectado novamente")));
        assert!(!r.radio_ausente);
        let lote = r.proximo_lote(t0 + Duration::from_secs(3), Some(true)).unwrap();
        assert_eq!(lote, vec!["cf1", "cf2"]);
        assert_eq!(r.drones_pendentes(), vec!["cf1", "cf2"]);

        // se conectar falhar por erro de rádio, recoloca o drone e aplica backoff crescente
        let falha = r.registrar_falha_radio(t0 + Duration::from_secs(4), Some("cf1"));
        assert!(falha.as_deref().is_some_and(|s| s.contains("Crazyradio ausente")));
        assert!(r.radio_ausente);
        assert_eq!(r.tentativa, 1);
        assert!(r.proximo_lote(t0 + Duration::from_secs(5), None).unwrap().is_empty());
        let retry = r.proximo_lote(t0 + Duration::from_secs(6), None).unwrap();
        assert_eq!(retry, vec!["cf1"]);

        // erro não-rádio remove o drone de em_curso em vez de travá-lo pendente
        r.descartar_em_curso("cf1");
        assert_eq!(r.drones_pendentes(), vec!["cf2"]);

        // quando o último drone conecta, limpa tudo
        r.marcar_conectado("cf2");
        assert!(!r.pendente());
        assert!(!r.radio_ausente);
    }

    #[test]
    fn reconexao_mantem_backoff_quando_dongle_0_morre_mas_dongle_1_segue_ativo() {
        let t0 = Instant::now();
        let validos = vec!["cf1".into(), "cf2".into(), "cf3".into()];
        let so_dongle1 = vec!["SER-1".to_string()];
        let dois_dongles = vec!["SER-1".to_string(), "SER-0".to_string()];

        let mut r = ReconexaoPosReinicio::default();
        r.agendar(vec!["cf1".into(), "cf2".into(), "cf3".into()]);

        // ponte sobe com dongle 1 ativo (`radio_presente: true`, `radios: ["SER-1"]`)
        assert!(r.ao_pronto(t0, &validos, Some(true), &so_dongle1).is_none());
        let lote = r.proximo_lote(t0, Some(true)).unwrap();
        assert_eq!(lote, vec!["cf1", "cf2", "cf3"]);

        // cf2 conecta pelo dongle 1; cf1 falha porque dongle 0 está morto
        r.marcar_conectado("cf2");
        let falha = r.registrar_falha_radio(t0 + Duration::from_millis(100), Some("cf1"));
        assert!(falha.is_some());
        assert!(r.radio_ausente);
        assert_eq!(r.tentativa, 1);

        // 50 ms depois chega Evento::Estado a 20 Hz ainda com radio_presente=true e mesmo ["SER-1"]:
        // NÃO pode resetar backoff nem re-disparar conectar imediatamente!
        assert!(
            r.atualizar_radio(t0 + Duration::from_millis(150), Some(true), &so_dongle1)
                .is_none()
        );
        assert!(r.radio_ausente);
        assert_eq!(r.tentativa, 1);
        assert!(
            r.proximo_lote(t0 + Duration::from_millis(200), Some(true))
                .unwrap()
                .is_empty()
        );

        // quando o operador repluga o dongle 0 e surge o serial novo "SER-0", retoma na hora
        let retomou = r.atualizar_radio(t0 + Duration::from_millis(500), Some(true), &dois_dongles);
        assert!(retomou.as_deref().is_some_and(|s| s.contains("novo Crazyradio")));
        assert!(!r.radio_ausente);
        assert_eq!(r.tentativa, 0);
        let lote2 = r
            .proximo_lote(t0 + Duration::from_millis(500), Some(true))
            .unwrap();
        assert_eq!(lote2, vec!["cf1", "cf3"]);
    }

    #[test]
    fn escreve_comandos_do_protocolo() {
        let s = serde_json::to_string(&Comando::PousarTodos).unwrap();
        assert_eq!(s, r#"{"cmd":"pousar_todos"}"#);
        let s = serde_json::to_string(&Comando::Mover {
            drone: "cf1".into(),
            dx: 0.1,
            dy: 0.0,
            dz: 0.0,
        })
        .unwrap();
        assert!(s.starts_with(r#"{"cmd":"mover","drone":"cf1""#));
        let comando = Comando::Formacao {
            trajetoria: "personalizada".into(),
            forma: "v".into(),
            espacamento: 0.55,
            rotacao: 15.0,
            altura: 0.5,
            escala: 0.8,
            velocidade: 1.0,
            sem_conferencia: false,
            sem_bateria: false,
            pular_checagens: vec![],
            area: [1.5, 1.4],
            centro_area: Some([0.1, -0.2]),
            pontos_formacao: Some(vec![[0.2, 0.0, 0.0, 30.0], [0.2, 0.2, 0.1, 0.0]]),
            pontos: None,
            drones: Some(vec!["cf1".into(), "cf3".into()]),
        };
        let s = serde_json::to_value(comando).unwrap();
        assert_eq!(s["cmd"], "formacao");
        assert!(s.get("integral").is_none());
        assert!(s.get("lei").is_none());
        assert_eq!(s["forma"], "v");
        assert_eq!(s["area"], serde_json::json!([1.5, 1.4]));
        assert_eq!(s["centro_area"], serde_json::json!([0.1, -0.2]));
        assert_eq!(
            s["pontos_formacao"],
            serde_json::json!([[0.2, 0.0, 0.0, 30.0], [0.2, 0.2, 0.1, 0.0]])
        );
        assert_eq!(s["drones"], serde_json::json!(["cf1", "cf3"]));
    }
}

/// Auxiliares da interface.
impl DroneEstado {
    /// Algum motor girando (teste de hélices, voo): mãos longe.
    pub fn motores_girando(&self) -> bool {
        self.motores
            .is_some_and(|m| m.into_iter().flatten().any(|x| x > 0.0))
            || self.empuxo.is_some_and(|e| e > 0.0)
    }

    /// Módulo da velocidade, m/s.
    pub fn rapidez(&self) -> Option<f64> {
        self.vel
            .map(|v| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt())
    }
}

/// Motivo pelo qual um reinício automático da ponte foi bloqueado (cooldown ou limite na janela).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BloqueioReinicio {
    Cooldown {
        restante_s: u64,
    },
    LimiteJanela {
        contagem: usize,
        maximo: usize,
        janela_min: u64,
    },
}

impl BloqueioReinicio {
    pub fn mensagem(&self) -> String {
        match self {
            BloqueioReinicio::Cooldown { restante_s } => format!(
                "reinício automático em pausa (aguarde {restante_s} s ou use \"Reiniciar ponte\")"
            ),
            BloqueioReinicio::LimiteJanela {
                contagem,
                maximo,
                janela_min,
            } => format!(
                "limite de reinícios automáticos atingido ({contagem}/{maximo} em {janela_min} min): verifique/reconecte o Crazyradio USB e reconecte manualmente ou reinicie a ponte"
            ),
        }
    }
}

/// Controla cooldown e limite de reinícios automáticos dentro de uma janela deslizante.
#[derive(Clone, Debug)]
pub struct ControleReinicioAuto {
    pub janela: Duration,
    pub max_reinicios: usize,
    pub cooldown: Duration,
    historico: VecDeque<Instant>,
    pub bloqueio_ativo: Option<BloqueioReinicio>,
}

impl Default for ControleReinicioAuto {
    fn default() -> Self {
        Self::novo(Duration::from_secs(600), 3, Duration::from_secs(30))
    }
}

impl ControleReinicioAuto {
    pub fn novo(janela: Duration, max_reinicios: usize, cooldown: Duration) -> Self {
        Self {
            janela,
            max_reinicios,
            cooldown,
            historico: VecDeque::new(),
            bloqueio_ativo: None,
        }
    }

    /// Remove registros fora da janela deslizante e limpa o alerta se o bloqueio já expirou.
    pub fn expirar(&mut self, agora: Instant) {
        while self
            .historico
            .front()
            .is_some_and(|t| agora.saturating_duration_since(*t) >= self.janela)
        {
            self.historico.pop_front();
        }
        match self.bloqueio_ativo {
            Some(BloqueioReinicio::LimiteJanela { .. }) if self.historico.len() < self.max_reinicios => {
                self.bloqueio_ativo = None;
            }
            Some(BloqueioReinicio::Cooldown { .. }) => {
                let restante = self.historico.back().and_then(|ult| {
                    let dec = agora.saturating_duration_since(*ult);
                    (dec < self.cooldown).then(|| (self.cooldown - dec).as_secs().max(1))
                });
                self.bloqueio_ativo =
                    restante.map(|restante_s| BloqueioReinicio::Cooldown { restante_s });
            }
            _ => {}
        }
    }

    /// Tenta autorizar um reinício automático. Se permitido, registra o instante e devolve a contagem na janela.
    pub fn tentar_registrar(&mut self, agora: Instant) -> Result<usize, BloqueioReinicio> {
        self.expirar(agora);
        if self.historico.len() >= self.max_reinicios {
            let b = BloqueioReinicio::LimiteJanela {
                contagem: self.historico.len(),
                maximo: self.max_reinicios,
                janela_min: (self.janela.as_secs() / 60).max(1),
            };
            self.bloqueio_ativo = Some(b.clone());
            return Err(b);
        }
        if let Some(ult) = self.historico.back() {
            let dec = agora.saturating_duration_since(*ult);
            if dec < self.cooldown {
                let restante_s = (self.cooldown - dec).as_secs().max(1);
                let b = BloqueioReinicio::Cooldown { restante_s };
                self.bloqueio_ativo = Some(b.clone());
                return Err(b);
            }
        }
        self.historico.push_back(agora);
        self.bloqueio_ativo = None;
        Ok(self.historico.len())
    }

    /// Zera o histórico e o alerta (ex.: reconexão manual bem-sucedida ou reinício manual da ponte).
    pub fn resetar(&mut self) {
        self.historico.clear();
        self.bloqueio_ativo = None;
    }

    #[cfg(test)]
    pub fn contagem_ativa(&mut self, agora: Instant) -> usize {
        self.expirar(agora);
        self.historico.len()
    }
}

/// Reconhece mensagens de log da ponte que indicam Crazyradio ausente ou travado no USB.
pub fn erro_de_radio_ausente(texto: &str) -> bool {
    let b = texto.to_lowercase();
    b.contains("sem crazyradio")
        || b.contains("couldn't load link driver")
        || b.contains("input/output error")
        || b.contains("errno 5")
        || b.contains("falha na comunicação com o crazyradio")
}

/// Degraus de espera (backoff exponencial limitado) para reconexão após reinício automático.
const BACKOFF_RECONEXAO_S: [u64; 5] = [2, 4, 8, 15, 30];

/// Gerencia a reconexão automática após um reinício da ponte sem disparar `conectar` cegamente
/// enquanto o Crazyradio está ausente.
#[derive(Clone, Debug, Default)]
pub struct ReconexaoPosReinicio {
    pub drones: Vec<String>,
    /// drones com tentativa em andamento (aguardando conexão ou erro)
    em_curso: Vec<String>,
    pub tentativa: u32,
    pub proxima_tentativa: Option<Instant>,
    pub radio_ausente: bool,
    pub aviso_ativo: Option<String>,
    ultimo_radio_presente: Option<bool>,
    ultimos_radios: Vec<String>,
}

impl ReconexaoPosReinicio {
    /// Prepara a fila de drones para reconectar depois do reinício da ponte.
    pub fn agendar(&mut self, drones: Vec<String>) {
        self.drones = drones;
        self.em_curso.clear();
        self.tentativa = 0;
        self.proxima_tentativa = None;
        self.radio_ausente = false;
        self.aviso_ativo = None;
        self.ultimo_radio_presente = None;
        self.ultimos_radios.clear();
    }

    pub fn limpar(&mut self) {
        self.drones.clear();
        self.em_curso.clear();
        self.tentativa = 0;
        self.proxima_tentativa = None;
        self.radio_ausente = false;
        self.aviso_ativo = None;
    }

    pub fn pendente(&self) -> bool {
        !self.drones.is_empty() || !self.em_curso.is_empty()
    }

    /// Todos os drones ainda aguardando reconexão (na fila + com tentativa em curso), sem duplicatas.
    pub fn drones_pendentes(&self) -> Vec<String> {
        let mut todos = self.drones.clone();
        for d in &self.em_curso {
            if !todos.contains(d) {
                todos.push(d.clone());
            }
        }
        todos
    }

    pub fn espera_atual(&self) -> Duration {
        let idx = (self.tentativa as usize).min(BACKOFF_RECONEXAO_S.len() - 1);
        Duration::from_secs(BACKOFF_RECONEXAO_S[idx])
    }

    pub fn segundos_restantes(&self, agora: Instant) -> Option<u64> {
        self.proxima_tentativa.map(|prox| {
            prox.saturating_duration_since(agora)
                .as_secs_f64()
                .ceil() as u64
        })
    }

    /// Chamado quando a ponte anuncia `pronto` com a lista válida de drones e o estado atual do rádio.
    /// Devolve `Some(mensagem_aviso)` quando a reconexão ficou aguardando o Crazyradio voltar.
    pub fn ao_pronto(
        &mut self,
        agora: Instant,
        drones_validos: &[String],
        radio_presente: Option<bool>,
        radios: &[String],
    ) -> Option<String> {
        self.drones.retain(|n| drones_validos.iter().any(|v| v == n));
        self.em_curso.clear();
        self.ultimo_radio_presente = radio_presente;
        self.ultimos_radios = radios.to_vec();
        if self.drones.is_empty() {
            self.limpar();
            return None;
        }
        if radio_presente == Some(false) {
            self.radio_ausente = true;
            let espera = self.espera_atual();
            self.proxima_tentativa = Some(agora + espera);
            let msg = format!(
                "Crazyradio ausente — reconecte o dongle USB; aguardando rádio para reconectar {} (nova tentativa em {} s)",
                self.drones.join(", "),
                espera.as_secs()
            );
            self.aviso_ativo = Some(msg.clone());
            Some(msg)
        } else {
            self.radio_ausente = false;
            self.aviso_ativo = None;
            self.proxima_tentativa = Some(agora);
            None
        }
    }

    /// Atualiza o estado conforme `radio_presente` e `radios` relatados em `estado`.
    /// Só retoma imediatamente se houve transição real `Some(false) -> Some(true)` ou se apareceu
    /// um novo serial de dongle USB (evitando loop quando o dongle 0 falhou e o dongle 1 segue ativo).
    pub fn atualizar_radio(
        &mut self,
        agora: Instant,
        radio_presente: Option<bool>,
        radios: &[String],
    ) -> Option<String> {
        let anterior = self.ultimo_radio_presente;
        let novo_serial = radios.iter().any(|s| !self.ultimos_radios.contains(s));
        self.ultimo_radio_presente = radio_presente;
        self.ultimos_radios = radios.to_vec();
        if !self.pendente() {
            return None;
        }
        match (anterior, radio_presente) {
            (Some(false), Some(true)) => {
                // O rádio passou de ausente para presente: retoma imediatamente
                for d in std::mem::take(&mut self.em_curso) {
                    if !self.drones.contains(&d) {
                        self.drones.push(d);
                    }
                }
                self.radio_ausente = false;
                self.tentativa = 0;
                self.proxima_tentativa = Some(agora);
                self.aviso_ativo = None;
                Some(format!(
                    "Crazyradio detectado novamente — retomando reconexão de {}",
                    self.drones.join(", ")
                ))
            }
            (_, Some(true)) if self.radio_ausente && novo_serial => {
                // Um dongle adicional voltou ao USB (ex.: dongle 0 replugado enquanto dongle 1 seguia ativo)
                for d in std::mem::take(&mut self.em_curso) {
                    if !self.drones.contains(&d) {
                        self.drones.push(d);
                    }
                }
                self.radio_ausente = false;
                self.tentativa = 0;
                self.proxima_tentativa = Some(agora);
                self.aviso_ativo = None;
                Some(format!(
                    "novo Crazyradio detectado — retomando reconexão de {}",
                    self.drones.join(", ")
                ))
            }
            (_, Some(false)) if !self.radio_ausente => {
                for d in std::mem::take(&mut self.em_curso) {
                    if !self.drones.contains(&d) {
                        self.drones.push(d);
                    }
                }
                self.radio_ausente = true;
                let espera = self.espera_atual();
                self.proxima_tentativa = Some(agora + espera);
                let msg = format!(
                    "Crazyradio ausente — reconecte o dongle USB (aguardando para reconectar {})",
                    self.drones.join(", ")
                );
                self.aviso_ativo = Some(msg.clone());
                Some(msg)
            }
            _ => None,
        }
    }

    /// Remove um drone quando ele já conectou (ou foi operado manualmente).
    pub fn marcar_conectado(&mut self, nome: &str) {
        self.drones.retain(|n| n != nome);
        self.em_curso.retain(|n| n != nome);
        if !self.pendente() {
            self.limpar();
        }
    }

    /// Remove um drone de `em_curso` quando a tentativa falhou por erro não relacionado ao rádio
    /// (ex.: drone desligado), evitando deixá-lo preso permanentemente em estado pendente.
    pub fn descartar_em_curso(&mut self, nome: &str) {
        self.em_curso.retain(|n| n != nome);
        if !self.pendente() {
            self.limpar();
        }
    }

    /// Quando uma tentativa de `conectar` falha por rádio ausente/travado, recoloca o drone na fila
    /// e aplica backoff em vez de disparar novas tentativas sem pausa.
    pub fn registrar_falha_radio(&mut self, agora: Instant, drone: Option<&str>) -> Option<String> {
        if !self.pendente() {
            return None;
        }
        if let Some(n) = drone {
            self.em_curso.retain(|d| d != n);
            if !self.drones.iter().any(|d| d == n) {
                self.drones.push(n.to_string());
            }
        } else {
            for d in std::mem::take(&mut self.em_curso) {
                if !self.drones.contains(&d) {
                    self.drones.push(d);
                }
            }
        }
        let espera = self.espera_atual();
        self.tentativa = self.tentativa.saturating_add(1);
        self.proxima_tentativa = Some(agora + espera);
        self.radio_ausente = true;
        let msg = format!(
            "Crazyradio ausente — reconecte o dongle USB; nova tentativa para {} em {} s (tentativa {})",
            self.drones.join(", "),
            espera.as_secs(),
            self.tentativa + 1
        );
        self.aviso_ativo = Some(msg.clone());
        Some(msg)
    }

    /// Verifica se chegou a hora de disparar uma rodada de `conectar`.
    /// Se `radio_presente == Some(false)`, NÃO dispara `conectar` — apenas avança o backoff
    /// e mantém o aviso explícito enquanto espera o dongle USB voltar.
    pub fn proximo_lote(
        &mut self,
        agora: Instant,
        radio_presente: Option<bool>,
    ) -> Result<Vec<String>, Option<String>> {
        if self.drones.is_empty() {
            return Ok(Vec::new());
        }
        let Some(prox) = self.proxima_tentativa else {
            return Ok(Vec::new());
        };
        if agora < prox {
            return Ok(Vec::new());
        }
        if radio_presente == Some(false) {
            self.radio_ausente = true;
            self.tentativa = self.tentativa.saturating_add(1);
            let espera = self.espera_atual();
            self.proxima_tentativa = Some(agora + espera);
            let msg = format!(
                "Crazyradio ausente — reconecte o dongle USB; aguardando para reconectar {} (próxima checagem em {} s)",
                self.drones.join(", "),
                espera.as_secs()
            );
            self.aviso_ativo = Some(msg.clone());
            return Err(Some(msg));
        }
        let lote = std::mem::take(&mut self.drones);
        for d in &lote {
            if !self.em_curso.contains(d) {
                self.em_curso.push(d.clone());
            }
        }
        self.proxima_tentativa = None;
        Ok(lote)
    }
}
