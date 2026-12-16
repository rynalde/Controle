//! Cliente da ponte Python (PROTOCOLO.md): abre `uv run python -m estagio ponte [--sim]` na raiz do repositório,
//! uma thread por pipe lê as linhas e as põe num canal que a interface esvazia a cada quadro. `Fonte` é a interface
//! comum à ponte e à demonstração (demo.rs).

use crate::estado::{Comando, Evento, Nivel};
use std::io::{BufRead, BufReader, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::time::{Duration, Instant};

/// O que chega da fonte: um evento do protocolo ou uma linha de texto para o registro.
#[derive(Debug)]
pub enum Entrada {
    Ev(Evento),
    Texto { nivel: Nivel, texto: String },
}

pub trait Fonte {
    /// Tudo o que chegou desde a última chamada (não bloqueia).
    fn receber(&mut self) -> Vec<Entrada>;
    fn enviar(&mut self, c: &Comando) -> Result<(), String>;
    /// `Some(motivo)` quando a fonte acabou (processo encerrado).
    fn encerrada(&mut self) -> Option<String>;
    /// Pede o fim: `sair` e fecha o stdin (a ponte pousa quem voa e encerra).
    fn sair(&mut self);
    /// Mata sem esperar.
    fn matar(&mut self);
}

/// Raiz do repositório (o painel fica em estagio/painel).
pub fn raiz() -> PathBuf {
    let p = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../.."));
    p.canonicalize().unwrap_or_else(|_| p.to_path_buf())
}

/// Linha do stdout: um evento JSON; o que não for evento vai para o registro como aviso com o erro exato do parser.
pub fn ler_stdout(linha: &str) -> Option<Entrada> {
    let l = linha.trim();
    if l.is_empty() {
        return None;
    }
    Some(match serde_json::from_str::<Evento>(l) {
        Ok(e) => Entrada::Ev(e),
        Err(err) => {
            eprintln!("painel: stdout fora do protocolo ({err}): {l}");
            Entrada::Texto {
                nivel: Nivel::Aviso,
                texto: format!("ponte (fora do protocolo: {err}): {l}"),
            }
        }
    })
}

/// Linha do stderr: texto livre (cflib, avisos do Python).
pub fn ler_stderr(linha: &str) -> Option<Entrada> {
    let l = linha.trim_end();
    (!l.trim().is_empty()).then(|| Entrada::Texto {
        nivel: Nivel::Info,
        texto: format!("ponte: {l}"),
    })
}

fn ler_pipe(
    pipe: impl Read + Send + 'static,
    tx: Sender<Entrada>,
    ler: fn(&str) -> Option<Entrada>,
) {
    std::thread::spawn(move || {
        let mut r = BufReader::new(pipe);
        let mut buf = Vec::new();
        loop {
            buf.clear();
            match r.read_until(b'\n', &mut buf) {
                Ok(0) | Err(_) => break,
                Ok(_) => {
                    if let Some(e) = ler(&String::from_utf8_lossy(&buf)) {
                        if tx.send(e).is_err() {
                            break;
                        }
                    }
                }
            }
        }
    });
}

pub struct Ponte {
    filho: Child,
    stdin: Option<ChildStdin>,
    rx: Receiver<Entrada>,
    fim: Option<String>,
}

impl Ponte {
    /// `uv run python -m estagio ponte [--sim]` na raiz do repositório.
    pub fn abrir(sim: bool) -> Result<Ponte, String> {
        let mut c = Command::new("uv");
        c.args(["run", "python", "-m", "estagio", "ponte"]);
        if sim {
            c.arg("--sim");
            if std::env::args().any(|a| a == "--ideal") {
                c.arg("--ideal"); // CrazySim sem vento, turbulência nem diferença de massa
            }
        }
        c.current_dir(raiz()).env("PYTHONUNBUFFERED", "1");
        Ponte::com(c).map_err(|e| format!("não abri a ponte (uv run python -m estagio ponte): {e}"))
    }

    /// Qualquer processo que fale o protocolo (os testes usam `sh`).
    pub fn com(mut c: Command) -> Result<Ponte, String> {
        c.stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        #[cfg(unix)]
        {
            // grupo próprio: o Ctrl+C do terminal não chega direto à ponte, e `matar` alcança o python sob o uv
            use std::os::unix::process::CommandExt;
            c.process_group(0);
        }
        let mut filho = c.spawn().map_err(|e| e.to_string())?;
        let (tx, rx) = channel();
        ler_pipe(filho.stdout.take().unwrap(), tx.clone(), ler_stdout);
        ler_pipe(filho.stderr.take().unwrap(), tx, ler_stderr);
        let stdin = filho.stdin.take();
        Ok(Ponte {
            filho,
            stdin,
            rx,
            fim: None,
        })
    }

    /// Espera até `limite` o processo acabar; mata depois disso.
    fn esperar(&mut self, limite: Duration) {
        let fim = Instant::now() + limite;
        while Instant::now() < fim {
            if self.encerrada().is_some() {
                return;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        self.matar();
    }
}

impl Fonte for Ponte {
    fn receber(&mut self) -> Vec<Entrada> {
        self.rx.try_iter().collect()
    }

    fn enviar(&mut self, c: &Comando) -> Result<(), String> {
        let Some(stdin) = self.stdin.as_mut() else {
            return Err("stdin da ponte fechado".into());
        };
        let mut s = serde_json::to_string(c).map_err(|e| e.to_string())?;
        s.push('\n');
        stdin
            .write_all(s.as_bytes())
            .and_then(|_| stdin.flush())
            .map_err(|e| format!("não escrevi na ponte: {e}"))
    }

    fn encerrada(&mut self) -> Option<String> {
        if self.fim.is_none() {
            if let Ok(Some(st)) = self.filho.try_wait() {
                self.fim = Some(match st.code() {
                    Some(0) => "a ponte encerrou".into(),
                    Some(c) => format!("a ponte encerrou com código {c}"),
                    None => "a ponte foi morta por um sinal".into(),
                });
            }
        }
        self.fim.clone()
    }

    fn sair(&mut self) {
        let _ = self.enviar(&Comando::Sair);
        self.stdin = None;
    }

    /// SIGTERM só ao uv (que o repassa ao python: a ponte pousa, fecha os drones e depois o simulador); se em 5 s
    /// não acabou, SIGKILL no grupo inteiro. Matar o grupo de cara derrubava o CrazySim antes da ponte, e ela
    /// ficava presa fechando drones mortos.
    fn matar(&mut self) {
        #[cfg(unix)]
        {
            let _ = Command::new("kill")
                .args(["-TERM", &self.filho.id().to_string()])
                .status();
            let fim = Instant::now() + Duration::from_secs(5);
            while Instant::now() < fim && matches!(self.filho.try_wait(), Ok(None)) {
                std::thread::sleep(Duration::from_millis(50));
            }
            let _ = Command::new("kill")
                .args(["-KILL", &format!("-{}", self.filho.id())])
                .status();
        }
        let _ = self.filho.kill();
        let _ = self.filho.wait();
        self.encerrada();
    }
}

impl Drop for Ponte {
    /// Rede de segurança (pânico, saída sem fechar a janela): pede `sair` e espera o pouso até 15 s.
    fn drop(&mut self) {
        if self.encerrada().is_none() {
            self.sair();
            self.esperar(Duration::from_secs(15));
        }
    }
}

#[cfg(test)]
mod testes {
    use super::*;

    #[test]
    fn linhas_do_stdout() {
        assert!(ler_stdout("  \n").is_none());
        let e = ler_stdout(r#"{"ev":"bateria","drone":"cf2","vbat":3.92}"#).unwrap();
        assert!(
            matches!(e, Entrada::Ev(Evento::Bateria { ref drone, vbat: Some(v) }) if drone == "cf2" && v == 3.92)
        );
        let e = ler_stdout(r#"{"ev":"pronto","modo":"sim","drones":[{"nome":"cf1","uri":"udp://x"}],
            "limites":{"altura":0.5,"altura_min":0.2,"altura_max":0.7,"desvio_max":0.2,"bateria_min":3.8,"bateria_critica":3.15}}"#
            .replace('\n', " ")
            .as_str())
        .unwrap();
        assert!(matches!(e, Entrada::Ev(Evento::Pronto { ref drones, .. }) if drones.len() == 1));
        // evento desconhecido, tipo inválido ou texto solto: registro, como aviso, com erro do serde_json e linha crua
        for (l, trecho_erro) in [
            ("Traceback (most recent call last):", "expected value"),
            (r#"{"ev":"novo"}"#, "unknown variant"),
            ("{quebrado", "key must be a string"),
            (r#"{"ev":"estado","t":"oops","drones":[]}"#, "invalid type"),
        ] {
            let e = ler_stdout(l).unwrap();
            assert!(
                matches!(e, Entrada::Texto { nivel: Nivel::Aviso, ref texto }
                    if texto.contains(l) && texto.contains(trecho_erro)),
                "esperava erro contendo {trecho_erro:?} e linha {l:?}, veio {e:?}"
            );
        }
    }

    #[test]
    fn linhas_do_stderr() {
        assert!(ler_stderr("\n").is_none());
        let e = ler_stderr("WARNING:cflib: sem rádio\n").unwrap();
        assert!(
            matches!(e, Entrada::Texto { nivel: Nivel::Info, ref texto } if texto == "ponte: WARNING:cflib: sem rádio")
        );
    }

    #[cfg(unix)]
    #[test]
    fn conversa_com_um_processo() {
        // eco: um evento e uma linha solta no stdout; o comando recebido volta pelo stderr
        let mut c = Command::new("sh");
        c.args([
            "-c",
            r#"printf '{"ev":"fim"}\nolá\n'; read l; echo "$l" >&2"#,
        ]);
        let mut p = Ponte::com(c).unwrap();
        p.enviar(&Comando::Pousar {
            drone: "cf1".into(),
        })
        .unwrap();
        let fim = Instant::now() + Duration::from_secs(5);
        let mut todas = Vec::new();
        while Instant::now() < fim && (todas.len() < 3 || p.encerrada().is_none()) {
            todas.extend(p.receber());
            std::thread::sleep(Duration::from_millis(10));
        }
        todas.extend(p.receber());
        assert!(todas.iter().any(|e| matches!(e, Entrada::Ev(Evento::Fim))));
        assert!(
            todas
                .iter()
                .any(|e| matches!(e, Entrada::Texto { texto, .. } if texto.ends_with("olá")))
        );
        assert!(todas.iter().any(|e| matches!(e, Entrada::Texto { texto, .. } if texto == r#"ponte: {"cmd":"pousar","drone":"cf1"}"#)));
        assert_eq!(p.encerrada().as_deref(), Some("a ponte encerrou"));
    }
}
