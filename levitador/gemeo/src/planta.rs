//! Planta real: Arduino com firmware/levitador_pid pela serial (9600 baud, Tempo;Referencia;Altura;PWM).
//! Linux/macOS: a porta é configurada com `stty` e lida como arquivo, sem dependência de serial no Rust.
//! Windows: COMx pelo crate serialport (não há stty, e o COM só abre uma vez).

use std::io::{BufRead, BufReader, ErrorKind, Read, Write};
use std::sync::mpsc::{Receiver, channel};

pub enum Linha {
    Amostra([f64; 4]),
    Texto(String),
    Fim(String),
}

pub struct Planta {
    pub porta: String,
    rx: Receiver<Linha>,
    escrita: Box<dyn Write + Send>,
}

/// dica quando não há porta
pub const SEM_PORTA: &str = if cfg!(windows) {
    "nenhuma porta COM"
} else if cfg!(target_os = "macos") {
    "nenhuma porta /dev/cu.usb*"
} else {
    "nenhuma porta /dev/ttyACM* ou /dev/ttyUSB*"
};

/// portas de Arduino no Windows: todas as COM
#[cfg(windows)]
pub fn portas() -> Vec<String> {
    let mut v: Vec<String> =
        serialport::available_ports().map(|ps| ps.into_iter().map(|p| p.port_name).collect()).unwrap_or_default();
    v.sort();
    v
}

#[cfg(windows)]
fn abrir(porta: &str) -> Result<(Box<dyn Read + Send>, Box<dyn Write + Send>), String> {
    let p = serialport::new(porta, 9600)
        .timeout(std::time::Duration::from_millis(200))
        .dtr_on_open(true)
        .open()
        .map_err(|e| format!("{porta}: {e}"))?;
    let leitura = p.try_clone().map_err(|e| format!("{porta}: {e}"))?;
    Ok((Box::new(leitura), Box::new(p)))
}

#[cfg(unix)]
fn abrir(porta: &str) -> Result<(Box<dyn Read + Send>, Box<dyn Write + Send>), String> {
    use std::fs::{File, OpenOptions};
    let stty_flag = if cfg!(target_os = "macos") { "-f" } else { "-F" };
    let ok = std::process::Command::new("stty")
        .args([stty_flag, porta, "9600", "raw", "-echo"])
        .status()
        .map_err(|e| format!("stty: {e}"))?;
    if !ok.success() {
        return Err(format!("stty falhou em {porta} (permissão? grupo uucp)"));
    }
    let leitura = File::open(porta).map_err(|e| format!("{porta}: {e}"))?;
    let escrita = OpenOptions::new().write(true).open(porta).map_err(|e| format!("{porta}: {e}"))?;
    Ok((Box::new(leitura), Box::new(escrita)))
}

/// portas de Arduino: Linux = ttyACM*/ttyUSB*, macOS = cu.usbmodem*/cu.usbserial*/cu.wchusbserial*
#[cfg(unix)]
pub fn portas() -> Vec<String> {
    let mut v: Vec<String> = std::fs::read_dir("/dev")
        .map(|d| d.filter_map(|e| e.ok()).map(|e| e.path().display().to_string()).collect())
        .unwrap_or_default();
    if cfg!(target_os = "macos") {
        v.retain(|p| {
            p.starts_with("/dev/cu.usbmodem")
                || p.starts_with("/dev/cu.usbserial")
                || p.starts_with("/dev/cu.wchusbserial")
        });
    } else {
        v.retain(|p| p.starts_with("/dev/ttyACM") || p.starts_with("/dev/ttyUSB"));
    }
    v.sort();
    v
}

/// mesma regra do plot_levitador_serial.py: 4 números separados por ';' no fim da linha
pub fn ler_linha(l: &str) -> Option<[f64; 4]> {
    let c: Vec<f64> = l.trim().split(';').map(|s| s.trim().parse().ok()).collect::<Option<_>>()?;
    (c.len() == 4).then(|| [c[0], c[1], c[2], c[3]])
}

impl Planta {
    pub fn conectar(porta: &str) -> Result<Self, String> {
        let (leitura, escrita) = abrir(porta)?;
        let (tx, rx) = channel();
        std::thread::spawn(move || {
            let mut r = BufReader::new(leitura);
            let mut buf = Vec::new();
            loop {
                match r.read_until(b'\n', &mut buf) {
                    Ok(0) => break,
                    Ok(_) => {
                        let l = String::from_utf8_lossy(&buf).trim().to_string();
                        buf.clear();
                        let msg = match ler_linha(&l) {
                            Some(a) => Linha::Amostra(a),
                            None if l.is_empty() || l == "Tempo;Referencia;Altura;PWM" => continue,
                            None => Linha::Texto(l),
                        };
                        if tx.send(msg).is_err() {
                            return; // desconectada pela interface
                        }
                    }
                    // Windows: leitura com timeout; os bytes já lidos ficam em buf até o fim da linha
                    Err(e) if matches!(e.kind(), ErrorKind::TimedOut | ErrorKind::Interrupted) => continue,
                    Err(e) => {
                        let _ = tx.send(Linha::Fim(e.to_string()));
                        return;
                    }
                }
            }
            let _ = tx.send(Linha::Fim("porta fechada".into()));
        });
        Ok(Self { porta: porta.into(), rx, escrita })
    }

    pub fn receber(&self) -> Vec<Linha> {
        self.rx.try_iter().collect()
    }

    /// comando do firmware, ex.: SET REF=25
    pub fn enviar(&mut self, cmd: &str) {
        let _ = writeln!(self.escrita, "{cmd}");
        let _ = self.escrita.flush();
    }
}

#[cfg(test)]
mod testes {
    #[test]
    fn linha_de_telemetria() {
        assert_eq!(super::ler_linha("12.345;20.00;19.87;143"), Some([12.345, 20.0, 19.87, 143.0]));
        assert_eq!(super::ler_linha(">> PARAMETROS ATUALIZADOS"), None);
        assert_eq!(super::ler_linha("Tempo;Referencia;Altura;PWM"), None);
    }
}
