//! Gêmeo digital: planta no MuJoCo + firmware PID portado de firmware/levitador_pid/src/main.cpp.

use std::ffi::{CString, c_char, c_double, c_int};
use std::path::Path;

#[repr(C)]
struct Lev {
    _p: [u8; 0],
}
unsafe extern "C" {
    fn lev_new(xml: *const c_char) -> *mut Lev;
    fn lev_timestep(h: *mut Lev) -> c_double;
    fn lev_mass(h: *mut Lev) -> c_double;
    fn lev_step(h: *mut Lev, fz: c_double, n: c_int);
    fn lev_state(h: *mut Lev, z: *mut c_double, vz: *mut c_double);
    fn lev_reset(h: *mut Lev, z: c_double);
    fn lev_free(h: *mut Lev);
}

pub const TUBO_CM: f64 = 50.0;
pub const BOLA_CM: f64 = 7.0;
pub const ALTURA_MAX: f64 = TUBO_CM - BOLA_CM;
pub const TS: f64 = 0.02; // delay(20) do firmware; padrão de Gemeo::ts

/// Parâmetros da planta. Origem de cada valor ao lado.
#[derive(Clone, Copy)]
pub struct Parametros {
    /// Ca·rho·A/2 [N·s²/m²]: Ca=1,17, rho=1,225, A=0,0025 (verificacao_levitador.py, valores de curso)
    pub alpha: f64,
    /// ganho do ventilador [m/s por PWM]: Veq / 111, com 111 = PWM médio pairando em 20 cm nos ensaios de 10/11
    pub k: f64,
    /// constante de tempo do ventilador [s]: valor de exemplo, não medido
    pub tau: f64,
    /// desvio do ruído do ultrassônico [cm]: valor de exemplo, não medido
    pub ruido_cm: f64,
}

impl Parametros {
    pub fn novos(massa: f64) -> Self {
        let alpha = 1.17 * 1.225 * 0.0025 / 2.0;
        let veq = (massa * 9.81 / alpha).sqrt();
        Self { alpha, k: veq / 111.0, tau: 0.5, ruido_cm: 0.3 }
    }
}

/// PID discreto do firmware, linha a linha (Tustin + anti-windup + derivada filtrada sobre a medida).
pub struct Firmware {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    erro_ant: f64,
    i_term: f64,
    u_ant: f64,
    u_sat_ant: f64,
    altura_ant: f64,
    d_filt: f64,
}

impl Firmware {
    pub fn novo() -> Self {
        Self {
            kp: 4.4577, ki: 3.4633, kd: 1.4344,
            erro_ant: 0.0, i_term: 0.0, u_ant: 0.0, u_sat_ant: 0.0, altura_ant: 0.0, d_filt: 0.0,
        }
    }

    pub fn passo(&mut self, r: f64, altura: f64, ts: f64) -> i32 {
        let (kp, ki, kd) = (self.kp, self.ki, self.kd);
        let erro = r - altura;
        let ti = if ki > 1e-4 { kp / ki } else { 1e6 };
        let td = if kp > 1e-4 { kd / kp } else { 0.0 };
        let tt = if td > 1e-4 { (ti * td).sqrt() } else { ti / 2.0 };
        self.i_term += ts / 2.0 * (erro + self.erro_ant) + tt * (self.u_sat_ant - self.u_ant);
        let d_raw = (altura - self.altura_ant) / ts;
        let tf = if td > 1e-4 { td / 10.0 } else { 0.05 };
        self.d_filt += ts / (tf + ts) * (d_raw - self.d_filt);
        let u = kp * erro + ki * self.i_term - kd * self.d_filt;
        let u_sat = u.clamp(0.0, 255.0);
        self.u_ant = u;
        self.u_sat_ant = u_sat;
        self.erro_ant = erro;
        self.altura_ant = altura;
        u_sat as i32
    }
}

pub struct Gemeo {
    h: *mut Lev,
    dt: f64, // passo do MuJoCo
    /// período de amostragem do firmware [s]
    pub ts: f64,
    pub p: Parametros,
    pub fw: Firmware,
    pub t: f64,
    pub v_ar: f64,   // velocidade do ar do ventilador [m/s]
    pub pwm: i32,
    pub medida: f64, // altura lida pelo ultrassônico [cm]
    semente: u64,
}

impl Gemeo {
    pub fn novo(xml: &Path) -> Self {
        let c = CString::new(xml.to_str().unwrap()).unwrap();
        let h = unsafe { lev_new(c.as_ptr()) };
        assert!(!h.is_null(), "falha ao carregar {}", xml.display());
        let dt = unsafe { lev_timestep(h) };
        let massa = unsafe { lev_mass(h) };
        Self {
            h,
            dt,
            ts: TS,
            p: Parametros::novos(massa),
            fw: Firmware::novo(),
            t: 0.0, v_ar: 0.0, pwm: 0, medida: 0.0, semente: 0x9E3779B97F4A7C15,
        }
    }

    pub fn reiniciar(&mut self) {
        unsafe { lev_reset(self.h, 0.0) };
        let p = self.p;
        let (kp, ki, kd) = (self.fw.kp, self.fw.ki, self.fw.kd);
        self.fw = Firmware { kp, ki, kd, ..Firmware::novo() };
        self.p = p;
        (self.t, self.v_ar, self.pwm, self.medida) = (0.0, 0.0, 0, 0.0);
    }

    pub fn massa(&self) -> f64 {
        unsafe { lev_mass(self.h) }
    }

    /// altura real da base da bola [cm] e velocidade [cm/s]
    pub fn estado(&self) -> (f64, f64) {
        let (mut z, mut v) = (0.0, 0.0);
        unsafe { lev_state(self.h, &mut z, &mut v) };
        (z * 100.0, v * 100.0)
    }

    fn gauss(&mut self) -> f64 {
        // xorshift + Box-Muller: ruído reprodutível sem dependência extra
        let mut u = || {
            self.semente ^= self.semente << 13;
            self.semente ^= self.semente >> 7;
            self.semente ^= self.semente << 17;
            (self.semente >> 11) as f64 / (1u64 << 53) as f64
        };
        let (a, b) = (u().max(1e-12), u());
        (-2.0 * a.ln()).sqrt() * (std::f64::consts::TAU * b).cos()
    }

    /// Um ciclo de 20 ms do firmware: mede, calcula PWM, ventilador e física.
    pub fn passo(&mut self, r: f64) {
        let (h, _) = self.estado();
        let ruido = self.p.ruido_cm * self.gauss();
        self.medida = (h + ruido).clamp(0.0, ALTURA_MAX);
        self.pwm = self.fw.passo(r, self.medida, self.ts);
        // Ts arredondado para múltiplo do passo do MuJoCo (2 ms)
        let sub = (self.ts / self.dt).round().max(1.0) as i32;
        let dt = self.dt;
        for _ in 0..sub {
            self.v_ar += dt / self.p.tau * (self.p.k * self.pwm as f64 - self.v_ar);
            let (_, vz) = self.estado();
            let rel = self.v_ar - vz / 100.0;
            unsafe { lev_step(self.h, self.p.alpha * rel * rel.abs(), 1) };
        }
        self.t += sub as f64 * self.dt;
    }
}

impl Drop for Gemeo {
    fn drop(&mut self) {
        unsafe { lev_free(self.h) };
    }
}

/// Um ensaio de bancada: Tempo;Referencia;Altura;PWM
pub struct Ensaio {
    pub nome: String,
    pub t: Vec<f64>,
    pub r: Vec<f64>,
    pub h: Vec<f64>,
    pub pwm: Vec<f64>,
}

impl Ensaio {
    pub fn ler(caminho: &Path) -> Option<Self> {
        let txt = std::fs::read_to_string(caminho).ok()?;
        let mut e = Ensaio {
            nome: caminho.file_stem()?.to_string_lossy().into(),
            t: vec![], r: vec![], h: vec![], pwm: vec![],
        };
        for l in txt.lines() {
            let c: Vec<f64> = l.split(';').filter_map(|s| s.trim().parse().ok()).collect();
            if c.len() == 4 {
                e.t.push(c[0]);
                e.r.push(c[1]);
                e.h.push(c[2]);
                e.pwm.push(c[3]);
            }
        }
        let t0 = *e.t.first()?;
        e.t.iter_mut().for_each(|t| *t -= t0);
        Some(e)
    }

    /// Roda o gêmeo com a referência do ensaio; devolve (h, pwm) do gêmeo em cada amostra.
    pub fn simular(&self, g: &mut Gemeo) -> Vec<(f64, f64)> {
        g.reiniciar();
        let mut out = Vec::with_capacity(self.t.len());
        for k in 0..self.t.len() {
            while g.t < self.t[k] {
                g.passo(self.r[k]);
            }
            out.push((g.estado().0, g.pwm as f64));
        }
        out
    }

    pub fn duracao(&self) -> f64 {
        *self.t.last().unwrap_or(&0.0)
    }

    /// amostra mais recente com tempo <= t
    pub fn em(&self, t: f64) -> usize {
        self.t.partition_point(|&x| x <= t).saturating_sub(1)
    }
}

#[cfg(test)]
mod testes {
    use super::*;

    #[test]
    fn paira_na_referencia() {
        let mut g = Gemeo::novo(&Path::new(env!("CARGO_MANIFEST_DIR")).join("levitador.xml"));
        g.p.ruido_cm = 0.0;
        for _ in 0..(30.0 / TS) as usize {
            g.passo(20.0);
        }
        let (h, _) = g.estado();
        assert!((h - 20.0).abs() < 1.0, "h = {h}");
        // em regime, PWM perto do PWM de pairar usado na calibração de k
        assert!((g.pwm - 111).abs() < 10, "pwm = {}", g.pwm);
    }
}
