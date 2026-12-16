//! Modelo 3D do Crazyflie 2 (MuJoCo Menagerie, simulador/modelos/bitcraze_crazyflie_2): lê o cf2.xml e as malhas
//! visuais .obj, simplifica e guarda os triângulos no referencial do corpo (m), cada um com a cor do material.
//! O modelo completo tem 9434 triângulos; o mapa usa `TRIS_MAPA`, a miniatura `TRIS_MINIATURA`.

use std::collections::HashMap;
use std::path::Path;

/// Tamanho para `cena3d::mapa` (3 drones a 60 fps).
pub const TRIS_MAPA: usize = 1200;
/// Tamanho para `cena3d::miniatura` (um drone grande no cartão).
pub const TRIS_MINIATURA: usize = 3000;

#[derive(Clone, Copy, Debug)]
pub struct Tri {
    /// Vértices no referencial do corpo, m (x para a frente, z para cima).
    pub v: [[f32; 3]; 3],
    /// Normal unitária para fora.
    pub n: [f32; 3],
    /// RGB 0..1 do material do cf2.xml.
    pub cor: [f32; 3],
    pub motor: Option<usize>,
}

#[derive(Clone, Debug, Default)]
pub struct Modelo {
    pub tris: Vec<Tri>,
    /// Raio da esfera envolvente, m.
    pub raio: f32,
    pub eixos_helices: [[f32; 2]; 4],
}

// ---------------------------------------------------------------------------- vetores
fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cruz(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn norma(a: [f32; 3]) -> f32 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}
/// Normal unitária da face (a, b, c), ou None se degenerada.
fn normal(v: &[[f32; 3]; 3]) -> Option<[f32; 3]> {
    let n = cruz(sub(v[1], v[0]), sub(v[2], v[0]));
    let m = norma(n);
    (m > 1e-14).then(|| [n[0] / m, n[1] / m, n[2] / m])
}

// Numeração do mixer Crazyflie em X, com +x para a frente e +y à esquerda.
fn motor_do_vertice([x, y, _]: [f32; 3]) -> usize {
    match (x >= 0.0, y >= 0.0) {
        (true, false) => 0,
        (false, false) => 1,
        (false, true) => 2,
        (true, true) => 3,
    }
}

fn eixos_helices(tris: &[Tri]) -> [[f32; 2]; 4] {
    let mut eixos = [[0.0; 2]; 4];
    for (i, eixo) in eixos.iter_mut().enumerate() {
        let vertices = || {
            tris.iter()
                .filter(move |t| t.motor == Some(i))
                .flat_map(|t| t.v)
        };
        let topo = vertices().map(|p| p[2]).fold(f32::NEG_INFINITY, f32::max);
        if !topo.is_finite() {
            continue;
        }
        for (k, coord) in eixo.iter_mut().enumerate() {
            let (min, max) = vertices()
                .filter(|p| p[2] == topo)
                .map(|p| p[k])
                .fold((f32::INFINITY, f32::NEG_INFINITY), |(min, max), v| {
                    (min.min(v), max.max(v))
                });
            *coord = (min + max) / 2.0;
        }
    }
    eixos
}

// ---------------------------------------------------------------------------- cf2.xml
/// Valor do atributo `nome="..."` dentro de uma etiqueta.
fn atributo<'a>(etiqueta: &'a str, nome: &str) -> Option<&'a str> {
    let mut resto = etiqueta;
    while let Some(i) = resto.find(nome) {
        let antes = resto[..i].chars().last();
        let depois = &resto[i + nome.len()..];
        if antes.is_some_and(char::is_whitespace) {
            let d = depois.trim_start();
            if let Some(d) = d.strip_prefix('=') {
                let d = d.trim_start();
                if let Some(d) = d.strip_prefix('"') {
                    return d.find('"').map(|f| &d[..f]);
                }
            }
        }
        resto = depois;
    }
    None
}

/// Todas as etiquetas `<nome ...>` do texto.
fn etiquetas<'a>(xml: &'a str, nome: &str) -> Vec<&'a str> {
    let abre = format!("<{nome}");
    xml.match_indices(abre.as_str())
        .filter_map(|(i, _)| {
            let r = &xml[i + abre.len()..];
            if !r.starts_with(|c: char| c.is_whitespace() || c == '/' || c == '>') {
                return None;
            }
            r.find('>').map(|f| &r[..f])
        })
        .collect()
}

/// (arquivo .obj, rgb) de cada geom da classe "visual".
fn geoms_visuais(xml: &str) -> Result<Vec<(String, [f32; 3], bool)>, String> {
    let mut materiais = HashMap::new();
    for t in etiquetas(xml, "material") {
        if let (Some(n), Some(c)) = (atributo(t, "name"), atributo(t, "rgba")) {
            let v: Vec<f32> = c
                .split_whitespace()
                .filter_map(|x| x.parse().ok())
                .collect();
            if v.len() >= 3 {
                materiais.insert(n.to_string(), [v[0], v[1], v[2]]);
            }
        }
    }
    let mut malhas = HashMap::new();
    for t in etiquetas(xml, "mesh") {
        if let Some(f) = atributo(t, "file") {
            // nome padrão do MuJoCo: o arquivo sem a extensão
            let n = atributo(t, "name").map(str::to_string).unwrap_or_else(|| {
                Path::new(f)
                    .file_stem()
                    .map(|s| s.to_string_lossy().into_owned())
                    .unwrap_or_default()
            });
            malhas.insert(n, f.to_string());
        }
    }
    let mut saida = Vec::new();
    for t in etiquetas(xml, "geom") {
        if atributo(t, "class") != Some("visual") {
            continue;
        }
        let Some(m) = atributo(t, "mesh") else {
            continue;
        };
        let arq = malhas
            .get(m)
            .ok_or_else(|| format!("malha {m} sem <mesh> no cf2.xml"))?;
        let cor = atributo(t, "material")
            .and_then(|n| materiais.get(n))
            .copied()
            .unwrap_or([0.6, 0.6, 0.6]);
        saida.push((
            arq.clone(),
            cor,
            atributo(t, "material") == Some("propeller_plastic"),
        ));
    }
    if saida.is_empty() {
        return Err("cf2.xml sem geom da classe visual".into());
    }
    Ok(saida)
}

// ---------------------------------------------------------------------------- .obj
/// Triângulos de um .obj (`v` e `f` nas formas a, a/b, a/b/c, a//c; polígonos em leque).
fn ler_obj(texto: &str, cor: [f32; 3], helices: bool, tris: &mut Vec<Tri>) -> Result<(), String> {
    let mut vs: Vec<[f32; 3]> = Vec::new();
    let mut face: Vec<usize> = Vec::new();
    for (k, linha) in texto.lines().enumerate() {
        let mut it = linha.split_whitespace();
        match it.next() {
            Some("v") => {
                let p: Vec<f32> = it.take(3).filter_map(|x| x.parse().ok()).collect();
                if p.len() != 3 {
                    return Err(format!("linha {}: vértice inválido", k + 1));
                }
                vs.push([p[0], p[1], p[2]]);
            }
            Some("f") => {
                face.clear();
                for c in it {
                    let i: i64 = c
                        .split('/')
                        .next()
                        .and_then(|x| x.parse().ok())
                        .ok_or(format!("linha {}: face inválida", k + 1))?;
                    // índices 1.. ou negativos (relativos ao fim)
                    let j = if i > 0 { i - 1 } else { vs.len() as i64 + i };
                    if j < 0 || j as usize >= vs.len() {
                        return Err(format!("linha {}: índice {i} fora da lista", k + 1));
                    }
                    face.push(j as usize);
                }
                for m in 1..face.len().saturating_sub(1) {
                    let v = [vs[face[0]], vs[face[m]], vs[face[m + 1]]];
                    if let Some(n) = normal(&v) {
                        tris.push(Tri {
                            v,
                            n,
                            cor,
                            motor: helices.then(|| motor_do_vertice(v[0])),
                        });
                    }
                }
            }
            _ => {}
        }
    }
    Ok(())
}

impl Modelo {
    fn de_tris(tris: Vec<Tri>, eixos_helices: [[f32; 2]; 4]) -> Modelo {
        let raio = tris
            .iter()
            .flat_map(|t| t.v.iter())
            .map(|&p| norma(p))
            .fold(0.0, f32::max);
        Modelo {
            tris,
            raio,
            eixos_helices,
        }
    }

    /// `dir`: a pasta com cf2.xml e assets/. Só as malhas da classe "visual".
    pub fn carregar(dir: &Path) -> Result<Modelo, String> {
        let xml = std::fs::read_to_string(dir.join("cf2.xml"))
            .map_err(|e| format!("{}: {e}", dir.join("cf2.xml").display()))?;
        // meshdir do <compiler>, "assets" no Menagerie
        let pasta = etiquetas(&xml, "compiler")
            .into_iter()
            .find_map(|t| atributo(t, "meshdir"))
            .unwrap_or("")
            .to_string();
        let mut tris = Vec::new();
        for (arq, cor, helices) in geoms_visuais(&xml)? {
            let p = dir.join(&pasta).join(&arq);
            let texto = std::fs::read_to_string(&p).map_err(|e| format!("{}: {e}", p.display()))?;
            ler_obj(&texto, cor, helices, &mut tris).map_err(|e| format!("{arq}: {e}"))?;
        }
        let eixos = eixos_helices(&tris);
        Ok(Modelo::de_tris(tris, eixos))
    }

    /// Cópia com no máximo `max_tris` triângulos (agrupamento de vértices), mantendo as cores.
    pub fn simplificado(&self, max_tris: usize) -> Modelo {
        if self.tris.len() <= max_tris {
            return self.clone();
        }
        // maior grade (células por lado) que cabe no limite; a contagem não é monótona, então confere no fim
        let (mut lo, mut hi) = (1usize, 512usize);
        while lo < hi {
            let m = (lo + hi).div_ceil(2);
            if self.agrupar(m).len() <= max_tris {
                lo = m
            } else {
                hi = m - 1
            }
        }
        let mut n = lo;
        loop {
            let t = self.agrupar(n);
            if t.len() <= max_tris || n == 1 {
                let mut t = t;
                t.truncate(max_tris);
                return Modelo::de_tris(t, self.eixos_helices);
            }
            n -= 1;
        }
    }

    /// Agrupa os vértices numa grade de `n` células no lado maior da caixa; cada célula vira a média dos seus
    /// vértices. Descarta triângulos degenerados e repetidos (mesmas células e cor).
    fn agrupar(&self, n: usize) -> Vec<Tri> {
        let mut mn = [f32::MAX; 3];
        let mut mx = [f32::MIN; 3];
        for p in self.tris.iter().flat_map(|t| t.v.iter()) {
            for k in 0..3 {
                mn[k] = mn[k].min(p[k]);
                mx[k] = mx[k].max(p[k]);
            }
        }
        let lado = (0..3).map(|k| mx[k] - mn[k]).fold(0.0, f32::max).max(1e-9);
        let h = lado / n as f32;
        let celula = |p: [f32; 3]| {
            [
                ((p[0] - mn[0]) / h) as i32,
                ((p[1] - mn[1]) / h) as i32,
                ((p[2] - mn[2]) / h) as i32,
            ]
        };
        let mut soma: HashMap<_, ([f32; 3], f32)> = HashMap::new();
        for (p, motor) in self.tris.iter().flat_map(|t| t.v.map(|p| (p, t.motor))) {
            let e = soma.entry((celula(p), motor)).or_insert(([0.0; 3], 0.0));
            for k in 0..3 {
                e.0[k] += p[k];
            }
            e.1 += 1.0;
        }
        let media = |c, motor| {
            let (s, m) = soma[&(c, motor)];
            [s[0] / m, s[1] / m, s[2] / m]
        };
        let mut vistos = std::collections::HashSet::new();
        let mut saida = Vec::new();
        for t in &self.tris {
            let c = [celula(t.v[0]), celula(t.v[1]), celula(t.v[2])];
            if c[0] == c[1] || c[1] == c[2] || c[0] == c[2] {
                continue;
            }
            let mut chave = c;
            chave.sort();
            let cor = t.cor.map(f32::to_bits);
            if !vistos.insert((chave, cor, t.motor)) {
                continue;
            }
            let v = c.map(|p| media(p, t.motor));
            if let Some(n) = normal(&v) {
                saida.push(Tri {
                    v,
                    n,
                    cor: t.cor,
                    motor: t.motor,
                });
            }
        }
        saida
    }
}

#[cfg(test)]
mod testes {
    use super::*;

    fn modelo() -> Modelo {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../simulador/modelos/bitcraze_crazyflie_2");
        Modelo::carregar(&dir).unwrap()
    }

    #[test]
    fn carrega_o_cf2_do_repositorio() {
        let m = modelo();
        assert!(m.tris.len() > 1000, "{} triângulos", m.tris.len());
        assert!(m.raio > 0.04 && m.raio < 0.12, "raio {}", m.raio);
        // cores dos 7 materiais visuais
        let mut cores: Vec<_> = m.tris.iter().map(|t| t.cor.map(f32::to_bits)).collect();
        cores.sort();
        cores.dedup();
        assert_eq!(cores.len(), 7);
        for t in &m.tris {
            assert!((norma(t.n) - 1.0).abs() < 1e-3);
        }
    }

    #[test]
    fn quatro_helices_preservadas_na_malha_simplificada() {
        let m = modelo().simplificado(TRIS_MAPA);
        for (i, [x, y]) in m.eixos_helices.into_iter().enumerate() {
            assert!(m.tris.iter().any(|t| t.motor == Some(i)));
            assert_eq!(motor_do_vertice([x, y, 0.0]), i);
            assert!(x.abs() > 0.02 && y.abs() > 0.02);
        }
    }

    #[test]
    fn simplificado_respeita_o_limite() {
        let m = modelo();
        for max in [300, TRIS_MAPA, TRIS_MINIATURA] {
            let s = m.simplificado(max);
            assert!(s.tris.len() <= max, "{} > {max}", s.tris.len());
            assert!(s.tris.len() > max / 2, "{} ≪ {max}", s.tris.len());
            assert!(s.raio <= m.raio * 1.001 && s.raio > m.raio * 0.8);
        }
        assert_eq!(m.simplificado(usize::MAX).tris.len(), m.tris.len());
    }

    #[test]
    fn le_faces_do_obj() {
        let mut t = Vec::new();
        ler_obj(
            "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1/1 2/2/2 3//3 -1\n",
            [1.0; 3],
            false,
            &mut t,
        )
        .unwrap();
        assert_eq!(t.len(), 2);
        assert!((t[0].n[2] - 1.0).abs() < 1e-6);
    }
}
