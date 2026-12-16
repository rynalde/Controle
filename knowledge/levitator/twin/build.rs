// Liga ao libmujoco do .venv do repositório (Linux/macOS), mujoco.framework (macOS), ou MUJOCO_DIR.
// Windows: MUJOCO_DIR = release oficial descompactada (include/, lib/mujoco.lib, bin/mujoco.dll).
use std::path::{Path, PathBuf};

fn find_lib_in(dir: &Path) -> Option<PathBuf> {
    std::fs::read_dir(dir)
        .ok()?
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .find(|p| {
            let name = p.file_name().unwrap().to_string_lossy();
            name.starts_with("libmujoco.so")
                || (name.starts_with("libmujoco") && name.ends_with(".dylib"))
        })
}

fn find_venv_mujoco() -> Option<PathBuf> {
    let raiz = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../..");
    std::fs::read_dir(raiz.join(".venv/lib"))
        .ok()?
        .filter_map(|e| e.ok())
        .map(|e| e.path().join("site-packages/mujoco"))
        .find(|p| p.join("include").exists())
}

fn find_macos_framework() -> Option<PathBuf> {
    let mut candidates = Vec::new();
    if let Ok(home) = std::env::var("HOME") {
        candidates.push(PathBuf::from(home).join("Library/Frameworks/mujoco.framework"));
    }
    candidates.push(PathBuf::from("/Library/Frameworks/mujoco.framework"));
    candidates.push(PathBuf::from("/Applications/MuJoCo.app/Contents/Frameworks/mujoco.framework"));
    candidates.into_iter().find(|p| p.join("Headers/mujoco.h").exists())
}

fn link_framework(fw: &Path) {
    let fw = fw.canonicalize().unwrap();
    let parent = fw.parent().expect("mujoco.framework sem diretório pai");
    let current = fw.join("Versions/Current");
    let lib = find_lib_in(&current).expect("libmujoco*.dylib não encontrado em mujoco.framework/Versions/Current");

    cc::Build::new()
        .file("src/shim.c")
        .flag("-F")
        .flag(parent.to_str().unwrap())
        .compile("shim");
    println!("cargo:rustc-link-arg={}", lib.display());
    println!("cargo:rustc-link-arg=-Wl,-rpath,{}", parent.display());
}

fn link_dir(dir: &Path) {
    let dir = dir.canonicalize().unwrap();
    let lib = find_lib_in(&dir).expect("libmujoco não encontrado");

    cc::Build::new().file("src/shim.c").include(dir.join("include")).compile("shim");
    println!("cargo:rustc-link-arg={}", lib.display());
    println!("cargo:rustc-link-arg=-Wl,-rpath,{}", dir.display());
}

/// Windows: o .venv não traz mujoco.lib, então só a release oficial; mujoco.dll vai para junto do .exe.
fn link_windows() {
    let dir = PathBuf::from(std::env::var("MUJOCO_DIR").expect(
        "Windows: defina MUJOCO_DIR com a release do MuJoCo (github.com/google-deepmind/mujoco/releases, *-windows-x86_64.zip)",
    ));
    let dir = dir.canonicalize().expect("MUJOCO_DIR não existe");
    cc::Build::new().file("src/shim.c").include(dir.join("include")).compile("shim");
    println!("cargo:rustc-link-search=native={}", dir.join("lib").display());
    println!("cargo:rustc-link-lib=dylib=mujoco");
    // OUT_DIR = target/<perfil>/build/gemeo-*/out: três níveis acima fica o .exe
    let out = PathBuf::from(std::env::var("OUT_DIR").unwrap());
    if let Some(perfil) = out.ancestors().nth(3) {
        let _ = std::fs::copy(dir.join("bin/mujoco.dll"), perfil.join("mujoco.dll"));
        let _ = std::fs::copy(dir.join("bin/mujoco.dll"), perfil.join("deps/mujoco.dll")); // cargo test
    }
}

fn main() {
    println!("cargo:rerun-if-changed=src/shim.c");
    println!("cargo:rerun-if-env-changed=MUJOCO_DIR");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows") {
        link_windows();
        return;
    }
    if let Ok(env_dir) = std::env::var("MUJOCO_DIR") {
        let p = PathBuf::from(env_dir);
        if p.join("Headers/mujoco.h").exists() {
            link_framework(&p);
        } else if p.join("mujoco.framework/Headers/mujoco.h").exists() {
            link_framework(&p.join("mujoco.framework"));
        } else {
            link_dir(&p);
        }
    } else if let Some(fw) = find_macos_framework().filter(|_| cfg!(target_os = "macos")) {
        // macOS: o libmujoco do .venv tem install name @rpath/mujoco.framework/..., então o framework vem antes
        link_framework(&fw);
    } else if let Some(venv) = find_venv_mujoco() {
        link_dir(&venv);
    } else if cfg!(target_os = "macos") {
        panic!("mujoco.framework não encontrado em ~/Library/Frameworks ou /Library/Frameworks (ou defina MUJOCO_DIR)");
    } else {
        panic!("sem .venv com mujoco: rode `uv sync` na raiz ou defina MUJOCO_DIR");
    }
}
