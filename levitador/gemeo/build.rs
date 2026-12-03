// Liga ao libmujoco que vem na roda Python do .venv do repositório (mesma versão do simulador/).
// Outro MuJoCo: MUJOCO_DIR=<pasta com include/ e libmujoco.so*>.
use std::path::PathBuf;

fn main() {
    let dir = std::env::var("MUJOCO_DIR").map(PathBuf::from).unwrap_or_else(|_| {
        let raiz = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        std::fs::read_dir(raiz.join(".venv/lib"))
            .expect("sem .venv: rode `uv sync` na raiz ou defina MUJOCO_DIR")
            .filter_map(|e| e.ok())
            .map(|e| e.path().join("site-packages/mujoco"))
            .find(|p| p.join("include").exists())
            .expect("mujoco não instalado no .venv")
    });
    let dir = dir.canonicalize().unwrap();
    let lib = std::fs::read_dir(&dir)
        .unwrap()
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .find(|p| p.file_name().unwrap().to_string_lossy().starts_with("libmujoco.so"))
        .expect("libmujoco.so não encontrado");

    cc::Build::new().file("src/shim.c").include(dir.join("include")).compile("shim");
    println!("cargo:rustc-link-arg={}", lib.display());
    println!("cargo:rustc-link-arg=-Wl,-rpath,{}", dir.display());
    println!("cargo:rerun-if-changed=src/shim.c");
    println!("cargo:rerun-if-env-changed=MUJOCO_DIR");
}
