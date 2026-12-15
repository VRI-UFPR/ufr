use std::{env, fs, path::PathBuf, process::Command};

fn main() {
    let raiz_ufr = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap()).parent().unwrap().to_path_buf();
    let out_dir = PathBuf::from(env::var("OUT_DIR").unwrap());
    let pasta_build = out_dir.join("ufr_build");
    let pasta_install = out_dir.join("ufr_install");

    fs::create_dir_all(&pasta_build).unwrap();

    // 1. Configura o CMake já com RPATH=$ORIGIN (procura plugins na mesma pasta do libufr.so)
    assert!(Command::new("cmake")
        .args([
            raiz_ufr.to_str().unwrap(),
            "-DCMAKE_BUILD_WITH_INSTALL_RPATH=ON",
            "-DCMAKE_INSTALL_RPATH=$ORIGIN",
        ])
        .current_dir(&pasta_build)
        .status()
        .unwrap()
        .success());

    // 2. Compila tudo
    assert!(Command::new("cmake")
        .args(["--build", ".", "--parallel"])
        .current_dir(&pasta_build)
        .status()
        .unwrap()
        .success());

    // 3. Instala sem sudo dentro de OUT_DIR/ufr_install/lib (junta TODAS as .so na mesma pasta)
    assert!(Command::new("cmake")
        .args(["--install", ".", "--prefix", pasta_install.to_str().unwrap()])
        .current_dir(&pasta_build)
        .status()
        .unwrap()
        .success());

    // 4. Linka o Rust apontando para essa pasta única
    let pasta_lib = pasta_install.join("lib");
    println!("cargo::rustc-link-search=native={}", pasta_lib.display());
    println!("cargo::rustc-link-lib=dylib=ufr");
    println!("cargo::rustc-link-arg=-Wl,-rpath,{}", pasta_lib.display());

    println!("cargo::rerun-if-changed={}/CMakeLists.txt", raiz_ufr.display());
}
