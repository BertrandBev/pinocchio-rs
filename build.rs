#![cfg_attr(
    not(any(feature = "download", feature = "source_build")),
    allow(dead_code)
)]

use std::env;
use std::path::{Path, PathBuf};

fn main() {
    // Skip download when generating docs
    if env::var("DOCS_RS").is_ok() {
        println!("cargo:rustc-cfg=docsrs");
        return;
    }

    // Asset plaform/arch validity
    Arch::get().expect("invalid arch");
    Plaform::get().expect("invalid platform");

    // Get the Cpp lib, which also holds the compiled cxx bridge
    println!("cargo:rerun-if-env-changed=PINOCCHIO_LIB");
    let lib = match env::var_os("PINOCCHIO_LIB") {
        Some(lib) => {
            let lib = std::path::absolute(lib).expect("invalid PINOCCHIO_LIB");
            assert!(
                lib.is_file(),
                "PINOCCHIO_LIB={} is not a file",
                lib.display()
            );
            println!("cargo:rerun-if-changed={}", lib.display());
            lib
        }
        None => fetch_lib(),
    };
    link_archive(&lib);

    // Link C++ runtime
    let target = env::var("TARGET").unwrap();
    if target.contains("apple") {
        println!("cargo:rustc-link-lib=c++");
    } else {
        println!("cargo:rustc-link-lib=stdc++");
    }

    // // Re-run if any C++ source or header changes
    println!("cargo:rerun-if-changed=src/lib.rs");
    println!("cargo:rerun-if-changed=cpp/src/pinocchio_bridge.cpp");
    println!("cargo:rerun-if-changed=cpp/src/pinocchio_bridge.h");
    println!("cargo:rerun-if-changed=cpp/xmake.lua");
}

fn link_archive(lib: &Path) {
    let dir = lib.parent().unwrap();
    let name = lib
        .file_name()
        .unwrap()
        .to_str()
        .expect("library file name is not UTF-8");
    println!("cargo:rustc-link-search=native={}", dir.display());
    println!("cargo:rustc-link-lib=static:+verbatim={name}");
}

#[cfg(feature = "source_build")]
fn fetch_lib() -> PathBuf {
    source_build();
    lib_path()
}

#[cfg(all(feature = "download", not(feature = "source_build")))]
fn fetch_lib() -> PathBuf {
    download_binary();
    lib_path()
}

#[cfg(not(any(feature = "download", feature = "source_build")))]
fn fetch_lib() -> PathBuf {
    panic!(
        "No libpinocchio.a to link: enable the 'download' or 'source_build' feature, or set PINOCCHIO_LIB"
    )
}

#[cfg(feature = "source_build")]
fn source_build() {
    use std::process::Command;
    let mut cmd = Command::new("xmake");
    let cmd = cmd
        .args(["-y", "-P", cpp_dir().to_str().unwrap()])
        .current_dir(&out_dir());
    let xmake_status = cmd.status().expect("xmake cmd error");
    assert!(xmake_status.success(), "xmake build failed");

    // Copy built lib
    let platform = Plaform::get().unwrap();
    let arch = Arch::get().unwrap();
    let src_dir = out_dir()
        .join("build")
        .join(platform.name())
        .join(arch.name())
        .join("release")
        .join(lib_name());
    let dst_dir = lib_dir();
    std::fs::create_dir_all(&dst_dir).expect("Failed to create output directory");
    std::fs::copy(src_dir, dst_dir.join(lib_name())).unwrap();
}

#[cfg(all(feature = "download", not(feature = "source_build")))]
fn download_binary() {
    let path = lib_path();
    let url = lib_url().unwrap();
    if !path.exists() {
        let lib_dir = lib_dir();
        std::fs::create_dir_all(&lib_dir).expect("Failed to create output directory");
        println!("cargo:info=Downloading pre-built binary");
        download_file(&url, &path);
    }
}

#[cfg(all(feature = "download", not(feature = "source_build")))]
fn download_file(url: &str, dest: &PathBuf) {
    let response = match ureq::get(url).call() {
        Ok(ok) => ok,
        Err(err) => {
            panic!(
                "Failed to download {}: {}\nTo build from source, enable the feature 'source_build'",
                url, err
            )
        }
    };

    let mut file =
        std::fs::File::create(dest).expect(&format!("Failed to create file at {:?}", dest));
    let mut reader = response.into_body().into_reader();
    std::io::copy(&mut reader, &mut file).expect("Failed to write downloaded file");
}

#[cfg(all(feature = "download", not(feature = "source_build")))]
fn lib_url() -> Option<String> {
    const RELEASE_URL: &str = "https://github.com/BertrandBev/pinocchio-rs/releases/download";
    let version = env::var("CARGO_PKG_VERSION").unwrap();
    let platform = Plaform::get()?.name();
    let arch = Arch::get()?.name();
    Some(format!(
        "{RELEASE_URL}/v{version}/libpinocchio-{platform}-{arch}.a"
    ))
}

#[derive(Clone, Copy)]
enum Plaform {
    Mac,
    Linux,
    #[allow(unused)]
    Windows,
}

#[derive(Clone, Copy)]
enum Arch {
    X64,
    ARM64,
}

impl Plaform {
    pub fn name(&self) -> &'static str {
        match self {
            Self::Mac => "macosx",
            Self::Linux => "linux",
            Self::Windows => "windows",
        }
    }

    pub fn get() -> Option<Self> {
        let target_os = env::var("CARGO_CFG_TARGET_OS").unwrap();
        match target_os.as_str() {
            "macos" => Some(Self::Mac),
            "linux" => Some(Self::Linux),
            _ => None,
        }
    }
}

impl Arch {
    pub fn name(&self) -> &'static str {
        match self {
            Self::X64 => "x64",
            Self::ARM64 => "arm64",
        }
    }

    pub fn get() -> Option<Self> {
        let target_arch = env::var("CARGO_CFG_TARGET_ARCH").unwrap();
        match target_arch.as_str() {
            "aarch64" => Some(Self::ARM64),
            "x86_64" => Some(Self::X64),
            _ => None,
        }
    }
}

// Path utils

#[cfg(feature = "source_build")]
fn cpp_dir() -> PathBuf {
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    manifest_dir.join("cpp")
}

fn out_dir() -> PathBuf {
    PathBuf::from(env::var("OUT_DIR").unwrap())
}

fn lib_dir() -> PathBuf {
    let platform = Plaform::get().unwrap();
    let arch = Arch::get().unwrap();
    let version = env::var("CARGO_PKG_VERSION").unwrap();
    out_dir()
        .join("lib")
        .join(format!("{version}"))
        .join(platform.name())
        .join(arch.name())
        .join("release")
}

fn lib_name() -> &'static str {
    "libpinocchio.a"
}

fn lib_path() -> PathBuf {
    lib_dir().join(lib_name())
}
