## Pinocchio RS

[![Crates.io Version](https://img.shields.io/crates/v/pinocchio_rs?color=green)](https://crates.io/crates/pinocchio_rs)
[![Crates.io MSRV](https://img.shields.io/crates/msrv/pinocchio_rs)](https://crates.io/crates/pinocchio_rs)
[![docs.rs](https://img.shields.io/docsrs/pinocchio_rs)](https://docs.rs/crate/pinocchio_rs)
[![Static Badge](https://img.shields.io/badge/handcoded%20-%20purple)](https://crates.io/crates/pinocchio_rs)

<p align="center">
  <img src="assets/anim.png" width="480">
</p>

Pinocchio-RS is a rust wrapper around [pinocchio](https://github.com/stack-of-tasks/pinocchio)

It can be used with pre-built binaries on linux or macos, downloaded at build time by the default `download` feature

```TOML
pinocchio_rs = { version = "latest"}
```

Or with a full source build (requires [https://xmake.io/](xmake) and `cxxbridge`, at the version of the `cxx` crate in use: `cargo install cxxbridge-cmd --version <cxx version>`)

```TOML
pinocchio_rs = { version = "latest", features = ["source_build"]}
```

To link a static library built or downloaded elsewhere, set `PINOCCHIO_LIB` to the path of the archive. Disable the default features to skip building the downloader:

```TOML
pinocchio_rs = { version = "latest", default-features = false }
```

### Double pendulum

Here's how to setup a simple pendulum

```rust
// Load the model from a URDF descriptor
let mut model = Model::load(
            &format!("{}/model/double_pendulum.urdf", env!("CARGO_MANIFEST_DIR")),
            false,
        )
        .unwrap();

// Initialize the state vector
let mut v = SVec::default();
let mut q = SVec::default();
q[0] = PI / 2.0;
q[1] = PI / 4.0;
model.forward_kinematics(&q, &v);

// Run sim loop
loop {
    // Zero torques on both joints
    let t = SVec::default();
    model.runge_kutta_4(&mut q, &mut v, &t, dt);
    // Or self.model.semi_implicit_euler(...) for faster iterations
    model.forward_kinematics(&q, &v);
    // Run at 100Hz
    std::thread::sleep(std::time::Duration::from_millis(10));
}
```
