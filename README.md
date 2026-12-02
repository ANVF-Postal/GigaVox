# GigaVox
Experimental open-source multiresolution voxel engine. Currently a CPU storage prototype, not a graphical engine.

See [vision](VISION.md), [architecture](ARCHITECTURE.md), [roadmap](ROADMAP.md) and [devlog](DEVLOG.md).

## Windows setup
Install Git, Rust via rustup (stable MSVC toolchain), and Visual Studio Build Tools with Desktop development with C++ and Windows SDK. VS Code with rust-analyzer is optional.

```powershell
cargo test
cargo run --release
```
Expected demo: two allocated bricks, sample materials 1 and 2. No window yet. Tests cover sparse allocation/reclamation, negative coordinates and multiscale alignment. Compilation and Windows testing pending.
