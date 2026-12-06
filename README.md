# osc-servo-ch32

[![CI](https://github.com/OpenServoCore/osc-servo-ch32/actions/workflows/ci.yml/badge.svg)](https://github.com/OpenServoCore/osc-servo-ch32/actions/workflows/ci.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](#license)

osc-servo-ch32 runs the smart servo firmware of [OpenServoCore](https://github.com/OpenServoCore) on the WCH CH32V006 microcontroller. OpenServoCore is an open smart servo project.

The servo kernel ([osc-servo-core](https://github.com/OpenServoCore/osc-servo-core)) and its drivers ([osc-servo-drivers](https://github.com/OpenServoCore/osc-servo-drivers)) contain no chip code. This crate holds the chip code. The HAL drives the CH32V006's peripherals. The providers implement the kernel's and the drivers' traits on those peripherals. The runtime brings the chip up and runs the kernel from the chip's interrupts. With this crate, the firmware of a board is one `run!` call with the board's configuration.

## Highlights

- Runs on the WCH CH32V006, a 48 MHz RISC-V microcontroller.
- The board's configuration is checked when the image builds. A pin, a channel or a value that breaks a rule is a compile error.
- Runs the whole servo, with current, velocity and position control, protections, the bus and telemetry.
- Runs under the [tinyboot](https://github.com/OpenServoCore/tinyboot) bootloader, so a host can update the firmware over the servo bus.

## Getting started

[osc-servo-firmware](https://github.com/OpenServoCore/osc-servo-firmware) builds the images of every board from this crate, one board config per board revision. It includes the tinyboot bootloader. Its README covers building the images and flashing them over a WCH-LinkE.

A new board on the same chip needs only a board config in osc-servo-firmware. An image built outside osc-servo-firmware adds the crate as a git dependency. The image also adds the bootloader's app crate (`tinyboot-ch32`) and the chip's runtime (`qingke`, `qingke-rt`). The crate is not on crates.io yet.

```toml
[dependencies]
osc-servo-ch32 = { git = "https://github.com/OpenServoCore/osc-servo-ch32", branch = "main", default-features = false, features = ["ch32v006x8x6", "rt", "tinymem"] }
tinyboot-ch32  = { version = "0.7.2", default-features = false, features = ["ch32v006x8x6", "system-flash"] }
qingke         = { version = "0.8.2", features = ["v2c", "critical-section-impl"] }
qingke-rt      = { version = "0.8.2", features = ["v2c"] }
panic-halt     = "1"
```

The crate builds on nightly Rust (`rust-toolchain.toml`). The image's `main.rs` installs the interrupt handlers and calls `run!` with the board's configuration. The configuration is a `BoardConfig` literal:

```rust
#![no_std]
#![no_main]

use panic_halt as _;

tinyboot_ch32::app::app_version!(
    compat = include!(concat!(env!("OUT_DIR"), "/board_compat.rs")),
    version = osc_servo_ch32::FIRMWARE_VERSION
);
osc_servo_ch32::install_isrs!();

#[qingke_rt::entry]
fn main() -> ! {
    osc_servo_ch32::run!(include!(concat!(env!("OUT_DIR"), "/board_config.rs")))
}
```

The image's `build.rs` uses [osc-board-spec](https://github.com/OpenServoCore/osc-board-spec) to write `board_config.rs` and `board_compat.rs` from the board config of the revision. This crate's own build script reads the same board config, named by the `OSC_BOARD` environment variable as an absolute path, and writes the board's pins from it: the bus and motor remaps, the motor channels and the STAT lamp, which a board may leave out. A firmware build without `OSC_BOARD` stops with an error. A host build (tests, clippy) uses the dev board's config in `fixtures/`. The image also links the `osc-config.x` fragment that this crate ships (`-Tosc-config.x`). The chip's `memory.x` defines the flash regions that `osc-config.x` places the slots in: `CONFIG_A`, `CONFIG_B` and `CALIB`. osc-servo-firmware has all of these files. It also has the custom target specification and the build profiles.

## Feature flags

`ch32v006x8x6` and `tinymem` are on by default.

| Feature | What it turns on |
| --- | --- |
| `ch32v006x8x6` | The chip. |
| `rt` | The interrupt vectors of the chip's PAC, for an image. |
| `tinymem` | Links the [tinymem](https://github.com/OpenServoCore/tinymem) `memcpy`, `memmove`, `memset`, `memcmp` and `bcmp` into the image. Without the feature, they come from `compiler_builtins`. |
| `bench` | The probe counters of the bench image, read over the debug link. |
| `bench-telcost` | The telemetry step measurement image. Turns on `bench`. |
| `bench-window` | The uncommon tick instruments beside the bench record: gamma(k), long ticks and entry lateness. Turns on `bench`. |
| `experiment` | The kernel's experiment image. |
| `loop-margin` | The kernel's loop-margin stimulus. |
| `defmt` | defmt logging. |

## Concepts

**Two interrupt levels and a main loop.** The kernel tick runs at the high interrupt level. It runs once per PWM period, when the ADC finishes its conversion. The bus vectors run at the low level, so the kernel always preempts the bus. The main loop does the work that has no deadline, and it sleeps in `wfi`. The main loop masks only the bus level. It never masks the kernel.

**The board configuration is a constant.** `run!` takes the `BoardConfig` as a `const` and checks it at compile time (`BoardConfig::assert_valid`, `Precomputed::assert_valid`). The constants the kernel needs, such as the timer reloads and the sense-chain conversions, are computed from it at build time.

**The saved configuration is in flash.** The `CONFIG_A` and `CONFIG_B` regions are the two slots of the saved configuration. `CALIB` holds the calibration and its tables. A SAVE from the host writes them while the torque is off.

**Bench and experiment images are features.** The same source builds the production image, the bench images with probe counters, and the kernel's experiment and loop-margin images. The production image contains none of the bench code.

## Further reading

- [docs/v006-performance.md](docs/v006-performance.md): the performance rules on the CH32V006, the fetch model they are based on, the layout traps and how to measure a change.
- [src/hal/SAFETY.md](src/hal/SAFETY.md): the rules for register access from more than one interrupt level.
- [osc-servo-core docs/osc-servo-kernel.md](https://github.com/OpenServoCore/osc-servo-core/blob/main/docs/osc-servo-kernel.md): the kernel tick, the interrupt priorities and how the chip binds them.
- [osc-servo-drivers docs/driver-pattern.md](https://github.com/OpenServoCore/osc-servo-drivers/blob/main/docs/driver-pattern.md): the layering this crate follows, with its `hal`, `cfg`, `providers` and `runtime` modules.
- [osc-servo-firmware](https://github.com/OpenServoCore/osc-servo-firmware): the board configs, the app and the bootloader, and the image build script.
- [osc-dev-v006](https://github.com/OpenServoCore/osc-dev-v006): the development board.
- [osc-bus](https://github.com/OpenServoCore/osc-bus) and [osc-adapter-ch32](https://github.com/OpenServoCore/osc-adapter-ch32): the command line tool and the USB adapter that talk to the servo over its bus.

## Contributing

Bug reports and pull requests are welcome on [GitHub](https://github.com/OpenServoCore/osc-servo-ch32). CI runs these commands on every pull request:

```sh
cargo fmt --all -- --check
cargo clippy --tests --features ch32v006x8x6 -- -D warnings
cargo build --features ch32v006x8x6
cargo test --features ch32v006x8x6 --lib
cargo check --features ch32v006x8x6,bench
cargo check --features ch32v006x8x6,bench-telcost
cargo check --features ch32v006x8x6,bench-window
cargo check --features ch32v006x8x6,experiment
cargo check --features ch32v006x8x6,loop-margin
```

## License

osc-servo-ch32 is licensed under either the [Apache License, Version 2.0](LICENSE-APACHE) or the [MIT license](LICENSE-MIT) at your option.
