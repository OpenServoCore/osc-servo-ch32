# osc-servo-ch32

osc-servo-ch32 is the chip layer of the OpenServoCore servo firmware for the WCH CH32V006. It holds the HAL (clocks, GPIO, ADC, op-amp, DMA, timers, USART, flash, interrupts), the providers that implement the traits of [osc-servo-drivers](https://github.com/OpenServoCore/osc-servo-drivers) and [osc-servo-core](https://github.com/OpenServoCore/osc-servo-core) on that hardware, and the runtime that brings the chip up and runs the kernel from its interrupts. A board image calls its `run!` macro with the board's configuration.

It was built for [OpenServoCore](https://github.com/OpenServoCore), an open smart servo project.

## Getting started

The crate is `no_std` and builds on nightly Rust (`rust-toolchain.toml`). It is not on crates.io yet. A board image takes it like this:

```toml
[dependencies]
osc-servo-ch32 = { git = "https://github.com/OpenServoCore/osc-servo-ch32", branch = "main", default-features = false, features = ["ch32v006x8x6", "rt", "tinymem"] }
```

[osc-dev-v006](https://github.com/OpenServoCore/osc-dev-v006) is a complete board image built on it.

## Features

- `ch32v006x8x6`: the chip (default).
- `rt`: the interrupt vectors of the chip's PAC, for an image.
- `tinymem`: links the [tinymem](https://github.com/OpenServoCore/tinymem) mem routines into the image (default).
- `bench`, `bench-telcost`, `bench-window`: the bench measurement images.
- `experiment`, `loop-margin`: the kernel's experiment image and the loop-margin stimulus.
- `defmt`: defmt logging.

## Documentation

- [docs/v006-performance.md](docs/v006-performance.md): the performance rules on the CH32V006, the fetch model they rest on, the layout traps and how to measure a change.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.
