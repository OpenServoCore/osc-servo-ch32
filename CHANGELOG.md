# Changelog

## 0.1.0 - unreleased

The first release.

- The CH32V006 HAL: clocks, GPIO, ADC, op-amp, DMA, timers, USART, flash and the interrupt controller.
- The providers that implement the kernel's and the drivers' traits on the chip.
- The runtime: bring-up, the interrupt handlers, the main loop and the driver registry, with the `run!` and `install_isrs!` macros.
- `BoardConfig` for the board's wiring, calibration and defaults, checked at compile time.
- The board's pins (bus and motor remaps, motor channels, an optional STAT lamp) from the board config `OSC_BOARD` names, written by the build script.
- The `osc-config.x` linker fragment for the saved-configuration and calibration slots.
- Features `ch32v006x8x6`, `rt`, `tinymem`, `bench`, `bench-telcost`, `bench-window`, `experiment`, `loop-margin` and `defmt`.
- The V006 performance document, in the `docs` folder.
