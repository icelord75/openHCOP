# Changelog

## 1.0.0 - 2026-12-22

First version with a number.

### Fixed

- Firmware: after the engine stopped with the ignition on, the first sparks of
  the next start could go to the wrong cylinder until the first CYP pulse. Now
  the order is forgotten after 1 s without IGN and CYP pulses, and the coils
  wait for CYP.
- `src/Makefile`: `make flash` and `make fuse` did not select the USBtiny
  programmer.
- `sim/README.md`: spark latency limit of test T7 (4 us, not 15 us).

### Added

- Simulation tests T22 to T24: engine stop, CYP sensor failure while driving.
- Firmware version text in the flash.

### Wiring

- No changes. The fuses are the same.
