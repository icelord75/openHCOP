# openHCOP

Coil-on-plug (COP) controller for Honda H-, F-, D- and B-series OBD1 engines.

openHCOP is a piggyback ignition controller. It replaces the ignition parts in
the distributor (igniter unit, ignition coil, cap, rotor and plug wires) with
four coil-on-plug coils, one per cylinder. The ECU keeps full control of
ignition timing and dwell: openHCOP only routes each ECU ignition pulse to the
coil of the right cylinder.

- Works with the stock OBD1 ECU, no ECU changes needed.
- Positive-triggered 3-wire COP coils with a built-in igniter
  (for example Honda K-series 30520-PNA-007, see [images/img.jpg](images/img.jpg)).
- Firing order 1-3-4-2.
- Tach output for the tachometer (and the A/T and cruise control units, which
  use the same signal).

## Proof of work

[![Proof of Work](https://img.youtube.com/vi/j7przlhhsT8/0.jpg)](https://www.youtube.com/watch?v=j7przlhhsT8)

![Installation](images/install.jpg)

## How it works

The controller needs two signals:

| Signal | From | Meaning |
|---|---|---|
| IGN | ECU ignition output (YEL/GRN, the wire that drives the igniter) | low = charge the coil (dwell), rising edge = spark |
| CYP | CYL sensor in the distributor (ORN = signal, WHT = ground) | one pulse per camshaft revolution, marks cylinder 1 |

1. After power-up the coils stay off and the LED blinks every 0.5 s until the
   first CYP pulse comes.
2. The CYP pulse tells that the next spark is cylinder 1. Every falling edge
   of IGN starts the dwell on the next coil in the firing order. The rising
   edge switches the coil off and fires it. The LED then toggles on every CYP
   pulse.
3. The firmware checks the order on every CYP pulse. If the ECU is already
   charging when CYP comes, that charge is cylinder 1 (a P13 ECU does this
   above ~2000 rpm). So the order also recovers at speed, after a lost IGN
   pulse or after a controller reset.

Safety and noise handling in the firmware:

- If IGN stays low (stuck ECU line) longer than the last time between two
  ignition events, the firmware cuts the dwell. This limit is at least 20 ms
  and at most 100 ms. Above 3000 rpm it is 20 ms. At cranking it is 100 ms,
  so the firmware never cuts the long cranking dwell of the ECU (P13: about
  30 to 40 ms at 200 to 300 rpm), and the spark comes on time.
- The firmware ignores a CYP pulse that comes sooner than 3/8 of the last CYP
  period, as noise.
- If neither IGN nor CYP comes for 1 s (the engine stopped with the ignition
  on), the firmware forgets the order. On the next start the coils stay off and
  the LED blinks until the first CYP pulse, as after power-up. A CYP sensor that
  fails while the engine runs does not stop the sparks.
- Watchdog: 30 ms.
- Spark latency (IGN rising edge to coil off): about 2.5 µs.

The CYL sensor wires are shared with the ECU: solder to them, do not cut or
twist over them.

## Hardware

Both boards use an ATtiny44A (internal 8 MHz RC oscillator), a 78L05 regulator,
a transistor input stage for the CYL sensor and a transistor tach output.
Protection:

- Each coil output: 100 Ω series resistor, 10 kΩ pull-down (coils stay off
  while the MCU is in reset) and 6.2 V clamp zener.
- Supply: SS14 reverse polarity diode and SMBJ18A TVS on the logic supply
  (coil current does not flow through the diode), 100 µH filter choke.
- IGN input: 30 kΩ pull-up to +12 V (it replaces the pull-up of the removed
  igniter), 30 kΩ series resistor and 4.7 V zener.

Both boards have the same schematic. They differ only in the board outline
and how they connect. The design files are KiCad 9 projects (converted from
the original Eagle design).

### Internal (`schematics/Internal/`)

Board 80 × 50 mm, mounts in place of the distributor internals. Solder pads:

| Pad | Signal |
|---|---|
| +12 | +12 V from the ignition switch (BLK/YEL) |
| +COILS, -COILS | supply for the coils (+12 V, ground) |
| 1, 2, 3, 4 | coil trigger outputs, cylinders 1 to 4 |
| IGN | ignition signal from the ECU (YEL/GRN) |
| TACH | tach output (BLU), open collector with 10 kΩ pull-up |
| C1<, C1> | CYL sensor signal (ORN), both pads are connected together |
| C1GND | CYL sensor ground (WHT) |

### Bolt-On (`schematics/Bolt-On/`)

Board 46 × 50 mm, mounts outside the distributor and connects through a 2×9
connector. Some parts are on the bottom side. You cut three wires to the
distributor (+12, tach and IGN) and tap the CYL sensor.
[docs/bolt-on-wiring.md](docs/bolt-on-wiring.md) gives the wire colors, the
wires to cut and the connector pinout.

### Distributor plugs

Wire colors of the distributor plug for OBD0, OBD1 and OBD2:

![Distributor plugs](images/distchart.jpg)

### MCU pins

| ATtiny44 pin | Function |
|---|---|
| PA0 | CYP input (CYL sensor, inverted by the input transistor) |
| PA1 | tach output (high during dwell) |
| PA2 | IGN input |
| PA3 | LED |
| PA4 to PA6, RESET | ISP programming header J1 |
| PB0, PB1, PB2, PA7 | coils of cylinders 1, 2, 3, 4 (high = charge) |

## Build and flash

The firmware is [src/main.c](src/main.c), built with [PlatformIO](https://platformio.org/):

    pio run                 # build
    pio run -t fuses        # write fuses (lfuse 0x52, hfuse 0xDD, efuse 0xFF), once
    pio run -t upload       # flash (USBtiny programmer by default, see platformio.ini)

Without PlatformIO (needs avr-gcc and avrdude):

    cd src
    make                    # build main.hex
    make flash              # flash
    make fuse               # write fuses
    make install            # flash and write fuses

The lfuse 0x52 keeps CKDIV8 programmed. The firmware switches the clock to the
full 8 MHz itself.

The ready firmware is in `release/`. [CHANGELOG.md](CHANGELOG.md) lists the
changes.

## Tests

The firmware tests run in a simulator ([simavr](https://github.com/buserror/simavr)).
The test bench feeds IGN and CYP signals like an engine at different speeds.
It checks the coil outputs, the firing order, dwell, latency and recovery from
noise and lost pulses. See [sim/README.md](sim/README.md).

    sudo apt install gcc-avr avr-libc simavr libsimavr-dev
    cd sim && make

If avr-gcc is only installed by PlatformIO, pass it explicitly:
`make -C sim AVRCC=~/.platformio/packages/toolchain-atmelavr/bin/avr-gcc`.

## Manufacturing

kicad-cli makes the Gerber and drill files from the KiCad boards, for example:

    cd schematics/Internal
    kicad-cli pcb export gerbers --subtract-soldermask -o gerber/ openHCOP-internal.kicad_pcb
    kicad-cli pcb export drill -o gerber/ openHCOP-internal.kicad_pcb

The [OSHPark shared project](https://oshpark.com/shared_projects/Hhu0kevI) is
the original Eagle revision, without the output and supply protection added
later.

## Project files

| Path | Contents |
|---|---|
| `src/` | firmware and its Makefile |
| `sim/` | simulation test bench |
| `release/` | ready firmware (`.hex`) with its SHA-256 |
| `schematics/Internal/`, `schematics/Bolt-On/` | KiCad 9 projects: schematic, board, footprint and symbol libraries |
| `docs/bolt-on-wiring.md` | Bolt-On harness wiring and connector pinout |
| `docs/openHCOP.pdf` | original presentation: schematic, parts list, wiring (original revision, before the protection rework) |
| `images/` | installation photo, distributor plug chart, coil drawing. `board.png` and `shematics.png` show the original revision |

## Known limitations

- The current firmware sync logic and the output and supply protection are
  verified in simulation and DRC only, not yet on a car.
- The CYP input threshold is about 1.7 V. The CYL sensor pulse may be weaker
  at cranking. Then sync happens only once the engine turns faster.
- The tach output drives the tachometer, the A/T and the cruise control units
  through a 10 kΩ pull-up. Check that all of them work.

## License

**openHCOP** is available under the [GNU GPL v3](LICENCE.md).
