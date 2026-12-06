# Bolt-On: wiring

The Bolt-On version sits between the ECU harness and the distributor
(OBD1 Honda, separate igniter in the distributor). You cut three wires of
the harness on the distributor side. This disables the original igniter
and coil, and openHCOP takes over.

The harness data comes from the former Eagle drawing
`schematics/Bolt-On/connection.sch`.

## Distributor harness

J1 is the 8-pin connector, J2 the 2-pin connector. The ECU side and the
distributor side are connected 1:1, except for the wires marked **cut**.

| Wire color | Connector pin | Signal | Distributor side | openHCOP |
|---|---|---|---|---|
| BLK/YEL | J2-2 | +12 V (IG1) to igniter and coil | **cut** | +12 |
| BLU | J2-1 | tachometer (igniter output) | **cut** | TACH (drives tacho, A/T and cruise units) |
| YEL/GRN | J1-1 | ignition signal from the ECU | **cut** | IGN |
| ORN | J1-4 | CYL sensor, signal | through | CYP (tap) |
| WHT | J1-8 | CYL sensor, ground | through | CYP ground (tap) |
| BLU/GRN | J1-2 | CRANK/TDC sensor | through | not used |
| ORN/BLU | J1-3 | CRANK/TDC sensor | through | not used |
| BLU/YEL | J1-6 | CRANK/TDC sensor | through | not used |
| WHT/BLU | J1-7 | CRANK/TDC sensor | through | not used |

J1 pin 5 is not used in the drawing.

The CYL sensor wires (ORN and WHT) are only tapped: the ECU still needs
the CYL signal. Solder to them, do not cut.

## Board connector (2×9, `OPENHCOP0`)

The pinout comes from the KiCad schematic in `schematics/Bolt-On/`.

| Pin | Signal |
|---|---|
| 1, 10 | CYP (CYL sensor signal, ORN) |
| 2, 3, 4, 11 | GND |
| 5, 6, 16 | +12 V |
| 7, 8, 9 | not connected |
| 12 | coil of cylinder 4 (IGN4) |
| 13 | coil of cylinder 3 (IGN3) |
| 14 | coil of cylinder 2 (IGN2) |
| 15 | coil of cylinder 1 (IGN1) |
| 17 | TACH output |
| 18 | IGN input from the ECU |
