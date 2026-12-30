# SDP27 LegDay — Main PCB (hardware)

KiCad 9 design files for the SDP27 main power/sensor-hub board (2-layer, 90 × 60 mm, 1.6 mm).
Arduino Nano ESP32 carrier with bq24074 Li-ion charger/load-sharing, TPS63802 3.3 V buck-boost,
two I2C/Qwiic IMU buses (SPI-mode option via DIP switch), FSR inputs, microSD breakout, and a
20-pin J10 header for the data-collection hat.

## Opening the design
1. Install **KiCad 9** (the files are KiCad 9 format).
2. Open `SDP.kicad_pro`. The project-local libraries in `Libraries/` load automatically
   through `fp-lib-table` / `sym-lib-table` (`${KIPRJMOD}` paths) — keep the folder layout intact.
3. Standard parts use KiCad 9's built-in footprint and 3D-model libraries.

No KiCad? See `docs/SDP27_Schematic.pdf` for the schematic and `docs/SDP27_PCB_Assembly.step` for the 3D board.

## Contents
| Path | What it is |
|---|---|
| `SDP.kicad_pro`, `SDP.kicad_sch`, `SDP.kicad_pcb` | Project, schematic, PCB layout |
| `fp-lib-table`, `sym-lib-table` | Project library tables |
| `Libraries/` | Custom symbols, footprints, and vendor 3D models (with source license) |
| `fabrication/gerbers/` | Gerber + Excellon drill files (KiCad export, 2026-11-17) |
| `fabrication/SDP27_Gerbers_2026-11-17.zip` | Same Gerbers, zipped as uploaded to JLCPCB |
| `fabrication/assembly/` | JLCPCB PCBA BOM + CPL (SMT-only, Basic-parts), DigiKey list for hand-soldered parts |
| `fabrication/ORDER_SETTINGS.md` | JLCPCB fab/assembly order settings |
| `docs/SDP27_Schematic.pdf` | Full schematic as a PDF (no KiCad needed) |
| `docs/SDP27_PCB_Assembly.step` | 3D model of the assembled board, with components (opens in Fusion, Onshape, SolidWorks, FreeCAD) |
| `docs/Mounting_Holes.csv` | H1–H3 (2.2 mm) mounting hole positions |
| `docs/J10_20pin_Pinout.csv` | J10 hat-connector pinout |

## Fabrication
Boards fabricated and SMT-assembled by JLCPCB (Nov 2026). Through-hole connectors, DIP switches,
the Nano ESP32 (A1) and the SD breakout (J8) are hand-installed.
