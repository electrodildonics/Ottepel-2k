# Ottepel-2K

![pic](Images/0.jpg)

*Ottepel (Оттепель) — “Thaw” in English.*
An automatic two-component cocktail dispenser, based on RP2040 and two diaphragm pumps. Fully operational. Documented somewhat beyond what the application strictly requires.

## Features:

- Two liquid components with adjustable mixing ratio
- Adjustable serving volume: 25–450 ml
- Display with pretty fancy UI
- Arduino-based control system

## Repository Contents

| Directory      | Description                                           |
| -------------- | ----------------------------------------------------- |
| CAD/           | STEP models for printing                              |
| Documentation/ | User manuals (English and Russian), assembly drawings |
| Firmware/      | Spaghetti-style platformio project                    |
| Images/        | Images                                                |

## Bill of Materials (BOM)

### Electronics

| #   | Name                                 | Qty | Note                                       |
| --- | ------------------------------------ | --- | ------------------------------------------ |
| 1   | RP2040 - Pico                        | 1   | Main mcu                                   |
| 2   | L298N H-Bridge module                | 1   | Motor driver                               |
| 3   | HX711 based load cell                | 1   | Load cell must be rated for at least 1-2kg |
| 4   | R365 Diaphragm pump                  | 2   |                                            |
| 5   | TFT 1.28 Inch GC9A01 Circular screen | 1   |                                            |
| 6   | B10K potentiometer                   | 2   |                                            |
| 7   | 12mm SPST push button                | 1   |                                            |
| 8   | DC-DC 5V Step Down module            | 1   | Any rated for at least 1A output current   |
| 9   | WS2812 LED Ring                      | 1   | 8x LEDs, 28mm OD, 14mm ID                  |
| 10  | 5.5x2.5 panel mount DC jack          | 1   |                                            |
| 11  | 12V 1.5A Power supply                | 1   |                                            |

### Other parts

| #   | Name                                        | Qty | Note                             |
| --- | ------------------------------------------- | --- | -------------------------------- |
| 1   | PLA Matte filament, 1kg                     | 1   | or any                           |
| 2   | 6mm ID PVC or Silicone tube, meters         | 2   | Food grade tubes                 |
| 3   | 120mm Stainless Steel 6mm OD coctail straws | 4   | For nozzles and for intake tubes |
| 4   | Self-tapping screw, ST3.5x25                | 9   |                                  |
| 5   | Self-tapping screw, ST3.5x19                | 4   |                                  |
| 6   | Self-tapping screw, ST2.9x13                | 9   |                                  |
| 7   | M4x12, countersunk screw                    | 4   |                                  |
