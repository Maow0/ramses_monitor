# RAMSES-II Monitor (`ramses_monitor`)

Flipper Zero external application (`.fap`) in C for decoding and bench-testing interoperability with the open-source **RAMSES-II** 868 MHz smart-heating telemetry protocol (`evofw3`, `ramses_rf`, and compatible sensors).

## Features

- **CC1101 Hardware Packet-Engine Driver (`cc1101_ramses.c`)**
  - Center frequency: **868.300 MHz** (`FREQ2=0x21`, `FREQ1=0x65`, `FREQ0=0x6A` for 26 MHz XOSC)
  - Modulation: **2-GFSK**, ~50.8 kHz deviation (`DEVIATN=0x50`), **203.1 kHz** RX channel filter (`MDMCFG4=0x8A`), **38,383.5 baud** (`MDMCFG3=0x83`)
  - Hardware sync-word detection (`SYNC1=0xFF`, `SYNC0=0x00`) feeding the CC1101 RX FIFO with GDO0 threshold interrupts (`IOCFG0=0x00`), avoiding bit-banging jitter
  - Preserves Flipper Zero's internal 868 MHz RF path switch (`IOCFG2`) and restores the radio to isolated sleep on exit
  - Optional External CC1101 module support (`CS=PA4`, `GDO0=PB2`, `GDO2=Sync Word`) with automatic fallback to Internal CC1101 if unplugged
- **RAMSES-II Protocol Layer (`ramses_protocol.c`)**
  - Over-the-air 8N1 UART bitstream packing/deframing (`0x55` preamble, `0xFF 0x00` sync, `0x33 0x55 0x53` header, `0x35` trailer) matching `evofw3`
  - Little-endian 8-bit <-> 4-bit Manchester codec (`evofw3` lookup tables)
  - Full frame type (`RQ`, `I`, `W`, `RP`), 24-bit node ID (`XX:XXXXXX`), optional params, 16-bit opcode, length, and 8-bit two's-complement checksum validation
  - Core telemetry decoding & serialization:
    - `0x30C9`: Zone ambient temperature (`0.01 C`)
    - `0x2309`: Target setpoint temperature (`0.01 C`)
    - `0x0008`: Heat demand percentage (`0x00` = 0%, `0xC8` = 100%)
    - `0x1FC9`: Node discovery / pairing announcement
- **Native Flipper Zero GUI (`ramses_app.c`)**
  - **Telemetry Monitor:** Real-time validated packet stream with source ID, opcode, parsed values, RSSI, and one-click logging to `/ext/apps_data/ramses_monitor/telemetry.log`
  - **Node Simulator:** Persistent local/destination Node IDs (`/ext/apps_data/ramses_monitor/config.txt`), adjustable `0x2309` setpoint (`0.5 C` steps), `0x0008` demand toggle (`0%` / `100%`), and `0x1FC9` pairing announcement transmitter
  - **Radio Settings:** Internal/External CC1101 toggle, frequency lock status, live noise-floor RSSI, and packet/error counters

## Project Layout

```text
ramses_monitor/
├── application.fam     # Flipper Zero external app manifest
├── ramses_app.h        # Application state, views, and storage paths
├── ramses_app.c        # ViewDispatcher GUI, config persistence, and logging
├── cc1101_ramses.h     # Sub-GHz CC1101 radio interface
├── cc1101_ramses.c     # CC1101 SPI registers, FIFO RX/TX worker, GDO0 EXTI
├── ramses_protocol.h   # RAMSES-II packet, Manchester, and telemetry APIs
├── ramses_protocol.c   # Protocol parser, 8N1/Manchester codec, frame builders
└── README.md
```

## Building with `ufbt`

1. Install [uFBT](https://github.com/flipperdevices/flipperzero-ufbt):
   ```bash
   pip install --upgrade ufbt
   ufbt update
   ```
2. Build the `.fap` from inside `ramses_monitor/`:
   ```bash
   cd ramses_monitor
   ufbt
   ```
   The compiled binary is generated at `dist/ramses_monitor.fap`.
3. Deploy and launch directly on a connected Flipper Zero over USB:
   ```bash
   ufbt launch
   ```
   Or copy `dist/ramses_monitor.fap` to `/ext/apps/Sub-GHz/ramses_monitor.fap` on the SD card.

### Building inside `flipperzero-firmware` (`fbt`)

Copy or symlink `ramses_monitor/` into `applications_user/ramses_monitor/` and run:
```bash
./fbt fap_ramses_monitor
```

## External CC1101 Wiring (Optional)

When toggling **CC1101 Radio -> External** in **Radio Settings**, connect a standard 868 MHz CC1101 breakout board to the Flipper Zero GPIO header:

| CC1101 Pin | Flipper Zero Pin | Signal |
| :--- | :--- | :--- |
| VCC | Pin 9 (`3V3`) | 3.3 V power |
| GND | Pin 8 / 11 / 18 (`GND`) | Ground |
| MOSI | Pin 2 (`A7`) | SPI MOSI |
| MISO | Pin 3 (`A6`) | SPI MISO |
| SCK | Pin 5 (`B3`) | SPI SCK |
| CSN | Pin 4 (`A4`) | SPI Chip Select |
| GDO0 | Pin 6 (`B2`) | FIFO Threshold IRQ |
| GDO2 | *(optional probe)* | Sync Word detect (`0x06`) |

## Bench Testing with `evofw3` / `ramses_rf`

1. **RX Verification (Real Sensors or `evofw3`):**
   - Open **Telemetry Monitor** on the Flipper Zero and enable **Log:ON**.
   - Real RAMSES-II sensor broadcasts (`0x30C9`, `0x2309`, `0x0008`, `0x1FC9`) appear in real time with RSSI and are appended in `evofw3`/`ramses_rf`-compatible format to `/ext/apps_data/ramses_monitor/telemetry.log`.
2. **TX Loopback Verification (Flipper -> `evofw3`):**
   - Attach an `evofw3` USB dongle (e.g., nanoCUL / SSM-D2) to a host running `ramses_rf` (`python -m ramses_cli listen /dev/ttyUSB0`).
   - Open **Node Simulator** on the Flipper Zero, keep the default virtual node ID `34:000001` (or edit via OK), and press **OK** on:
     - **TX Setpt 2309** (adjust with Left/Right in `0.5 C` steps) -> `evofw3` prints `... I --- 34:000001 01:000001 --:------ 2309 003 000866`
     - **TX Demand 0008** (toggle `0%` / `100%`) -> `evofw3` prints `... I --- 34:000001 01:000001 --:------ 0008 002 00C8`
     - **TX Pair 1FC9** -> `evofw3` prints `... I --- 34:000001 --:------ 34:000001 1FC9 018 ...`
3. **Regional Regulatory Note:**
   - The 868.300 MHz SRD band is permitted in Region 1 (EU/UK). On Flipper Zero firmware provisioned for regions where 868.3 MHz TX is restricted, **Telemetry Monitor (RX)** continues to operate normally while TX displays `Region Lock`.
