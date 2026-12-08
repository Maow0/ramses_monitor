# RAMSES-II Monitor (`ramses_monitor` v2.0)

Flipper Zero external application (`.fap`) in C for decoding, bench-testing, and bridging the open-source **RAMSES-II** 868 MHz smart-heating & HVAC telemetry protocol (`evofw3`, `ramses_rf`, Home Assistant, and compatible sensors).

## Features

- **CC1101 Hardware Packet-Engine Driver (`cc1101_ramses.c`)**
  - Center frequency: **868.300 MHz** with live **±50 kHz fine-tuning** in 5 kHz steps (`FREQ2/1/0` + live PLL recalibration)
  - Modulation: **2-GFSK**, ~50.8 kHz deviation (`DEVIATN=0x50`), **203.1 kHz** RX channel filter (`MDMCFG4=0x8A`), **38,383.5 baud** (`MDMCFG3=0x83`)
  - Hardware sync-word detection (`SYNC1=0xFF`, `SYNC0=0x00`) + CC1101 RX/TX FIFO with `GDO0` EXTI interrupts
  - Preserves Flipper Zero's onboard 868 MHz RF path switch (`IOCFG2`) and cleanly restores radio/SPI/GPIO on exit
  - Optional External CC1101 module (`CS=PA4`, `GDO0=PB2`, `GDO2=Sync Word`) with automatic fallback to Internal CC1101
- **RAMSES-II Protocol Layer (`ramses_protocol.c`)**
  - `evofw3`-compatible 8N1 UART bitstream packing/deframing + Manchester codec + two's-complement checksum validation
  - Full frame types (`RQ`, `I`, `W`, `RP`), 24-bit node IDs (`XX:XXXXXX`), device class tags (`CTL`, `TRV`, `BDR`, `STA`, `OTB`, `DHW`, `FAN`, etc.), and `evofw3` ASCII TX parser
  - Decoded opcodes:
    - `0x30C9` Ambient Temp, `0x2309` Target Setpoint, `0x1260` DHW Temp
    - `0x0008` Boiler/Relay Heat Demand, `0x3150` Zone Heat Demand, `0x3EF0`/`0x3EF1` Boiler/Actuator Modulation
    - `0x1060` Battery % & Low-Battery Alert, `0x0004` Zone Names, `0x1F09` Sync Cycle, `0x1FC9` Node Pairing
    - `0x22F1` HVAC Fan Speed, `0x31DA` HVAC Air Quality (Temp / RH% / CO2 ppm)
- **Bidirectional USB `evofw3` Gateway (`ramses_usb_bridge.c`)**
  - Switches Flipper USB to **Dual-CDC** so CLI remains on VCP0 while **VCP1** (`/dev/ttyACM1`) acts as a live `evofw3` RF gateway (`!V` handshake, RX streaming, and host TX packet relay) for `ramses_rf` / Home Assistant
- **Native Flipper Zero GUI (`ramses_app.c`)**
  - **Telemetry Monitor:** Live validated packet list with opcode **Filter**, **Clear**, **Inspect** (full Packet Inspector with raw hex & all 3 address slots), and SD logging (`/ext/apps_data/ramses_monitor/telemetry.log`)
  - **Discovered Nodes:** Auto-catalogs up to 16 heard nodes with class tags, latest telemetry, RSSI, age, and one-click **Set Dest** for the Simulator
  - **Node Simulator:** Persistent Local/Dest Node IDs (`/ext/apps_data/ramses_monitor/config.txt`), TX for `0x30C9` Ambient Temp (`0.5 C` steps), `0x2309` Setpoint (`0.5 C` steps), `0x0008` Heat Demand (`0%`/`100%`), `0x1FC9` Pairing, and **Auto Beacon** (`OFF`/`15s`/`30s`/`60s`)
  - **USB evofw3 Gateway:** Live VCP1 link status, RX/TX counters, and one-tap Enable/Disable
  - **Radio Settings:** Internal/External CC1101, ±50 kHz Freq Offset, LED/Vibro alerts, SD Log, USB Gateway, Synth Lock, Noise Floor RSSI, and packet counters

## Building with `ufbt`

```bash
pip install --upgrade ufbt
cd ramses_monitor
# For Momentum Firmware (release or dev):
ufbt update --index-url="https://up.momentum-fw.dev/firmware/directory.json" --channel=release
ufbt
```

Output binary: `dist/ramses_monitor.fap` (deploy to `/ext/apps/Sub-GHz/ramses_monitor.fap` or run `ufbt launch`).

## External CC1101 Wiring (Optional)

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

## Using USB `evofw3` Gateway Mode

1. Connect Flipper Zero to your host (PC / Raspberry Pi / Home Assistant) via USB.
2. Open **USB evofw3 Gateway** in the app and press **Enable**.
3. Point `ramses_rf` at the second CDC serial port (e.g., `/dev/ttyACM1` on Linux):
   ```bash
   python -m ramses_cli listen /dev/ttyACM1
   ```
4. Disabling the gateway or exiting the app automatically restores standard Flipper USB CDC mode.
