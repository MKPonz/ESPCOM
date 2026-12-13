# ESPCom — an ESP32 A-Com for Digimon virtual pets

An ESP32 port of the [DMComm](https://dmcomm.github.io/) A-Com. It plugs into a vpet's prongs and acts as another device. Starting with v0.2.0 it's controlled over **Bluetooth** by the **VitalLink** Android app, and USB serial still works for debugging. The WiFi and wificom.dev code are gone.

| Toy | Signal | Status |
|---|---|---|
| Digital Monster Ver. 20th (DM20) | `V` | Battles and Copymon verified in v0.1.x |
| D-3 (US Ver. 1), other DMOG-style toys | `V` | Uses DMComm's timing for the US D-3 Ver. 1. Needs testing |
| D-Ark / D-3 -25th Color Evolution-, Digimon Color, Pendulum Color | `C` | New in v0.2.0, experimental |

## Hardware

Same circuit as before: two resistors and two wires (see `espcom_wiring.png`). `GPIO33` is used because it's ADC1-capable and can drive output. The Color toys use the same 2-prong connection.

## Build

1. Install Arduino IDE with ESP32 board support (Boards Manager → **esp32** by Espressif; core 4.x or 3.x both work). Pick the board **ESP32 Dev Module**.
2. Set **Tools → Partition Scheme → Huge APP (3MB No OTA/1MB SPIFFS)**. The Bluetooth stack is large.
3. Upload. No libraries and no `secrets.h` are needed any more, so delete `secrets.h` from your copy.

GitHub Actions compiles the firmware on every push and attaches the `.bin` files to the run.

## Using it with VitalLink

Power the ESPCom (USB power bank or phone charger), open VitalLink → **Vpets**, and tap **Connect**. The ESPCom advertises as `ESPCom` using the Nordic UART service:

- Service `6E400001-B5A3-F393-E0A9-E50E24DCCA9E`
- RX (app writes) `6E400002-…`
- TX (notify) `6E400003-…`

Commands are lines ending in `\n`, the same as over serial. Output comes back in 20-byte notifications, and the app joins them at newlines.

## Commands

| Command | Action |
|---|---|
| `V1-…` / `V2-…` | Run a classic DigiROM. In `V1` ESPCom goes first; in `V2` the toy goes first |
| `C1-…` / `C2-…` | Run a Color DigiROM. Each segment is 8 words (32 hex digits); `____` copies the received word and `++++` is the sum of the earlier words |
| `P` | Stop the active DigiROM |
| `I` | Version and supported protocols |
| `t` | Voltage test: checks the divider and idle level |
| `c` | Send a test packet and log line transitions |

An active DigiROM is retried every 3 seconds until you send `P`. Each attempt prints DMComm-style output such as `s:FC03 r:FD02 s:FD02 r:FC03 t`.

Classic segment syntax follows DMComm: `^0` copies and `^F` inverts a received digit, and `@N` sets the check digit so the running checksum equals `N`.

## Credits

- **BladeSabre**: the [DMComm project](https://github.com/dmcomm/dmcomm-python), which reverse-engineered these protocols. All timings, packet structures and the Color protocol are ported from that work (MIT).
- **Ben | Katsu**, Alpha Project: the original A-Com circuit.
- **humulos**: [Digitama Hatchery](https://humulos.com/digimon/dm20/), used to check the DM20 tables.
