# ESP32 ESP-NOW Bidirectional Telemetry Bridge

Flash-once wireless telemetry and remote tuning bridge between two **ESP32 DevKit** boards and the **FRDM-MCXN947** line follower (`LPUART2` on shield header `J9`).

- `esp/robot_bridge/` — runs on the robot-mounted ESP32 DevKit (`Serial2` @ `230400` 8N1 <-> ESP-NOW Ch 1)
- `esp/laptop_bridge/` — runs on the laptop-connected ESP32 DevKit (USB Serial Monitor @ `115200` <-> ESP-NOW Ch 1)

Telemetry lines from the MCXN947 pass through transparently, so adding new telemetry fields or maze junction logs in `source/` never requires reflashing either ESP32. Commands typed in Serial Monitor are framed with CRC-8 (`$<cmd>*<XX>\n`) by the laptop ESP32 and validated by the MCXN947.

---

## 1. Hardware Wiring (FRDM-MCXN947 RevA Shield <-> Robot ESP32 DevKit)

| Shield Pin | Shield Net | MCXN947 / Rail | Signal Direction | Robot ESP32 DevKit Pin |
|---|---|---|---|---|
| `J9[5]` | `SCL` | `PIO4_1` (`FC2_P1` / `LPUART2_TXD`) | MCU -> ESP32 (3.3V) | `GPIO16` (`RX2`) |
| `J9[9]` | `SDA` | `PIO4_0` (`FC2_P0` / `LPUART2_RXD`) | ESP32 -> MCU (3.3V) | `GPIO17` (`TX2`) |
| `J9[6]` or `J9[8]` | `GND` | `GND` | Common Ground | `GND` |
| `J13[2]` or `J17[2]` | `+5V` | `MP1584EN` 5V Buck | Power (5.0V, battery ON) | `VIN` / `5V` |

> **WARNING — Shield `J9` Power Pins (`NXPCup_FRDM-MCXN947_Shield_RevA`, sheet 6):**
> - **NEVER connect ESP32 `VIN` to `J9[10]`!** `J9[10]` routes to raw battery voltage (`+BATT`) through jumper `J14` and will destroy the ESP32.
> - `J9[4]` is **unconnected (NC)**.
> - `J9[2]` only connects to `5V_Board` (after Schottky diode `D1`) if jumper `J15` is populated, and `D1`'s ~0.4V drop can trigger brownouts during 300–400 mA ESP32 Wi-Fi TX bursts. Pull `+5V` directly from unused servo/PWM header `J13[2]` or `J17[2]` instead.

**USB-Only Bench Testing Note:** When the battery power switch `S1` is OFF, `J13[2]`/`J17[2]` are unpowered. Power the Robot ESP32 from its own USB cable while keeping `J9[5]` (`RX2`), `J9[9]` (`TX2`), and `J9[6]`/`J9[8]` (`GND`) connected. Do not connect `VIN` to `J13[2]`/`J17[2]` simultaneously if back-feeding is a concern during USB bench tests (keep `VIN` disconnected on USB, or switch battery ON only when USB is unplugged from the Robot ESP32).

---

## 2. Arduino IDE Setup & MAC Pairing

**Board Settings (Arduino IDE):**
- Board: `ESP32 Dev Module` (works with Arduino-ESP32 core `v2.x`, `v3.0–3.2`, and `v3.3+`)
- Upload Speed: `921600` (or `115200`)
- Serial Monitor: `115200` baud, line ending `Newline` or `Both NL & CR`

**Step-by-step pairing (no extra sketch needed):**
1. Open `esp/robot_bridge/robot_bridge.ino`, flash it to the **Robot ESP32**, open Serial Monitor at `115200`, press `EN` (Reset), and copy its printed `Robot STA MAC: AA:BB:CC:DD:EE:FF`.
2. Open `esp/laptop_bridge/laptop_bridge.ino`, paste the Robot MAC into `ROBOT_MAC[6]`, flash it to the **Laptop ESP32**, open Serial Monitor at `115200`, press `EN`, and copy its printed `Laptop STA MAC: 11:22:33:44:55:66`.
3. Paste the Laptop MAC into `LAPTOP_MAC[6]` in `esp/robot_bridge/robot_bridge.ino` and reflash the **Robot ESP32** once.
4. Confirm both sketches use the same `BRIDGE_WIFI_CHANNEL` (default `1`). If Wi-Fi channel 1 is noisy at the venue, change both to channel `6` or `11` and reflash.

---

## 3. Serial Monitor Command Cheatsheet

Type plain commands in Arduino Serial Monitor (`115200` baud). The Laptop ESP32 appends `$<cmd>*<CRC8>\n` automatically and retries up to 3 times if MAC-ACK fails.

### Robot Commands (forwarded to MCXN947)

| Command | Allowed State | Valid Range | Effect / Reply |
|---|---|---|---|
| `stop` | `IDLE`, `RUN` | — | Immediate `HbridgeBrake()` -> `OK st=IDLE` |
| `start` | `IDLE` only | — | Resets PID & starts run -> `OK st=RUN` |
| `kp <v>` | `IDLE` only | `0.00 .. 200.00` | Sets `g_params.kp` -> `OK kp=<v>` |
| `kd <v>` | `IDLE` only | `0.00 .. 50.00` | Sets `g_params.kd` -> `OK kd=<v>` |
| `alpha <v>` | `IDLE` only | `0.01 .. 1.00` | Sets `g_params.d_alpha` -> `OK a=<v>` |
| `spd <v>` | `IDLE` only | `0.0 .. 100.0` | Sets `g_params.base_speed` -> `OK spd=<v>` |
| `scale <v>` | `IDLE` only | `0.10 .. 1.00` | Sets `g_params.drive_scale` -> `OK sc=<v>` |
| `preset <id>` | `IDLE` only | `1` or `2` | Loads preset & updates `LED_RED` -> `OK p=<id>` |
| `rate <hz>` | `IDLE`, `RUN` | `0 .. 50` (int) | Sets telemetry rate (`0` pauses stream) -> `OK rate=<hz>` |
| `get` | `IDLE`, `RUN` | — | Prints full `CFG st=... p=... spd=... kp=... kd=... a=... sc=... rate=... drop=...` |
| `ping` | `IDLE`, `RUN` | — | Link + CRC check -> `PONG` |

Error replies: `ERR RUNNING` (mutating command sent while running), `ERR RANGE` (missing/bad/out-of-range arg), `ERR CRC` (corrupted frame), `ERR CMD` (unknown command).

### Local Laptop-Bridge Commands (not sent to MCXN947)
- `?mac` — reprints Laptop STA MAC and configured peer `ROBOT_MAC`.
- `?stats` — prints `rx_pkts`, `tx_cmds`, `tx_fails`, and `seq_drops`.

### Telemetry Stream Format (25 Hz default)
```text
T,ms=12450,st=RUN,p=1,s=00011000,pos=0.00,cmd=0.00,L=100.0,R=100.0
T,ms=12490,st=IDLE,p=1,s=00000000,pos=LOST,cmd=0.00,L=0.0,R=0.0
```
`s=` prints bit 0 (leftmost sensor) first through bit 7 (rightmost sensor).

---

## 4. Bench Loopback & Hardware Bring-Up Checklist

1. **ESP-to-ESP loopback (before wiring to MCXN947):**
   - Temporarily jumper `GPIO16` <-> `GPIO17` on the Robot ESP32.
   - Type `ping` in Laptop Serial Monitor; you should see `$ping*DC` echoed back and the built-in blue LED (`GPIO2`) blink on both ESPs. Remove the jumper.
2. **MCXN947 bring-up (wheels lifted off table):**
   - Build & flash the MCXN947 firmware in MCUXpresso IDE (ensure `source/telemetry.c` and `source/telemetry_proto.c` are compiled).
   - Wire `J9[5]` -> `GPIO16`, `J9[9]` -> `GPIO17`, `J9[6]`/`J9[8]` -> `GND`, and power Robot ESP32.
   - Type `ping` -> expect `PONG`. Type `get` -> expect `CFG ...`.
   - Move black tape under `S10..S17` in `IDLE` and confirm `s=` and `pos=` update live.
   - Test `kp 30`, `kd 0.5`, `preset 2` (confirm `LED_RED` turns ON), `preset 1` (`LED_RED` turns OFF).
   - Test `start` -> wheels spin -> send `kp 10` (expect `ERR RUNNING`) -> send `stop` (confirm immediate `HbridgeBrake()`).
   - Unplug the Robot ESP32 and confirm physical `SW2` still starts/stops the robot with zero stalls.
3. **Troubleshooting `J9` (`I2C2` bus check):**
   - On FRDM-MCXN947, `PIO4_0`/`PIO4_1` share traces with on-board `I2C2`. If `ping` fails or shows garbled RX while telemetry TX works, first lower `TELEM_UART_BAUD` (`include/Config.h`) and `MCU_UART_BAUD` (`robot_bridge.ino`) from `230400` to `115200`. If contention persists on `PIO4_0`, switch `TELEM_LPUART_BASE`, `TELEM_LPUART_INSTANCE`, and `TELEM_LPUART_IRQN` in `include/Config.h` to `LPUART0`, `0U`, and `LP_FLEXCOMM0_IRQn` (`PIO0_16` RX / `PIO0_17` TX, already muxed and clocked at 12 MHz; `telemetry_init()` enables the configured NVIC IRQ automatically).
