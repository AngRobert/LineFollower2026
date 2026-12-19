# ESP-NOW Bidirectional Telemetry & Remote Tuning Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a bidirectional MAC-paired ESP-NOW telemetry and remote-tuning system bridging two ESP32 DevKits (`esp/`) to the FRDM-MCXN947 (`LPUART2` on shield `J9`) with zero blocking I/O in the 500 Hz control loop.

**Architecture:** Both ESP32 DevKits run flash-once Arduino sketches that pair by STA MAC on fixed Wi-Fi channel 1 using a 4-byte (`0xA5`) ESP-NOW envelope; MCU-to-laptop telemetry lines pass through transparently, while Laptop-ESP wraps user commands from Serial Monitor as `$<cmd>*<CRC8>\n` with up to 3 MAC-ACK retries. On the MCXN947, a pure C99 protocol module (`telemetry_proto.c/.h`) handles CRC-8, RX frame extraction, IDLE-only safety interlocks, and integer-only formatting, while `telemetry.c/.h` drives `LPUART2` via non-blocking interrupt ring buffers (`LP_FLEXCOMM_SetIRQHandler`) integrated cleanly into `main.c`'s 500 Hz `SysTick` loop.

**Architecture Diagram:**

```mermaid
graph LR
    subgraph Laptop
        SM["Arduino Serial Monitor (115200)"]
    end
    subgraph "esp/laptop_bridge"
        LB["laptop_bridge.ino\nCRC-8 framer + ?mac/?stats\nFreeRTOS RX queue + 3x TX retry"]
    end
    subgraph "esp/robot_bridge"
        RB["robot_bridge.ino\nSerial2 (230400) <-> ESP-NOW\nFreeRTOS RX queue"]
    end
    subgraph "FRDM-MCXN947 (source/ & include/)"
        DRV["telemetry.c/.h\nLPUART2 IRQ + 512B TX / 128B RX RB"]
        PROTO["telemetry_proto.c/.h\nCRC-8, RX parser, cmd guard, formatter"]
        MAIN["main.c + Config.h\n500 Hz loop, robot_start/stop"]
    end

    SM <-->|USB Serial| LB
    LB <-->|"ESP-NOW Ch 1 (0xA5 envelope)"| RB
    RB <-->|"J9[5] TX / J9[9] RX (3.3V)"| DRV
    DRV <--> PROTO
    DRV <--> MAIN
```

**Tech Stack:** Bare-metal C99 (`arm-none-eabi-gcc -std=gnu99`, Redlib integer printf `-DPRINTF_FLOAT_ENABLE=0`), NXP MCUXpresso SDK (`fsl_lpuart.h`, `fsl_lpflexcomm.h`), host `gcc`/`g++` unit tests, Arduino IDE for ESP32 DevKit (`WiFi.h`, `esp_now.h`, `esp_wifi.h`, FreeRTOS queues).

**Spec:** [2026-12-19-espnow-telemetry-design.md](file:///home/robert/facultate/LineFollower2026/docs/superpowers/specs/2026-12-19-espnow-telemetry-design.md)

## Global Constraints

- Bare-metal C99 on MCXN947: zero dynamic allocation (`malloc`/`free`), zero `%f` stdio formatting (`-DPRINTF_FLOAT_ENABLE=0`), zero blocking UART writes or `PRINTF` inside `STATE_RUNNING`.
- NEVER modify `board/pin_mux.c`, `board/pin_mux.h`, `board/peripherals.c`, `board/peripherals.h`, `board/board.h`, or `nxpcup-linefollower.mex`.
- NEVER use `LED_GREEN_*` (`PIO0_27`), `LED_BLUE_*` (`PIO1_2`), or `LP_FLEXCOMM9` (`PIO2_7` collides with `S02`).
- Use `LPUART2` (`LP_FLEXCOMM2`, instance `2U`, `12000000U` Hz clock, `230400U` baud, `PIO4_1` TX on `J9[5]`, `PIO4_0` RX on `J9[9]`).
- Power wiring in docs: Robot ESP32 `VIN`/`5V` pulls `+5V` from `J13[2]` or `J17[2]` (direct `MP1584EN` buck); warn explicitly that `J9[4]` is NC, `J9[2]` requires jumper `J15`, and `J9[10]` is raw `+BATT` via `J14` (**never** wire ESP32 to `J9[10]`).
- All ESP32 sketches and docs live under `esp/` as self-contained Arduino IDE folders (`esp/robot_bridge/robot_bridge.ino`, `esp/laptop_bridge/laptop_bridge.ino`, `esp/README.md`) with Arduino-ESP32 v2.x, v3.0–3.2, and v3.3+ callback guards.
- Host unit tests live under `tests/` (outside `source/`) so MCUXpresso IDE does not compile them into target firmware.
- Parameter mutations (`start`, `kp`, `kd`, `alpha`, `spd`, `scale`, `preset`) are rejected with `ERR RUNNING` while `STATE_RUNNING`; `stop`, `get`, `rate`, and `ping` are allowed in both `STATE_IDLE` and `STATE_RUNNING`.
- Physical `SW2` Start/Emergency-Stop/Hold-Preset must keep working identically even if ESP32 is disconnected or unpowered.

## Review Focus

1. **Windows CRLF (`\r\n`) and extra whitespace in Serial Monitor commands:** Arduino Serial Monitor defaults to `\r\n`; RX frame extractor and command parser must accept `$<cmd>*<XX>\r\n` and tolerate leading/multiple spaces without returning `ERR CRC` or `ERR CMD` (pinned in Tasks 1, 2, and 5).
2. **ESP32 boot garbage or truncated frame immediately before an emergency `$stop*A5\n`:** A nested `$` mid-frame must discard the stale partial frame and resync cleanly so `$stop*A5\n` still executes (pinned in Task 1).
3. **Same-tick `start` + `stop` (or `SW2` press + remote `start`) conflict:** `stop` must always take precedence over `start` so the robot cannot lunge unexpectedly (pinned in Tasks 3 and 4).
4. **Fixed-point rounding carry / negative-zero formatting and trailing garbage in numbers:** Formatting `-0.004f` must emit `0.00` (not `-0.00`), `99.996f` must emit `100.00` (not `99.100`), and inputs like `kp 25abc` or `rate 25.5` must return `ERR RANGE` (pinned in Tasks 1 and 2).
5. **`LPUART2` RX overrun/framing error lockup and TX ring-buffer saturation:** Clearing `OR`/`FE`/`NF`/`PF` flags in ISR prevents permanent RX stall, and a saturated TX ring buffer must drop whole lines atomically while incrementing `tx_drops` with zero blocking (pinned in Task 3).

---

### Task 1: Protocol Core — Ring Buffer, CRC-8, RX Frame Extractor, and Fixed-Point Codec

**Files:**
- Create: [source/telemetry_proto.h](file:///home/robert/facultate/LineFollower2026/source/telemetry_proto.h)
- Create: [source/telemetry_proto.c](file:///home/robert/facultate/LineFollower2026/source/telemetry_proto.c)
- Test: [tests/test_telemetry_proto.c](file:///home/robert/facultate/LineFollower2026/tests/test_telemetry_proto.c)

**Interfaces:**
- Consumes: Standard C99 headers only (`<stdint.h>`, `<stdbool.h>`, `<stddef.h>`).
- Produces (declared in `source/telemetry_proto.h`):
  - `typedef struct { uint8_t *buf; uint16_t size; volatile uint16_t head; volatile uint16_t tail; } telem_ringbuf_t;` (usable capacity is `size - 1`)
  - `void telem_rb_init(telem_ringbuf_t *rb, uint8_t *storage, uint16_t size);`
  - `uint16_t telem_rb_free(const telem_ringbuf_t *rb);`
  - `bool telem_rb_push(telem_ringbuf_t *rb, uint8_t byte);`
  - `bool telem_rb_pop(telem_ringbuf_t *rb, uint8_t *out);`
  - `bool telem_rb_write_all(telem_ringbuf_t *rb, const uint8_t *data, size_t len);`
  - `uint8_t telem_crc8(const uint8_t *data, size_t len);` (poly `0x07`, init `0x00`, no reflect/xorout)
  - `typedef enum { TELEM_RX_NONE = 0, TELEM_RX_FRAME_OK, TELEM_RX_CRC_ERR } telem_rx_status_t;`
  - `#define TELEM_MAX_CMD_LEN 80U`
  - `typedef struct { char buf[TELEM_MAX_CMD_LEN + 1U]; uint8_t len; bool in_frame; bool overflow; } telem_rx_parser_t;`
  - `void telem_rx_parser_init(telem_rx_parser_t *p);`
  - `telem_rx_status_t telem_rx_parser_feed(telem_rx_parser_t *p, uint8_t byte, char *out_cmd, size_t out_cap);`
  - `bool telem_parse_float(const char *s, float *out);` (accepts `[+-]?[0-9]+(\.[0-9]{1,3})?` with no trailing junk)
  - `bool telem_parse_u32(const char *s, uint32_t *out);` (accepts `[0-9]+` with no trailing junk)
  - `size_t telem_format_status(char *out, size_t cap, uint32_t t_ms, bool running, uint8_t preset, uint8_t norm_mask, bool line_seen, float line_pos, float turn_cmd, float speed_left, float speed_right);`
  - `size_t telem_format_cfg(char *out, size_t cap, bool running, uint8_t preset, float base_speed, float kp, float kd, float d_alpha, float drive_scale, uint8_t rate_hz, uint32_t tx_drops);`

- [ ] **Step 1: Write failing host unit tests for ring buffer, CRC-8, RX parser, fixed-point parser, and formatters**

Create `tests/test_telemetry_proto.c` with `assert`-based tests covering:
```c
static void test_crc8_vectors(void) {
    assert(telem_crc8((const uint8_t *)"123456789", 9U) == 0xF4U);
    assert(telem_crc8((const uint8_t *)"ping", 4U)      == 0xDCU);
    assert(telem_crc8((const uint8_t *)"stop", 4U)      == 0xA5U);
    assert(telem_crc8((const uint8_t *)"start", 5U)     == 0x3FU);
    assert(telem_crc8((const uint8_t *)"kp 28.5", 7U)   == 0x19U);
}

static void test_rx_parser_valid_crlf_resync_and_crc_err(void) {
    /* 1. Pre-$ boot noise ignored silently; LF and CRLF both accepted */
    /* Feed "boot junk$stop*A5\r\n" -> TELEM_RX_FRAME_OK, out_cmd == "stop" */
    /* 2. Nested $ mid-frame resyncs so emergency stop executes:
     *    Feed "$corrupt$stop*A5\n" -> TELEM_RX_FRAME_OK, out_cmd == "stop" */
    /* 3. Bad CRC: Feed "$stop*00\n" -> TELEM_RX_CRC_ERR */
    /* 4. Missing *XX: Feed "$stop\n" -> TELEM_RX_CRC_ERR */
    /* 5. Overflow > TELEM_MAX_CMD_LEN: returns TELEM_RX_CRC_ERR on \n, then recovers on next "$ping*DC\n" */
}

static void test_ringbuf_wrap_and_atomic_write_all(void) {
    /* Capacity 16 (15 usable): fill 10 bytes, pop 6, write_all 10 (wraps around) -> true */
    /* Try write_all 6 when only 5 free -> returns false, zero bytes added */
}

static void test_fixed_point_parse_and_format(void) {
    /* Parse valid: "28.5"->28.5f, "0.01"->0.01f, "-3.5"->-3.5f, "100"->100.0f */
    /* Reject junk: "", "25abc", "1.2.3", "25.5" in telem_parse_u32, "-5" in telem_parse_u32 */
    /* Format status:
     *   t_ms=12450, running=true, preset=1, norm_mask=0x18 (bits 3,4 -> "00011000"),
     *   line_seen=true, pos=0.0f, cmd=0.0f, L=100.0f, R=100.0f
     *   -> "T,ms=12450,st=RUN,p=1,s=00011000,pos=0.00,cmd=0.00,L=100.0,R=100.0\n" */
    /* Bit-order check: norm_mask=0x01 (bit 0 = leftmost) -> "s=10000000" */
    /* Lost-line & rounding-carry & neg-zero check:
     *   line_seen=false, pos=-0.004f (ignored), cmd=-0.004f -> "cmd=0.00", L=99.996f -> "L=100.0" */
    /* Format cfg:
     *   "CFG st=IDLE p=1 spd=80.00 kp=28.50 kd=0.80 a=0.20 sc=1.00 rate=25 drop=3\n" */
}
```

- [ ] **Step 2: Run host test build to verify it fails**

Run: `gcc -std=gnu99 -Wall -Wextra -Werror -Isource tests/test_telemetry_proto.c source/telemetry_proto.c -o /tmp/test_telemetry_proto`
Expected: FAIL (`source/telemetry_proto.h`: No such file or directory).

- [ ] **Step 3: Implement `source/telemetry_proto.h` and `source/telemetry_proto.c`**

Implement all Task 1 functions declared in `Interfaces`:
- `telem_ringbuf_t`: store `head`/`tail` modulo `size` (1 slot sentinel so `free = (tail + size - head - 1) % size`), `telem_rb_write_all` checks `telem_rb_free(rb) < len` before copying any byte.
- `telem_crc8`: bitwise loop with polynomial `0x07`, init `0x00`.
- `telem_rx_parser_feed`: on `$` reset `len = 0, in_frame = true, overflow = false`; ignore `\r` inside frame; on `\n` when `in_frame` verify `!overflow`, locate last `*` with exactly 2 valid hex digits after it, compare `telem_crc8` over bytes before `*`, copy command string into `out_cmd`, reset `in_frame = false`.
- `telem_parse_float` / `telem_parse_u32`: pure integer accumulation (up to 3 fractional digits for float, reject empty string, lone `.`, multiple `.`, or any non-digit trailing byte).
- `telem_format_status` / `telem_format_cfg`: write directly into `out` with bounds checks using integer division (`scaled = (int32_t)(mag * scale + 0.5f)` so carry rounds `99.996f` to `100.00` and `-0.004f` suppresses `-` when `scaled == 0`), printing `norm_mask` bit 0 first through bit 7 (`(norm_mask & (1U << i)) ? '1' : '0'` for `i = 0..7`).

- [ ] **Step 4: Run host unit tests and verify all pass**

Run: `gcc -std=gnu99 -Wall -Wextra -Werror -Isource tests/test_telemetry_proto.c source/telemetry_proto.c -o /tmp/test_telemetry_proto && /tmp/test_telemetry_proto`
Expected: PASS (exit code 0, zero warnings).

- [ ] **Step 5: Commit Task 1**

```bash
git add -- source/telemetry_proto.h source/telemetry_proto.c tests/test_telemetry_proto.c
git commit -m "feat(telemetry): add pure C99 protocol codec, CRC-8, RX framer, and ring buffer" -- source/telemetry_proto.h source/telemetry_proto.c tests/test_telemetry_proto.c
```

---

### Task 2: Command Dispatcher & IDLE-Only Safety Interlocks

**Files:**
- Modify: [source/telemetry_proto.h](file:///home/robert/facultate/LineFollower2026/source/telemetry_proto.h)
- Modify: [source/telemetry_proto.c](file:///home/robert/facultate/LineFollower2026/source/telemetry_proto.c)
- Modify: [tests/test_telemetry_proto.c](file:///home/robert/facultate/LineFollower2026/tests/test_telemetry_proto.c)

**Interfaces:**
- Consumes: `telem_parse_float`, `telem_parse_u32`, `telem_format_cfg` from Task 1.
- Produces (added to `source/telemetry_proto.h`):
  - `typedef struct { float drive_scale; float base_speed; float kp; float kd; float d_alpha; uint8_t active_preset; bool running; uint8_t rate_hz; uint32_t tx_drops; } telem_state_t;`
  - `typedef struct { bool req_stop; bool req_start; uint8_t req_preset; /* 0=none, 1 or 2 */ bool params_changed; bool rate_changed; uint8_t new_rate_hz; } telem_actions_t;`
  - `size_t telem_handle_command(const char *cmd_line, telem_state_t *state, telem_actions_t *actions, char *reply, size_t reply_cap);`

- [ ] **Step 1: Add failing command-dispatcher tests to `tests/test_telemetry_proto.c`**

Add tests covering every command, state guard, case-insensitivity, whitespace tolerance, and boundary value from Spec Section 6.3:
```c
static void test_cmd_idle_mutations_and_bounds(void) {
    /* kp: 0.00 -> OK kp=0.00; 200.00 -> OK kp=200.00; -0.01 / 200.01 / "25abc" / missing -> ERR RANGE */
    /* kd: 0.00..50.00 accepted; -1 / 50.01 -> ERR RANGE */
    /* alpha: 0.01..1.00 accepted; 0.00 / 1.01 -> ERR RANGE */
    /* spd: 0.0..100.0 accepted; -0.1 / 100.1 -> ERR RANGE */
    /* scale: 0.10..1.00 accepted; 0.09 / 1.01 -> ERR RANGE */
    /* preset: "preset 1" -> actions.req_preset==1, "OK p=1\n"; "preset 2" -> req_preset==2; "preset 3" -> ERR RANGE */
    /* start in IDLE: actions.req_start==true, "OK st=RUN\n" */
    /* case-insensitive & extra spaces: "  Kp   28.5  " -> "OK kp=28.50\n", state.kp==28.5f */
    /* rate: "rate 0" -> new_rate_hz==0, "OK rate=0\n"; "rate 50" -> OK; "rate 51" / "rate 25.5" -> ERR RANGE */
    /* ping -> "PONG\n"; get -> "CFG st=IDLE ..."; unknown "foo" -> "ERR CMD\n" */
    /* extra unexpected arg on no-arg cmd ("stop 1" or "start now") -> ERR RANGE or handled cleanly (pin exact behavior: reject extra args on 1-arg cmds, accept exact token count) */
}

static void test_cmd_running_interlocks(void) {
    /* With state.running = true:
     *   start, kp 10, kd 1, alpha 0.2, spd 50, scale 0.8, preset 2 -> ALL return "ERR RUNNING\n"
     *     and leave state fields & actions.req_start/req_preset/params_changed untouched.
     *   stop -> actions.req_stop == true, "OK st=IDLE\n"
     *   STOP (uppercase) -> actions.req_stop == true, "OK st=IDLE\n"
     *   ping -> "PONG\n"
     *   rate 10 -> actions.rate_changed == true, actions.new_rate_hz == 10, "OK rate=10\n"
     *   get -> "CFG st=RUN ..." */
}
```

- [ ] **Step 2: Run host test build to verify it fails**

Run: `gcc -std=gnu99 -Wall -Wextra -Werror -Isource tests/test_telemetry_proto.c source/telemetry_proto.c -o /tmp/test_telemetry_proto`
Expected: FAIL (undeclared `telem_state_t` / `telem_handle_command`).

- [ ] **Step 3: Implement `telem_handle_command` in `source/telemetry_proto.c`**

- Tokenize `cmd_line` by ASCII spaces/tabs into at most 2 tokens (`verb`, optional `arg`), rejecting trailing extra tokens with `ERR RANGE`.
- Case-insensitive ASCII comparison for `verb`.
- Enforce exact bounds from Spec Section 6.3 (`kp` `0..200`, `kd` `0..50`, `alpha` `0.01..1.00`, `spd` `0..100`, `scale` `0.10..1.00`, `preset` `1|2`, `rate` `0..50`).
- Reject `start`, `kp`, `kd`, `alpha`, `spd`, `scale`, `preset` with `ERR RUNNING\n` when `state->running` is true (before checking args or mutating `state`).
- Format `OK ...`, `CFG ...`, `PONG\n`, `ERR ...\n` using the Task 1 integer formatter helpers (no `snprintf`).
- Note: do NOT clear prior fields of `actions` inside `telem_handle_command` (so multiple commands drained in one tick accumulate cleanly; caller initializes `actions` to zero before draining).

- [ ] **Step 4: Run host unit tests and verify all pass**

Run: `gcc -std=gnu99 -Wall -Wextra -Werror -Isource tests/test_telemetry_proto.c source/telemetry_proto.c -o /tmp/test_telemetry_proto && /tmp/test_telemetry_proto`
Expected: PASS (exit code 0, zero warnings).

- [ ] **Step 5: Commit Task 2**

```bash
git add -- source/telemetry_proto.h source/telemetry_proto.c tests/test_telemetry_proto.c
git commit -m "feat(telemetry): add command dispatcher with IDLE-only safety interlocks" -- source/telemetry_proto.h source/telemetry_proto.c tests/test_telemetry_proto.c
```

---

### Task 3: MCXN947 `LPUART2` Non-Blocking Driver & `Config.h` Parameter Extensions

**Files:**
- Modify: [include/Config.h](file:///home/robert/facultate/LineFollower2026/include/Config.h)
- Create: [source/telemetry.h](file:///home/robert/facultate/LineFollower2026/source/telemetry.h)
- Create: [source/telemetry.c](file:///home/robert/facultate/LineFollower2026/source/telemetry.c)
- Create: [tests/stubs/fsl_lpuart.h](file:///home/robert/facultate/LineFollower2026/tests/stubs/fsl_lpuart.h)
- Create: [tests/stubs/fsl_lpflexcomm.h](file:///home/robert/facultate/LineFollower2026/tests/stubs/fsl_lpflexcomm.h)
- Test: [tests/test_telemetry_driver.c](file:///home/robert/facultate/LineFollower2026/tests/test_telemetry_driver.c)

**Interfaces:**
- Consumes: `telemetry_proto.h` (Tasks 1–2), `Config.h` (`g_params`, `params_load_preset`), NXP SDK `fsl_lpuart.h` (`LPUART_Init`, `LPUART_GetDefaultConfig`, `LPUART_EnableInterrupts`, `LPUART_DisableInterrupts`, `LPUART_GetEnabledInterrupts`, `LPUART_GetStatusFlags`, `LPUART_ClearStatusFlags`, `LPUART_ReadByte`, `LPUART_WriteByte`) and `fsl_lpflexcomm.h` (`LP_FLEXCOMM_SetIRQHandler`).
- Produces:
  - In `include/Config.h`:
    - `PRESET1_KD` (`0.0f`), `PRESET2_KD` (`0.0f`), `PRESET1_D_ALPHA` (`LINE_PID_D_ALPHA`), `PRESET2_D_ALPHA` (`LINE_PID_D_ALPHA`)
    - `TELEM_LPUART_BASE` (`LPUART2`), `TELEM_LPUART_INSTANCE` (`2U`), `TELEM_LPUART_CLK_HZ` (`12000000U`), `TELEM_UART_BAUD` (`230400U`), `TELEM_DEFAULT_RATE_HZ` (`25U`), `TELEM_MAX_RATE_HZ` (`50U`)
    - Add `float kd;` and `float d_alpha;` to `robot_params_t`
  - In `source/telemetry.h`:
    - `void telemetry_init(void);`
    - `bool telemetry_send_line(const char *line, size_t len);`
    - `void telemetry_process_rx(telem_actions_t *actions);`
    - `void telemetry_emit_tick(uint32_t t_ms, uint8_t norm_mask, bool line_seen, float line_pos, float turn_cmd, float speed_left, float speed_right);`
    - `uint8_t telemetry_get_rate_hz(void);`
    - `uint32_t telemetry_get_tx_drops(void);`

- [ ] **Step 1: Write failing host driver test with minimal NXP SDK stubs**

Create `tests/stubs/fsl_lpuart.h`, `tests/stubs/fsl_lpflexcomm.h`, and `tests/test_telemetry_driver.c` that compile `source/telemetry.c` directly on host (`-Itests/stubs -Isource -Iinclude`) and verify:
```c
static void test_init_configures_lpuart2_230400_and_irq(void) {
    /* telemetry_init() calls LPUART_Init(LPUART2, 230400, 12000000, enableTx=true, enableRx=true),
     * registers LP_FLEXCOMM_SetIRQHandler(2U, ..., LP_FLEXCOMM_PERIPH_LPUART),
     * enables RX full + RX error interrupts (NOT TX empty until data is queued). */
}

static void test_tx_isr_drains_and_disables_tie_and_drops_atomically_when_full(void) {
    /* Enqueue a line via telemetry_send_line() -> TIE enabled; invoke ISR until TIE disabled -> exact bytes written.
     * Fill TX buffer without draining ISR until next telemetry_send_line() returns false:
     * verify telemetry_get_tx_drops() increments by 1 and draining ISR outputs only complete lines (zero truncation). */
}

static void test_rx_isr_clears_overrun_errors_and_processes_stop_over_start(void) {
    /* Inject OR|FE|NF flags in mock LPUART2 status + trigger ISR -> verify LPUART_ClearStatusFlags clears all error flags
     * and subsequent RX bytes "$start*3F\n$stop*A5\n" still arrive.
     * Call telemetry_process_rx(&actions) in STATE_IDLE -> verify actions.req_stop == true AND actions.req_start == false
     * (stop wins over start in the same tick!), and replies "OK st=RUN\n" / "OK st=IDLE\n" queued cleanly. */
}

static void test_bad_crc_emits_err_crc_and_emit_tick_respects_rate_divider(void) {
    /* Feed "$stop*00\n" -> TX output contains "ERR CRC\n".
     * At default 25 Hz (500 / 25 = 20 ticks), calling telemetry_emit_tick() 40 times emits exactly 2 "T,..." lines.
     * After "$rate 0*...\n", 50 calls to telemetry_emit_tick() emit 0 lines. */
}
```

- [ ] **Step 2: Run host driver test to verify it fails**

Run: `gcc -std=gnu99 -Wall -Wextra -Werror -Itests/stubs -Isource -Iinclude tests/test_telemetry_driver.c source/telemetry.c source/telemetry_proto.c -o /tmp/test_telemetry_driver`
Expected: FAIL (`source/telemetry.c`: No such file or directory).

- [ ] **Step 3: Update `include/Config.h` and implement `source/telemetry.h` & `source/telemetry.c`**

- In `include/Config.h`, add `PRESET1_KD`, `PRESET2_KD`, `PRESET1_D_ALPHA`, `PRESET2_D_ALPHA`, the `TELEM_*` constants, and `float kd; float d_alpha;` to `robot_params_t`.
- In `source/telemetry.c`:
  - Static buffers: `s_tx_storage[512]`, `s_rx_storage[128]`, `s_tx_rb`, `s_rx_rb`, `s_rx_parser`, `s_rate_hz = TELEM_DEFAULT_RATE_HZ`, `s_tick_div = 0U`, `s_tx_drops = 0U`.
  - ISR `telemetry_lpuart_isr(uint32_t instance, void *handle)`:
    - Drain all available RX bytes while `(LPUART_GetStatusFlags(TELEM_LPUART_BASE) & kLPUART_RxDataRegFullFlag)` is set via `LPUART_ReadByte()` into `s_rx_rb`.
    - Clear any active RX error flags (`kLPUART_RxOverrunFlag | kLPUART_FramingErrorFlag | kLPUART_NoiseErrorFlag | kLPUART_ParityErrorFlag`) via `LPUART_ClearStatusFlags()`.
    - If `kLPUART_TxDataRegEmptyInterruptEnable` is enabled and `kLPUART_TxDataRegEmptyFlag` is set: pop one byte from `s_tx_rb` and call `LPUART_WriteByte()`; if empty, disable `kLPUART_TxDataRegEmptyInterruptEnable`.
  - `telemetry_send_line`: briefly disable `kLPUART_TxDataRegEmptyInterruptEnable` around `telem_rb_write_all` (or rely on SPSC head/tail discipline), increment `s_tx_drops` on failure, enable `kLPUART_TxDataRegEmptyInterruptEnable` on success.
  - `telemetry_process_rx`: initialize `*actions = {0}`; pop bytes from `s_rx_rb`, feed `telem_rx_parser_feed`; on `TELEM_RX_CRC_ERR` send `"ERR CRC\n"`; on `TELEM_RX_FRAME_OK` build `telem_state_t` from `g_params`, call `telem_handle_command`, apply mutated `g_params` fields / `s_rate_hz` back, send reply; before returning, enforce `if (actions->req_stop) { actions->req_start = false; }` so `stop` always wins.
  - `telemetry_emit_tick`: if `s_rate_hz == 0U`, return; compute `period_ticks = CONTROL_LOOP_HZ / s_rate_hz`; when `++s_tick_div >= period_ticks`, reset `s_tick_div = 0U`, format via `telem_format_status()`, and call `telemetry_send_line()`.

- [ ] **Step 4: Run both host test suites and verify all pass**

Run:
```bash
gcc -std=gnu99 -Wall -Wextra -Werror -Isource tests/test_telemetry_proto.c source/telemetry_proto.c -o /tmp/test_telemetry_proto && /tmp/test_telemetry_proto
gcc -std=gnu99 -Wall -Wextra -Werror -Itests/stubs -Isource -Iinclude tests/test_telemetry_driver.c source/telemetry.c source/telemetry_proto.c -o /tmp/test_telemetry_driver && /tmp/test_telemetry_driver
```
Expected: Both PASS with exit code 0 and zero warnings.

- [ ] **Step 5: Commit Task 3**

```bash
git add -- include/Config.h source/telemetry.h source/telemetry.c tests/stubs/fsl_lpuart.h tests/stubs/fsl_lpflexcomm.h tests/test_telemetry_driver.c
git commit -m "feat(telemetry): implement non-blocking LPUART2 IRQ driver and Config.h PD fields" -- include/Config.h source/telemetry.h source/telemetry.c tests/stubs/fsl_lpuart.h tests/stubs/fsl_lpflexcomm.h tests/test_telemetry_driver.c
```

---

### Task 4: Control Loop Integration in `source/main.c`

**Files:**
- Modify: [source/main.c](file:///home/robert/facultate/LineFollower2026/source/main.c)

**Interfaces:**
- Consumes: `telemetry_init`, `telemetry_process_rx`, `telemetry_emit_tick`, `telem_actions_t` (Task 3); `g_params.kd`, `g_params.d_alpha`, `PRESET1_KD`, `PRESET2_KD`, `PRESET1_D_ALPHA`, `PRESET2_D_ALPHA` (Task 3).
- Produces: Integrated 500 Hz `main.c` control loop where `SW2` and remote commands share `robot_start()` / `robot_stop()`, `SW2` stop takes priority, and telemetry streams in both `STATE_IDLE` and `STATE_RUNNING`.

- [ ] **Step 1: Update `params_load_preset()` and factor `robot_start()` / `robot_stop()` in `source/main.c`**

- In `params_load_preset(uint8_t preset_id)`: also load `g_params.kd` (`PRESET1_KD`/`PRESET2_KD`) and `g_params.d_alpha` (`PRESET1_D_ALPHA`/`PRESET2_D_ALPHA`).
- Add static helpers:
  - `static void robot_start(pid_struct *line_pid, float *last_valid_pos, uint16_t *lost_line_ticks)` — calls `pid_init(line_pid, g_params.kp, 0.0f, g_params.kd, g_params.base_speed - LINE_MIN_INNER_SPEED, g_params.d_alpha)`, zeroes `*last_valid_pos` and `*lost_line_ticks`, sets `g_params.state = STATE_RUNNING`.
  - `static void robot_stop(pid_struct *line_pid, float *last_valid_pos, uint16_t *lost_line_ticks)` — sets `g_params.state = STATE_IDLE`, calls `HbridgeBrake(&g_hbridge)`, `reset_pid_state(line_pid)`, zeroes `*last_valid_pos` and `*lost_line_ticks`.

- [ ] **Step 2: Wire `telemetry_init()`, `telemetry_process_rx()`, and `telemetry_emit_tick()` into `main()`**

- Call `telemetry_init();` right after `buttons_init();` (after `HbridgeBrake()` and before `SysTick_Config`).
- Add `uint32_t uptime_ms = 0U;` incremented by `2U` (i.e., `1000U / CONTROL_LOOP_HZ`) on each `SysTick` tick.
- Each tick:
  1. Poll `SW2` at 50 Hz (`btn_div`), capturing `sw2_stop` / `sw2_start` / `sw2_hold`.
  2. Call `telemetry_process_rx(&telem_act);`.
  3. Apply state transitions with strict stop priority:
     - If `g_params.state == STATE_RUNNING`: if `sw2_stop || telem_act.req_stop`, call `robot_stop(...)` (and `button_consume_press()` if `sw2_stop`).
     - Else (`STATE_IDLE`):
       - Apply preset change first (`if (sw2_hold) params_switch_preset(); else if (telem_act.req_preset != 0U) params_load_preset(telem_act.req_preset);`).
       - If `!telem_act.req_stop && (sw2_start || telem_act.req_start)`, call `robot_start(...)`.
  4. In `STATE_IDLE`: keep `HbridgeBrake(&g_hbridge)` and sensor read (`norm_mask`, `line_seen`, `line_pos`), call `telemetry_emit_tick(uptime_ms, norm_mask, line_seen, line_pos, 0.0f, 0.0f, 0.0f);`, and keep existing `#if DEBUG_LF` block intact.
  5. In `STATE_RUNNING`: after computing `turn_cmd`, `speed_left`, `speed_right` and commanding `HbridgeSpeed`/`HbridgeBrake`, call `telemetry_emit_tick(uptime_ms, norm_mask, line_seen, line_pos, turn_cmd, speed_left, speed_right);` (if lost-line failsafe fires, call `robot_stop(...)` and emit the stopped tick).

- [ ] **Step 3: Verify `source/main.c` safety invariants and syntax check**

Run:
1. Verify zero edits to forbidden generated board files:
   `git diff --name-only board/ nxpcup-linefollower.mex`
   Expected: empty output.
2. Verify zero `PRINTF` / `malloc` / `LED_GREEN` / `LED_BLUE` added in `STATE_RUNNING` or `source/telemetry*`:
   `grep -n "PRINTF\|malloc\|free\|LED_GREEN\|LED_BLUE" source/telemetry.c source/telemetry_proto.c`
   Expected: no matches.
3. Re-run both host test binaries to ensure `Config.h` + `telemetry*.c` still compile cleanly with `-Wall -Wextra -Werror`.

- [ ] **Step 4: Commit Task 4**

```bash
git add -- source/main.c
git commit -m "feat(control): integrate LPUART2 telemetry and IDLE-gated remote commands in main loop" -- source/main.c
```

---

### Task 5: ESP32 DevKit Arduino Sketches & Wiring/Bring-Up Guide (`esp/`)

**Files:**
- Create: [esp/laptop_bridge/bridge_codec.h](file:///home/robert/facultate/LineFollower2026/esp/laptop_bridge/bridge_codec.h)
- Create: [esp/robot_bridge/bridge_codec.h](file:///home/robert/facultate/LineFollower2026/esp/robot_bridge/bridge_codec.h)
- Create: [esp/robot_bridge/robot_bridge.ino](file:///home/robert/facultate/LineFollower2026/esp/robot_bridge/robot_bridge.ino)
- Create: [esp/laptop_bridge/laptop_bridge.ino](file:///home/robert/facultate/LineFollower2026/esp/laptop_bridge/laptop_bridge.ino)
- Create: [esp/README.md](file:///home/robert/facultate/LineFollower2026/esp/README.md)
- Test: [tests/test_esp_bridge_logic.cpp](file:///home/robert/facultate/LineFollower2026/tests/test_esp_bridge_logic.cpp)

**Interfaces:**
- Consumes: Exact wire formats from Tasks 1–2 (`$<cmd>*<CRC8_HEX>\n`, CRC-8 poly `0x07` init `0x00`, `230400` 8N1 UART on `J9`, `115200` USB Serial).
- Produces:
  - Header-only pure C++ codec `bridge_codec.h` (identical copy in both sketch folders so Arduino IDE compiles with zero `../` path issues):
    - `static constexpr uint8_t BRIDGE_MAGIC = 0xA5U;`
    - `static constexpr uint8_t BRIDGE_TYPE_TELEM = 0x01U;`
    - `static constexpr uint8_t BRIDGE_TYPE_CMD = 0x02U;`
    - `static constexpr size_t BRIDGE_MAX_PAYLOAD = 246U;`
    - `static constexpr size_t BRIDGE_MAX_RAW_CMD = 64U;`
    - `struct BridgePacket { uint8_t type; uint8_t seq; uint8_t len; uint8_t payload[BRIDGE_MAX_PAYLOAD]; };`
    - `uint8_t bridge_crc8(const uint8_t *data, size_t len);`
    - `size_t bridge_frame_command(const char *raw_line, char *out, size_t out_cap);` (trims leading/trailing spaces & `\r`/`\n`, returns `0` if empty or `> 64` chars, else writes `$<trimmed>*<XX>\n`)
    - `size_t bridge_pack_envelope(uint8_t type, uint8_t seq, const uint8_t *payload, size_t len, uint8_t *out, size_t out_cap);`
    - `bool bridge_unpack_envelope(const uint8_t *raw, size_t raw_len, BridgePacket *pkt);`
  - Self-contained Arduino IDE sketches `esp/robot_bridge/robot_bridge.ino` and `esp/laptop_bridge/laptop_bridge.ino`.
  - Complete operator & hardware guide `esp/README.md`.

- [ ] **Step 1: Write failing host C++ test against `esp/laptop_bridge/bridge_codec.h`**

Create `tests/test_esp_bridge_logic.cpp` including `"bridge_codec.h"` and testing:
- `bridge_crc8` parity with Task 1 vectors (`"123456789"` -> `0xF4`, `"ping"` -> `0xDC`, `"stop"` -> `0xA5`, `"start"` -> `0x3F`, `"kp 28.5"` -> `0x19`).
- `bridge_frame_command`: `"  kp 28.5 \r\n"` -> `"$kp 28.5*19\n"`, `"stop\r\n"` -> `"$stop*A5\n"`, `"   \r\n"` -> `0`, 65-char string -> `0`.
- `bridge_pack_envelope` / `bridge_unpack_envelope`: valid round-trip (`magic=0xA5`, `type=0x02`, `seq=7`, payload `"$stop*A5\n"`), rejects bad magic, rejects `len == 0` or `len > 246`, rejects truncated `raw_len < 4 + len`.

- [ ] **Step 2: Run host C++ test to verify it fails**

Run: `g++ -std=c++17 -Wall -Wextra -Werror -Iesp/laptop_bridge tests/test_esp_bridge_logic.cpp -o /tmp/test_esp_bridge_logic`
Expected: FAIL (`bridge_codec.h`: No such file or directory).

- [ ] **Step 3: Implement `bridge_codec.h` (both sketch folders), `robot_bridge.ino`, `laptop_bridge.ino`, and `esp/README.md`**

- Implement `esp/laptop_bridge/bridge_codec.h` and copy identically to `esp/robot_bridge/bridge_codec.h`.
- **`esp/robot_bridge/robot_bridge.ino`** (`#include "bridge_codec.h"`):
  - Top config block: `LAPTOP_MAC[6]` placeholder (`{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}` with clear `// EDIT THIS` comment), `BRIDGE_WIFI_CHANNEL = 1`, `MCU_UART_BAUD = 230400`, `MCU_RX_PIN = 16`, `MCU_TX_PIN = 17`, `LED_PIN = 2`.
  - `WiFi.mode(WIFI_STA)`, `WiFi.setSleep(false)`, `esp_wifi_set_channel(BRIDGE_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE)`.
  - Prints own STA MAC on `Serial` (`115200`) at boot.
  - `Serial2.setRxBufferSize(1024); Serial2.begin(MCU_UART_BAUD, SERIAL_8N1, MCU_RX_PIN, MCU_TX_PIN);`.
  - FreeRTOS queue (`xQueueCreate(16, sizeof(BridgePacket))`) between `onEspNowRecv` and `loop()` — zero `Serial2.write()` inside Wi-Fi callback.
  - Arduino-ESP32 core guards: `#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3` for `esp_now_register_recv_cb`, and `#if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 3, 0)` for `esp_now_register_send_cb`.
  - Strict peer MAC verification inside `onEspNowRecv`; drops non-peer packets.
  - Buffers `Serial2` bytes and sends `BRIDGE_TYPE_TELEM` ESP-NOW packet via `bridge_pack_envelope` on `\n` (coalescing complete lines up to 240 bytes), buffer >= 200 bytes, or 10 ms flush timeout.
  - Forwards queued `BRIDGE_TYPE_CMD` packets directly to `Serial2.write(pkt.payload, pkt.len)` and blinks `LED_PIN`.

- **`esp/laptop_bridge/laptop_bridge.ino`** (`#include "bridge_codec.h"`):
  - Top config block: `ROBOT_MAC[6]`, `BRIDGE_WIFI_CHANNEL = 1`, `USB_SERIAL_BAUD = 115200`, `LED_PIN = 2`.
  - Same Wi-Fi/ESP-NOW setup, boot STA MAC printout, version guards, peer MAC filter, and FreeRTOS RX queue.
  - Drains RX queue in `loop()`: checks `seq` gaps (increments `g_seq_drops`), writes `BRIDGE_TYPE_TELEM` payload verbatim to `Serial`, blinks `LED_PIN`.
  - Reads USB `Serial` line-by-line (handles `\n` and `\r\n`, max 64 chars):
    - `?mac` -> prints own MAC and configured `ROBOT_MAC`.
    - `?stats` -> prints `rx_pkts`, `tx_cmds`, `tx_fails`, `seq_drops`.
    - Otherwise frames via `bridge_frame_command`, packs via `bridge_pack_envelope(BRIDGE_TYPE_CMD, ...)`, and sends with up to 3 attempts (15 ms timeout/spacing waiting on volatile send-done flag from `onEspNowSend`); prints `[BRIDGE] TX_FAIL: <cmd>\n` if all 3 attempts fail.

- **`esp/README.md`:**
  - Exact wiring table (`J9[5]` -> `GPIO16`, `J9[9]` -> `GPIO17`, `J9[6]`/`J9[8]` -> `GND`, `J13[2]` or `J17[2]` `+5V` -> `VIN`), explicit **WARNING** box (`J9[4]` NC, `J9[2]` requires jumper `J15`, **NEVER** connect ESP32 to `J9[10]` raw `+BATT`), and USB-only bench power note.
  - Step-by-step MAC pairing procedure + Arduino IDE board settings (`ESP32 Dev Module`, `115200` baud Serial Monitor).
  - Full Serial Monitor command cheatsheet (`start`, `stop`, `kp`, `kd`, `alpha`, `spd`, `scale`, `preset`, `rate`, `get`, `ping`, `?mac`, `?stats`) and bench loopback + MCXN947 bring-up checklist (including `I2C2` check on `J9` / fallback note to `115200` or `LPUART0`).

- [ ] **Step 4: Run host C++ test & verify identical `bridge_codec.h` copies**

Run:
```bash
diff -u esp/laptop_bridge/bridge_codec.h esp/robot_bridge/bridge_codec.h
g++ -std=c++17 -Wall -Wextra -Werror -Iesp/laptop_bridge tests/test_esp_bridge_logic.cpp -o /tmp/test_esp_bridge_logic && /tmp/test_esp_bridge_logic
```
Expected: `diff` produces no output and test binary exits 0 with zero warnings.

- [ ] **Step 5: Commit Task 5**

```bash
git add -- esp/laptop_bridge/bridge_codec.h esp/robot_bridge/bridge_codec.h esp/robot_bridge/robot_bridge.ino esp/laptop_bridge/laptop_bridge.ino esp/README.md tests/test_esp_bridge_logic.cpp
git commit -m "feat(esp): add MAC-paired ESP32 ESP-NOW bridge sketches and wiring guide" -- esp/laptop_bridge/bridge_codec.h esp/robot_bridge/bridge_codec.h esp/robot_bridge/robot_bridge.ino esp/laptop_bridge/laptop_bridge.ino esp/README.md tests/test_esp_bridge_logic.cpp
```
