# Project Brief: 24-Hour Hackathon Line-Follower Maze Solver (FRDM-MCXN947)

You are the sole bare-metal embedded systems engineer on this project. Read and internalize the full scope, hardware constraints, and phased roadmap below before touching any code. Do NOT write or modify any files yet—wait for my explicit milestone task.

## 1. Mission & Competition Scope
- **Event:** 24-hour robotics hackathon. Reliability beats cleverness; we must always keep a working, flashable build at every milestone.
- **Hardware Parity:** Every competing team runs identical stock hardware. Winning comes strictly from control quality, reliable junction classification, active braking, and Run 2 speed optimization.
- **Maze Rules:**
  - The maze has **NO loops** (tree topology). Do NOT implement Dijkstra, A*, or flood-fill.
  - **2-Run Format:**
    - **Run 1 (Explore & Map):** Solve using Left-Hand Rule (`LSRB`) or Right-Hand Rule (`RSLB`), recording every node and simplifying dead ends online (`LBL->S`, `LBS->R`, `RBL->B`, `SBS->B`, `SBL->R`, `LBR->B`) so the stored stack is the unique shortest path.
    - **Run 2 (Speed Replay):** Replay the simplified turn list with zero junction-classification pauses and maximum safe speed.
  - Scoring may be Run 2 only or combined Run 1 + Run 2, so Run 1 speed must remain independently tunable via presets.

## 2. Exact Hardware Reality (Do Not Hallucinate Missing Parts)
- **MCU:** NXP FRDM-MCXN947 (Cortex-M33 @ 150 MHz, 512 KB SRAM, MCUXpresso SDK, single-core `cm33_core0`).
- **Chassis:** Differential-drive 2WD (2 DC motors + 1 ball caster). **NO steering servo, NO encoders, NO IMU/gyro, NO EDF/impeller fan, NO battery voltage ADC circuit.**
- **Motor Drivers:** Two paralleled **DRV8833** H-bridges on the NXP Cup RevA Shield (`U2` -> Motor 1, `U3` -> Motor 2).
  - Motor 1: `PIO0_25` (`CTIMER0` `MATCH 1`, 1 kHz PWM) + `PIO0_24` (`GPIO0` pin 24 Dir).
  - Motor 2: `PIO0_26` (`CTIMER0` `MATCH 2`, 1 kHz PWM) + `PIO0_27` (`GPIO0` pin 27 Dir).
  - Truth table: `IN1=1, IN2=1` = Active Short Brake (Slow Decay); `IN1=0, IN2=0` = Coast (Fast Decay).
- **Line Sensor Array:** 8 IR sensors plugged into shield connector `J8` (`S10`..`S17`), routed through **LM339 hardware comparators** with a single physical reference pot (`RV1`).
  - **100% digital GPIO inputs** (`raw_S10()`..`raw_S17()`). Never write ADC sensor code.
  - Note: Left-to-right bit order and black/white logic polarity will be verified on physical hardware during bring-up; keep polarity/bit-order easy to flip in one place.
- **UI & Switches:**
  - `SW2` (`GPIO0_23`, active-low): Start / Emergency Stop button. Free pin, NOT configured in `pin_mux.c` (must configure `PORT0_23` mux, pull-up, and `IBE=1` in C).
  - `LED_RED` (`GPIO0_10`, active-low): ONLY safe status LED. Free pin, NOT configured in `pin_mux.c` (must mux `PORT0_10` to `Alt0` in C).
  - `SW1` (4-way DIP switch on shield, active-HIGH with 10k pull-downs): Planned for Preset/Mode and LHR/RHR selection once its 4 exact FRDM pins are confirmed from the schematic. Do NOT guess its pins.

## 3. Non-Negotiable Hardware Safety Invariants
1. **NEVER touch `pin_mux.c/h`, `peripherals.c/h`, `board.h`, or the `.mex` file** unless explicitly instructed.
2. **NEVER call `LED_GREEN_*`:** `PIO0_27` is Motor 2's direction pin.
3. **NEVER call `LED_BLUE_*`:** `PIO1_2` is comparator sensor `S01` (output contention).
4. **NEVER copy camera/servo/ESP drivers blindly:** `CTIMER2`, `LP_FLEXCOMM2`, and `LP_FLEXCOMM9` are not initialized in this project, and `FC9_P5` (`PIO2_7`) collides with sensor `S02`.
5. **Kill Boot Lunge:** `CTIMER0` initializes at 50% duty while Dir pins default to `0`. Always call `HbridgeInit()` and `HbridgeBrake()` immediately after `BOARD_InitBootPeripherals()` before any delay.
6. **No Blocking I/O in Control Loop:** Never call `PRINTF` or blocking UART writes inside the running tick loop (breaks timing and triggers semihosting HardFaults when unplugged from USB). Keep any debug dumps strictly in `IDLE`.

## 4. Target Software Architecture & Winning Concepts
We are reusing proven patterns from our prior NXP Cup FRDM-MCXN947 codebase (deterministic `SysTick`, float-resolution Slow-Decay PWM, debounced `SW2` state machine, filtered derivative) while discarding Ackermann camera logic.
- **Control Loop:** Deterministic `SysTick` tick (starting at 50 Hz in the base port, moving to 500 Hz for line following).
- **Motor Control:** Float-tick Slow-Decay PWM with `0.0f` commanding active brake (not coast) so 1-wheel pivots lock the inside wheel cleanly. Short active-brake / reverse-torque pulses before turns to stop ball-caster slide.
- **Line Following:** Weighted-average position from the 8 digital bits feeding a fixed-tick **filtered PD controller** (`Ki = 0`; low-pass filter on `D` is mandatory to smooth discrete 8-bit sensor steps). Always reset PD state after turns.
- **Node Consistency (Zero Desync):** Record **forced 90-degree bends** as nodes (`L`/`R`) alongside real intersections in both Run 1 and Run 2 so path indices never drift (`LBR->B` still simplifies dead ends around bends).
- **Dead-End vs. Lost-Line Separation:** All-white (`0x00`) after center-sensor tracking = true dead end (`B`); all-white after outer-sensor tracking = line overshoot recovery (spin back toward last error, do NOT log `B`).
- **Finish Pad Detection:** All-black (`0xFF`) followed by advancing ~1 tape width; still all-black = `FINISH`, center line = Cross (`+`), all-white = T-junction (`T`).
- **Run 2 Speedups:**
  - No classification creep at known turns; use closed-loop 1-wheel / tight-differential pivots (exploiting half wheel-track `W/2` ~ sensor-bar offset `L_bar`) with active brake on line capture.
  - **Outer-sensor masking on `S` junctions:** Blast straight through known `S` nodes at full speed while briefly masking outer sensors so perpendicular tape doesn't pull PD off-line.
  - **Coarse straight-length bursts only:** Bucket Run 1 segment durations into Short/Medium/Long; only boost on genuinely Long straights for ~50-60% of projected time, then settle to repeatable junction-entry speed. Never rely on fragile `PWM * dt` integration to brake right at a junction.
- **Diagnostics:** Lightweight SRAM Junction Event Ring Buffer (`t_ms`, `raw_mask`, `node_type`, `decision`, `path_len`) dumpable in `IDLE`.

## Working Rules
- Write clean bare-metal C99 with zero dynamic allocation (`malloc`/`free`).
- Only implement the specific milestone I ask for—do not sneak in future milestones or unrequested refactors.
- If a requested change conflicts with any hardware invariant above, stop and flag it immediately.

Confirm you have understood the scope and constraints in 3 short bullet points, and wait for Milestone 0 instructions.