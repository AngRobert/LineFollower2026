#include "utils.h"
#include "fsl_clock.h"
#include "fsl_gpio.h"
#include "fsl_port.h"
#include "fsl_debug_console.h"
#include "hbridge.h"
#include "Config.h"

static int button_prev_state = 1;
static int button_debounce_cnt = 0;
static uint32_t button_hold_cnt = 0;
static uint8_t button_hold_fired = 0;
static uint8_t button_long_hold_fired = 0;
static uint8_t button_press_consumed = 0;

void buttons_init(void)
{
    /* PIO0_23 (SW2, active-low) is not configured in pin_mux.c; configure explicitly.
     * On MCXN947, kPORT_PullUp (3U) sets both PE=1 (pull enable) and PS=1 (pull-up). */
    CLOCK_EnableClock(kCLOCK_Port0);
    CLOCK_EnableClock(kCLOCK_Gpio0);

    const port_pin_config_t sw2_port_cfg = {
        .pullSelect          = kPORT_PullUp,
        .pullValueSelect     = kPORT_LowPullResistor,
        .slewRate            = kPORT_FastSlewRate,
        .passiveFilterEnable = kPORT_PassiveFilterDisable,
        .openDrainEnable     = kPORT_OpenDrainDisable,
        .driveStrength       = kPORT_LowDriveStrength,
        .mux                 = kPORT_MuxAlt0,
        .inputBuffer         = kPORT_InputBufferEnable,
        .invertInput         = kPORT_InputNormal,
        .lockRegister        = kPORT_UnlockRegister
    };
    PORT_SetPinConfig(PORT0, 23U, &sw2_port_cfg);

    gpio_pin_config_t in_cfg = {
        .pinDirection = kGPIO_DigitalInput,
        .outputLogic  = 0U
    };
    GPIO_PinInit(GPIO0, 23U, &in_cfg);

    button_prev_state      = 1; /* idles HIGH due to pull-up */
    button_debounce_cnt    = 0;
    button_hold_cnt        = 0;
    button_hold_fired      = 0;
    button_long_hold_fired = 0;
    button_press_consumed  = 0;
}

button_event_t button_update(void)
{
    button_event_t event = BUTTON_EVT_NONE;
    int button_raw = (int)GPIO_PinRead(GPIO0, 23U);

    if (button_raw != button_prev_state) {
        button_debounce_cnt++;
        if (button_debounce_cnt >= 3) {
            int was_released = (button_prev_state == 1);
            button_prev_state = button_raw;
            button_debounce_cnt = 0;

            if (was_released && button_raw == 0) {
                /* Falling edge: Button just pressed down */
                button_hold_cnt = 0;
                button_hold_fired = 0;
                button_long_hold_fired = 0;
                button_press_consumed = 0;
                event = BUTTON_EVT_PRESS;
            } else if (!was_released && button_raw == 1) {
                /* Rising edge: Button just released */
                if (!button_hold_fired && !button_press_consumed) {
                    event = BUTTON_EVT_SHORT_CLICK;
                }
                button_hold_cnt = 0;
                button_hold_fired = 0;
                button_long_hold_fired = 0;
                button_press_consumed = 0;
            }
        }
    } else {
        button_debounce_cnt = 0;

        /* While stably held in pressed state (0) */
        if (button_prev_state == 0) {
            button_hold_cnt++;
            if (!button_hold_fired && !button_press_consumed && (button_hold_cnt >= BUTTON_HOLD_TICKS)) {
                button_hold_fired = 1;
                event = BUTTON_EVT_HOLD;
            } else if (!button_long_hold_fired && !button_press_consumed && (button_hold_cnt >= BUTTON_LONG_HOLD_TICKS)) {
                button_long_hold_fired = 1;
                event = BUTTON_EVT_LONG_HOLD;
            }
        }
    }

    return event;
}

void button_consume_press(void)
{
    button_press_consumed = 1;
}

int button_pressed_edge(void)
{
    button_event_t evt = button_update();
    return (evt == BUTTON_EVT_PRESS) ? 1 : 0;
}

int button_is_pressed(void)
{
    return (button_prev_state == 0);
}

void print_double(const char *label, float val)
{
    const char *sign = (val < 0.0f) ? "-" : "";
    float mag = (val < 0.0f) ? -val : val;
    int whole = (int)mag;
    int frac = (int)((mag - (float)whole) * 100.0f + 0.5f);
    if (frac >= 100) {
        whole++;
        frac -= 100;
    }
    PRINTF("%s%s%d.%02d\r\n", label, sign, whole, frac);
}

void TestHbridge(void)
{
    PRINTF("=== H-Bridge Test ===\r\n");

    /* Phase 1: Both motors forward */
    PRINTF("Both motors forward...\r\n");
    HbridgeSpeed(&g_hbridge, 50.0f, 50.0f);
    for (int i = 0; i < 20; i++) {
        volatile int delay = 1000000;
        while (delay) { delay--; }
        if (button_pressed_edge()) {
            HbridgeBrake(&g_hbridge);
            return;
        }
    }
    HbridgeBrake(&g_hbridge);

    /* Brief pause between phases */
    PRINTF("Pause...\r\n");
    for (int i = 0; i < 10; i++) {
        volatile int delay = 1000000;
        while (delay) { delay--; }
    }

    /* Phase 2: Left motor only */
    PRINTF("Left motor only...\r\n");
    HbridgeSpeed(&g_hbridge, 50.0f, 0.0f);
    for (int i = 0; i < 20; i++) {
        volatile int delay = 1000000;
        while (delay) { delay--; }
        if (button_pressed_edge()) {
            HbridgeBrake(&g_hbridge);
            return;
        }
    }
    HbridgeBrake(&g_hbridge);

    /* Brief pause */
    PRINTF("Pause...\r\n");
    for (int i = 0; i < 10; i++) {
        volatile int delay = 1000000;
        while (delay) { delay--; }
    }

    /* Phase 3: Right motor only */
    PRINTF("Right motor only...\r\n");
    HbridgeSpeed(&g_hbridge, 0.0f, 50.0f);
    for (int i = 0; i < 20; i++) {
        volatile int delay = 1000000;
        while (delay) { delay--; }
        if (button_pressed_edge()) {
            HbridgeBrake(&g_hbridge);
            return;
        }
    }
    HbridgeBrake(&g_hbridge);

    PRINTF("=== H-Bridge Test Done ===\r\n");
}
