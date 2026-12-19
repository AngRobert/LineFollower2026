#ifndef UTILS_H
#define UTILS_H

#include <stdint.h>

typedef enum {
    BUTTON_EVT_NONE = 0,
    BUTTON_EVT_PRESS,        /* Falling edge: button pressed down (emergency stop while running) */
    BUTTON_EVT_SHORT_CLICK,  /* Released before hold threshold (start Explore or Best-Path run) */
    BUTTON_EVT_HOLD          /* Held continuously >= BUTTON_CLEAR_HOLD_TICKS (erase Flash & reset to Explore) */
} button_event_t;

void buttons_init(void);
button_event_t button_update(void);
void button_consume_press(void);
int button_pressed_edge(void);
int button_is_pressed(void);
void print_double(const char *label, float val);
void TestHbridge(void);

#endif /* UTILS_H */
