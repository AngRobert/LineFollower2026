#ifndef UTILS_H
#define UTILS_H

#include <stdint.h>

typedef enum {
    BUTTON_EVT_NONE = 0,
    BUTTON_EVT_PRESS,        /* Falling edge: button pressed down */
    BUTTON_EVT_SHORT_CLICK,  /* Button released after short press without hold trigger */
    BUTTON_EVT_HOLD,         /* Button held continuously for >= BUTTON_HOLD_TICKS (1 s) */
    BUTTON_EVT_LONG_HOLD     /* Button held continuously for >= BUTTON_LONG_HOLD_TICKS (3 s) */
} button_event_t;

void buttons_init(void);
button_event_t button_update(void);
void button_consume_press(void);
int button_pressed_edge(void);
int button_is_pressed(void);
void print_double(const char *label, float val);
void TestHbridge(void);

#endif /* UTILS_H */
