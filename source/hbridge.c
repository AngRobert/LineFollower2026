#include "hbridge.h"
#include "fsl_ctimer.h"
#include "fsl_gpio.h"
#include "Config.h"

Hbridge g_hbridge;

void HbridgeInit(Hbridge *h,
                 CTIMER_Type *pwmPeriph,
                 ctimer_match_t periodCh,
                 ctimer_match_t pwm1Ch,
                 ctimer_match_t pwm2Ch,
                 GPIO_Type *m1DirPort, uint32_t m1DirPin,
                 GPIO_Type *m2DirPort, uint32_t m2DirPin)
{
    h->periodChannel    = periodCh;
    h->pwm1Channel      = pwm1Ch;
    h->pwm2Channel      = pwm2Ch;
    h->motor1DirPort    = m1DirPort;
    h->motor1DirPin     = m1DirPin;
    h->motor2DirPort    = m2DirPort;
    h->motor2DirPin     = m2DirPin;
    h->pwmPeripheral    = pwmPeriph;
    if (h != &g_hbridge) {
        g_hbridge = *h;
    }
}

static inline void set_pwm_duty_float(CTIMER_Type *base, ctimer_match_t periodCh, ctimer_match_t matchCh, float duty_percent)
{
    if (duty_percent <= 0.0f) {
        base->MR[matchCh] = base->MR[periodCh] + 1U;
    } else if (duty_percent >= 100.0f) {
        base->MR[matchCh] = 0U;
    } else {
        uint32_t period = base->MR[periodCh];
        base->MR[matchCh] = (uint32_t)((float)period * (100.0f - duty_percent) / 100.0f + 0.5f);
    }
}

void HbridgeSpeed(Hbridge *h, float speed_left, float speed_right)
{
    /* Optional wiring normalization configured in Config.h.
     * Invert logical Left/Right FIRST, then swap channels if needed. */
#if MOTOR_LEFT_INVERT
    speed_left = -speed_left;
#endif
#if MOTOR_RIGHT_INVERT
    speed_right = -speed_right;
#endif
#if MOTOR_SWAP_LR
    float tmp = speed_left;
    speed_left = speed_right;
    speed_right = tmp;
#endif

    /* Clamp to -100.0f..+100.0f */
    if (speed_left >  100.0f) speed_left =  100.0f;
    if (speed_left < -100.0f) speed_left = -100.0f;
    if (speed_right >  100.0f) speed_right =  100.0f;
    if (speed_right < -100.0f) speed_right = -100.0f;

    /* Plant gain scaling */
    float scaled_left  = speed_left  * g_params.drive_scale;
    float scaled_right = speed_right * g_params.drive_scale;

    float duty_left, duty_right;

    /* Left Motor (Motor 2: IN3 on pwm2Channel/P0_26, IN4 on motor2DirPin/P0_27)
     * 0.0f commands Active Short Brake (IN3=1, IN4=1) for smooth Slow-Decay transitions.
     * Negative direction (Dir=0) runs in DRV8833 Fast Decay (Coast), which loses low-end
     * torque to gearbox stiction; lift duty linearly (18%..100%) to match Slow Decay. */
    if (scaled_left > 0.0f) {
        GPIO_PinWrite(h->motor2DirPort, h->motor2DirPin, 1U);
        duty_left = 100.0f - scaled_left;
    } else if (scaled_left < 0.0f) {
        GPIO_PinWrite(h->motor2DirPort, h->motor2DirPin, 0U);
        duty_left = 18.0f + (0.82f * (-scaled_left));
    } else {
        GPIO_PinWrite(h->motor2DirPort, h->motor2DirPin, 1U);
        duty_left = 100.0f;
    }

    /* Right Motor (Motor 1: IN1 on pwm1Channel/P0_25, IN2 on motor1DirPin/P0_24) */
    if (scaled_right > 0.0f) {
        GPIO_PinWrite(h->motor1DirPort, h->motor1DirPin, 1U);
        duty_right = 100.0f - scaled_right;
    } else if (scaled_right < 0.0f) {
        GPIO_PinWrite(h->motor1DirPort, h->motor1DirPin, 0U);
        duty_right = 18.0f + (0.82f * (-scaled_right));
    } else {
        GPIO_PinWrite(h->motor1DirPort, h->motor1DirPin, 1U);
        duty_right = 100.0f;
    }

    /* Update PWM duty cycles independently to eliminate cross-motor coupling (float tick resolution) */
    set_pwm_duty_float(h->pwmPeripheral, h->periodChannel, h->pwm2Channel, duty_left);
    set_pwm_duty_float(h->pwmPeripheral, h->periodChannel, h->pwm1Channel, duty_right);
}

void HbridgeBrake(Hbridge *h)
{
    /* Active Short Brake (Slow Decay): IN1=1, IN2=1 */
    GPIO_PinWrite(h->motor1DirPort, h->motor1DirPin, 1U);
    GPIO_PinWrite(h->motor2DirPort, h->motor2DirPin, 1U);

    set_pwm_duty_float(h->pwmPeripheral, h->periodChannel, h->pwm1Channel, 100.0f);
    set_pwm_duty_float(h->pwmPeripheral, h->periodChannel, h->pwm2Channel, 100.0f);
}
