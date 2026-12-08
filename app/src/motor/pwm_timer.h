/**
 * @file pwm_timer.h
 * @brief High Speed Center Aligned PWM Generation Interface for 3 Phase Inverters
 *
 * Configures STM32 TIM1 peripheral for center aligned complementary PWM drive 
 * with dead time insertion, output enable management, and TRGO generation for ADC trigger.
 */

#ifndef PWM_TIMER_H_
#define PWM_TIMER_H_

#include <zephyr/kernel.h>
#include <stdbool.h>
#include <stm32_ll_tim.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Configuration Constants */
/* TIM1 clock: APB2 120 MHz x2 = 240 MHz. Center aligned: f = 240 MHz / (2 * ARR) */
#define PWM_TIMER_ARR_20KHZ_120MHZ   6000U  /**< ARR for 20 kHz center-aligned PWM (240 MHz timer clock) */
#define PWM_TIMER_CLK_HZ             240000000U /**< TIM1 kernel clock (CKD = 1, tDTS = 4.17 ns) */
#define PWM_TIMER_DEAD_TIME_NS       800U       /**< MCU dead time; DRV8334 DEADT must be shorter */
#define PWM_TIMER_DEAD_TIME_TICKS \
    ((uint32_t)(((uint64_t)PWM_TIMER_DEAD_TIME_NS * PWM_TIMER_CLK_HZ + 999999999U) / 1000000000U))
#define PWM_TIMER_MAX_DUTY_PCT       90U    /**< Maximum allowable duty cycle limit (%) */

/**
 * @brief Get pointer to the active TIM1 peripheral instance.
 *
 * Used by control modules (e.g., FOC controller) to set compare registers or 
 * read timer status registers without managing global state variables.
 *
 * @return TIM_TypeDef* Pointer to TIM1 register memory map
 */
TIM_TypeDef *pwm_timer_get_instance(void);

/**
 * @brief Initialize and start center-aligned 3-phase PWM generation on TIM1.
 *
 * Configures TIM1 CH1/CH1N, CH2/CH2N, CH3/CH3N for PWM Mode 1 with dead time,
 * the nFAULT break input, preloads enabled, and TRGO on every update event
 * (peak and valley: two ADC samples per period). The outputs stay off
 * (MOE = 0) until pwm_timer_enable_outputs().
 *
 * @return 0 on success, negative error code on failure.
 */
int pwm_timer_start_3phase_center_aligned(void);

/**
 * @brief Set compare raw ticks directly on all 3 PWM channels.
 *
 * @param ccr1 Ticks for Channel 1
 * @param ccr2 Ticks for Channel 2
 * @param ccr3 Ticks for Channel 3
 */
void pwm_timer_set_duty_ticks(uint32_t ccr1, uint32_t ccr2, uint32_t ccr3);

/**
 * @brief Set duty cycle in percent (0..100) of the current period on all
 *        3 channels. No clamping, callers apply their own limits.
 */
void pwm_timer_set_duty_pct(float duty_a, float duty_b, float duty_c);

/**
 * @brief Set the Main Output Enable (MOE) bit if it is not already set.
 */
void pwm_timer_enable_outputs(void);

/**
 * @brief Safely disable all PWM outputs by clearing the Main Output Enable (MOE) bit.
 */
void pwm_timer_stop_outputs(void);

/**
 * @brief Clear MOE from any context, also a zero-latency ISR: one register
 *        write, all gate inputs go to their idle level (low, FETs off).
 */
static inline void pwm_timer_kill_outputs(void)
{
    TIM1->BDTR &= ~TIM_BDTR_MOE;
}

/** @brief Read the three compare values (ISR safe). */
static inline void pwm_timer_get_duty_ticks(uint32_t ccr[3])
{
    ccr[0] = TIM1->CCR1;
    ccr[1] = TIM1->CCR2;
    ccr[2] = TIM1->CCR3;
}

/** @brief Write the three compare values (ISR safe, preloaded). */
static inline void pwm_timer_write_duty_ticks(uint32_t a, uint32_t b, uint32_t c)
{
    TIM1->CCR1 = a;
    TIM1->CCR2 = b;
    TIM1->CCR3 = c;
}

/** @brief True if MOE is set (bridge switching), ISR safe. */
static inline bool pwm_timer_outputs_enabled_fast(void)
{
    return (TIM1->BDTR & TIM_BDTR_MOE) != 0U;
}

/** @brief True while the counter counts down (just after the peak). */
static inline bool pwm_timer_counting_down(void)
{
    return (TIM1->CR1 & TIM_CR1_DIR) != 0U;
}

/** @brief True if MOE is set (bridge switching). */
bool pwm_timer_outputs_enabled(void);

/** @brief True if the break flag (nFAULT seen on BKIN) is set. */
bool pwm_timer_break_active(void);

/** @brief Clear the break flag (needed before MOE can be set again). */
void pwm_timer_break_clear(void);

#ifdef __cplusplus
}
#endif

#endif /* PWM_TIMER_H_ */