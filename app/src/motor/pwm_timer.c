/**
 * @file pwm_timer.c
 * @brief STM32 TIM1 LL Peripheral Driver Implementation
 */

#include <zephyr/devicetree.h>

#include "pwm_timer.h"

/* Devicetree Node Definitions */
#define TIM1_NODE DT_NODELABEL(timers1)

#if !DT_NODE_HAS_STATUS_OKAY(TIM1_NODE)
#error "Devicetree node 'timers1' is disabled or missing."
#endif

/* Encapsulated static reference to hardware peripheral */
static TIM_TypeDef *const tim1_instance = (TIM_TypeDef *)DT_REG_ADDR(TIM1_NODE);

TIM_TypeDef *pwm_timer_get_instance(void)
{
    return tim1_instance;
}

/*
 * Dead-time ticks (tDTS = 1 / 240 MHz, CKD = 1) -> BDTR.DTG (RM0433):
 *   0xxxxxxx  DT = DTG[6:0]            ticks    0 ..  127
 *   10xxxxxx  DT = (64 + DTG[5:0]) * 2  ticks  128 ..  254
 *   110xxxxx  DT = (32 + DTG[4:0]) * 8  ticks  256 ..  504
 *   111xxxxx  DT = (32 + DTG[4:0]) * 16 ticks  512 .. 1008
 * Rounds up: the inserted dead time is never shorter than requested.
 */
static uint32_t dead_time_dtg(uint32_t ticks)
{
    if (ticks <= 127U) {
        return ticks;
    }
    if (ticks <= 254U) {
        return 0x80U | ((ticks + 1U) / 2U - 64U);
    }
    if (ticks <= 504U) {
        return 0xC0U | ((ticks + 7U) / 8U - 32U);
    }
    if (ticks > 1008U) {
        ticks = 1008U;
    }
    return 0xE0U | ((ticks + 15U) / 16U - 32U);
}

int pwm_timer_start_3phase_center_aligned(void)
{
    /* 1. Disable counter and clear main outputs during setup */
    LL_TIM_DisableCounter(tim1_instance);
    LL_TIM_DisableAllOutputs(tim1_instance);

    /* 2. Configure timebase: Center-aligned mode at 20 kHz */
    LL_TIM_SetPrescaler(tim1_instance, 0);
    LL_TIM_SetAutoReload(tim1_instance, PWM_TIMER_ARR_20KHZ_120MHZ);
    LL_TIM_SetCounterMode(tim1_instance, LL_TIM_COUNTERMODE_CENTER_UP_DOWN);

    /* 3. Initialize startup 50% duty cycle across all phases */
    const uint32_t mid_compare = PWM_TIMER_ARR_20KHZ_120MHZ / 2U;
    LL_TIM_OC_SetCompareCH1(tim1_instance, mid_compare);
    LL_TIM_OC_SetCompareCH2(tim1_instance, mid_compare);
    LL_TIM_OC_SetCompareCH3(tim1_instance, mid_compare);

    /* 4. Configure channels in PWM Mode 1 with shadow preloads enabled */
    LL_TIM_OC_SetMode(tim1_instance, LL_TIM_CHANNEL_CH1, LL_TIM_OCMODE_PWM1);
    LL_TIM_OC_SetMode(tim1_instance, LL_TIM_CHANNEL_CH2, LL_TIM_OCMODE_PWM1);
    LL_TIM_OC_SetMode(tim1_instance, LL_TIM_CHANNEL_CH3, LL_TIM_OCMODE_PWM1);

    LL_TIM_OC_EnablePreload(tim1_instance, LL_TIM_CHANNEL_CH1);
    LL_TIM_OC_EnablePreload(tim1_instance, LL_TIM_CHANNEL_CH2);
    LL_TIM_OC_EnablePreload(tim1_instance, LL_TIM_CHANNEL_CH3);

    /* 5. Set active-high polarity for main and complementary channels */
    LL_TIM_OC_SetPolarity(tim1_instance, LL_TIM_CHANNEL_CH1, LL_TIM_OCPOLARITY_HIGH);
    LL_TIM_OC_SetPolarity(tim1_instance, LL_TIM_CHANNEL_CH1N, LL_TIM_OCPOLARITY_HIGH);
    LL_TIM_OC_SetPolarity(tim1_instance, LL_TIM_CHANNEL_CH2, LL_TIM_OCPOLARITY_HIGH);
    LL_TIM_OC_SetPolarity(tim1_instance, LL_TIM_CHANNEL_CH2N, LL_TIM_OCPOLARITY_HIGH);
    LL_TIM_OC_SetPolarity(tim1_instance, LL_TIM_CHANNEL_CH3, LL_TIM_OCPOLARITY_HIGH);
    LL_TIM_OC_SetPolarity(tim1_instance, LL_TIM_CHANNEL_CH3N, LL_TIM_OCPOLARITY_HIGH);

    /* 6. Enable output channels */
    LL_TIM_CC_EnableChannel(tim1_instance, LL_TIM_CHANNEL_CH1);
    LL_TIM_CC_EnableChannel(tim1_instance, LL_TIM_CHANNEL_CH1N);
    LL_TIM_CC_EnableChannel(tim1_instance, LL_TIM_CHANNEL_CH2);
    LL_TIM_CC_EnableChannel(tim1_instance, LL_TIM_CHANNEL_CH2N);
    LL_TIM_CC_EnableChannel(tim1_instance, LL_TIM_CHANNEL_CH3);
    LL_TIM_CC_EnableChannel(tim1_instance, LL_TIM_CHANNEL_CH3N);

    /*
     * 7. BDTR: dead time, break input BKIN (PE15 = DRV8334 nFAULT, active
     * low, 8 sample filter) and off-state selection. No automatic output
     * enable: after a break MOE stays cleared until software re-arms.
     * With OSSI/OSSR set and the idle levels at 0 (CR2.OISx reset value),
     * MOE = 0 drives all six gate inputs low: every FET off.
     */
    WRITE_REG(tim1_instance->BDTR,
              dead_time_dtg(PWM_TIMER_DEAD_TIME_TICKS) |
              TIM_BDTR_BKE |                  /* break enabled */
              (0x3U << TIM_BDTR_BKF_Pos) |   /* filter fCK_INT, N = 8 */
              TIM_BDTR_OSSR | TIM_BDTR_OSSI);  /* BKP = 0: active low */

    /* 8. Trigger setup: Emit TRGO pulse on Update Event for ADC sampling */
    LL_TIM_SetTriggerOutput(tim1_instance, LL_TIM_TRGO_UPDATE);
    LL_TIM_SetRepetitionCounter(tim1_instance, 0);

    /* 9. Commit shadow registers and start counter */
    LL_TIM_GenerateEvent_UPDATE(tim1_instance);
    LL_TIM_ClearFlag_UPDATE(tim1_instance);
    LL_TIM_EnableARRPreload(tim1_instance);

    /* Outputs stay off (MOE = 0) until the safety layer arms the bridge */
    LL_TIM_ClearFlag_BRK(tim1_instance);
    LL_TIM_EnableCounter(tim1_instance);

    return 0;
}

void pwm_timer_set_duty_ticks(uint32_t ccr1, uint32_t ccr2, uint32_t ccr3)
{
    LL_TIM_OC_SetCompareCH1(tim1_instance, ccr1);
    LL_TIM_OC_SetCompareCH2(tim1_instance, ccr2);
    LL_TIM_OC_SetCompareCH3(tim1_instance, ccr3);
}

void pwm_timer_stop_outputs(void)
{
    LL_TIM_DisableAllOutputs(tim1_instance);
    /* 50 % keeps both ADC sample windows valid for the next start */
    const uint32_t mid = LL_TIM_GetAutoReload(tim1_instance) / 2U;

    pwm_timer_set_duty_ticks(mid, mid, mid);
}

void pwm_timer_set_duty_pct(float duty_a, float duty_b, float duty_c)
{
    const float arr = (float)LL_TIM_GetAutoReload(tim1_instance);

    pwm_timer_set_duty_ticks((uint32_t)(duty_a * arr / 100.0f),
                             (uint32_t)(duty_b * arr / 100.0f),
                             (uint32_t)(duty_c * arr / 100.0f));
}

void pwm_timer_enable_outputs(void)
{
    if (!LL_TIM_IsEnabledAllOutputs(tim1_instance)) {
        LL_TIM_EnableAllOutputs(tim1_instance);
    }
}

bool pwm_timer_outputs_enabled(void)
{
    return LL_TIM_IsEnabledAllOutputs(tim1_instance) != 0U;
}

bool pwm_timer_break_active(void)
{
    return LL_TIM_IsActiveFlag_BRK(tim1_instance) != 0U;
}

void pwm_timer_break_clear(void)
{
    LL_TIM_ClearFlag_BRK(tim1_instance);
}
