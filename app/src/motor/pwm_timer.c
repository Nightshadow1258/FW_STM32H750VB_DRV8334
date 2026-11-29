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

    /* 7. Configure BDTR: Dead-time insertion and automatic output enable */
    LL_TIM_OC_SetDeadTime(tim1_instance, PWM_TIMER_DEFAULT_DEAD_TIME);
    LL_TIM_DisableBRK(tim1_instance);
    LL_TIM_EnableAutomaticOutput(tim1_instance);

    /* 8. Trigger setup: Emit TRGO pulse on Update Event for ADC sampling */
    LL_TIM_SetTriggerOutput(tim1_instance, LL_TIM_TRGO_UPDATE);
    LL_TIM_SetRepetitionCounter(tim1_instance, 0);

    /* 9. Commit shadow registers and start counter */
    LL_TIM_GenerateEvent_UPDATE(tim1_instance);
    LL_TIM_ClearFlag_UPDATE(tim1_instance);
    LL_TIM_EnableARRPreload(tim1_instance);

    LL_TIM_EnableAllOutputs(tim1_instance);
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
    pwm_timer_set_duty_ticks(0, 0, 0);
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
