/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_tick.c
  * @brief          : HAL delay functions
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : TIM14 is the HAL TimeBase; DWT provides microsecond delays
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "bsp_tick.h"
#include "main.h"

/**
  * @brief Microsecond delay using the Cortex-M4 cycle counter, without an IRQ.
  * The old code read TIM2 although the HAL timebase is TIM14 in this project.
  * Small chunks keep cycle arithmetic safe even for a long requested delay.
  */
// void Delay_us(uint32_t us)
// {
//     uint32_t cycles_per_us = SystemCoreClock / 1000000U;
//     CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
//     DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
//     while (us != 0U)
//     {
//         uint32_t chunk = us > 1000U ? 1000U : us;
//         uint32_t started = DWT->CYCCNT;
//         uint32_t cycles = chunk * cycles_per_us;
//         while ((uint32_t)(DWT->CYCCNT - started) < cycles) { }
//         us -= chunk;
//     }
// }
//------------------------------------------------------------------------------

/**
  * @brief  millisecond delay
  * @param  ms: delay millisecond
  * @retval none
  */
void Delay_ms(uint32_t ms)
{
    uint32_t now = HAL_GetTick();

    while((HAL_GetTick()-now) < ms);
}
//------------------------------------------------------------------------------



