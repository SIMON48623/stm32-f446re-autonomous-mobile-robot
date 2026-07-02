#include "bsp_tim.h"
#include "stm32f4xx_hal_gpio.h"
#include "tim.h"

void Bsp_Tim7_Start(void)
{
    HAL_TIM_Base_Start_IT(&htim7);
}

/* Timer interrupt callbacks */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM14)
    {
        HAL_IncTick();
    }
    else if (htim->Instance == TIM7)
    {
        /* TIM7 unused now, preserved for scaling */
    }
}
