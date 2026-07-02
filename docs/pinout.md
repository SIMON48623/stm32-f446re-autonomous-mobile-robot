# Pinout and Peripheral Summary

This summary is derived from `W4.1_Tasks.ioc`. Use the `.ioc` file as the authoritative source when regenerating STM32CubeMX code.

| Pin | Peripheral / Signal | Role |
|---|---|---|
| PA2 | USART2_TX | Serial interface / debug channel. |
| PA3 | USART2_RX | Serial interface / debug channel. |
| PA5 | GPIO_Output | Board LED / general output. |
| PA6 | TIM3_CH1 | Encoder input. |
| PB5 | TIM3_CH2 | Encoder input. |
| PB6 | TIM4_CH1 | Encoder input. |
| PB7 | TIM4_CH2 | Encoder input. |
| PC6 | TIM8_CH1 | Motor PWM output. |
| PA7 | TIM8_CH1N | Complementary motor PWM output. |
| PC7 | TIM8_CH2 | Motor PWM output. |
| PB0 | TIM8_CH2N | Complementary motor PWM output. |
| PA9 | USART1_TX | UART channel. |
| PA10 | USART1_RX | UART channel with DMA RX. |
| PB10 | USART3_TX | UART channel. |
| PC5 | USART3_RX | UART channel with DMA RX. |
| PB8 | I2C1_SCL | I2C bus, pull-up enabled. |
| PB9 | I2C1_SDA | I2C bus, pull-up enabled. |
| PA8 | I2C3_SCL | I2C bus, pull-up enabled. |
| PC9 | I2C3_SDA | I2C bus, pull-up enabled. |
| PC13 | EXTI13 | User button / external interrupt. |
| PA13 | SWDIO | SWD debug. |
| PA14 | SWCLK | SWD debug. |

DMA is configured for USART3 RX/TX and USART1 RX in the CubeMX project.
