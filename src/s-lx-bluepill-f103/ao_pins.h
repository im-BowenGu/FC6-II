/*
 * S-LX STM32F103C8T6 "Blue Pill" flight target (UKROC 2027 competition).
 *
 * Autonomous onboard guidance only: no radio, GNSS, pyro or ground-control
 * interface exists in this target. See rocket-profile/include/slx_profile.h
 * and rocket/AVIONICS.md §2.1 for the rule-13 posture.
 */

#ifndef _AO_PINS_H_
#define _AO_PINS_H_

/*
 * Blue Pill board: 8 MHz HSE crystal, PLL x9 -> 72 MHz SYSCLK.
 * USB is not used by the application; the flash loader still gets 48 MHz.
 */
#define AO_HSE                          1
#define AO_HSE_BYPASS                   0
#define AO_RCC_CFGR_USBPRE              STM_RCC_CFGR_USBPRE_1_5
#define AO_RCC_CFGR_PLLMUL              STM_RCC_CFGR_PLLMUL_9
#define AO_RCC_CFGR_PLLXTPRE            STM_RCC_CFGR_PLLXTPRE_1
#define AO_RCC_CFGR_PPRE2_DIV           STM_RCC_CFGR_PPRE2_DIV_1
#define AO_RCC_CFGR_PPRE1_DIV           STM_RCC_CFGR_PPRE1_DIV_2
#define AO_RCC_CFGR_HPRE_DIV            STM_RCC_CFGR_HPRE_DIV_1
#define AO_RCC_CFGR_ADCPRE              STM_RCC_CFGR_ADCPRE_6

#define AO_SYSCLK                       72000000UL
#define AO_HCLK                         72000000UL
#define AO_APB1CLK                      36000000UL
#define AO_APB2CLK                      72000000UL
#define AO_ADCCLK                       12000000UL

/* APB dividers behind the clock macros above. ao_fast_timer.c derives the
 * general-purpose timer clock from these when selecting its prescaler. */
#define AO_APB1_PRESCALER               2
#define AO_APB2_PRESCALER               1

/* Kernel configuration. The guidance and logger each get a 768-byte stack. */
#define HAS_TASK                        1
#define HAS_TASK_INFO                   1
#define AO_NUM_TASKS                    4
#define AO_STACK_SIZE                   768
#define HAS_STACK_GUARD                 0
#define AO_CHECK_STACK                  0
#define HAS_SAMPLE_PROFILE              0
#define AO_PROFILE                      0

/*
 * Rule-13 posture. The flight image has no radio, GNSS, pyro or console.
 *
 * AO_SLX_BENCH_CONSOLE is the one switch for the optional bench-only USB
 * command console. It stays 0 in the flight Makefile; Makefile.bench sets it
 * to 1 and links the USB/stdio/command sources as a separate image.
 */
#ifndef AO_SLX_BENCH_CONSOLE
#define AO_SLX_BENCH_CONSOLE             0
#endif

#define HAS_RADIO                       0
#define HAS_TELEMETRY                   0
#define HAS_APRS                        0
#define HAS_COMPANION                   0
#if AO_SLX_BENCH_CONSOLE
#define HAS_USB                         1
/* Blue Pill D+ (PA12) has a fixed 1.5k pull-up; no GPIO to toggle. */
#define HAS_USB_PULLUP                  0
#else
#define HAS_USB                         0
#endif
#define HAS_PYRO                        0
#define AO_PYRO_NUM                     0
#define HAS_GPS                         0

/*
 * Non-volatile backup log/config. Disabled by default: no external storage
 * part is fitted to the flight article. Set AO_SLX_USE_STORAGE=1 (make
 * variable) only after fitting an M25-family SPI NOR flash and rechecking
 * UKROC mass/CG. See README.md in this directory.
 */
#ifndef AO_SLX_USE_STORAGE
#define AO_SLX_USE_STORAGE              0
#endif
/*
 * M25 NOR flash is a storage-config device, not an I2C EEPROM. Keep the two
 * ao_config.h backends mutually exclusive: enabling both redefines the
 * ao_config_* macros. HAS_EEPROM gates the unrelated AT24C driver, which is
 * not fitted here, so it stays off even when item 5 is enabled.
 */
#define USE_STORAGE_CONFIG              AO_SLX_USE_STORAGE
#define USE_EEPROM_CONFIG               0
#define HAS_EEPROM                      0
#define HAS_LOG                         0

/* Binary log record layout used by ao_log_fat.c and ao_slx.c. The AltOS
 * log driver itself (ao_log.c) is not linked; only the FAT writer is. */
#define AO_LOG_FORMAT                   AO_LOG_FORMAT_TELEMEGA

#define LOW_LEVEL_DEBUG                 0
#define HAS_BEEP                        0
#define PACKET_HAS_SLAVE                0
#define PACKET_HAS_MASTER               0

/* PC13 onboard LED is active low. The target-local ao_led.c handles that. */
#define HAS_LED                         1
#define LED_0_PORT                      (&stm_gpioc)
#define LED_0_PIN                       13
#define LED_0_ACTIVE_LOW                1
#define AO_LED_GREEN                    (1U << 0)
#define AO_LED_PANIC                    AO_LED_GREEN
#define LEDS_AVAILABLE                  AO_LED_GREEN

/* I2C1 on PB6/PB7: BMP280 0x76, ICM-20689 0x68, PCA9685 0x40. */
#define HAS_I2C_1                       1
#define I2C_1_PB6_PB7                   1
#define I2C_1_PB8_PB9                   0
#define HAS_I2C_2                       0
#define I2C_2_PB10_PB11                 0

/* SPI1 on PA5/PA6/PA7; microSD chip select is PA4, active low. */
#define HAS_SPI_1                       1
#define SPI_1_PA5_PA6_PA7               1
#define SPI_1_PB3_PB4_PB5               0
#define SPI_1_PE13_PE14_PE15            0
#define SPI_1_MODE_OUTPUT               STM_GPIO_CR_MODE_OUTPUT_10MHZ
#define HAS_SPI_2                       0
#define SPI_2_PB13_PB14_PB15            0
#define AO_SDCARD_SPI_BUS               (AO_SPI_1_PA5_PA6_PA7 | AO_SPI_MODE_0)
#define AO_SDCARD_SPI_CS_PORT           (&stm_gpioa)
#define AO_SDCARD_SPI_CS_PIN            4

/*
 * The shared SD-card driver still uses legacy AO_SPI_SPEED_* names and the
 * STM32F4-only stm_pupdr_set() helper. F103 selects SPI speeds through
 * ao_spi_speed() and has external wire pull-ups, so provide target-local
 * shims instead of changing shared firmware for every upstream target.
 * These macros are visible only while compiling this target.
 */
#define AO_SPI_SPEED_250kHz             ao_spi_speed(AO_SDCARD_SPI_BUS, 250000U)
#define AO_SPI_SPEED_FAST               ao_spi_speed(AO_SDCARD_SPI_BUS, 20000000U)
#define STM_PUPDR_PULL_UP               0
/* The shim below discards its arguments, but ao_sdcard.c still names them;
 * define the real SPI1 pins so the F103 target compiles. */
#define AO_SDCARD_SPI_PORT             (&stm_gpioa)
#define AO_SDCARD_SPI_SCK_PIN          5
#define AO_SDCARD_SPI_MISO_PIN         6
#define AO_SDCARD_SPI_MOSI_PIN         7
#define stm_pupdr_set(port, pin, mode)  do { (void) (port); (void) (pin); (void) (mode); } while (0)

/* PA1 battery divider (1:2) through ADC1 IN1. */
#define HAS_ADC                         0
#define HAS_ADC_SINGLE                  1
#define HAS_ADC_TEMP                    0
#define AO_NUM_ADC                      1
#define AO_ADC_SQ1                      1
#define AO_ADC_PIN0_PORT                (&stm_gpioa)
#define AO_ADC_PIN0_PIN                 1
#define AO_ADC_DUMP(p)                  ((void) (p))

struct ao_adc {
	int16_t				v_batt;
};

/* Wake the control task on each 100 Hz SysTick. */
void slx_timer_hook(void);
#define AO_TIMER_HOOK do {						\
		slx_timer_hook();					\
	} while (0)

/* Discrete S-LX pins, mirrored from slx_stm32_pinmap.h. */
#define AO_SLX_ARM_PORT               (&stm_gpioa)
#define AO_SLX_ARM_PIN                0
#define AO_SLX_LED_PORT               LED_0_PORT
#define AO_SLX_LED_PIN                LED_0_PIN

/*
 * Item 2: AltOS button/debounce driver for the arm switch. TIM4 is otherwise
 * unused (no beeper, PWM or quadrature on this target). The AltOS button API
 * returns a stable value via ao_button_get(AO_BUTTON_ARM) after 50 ms.
 */
#define AO_FAST_TIMER                   4
#define FAST_TIMER_FREQ                 10000
#define AO_BUTTON_COUNT                 1
#define AO_BUTTON_MODE                  AO_EXTI_MODE_PULL_UP
#define AO_BUTTON_INVERTED              1
#define AO_BUTTON_ARM                   0
#define AO_BUTTON_0_PORT                AO_SLX_ARM_PORT
#define AO_BUTTON_0                     AO_SLX_ARM_PIN

/*
 * Item 5: optional M25-family SPI NOR flash on PA3, sharing SPI1 with the SD
 * card. Only compiled when AO_SLX_USE_STORAGE=1; the flight image leaves it
 * out because no such part is installed.
 */
#if AO_SLX_USE_STORAGE
#define AO_M25_SPI_BUS                  (AO_SPI_1_PA5_PA6_PA7 | AO_SPI_MODE_0)
#define AO_M25_SPI_CS_PORT              (&stm_gpioa)
#define AO_M25_SPI_CS_MASK              (1U << 3)
#endif

#endif /* _AO_PINS_H_ */
