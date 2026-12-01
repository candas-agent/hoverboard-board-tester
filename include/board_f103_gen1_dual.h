#pragma once
// ---------------------------------------------------------------------------
// Gen 1 dual hoverboard mainboard (STM32F103RC / VC, GD32F103RC), "variant 0".
// Pins from EFeru hoverboard-firmware-hack-FOC Inc/defines.h (BOARD_VARIANT 0) and
// regview references/hoverboard-rct6-variant0.json. Schematic: EFeru docs/20150722_hoverboard_sch.pdf.
// ---------------------------------------------------------------------------

// Power
#define PIN_LATCH        PA5    // OFF_PIN: high keeps the logic supply on after the button is released
#define PIN_BUTTON       PA1    // BUTTON_PIN: input, no pull (EFeru setup.c)
#define PIN_VBUS         PC2    // DCLINK_PIN: bus voltage after the TIP127 switch, divider 30k / 1k

// Bus voltage gain [V per V at the pin]: 29.3 measured on the foc-testbench STM32F103 board
// (2026-11-19, 26.0 V supply). The 30k / 1k divider alone gives 31. Check on the reference board.
#define VBUS_GAIN        29.3f

// User interface
#define PIN_LED          PB2    // LED_PIN, push-pull output
#define PIN_BUZZER       PA4    // BUZZER_PIN, passive buzzer: EFeru toggles it to make a square wave
#define PIN_CHARGER      PA12   // CHARGER_PIN: input with pull-up (EFeru setup.c), low = charger plugged (not verified)

// Serial ports, joined by a crossed cable WITHOUT pin 1 (+VSW, ~15 V):
// USART2 TX PA2 -> USART3 RX PB11, USART3 TX PB10 -> USART2 RX PA3
#define PIN_U2_TX        PA2
#define PIN_U2_RX        PA3
#define PIN_U3_TX        PB10
#define PIN_U3_RX        PB11

// Overcurrent comparators (NPN on the DC shunt, active low): timer break inputs. Timers measured in stage 4a
// (6427, STM32F103RC, 2026-12-01: PB12 low breaks TIM1, PA6 low breaks TIM8), as in the datasheet. Named after the
// motor of their timer; which motor's shunt drives each comparator is not verified (schematic).
#define PIN_BREAK_RIGHT  PB12   // TIM1_BKIN
#define PIN_BREAK_LEFT   PA6    // TIM8_BKIN

// Hall sensors: inputs, no pull (EFeru setup.c). Powered by the board, not by the ST-Link 3.3 V.
#define PIN_HALL_L_U     PB5
#define PIN_HALL_L_V     PB6
#define PIN_HALL_L_W     PB7
#define PIN_HALL_R_U     PC10
#define PIN_HALL_R_V     PC11
#define PIN_HALL_R_W     PC12

// Current sense (analog)
#define PIN_DC_LEFT      PC0    // DC link current, left motor (shunt 2 x 7 mOhm, gain ~11)
#define PIN_DC_RIGHT     PC1    // DC link current, right motor
// phase currents from the low side R_ds_on, 2 phases per motor (EFeru names: *_U_CUR_PIN, *_V_CUR_PIN)
#define PIN_VDS_L_U      PA0
#define PIN_VDS_L_V      PC3
#define PIN_VDS_R_U      PC4
#define PIN_VDS_R_V      PC5

// Power stage gate driver inputs: high sides active high (pull-down), low sides ACTIVE LOW (floating = off).
// No timer remap: TIMx CH1..3 = phases U, V, W, CH1N..3N = their low sides.
#define PIN_R_UH         PA8    // right motor, TIM1
#define PIN_R_VH         PA9
#define PIN_R_WH         PA10
#define PIN_R_UL         PB13
#define PIN_R_VL         PB14
#define PIN_R_WL         PB15
#define PIN_L_UH         PC6    // left motor, TIM8
#define PIN_L_VH         PC7
#define PIN_L_WH         PC8
#define PIN_L_UL         PA7
#define PIN_L_VL         PB0
#define PIN_L_WL         PB1

// Hoverboard hub motors: 15 pole pairs (Split_Hoverboard_SimpleFOC config.h, foc-testbench equiv tests)
#define POLE_PAIRS       15
