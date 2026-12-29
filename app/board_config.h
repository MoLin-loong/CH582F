#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "HAL.h"

#define HALL_PIN   GPIO_Pin_12
#define MOTION_PIN GPIO_Pin_13
#define STATUS_LED_PIN GPIO_Pin_15
#define STATUS_LED_ACTIVE_HIGH 1

/* PB12 is push-pull. R3 provides the PB13 pull-up on this board. */
#define HALL_INPUT_MODE   GPIO_ModeIN_Floating
#define MOTION_INPUT_MODE GPIO_ModeIN_Floating

/* Populate from the board schematic. Never include sensor or debug pins. */
#define UNUSED_PA_PULLDOWN 0u
#define UNUSED_PB_PULLDOWN 0u

#endif
