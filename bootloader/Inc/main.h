/**
 * @file    main.h
 * @brief   Minimal main.h for the standalone CAN bootloader.
 *
 * This header satisfies the #include "main.h" in can_bootloader.c
 * without pulling in the full application's definitions.
 */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g4xx_hal.h"

void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
