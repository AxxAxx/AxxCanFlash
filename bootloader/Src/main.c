/**
 * @file    main.c
 * @brief   Standalone CAN bootloader for STM32G491KEU6.
 *
 * This is the main entry point for the bootloader, which resides in flash at
 * 0x0800_0000 and must fit within 16 KB (up to 0x0800_3FFF).  It uses the
 * STM32 HAL library directly -- no CubeMX-generated peripheral init code.
 *
 * Boot sequence on every reset:
 *   1. Check the DFU RAM flag at 0x2001BFF8 (NOLOAD section, safe to read
 *      from main() since the linker script keeps it outside BSS).
 *   2. If the DFU flag is set OR no valid application firmware exists,
 *      enter DFU mode immediately.
 *   3. Otherwise, open a brief 100 ms CAN listen window.  If a SCAN_REQUEST
 *      or ENTER_DFU command arrives during this window, enter DFU mode.
 *   4. If the window expires with no DFU request, jump to the application.
 *
 * DFU mode:
 *   - Heartbeat LED (PA7) blinks at 200 ms toggle rate.
 *   - Status LED (PA6) held solid ON.
 *   - CAN bootloader protocol runs indefinitely (firmware transfer).
 *   - 60-second inactivity timeout triggers a system reset, which will
 *     attempt to boot the application again.
 *
 * Hardware:
 *   MCU              STM32G491KEU6, 160 MHz from 24 MHz HSE via PLL
 *   FDCAN1           PA11 = RX, PA12 = TX, 250 kbps nominal
 *   CRC              Hardware CRC unit for firmware verification
 *   Status LED       PA6, active high
 *   Heartbeat LED    PA7, active high
 *   CAN termination  PB0, set HIGH to enable 120-ohm termination
 *   SWD debug        PA13 / PA14
 *
 * Dependencies:
 *   - STM32G4 HAL drivers
 *   - can_bootloader.c / can_bootloader.h from the application project
 *     (included via relative path ../STM32_CAN_NODE/Core/Inc)
 *
 * NOTE: This file calls can_bootloader_set_dfu_mode(), a function that must
 *       be added to can_bootloader.c/.h.  It simply sets the internal state
 *       machine to CAN_BOOT_STATE_DFU_WAIT so the bootloader can directly
 *       enter DFU mode without going through the request-reset-check cycle.
 *       Prototype: void can_bootloader_set_dfu_mode(void);
 */

/* ======================================================================== */
/*  Includes                                                                */
/* ======================================================================== */

#include "stm32g4xx_hal.h"
#include "can_bootloader.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* ======================================================================== */
/*  Peripheral Handles                                                      */
/* ======================================================================== */

FDCAN_HandleTypeDef hfdcan1;
CRC_HandleTypeDef   hcrc;

/* ======================================================================== */
/*  Forward Declarations                                                    */
/* ======================================================================== */

void        SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_CRC_Init(void);
void        Error_Handler(void);

/* ======================================================================== */
/*  Configuration                                                           */
/* ======================================================================== */

/**
 * Node ID used by the bootloader.  Must match the application's node ID.
 * In the future this could be read from a flash configuration page.
 */
#define BOOTLOADER_NODE_ID  1

/* ======================================================================== */
/*  LED Control Macros                                                      */
/* ======================================================================== */

#define LED_HEARTBEAT_ON()      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET)
#define LED_HEARTBEAT_OFF()     HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET)
#define LED_HEARTBEAT_TOGGLE()  HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_7)
#define LED_STATUS_ON()         HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_SET)
#define LED_STATUS_OFF()        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET)

/* ======================================================================== */
/*  FDCAN RX Callbacks                                                      */
/* ======================================================================== */

/**
 * @brief  FDCAN FIFO 1 receive callback -- bootloader protocol frames.
 *
 * The RX filter directs bootloader CAN IDs (0x7E0-0x7E3) to FIFO 1.
 * Every frame that arrives here is forwarded to the bootloader state machine.
 */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
    if (RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) {
        FDCAN_RxHeaderTypeDef rx_header;
        uint8_t rx_data[8];

        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &rx_header, rx_data) == HAL_OK) {
            can_bootloader_handle_rx(&rx_header, rx_data);
        }
    }
}

/**
 * @brief  FDCAN FIFO 0 receive callback -- catch-all for stray frames.
 *
 * If a bootloader-range frame (0x7E0-0x7E3) somehow ends up in FIFO 0,
 * forward it to the bootloader state machine.
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if (RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) {
        FDCAN_RxHeaderTypeDef rx_header;
        uint8_t rx_data[8];

        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK) {
            if (rx_header.Identifier >= 0x7E0U && rx_header.Identifier <= 0x7E3U) {
                can_bootloader_handle_rx(&rx_header, rx_data);
            }
        }
    }
}

/* ======================================================================== */
/*  Main Entry Point                                                        */
/* ======================================================================== */

int main(void)
{
    /* -------------------------------------------------------------------- */
    /*  Step 0 : Core and peripheral initialisation                         */
    /* -------------------------------------------------------------------- */

    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_CRC_Init();
    MX_FDCAN1_Init();

    /* Enable on-board 120-ohm CAN bus termination */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);

    /* Start the FDCAN peripheral */
    HAL_FDCAN_Start(&hfdcan1);

    /* Initialise the CAN bootloader module (sets up RX filters, etc.) */
    can_bootloader_init(&hfdcan1, &hcrc, BOOTLOADER_NODE_ID);

    /* -------------------------------------------------------------------- */
    /*  Step 1 : Check DFU RAM flag                                         */
    /*                                                                      */
    /*  The DFU flag lives in a NOLOAD linker section at 0x2001BFF8, so the */
    /*  C runtime startup does not zero it.  Safe to read here in main().   */
    /*  If the flag is present it is cleared so the next reset boots        */
    /*  normally.                                                           */
    /* -------------------------------------------------------------------- */

    bool enter_dfu = can_bootloader_check_dfu_flag();

    /* -------------------------------------------------------------------- */
    /*  Step 2 : Determine whether a valid application exists               */
    /* -------------------------------------------------------------------- */

    bool     app_valid   = false;
    uint32_t app_address = CAN_BOOT_SLOT_A_ADDR;   /* default to Slot A */

    flash_metadata_t *meta = can_bootloader_read_metadata();
    if (meta != NULL) {
        uint8_t active = meta->active_slot;
        app_address = (active == CAN_BOOT_SLOT_A)
                      ? CAN_BOOT_SLOT_A_ADDR
                      : CAN_BOOT_SLOT_B_ADDR;
        app_valid = can_bootloader_is_slot_valid(active);
    }

    if (!app_valid) {
        enter_dfu = true;
    }

    /* -------------------------------------------------------------------- */
    /*  Step 3 : Brief 100 ms CAN listen window                             */
    /*                                                                      */
    /*  If the DFU flag was not set and the application appears valid, we    */
    /*  listen on the CAN bus for 100 ms.  A host tool can send             */
    /*  ENTER_DFU during this window to prevent the application from        */
    /*  starting (useful for recovery when the app is broken but the        */
    /*  metadata still looks valid).                                        */
    /*                                                                      */
    /*  We poll FIFO 1 directly rather than relying on the interrupt-driven */
    /*  state machine, because the module starts in IDLE state where an     */
    /*  ENTER_DFU would trigger request_dfu() (reset loop).                 */
    /* -------------------------------------------------------------------- */

    if (!enter_dfu) {
        /*
         * Disable FIFO 1 interrupt during the boot window to avoid a
         * race between polling and the ISR (which would call
         * can_bootloader_handle_rx and potentially trigger an unwanted
         * NVIC_SystemReset via request_dfu).
         */
        HAL_FDCAN_DeactivateNotification(&hfdcan1,
                                         FDCAN_IT_RX_FIFO1_NEW_MESSAGE);

        uint32_t start = HAL_GetTick();

        while ((HAL_GetTick() - start) < 100U) {
            FDCAN_RxHeaderTypeDef rx_header;
            uint8_t rx_data[8];

            if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO1) > 0U) {
                if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO1,
                                           &rx_header, rx_data) == HAL_OK) {
                    if (rx_header.Identifier == CAN_BOOT_ID_HOST_CMD) {
                        uint8_t cmd    = rx_data[0];
                        uint8_t target = rx_data[1];

                        if (target == BOOTLOADER_NODE_ID ||
                            target == CAN_BOOT_NODE_ID_BROADCAST) {
                            if (cmd == CAN_BOOT_CMD_ENTER_DFU) {
                                enter_dfu = true;
                                break;
                            }
                            if (cmd == CAN_BOOT_CMD_SCAN_REQUEST) {
                                /* Respond to network scans even during the
                                 * boot window so the host knows we are alive. */
                                can_bootloader_handle_rx(&rx_header, rx_data);
                            }
                        }
                    }
                }
            }
        }

        /* Re-enable FIFO 1 interrupt for normal operation. */
        HAL_FDCAN_ActivateNotification(&hfdcan1,
                                       FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);
    }

    /* -------------------------------------------------------------------- */
    /*  Step 4 : Jump to application or enter DFU mode                      */
    /* -------------------------------------------------------------------- */

    if (!enter_dfu && app_valid) {
        /* Ensure LEDs are off before handing control to the application */
        LED_HEARTBEAT_OFF();
        LED_STATUS_OFF();

        /* Does not return on success */
        can_bootloader_jump_to_app(app_address);

        /* If we reach here the jump failed -- fall through to DFU mode */
    }

    /* -------------------------------------------------------------------- */
    /*  DFU Mode                                                            */
    /*                                                                      */
    /*  Status LED solid ON, heartbeat LED blinks at 200 ms toggle rate.    */
    /*  The CAN bootloader protocol handles the firmware transfer.          */
    /*  A 60-second inactivity timeout (inside can_bootloader_process)      */
    /*  will trigger a system reset, which re-enters this boot sequence.    */
    /* -------------------------------------------------------------------- */

    LED_STATUS_ON();

    /*
     * Directly transition the bootloader state machine to DFU_WAIT so that
     * it will accept FW_HEADER and other DFU commands immediately.
     *
     * DEPENDENCY: can_bootloader_set_dfu_mode() must be added to
     * can_bootloader.c/.h.  Implementation is trivial:
     *   void can_bootloader_set_dfu_mode(void) {
     *       state = CAN_BOOT_STATE_DFU_WAIT;
     *   }
     */
    can_bootloader_set_dfu_mode();

    uint32_t led_tick = HAL_GetTick();

    while (1) {
        /* Drive the bootloader state machine (timeout, flash ops, etc.) */
        can_bootloader_process();

        /* Rapid heartbeat blink to indicate DFU mode */
        if ((HAL_GetTick() - led_tick) >= 200U) {
            LED_HEARTBEAT_TOGGLE();
            led_tick = HAL_GetTick();
        }
    }
}

/* ======================================================================== */
/*  System Clock Configuration -- 160 MHz from 24 MHz HSE via PLL          */
/*                                                                          */
/*  PLL path : HSE (24 MHz) / PLLM=3 = 8 MHz --> x40 = 320 MHz            */
/*             PLLR = /2 --> 160 MHz SYSCLK                                 */
/*  AHB  = SYSCLK / 1 = 160 MHz                                            */
/*  APB1 = HCLK   / 1 = 160 MHz                                            */
/*  APB2 = HCLK   / 1 = 160 MHz                                            */
/* ======================================================================== */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /* Boost-mode voltage scaling is required for 160 MHz operation */
    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

    /* HSE oscillator + PLL configuration */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM       = RCC_PLLM_DIV3;
    RCC_OscInitStruct.PLL.PLLN       = 40;
    RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ       = RCC_PLLQ_DIV2;
    RCC_OscInitStruct.PLL.PLLR       = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    /* Bus clock configuration */
    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK   | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1  | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
        Error_Handler();
    }
}

/* ======================================================================== */
/*  GPIO Initialisation -- only pins the bootloader uses                    */
/* ======================================================================== */

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* Enable GPIO peripheral clocks */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();      /* PF0/PF1 carry HSE crystal */

    /* LEDs : PA6 (Status), PA7 (Heartbeat) -- push-pull, low speed */
    GPIO_InitStruct.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* CAN termination : PB0 -- push-pull, low speed */
    GPIO_InitStruct.Pin   = GPIO_PIN_0;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* Default state: LEDs off, termination off */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
}

/* ======================================================================== */
/*  FDCAN1 Initialisation -- 250 kbps nominal, matching application config  */
/* ======================================================================== */

static void MX_FDCAN1_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* Enable FDCAN peripheral clock and select PCLK1 (160 MHz) as kernel clock.
     * Reset default is HSE (24 MHz) which gives the wrong baud rate. */
    __HAL_RCC_FDCAN_CLK_ENABLE();
    __HAL_RCC_FDCAN_CONFIG(RCC_FDCANCLKSOURCE_PCLK1);

    /* FDCAN1 RX : PA11, AF9, internal pull-up */
    GPIO_InitStruct.Pin       = GPIO_PIN_11;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull      = GPIO_PULLUP;
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_FDCAN1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* FDCAN1 TX : PA12, AF9, no pull */
    GPIO_InitStruct.Pin  = GPIO_PIN_12;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* FDCAN interrupt lines */
    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    HAL_NVIC_SetPriority(FDCAN1_IT1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(FDCAN1_IT1_IRQn);

    /* -------------------------------------------------------------------- */
    /*  FDCAN1 peripheral configuration                                     */
    /*                                                                      */
    /*  Nominal bit rate (classic CAN and FD arbitration phase):             */
    /*    160 MHz / prescaler=40 / (1 + seg1=13 + seg2=2) = 250 kbps       */
    /*                                                                      */
    /*  Data phase (FD BRS -- bootloader sends classic frames, but the bus  */
    /*  may carry FD frames from other nodes):                              */
    /*    160 MHz / prescaler=2 / (1 + seg1=10 + seg2=1) = ~6.67 Mbps      */
    /* -------------------------------------------------------------------- */

    hfdcan1.Instance                  = FDCAN1;
    hfdcan1.Init.ClockDivider         = FDCAN_CLOCK_DIV1;
    hfdcan1.Init.FrameFormat          = FDCAN_FRAME_FD_BRS;
    hfdcan1.Init.Mode                 = FDCAN_MODE_NORMAL;
    hfdcan1.Init.AutoRetransmission   = ENABLE;
    hfdcan1.Init.TransmitPause        = ENABLE;
    hfdcan1.Init.ProtocolException    = DISABLE;
    hfdcan1.Init.NominalPrescaler     = 40;
    hfdcan1.Init.NominalSyncJumpWidth = 2;
    hfdcan1.Init.NominalTimeSeg1      = 13;
    hfdcan1.Init.NominalTimeSeg2      = 2;
    hfdcan1.Init.DataPrescaler        = 2;
    hfdcan1.Init.DataSyncJumpWidth    = 1;
    hfdcan1.Init.DataTimeSeg1         = 10;
    hfdcan1.Init.DataTimeSeg2         = 1;
    hfdcan1.Init.StdFiltersNbr        = 2;
    hfdcan1.Init.ExtFiltersNbr        = 0;
    hfdcan1.Init.TxFifoQueueMode      = FDCAN_TX_FIFO_OPERATION;

    if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK) {
        Error_Handler();
    }

    /* Reject everything that does not match an explicit filter */
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                 FDCAN_REJECT,          /* std non-match  */
                                 FDCAN_REJECT,          /* ext non-match  */
                                 FDCAN_REJECT_REMOTE,   /* std remote     */
                                 FDCAN_REJECT_REMOTE);  /* ext remote     */

    /* Bootloader RX filter: IDs 0x7E0-0x7E3 -> FIFO 1 */
    {
        FDCAN_FilterTypeDef filter = {0};
        filter.IdType       = FDCAN_STANDARD_ID;
        filter.FilterIndex  = 1;
        filter.FilterType   = FDCAN_FILTER_RANGE;
        filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
        filter.FilterID1    = 0x7E0;
        filter.FilterID2    = 0x7E3;
        HAL_FDCAN_ConfigFilter(&hfdcan1, &filter);
    }

    /* Enable FIFO 1 new-message interrupt (bootloader frames land here) */
    HAL_FDCAN_ActivateNotification(&hfdcan1,
                                   FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);
}

/* ======================================================================== */
/*  CRC Initialisation                                                      */
/* ======================================================================== */

static void MX_CRC_Init(void)
{
    __HAL_RCC_CRC_CLK_ENABLE();

    hcrc.Instance                     = CRC;
    hcrc.Init.DefaultPolynomialUse    = DEFAULT_POLYNOMIAL_ENABLE;
    hcrc.Init.DefaultInitValueUse     = DEFAULT_INIT_VALUE_ENABLE;
    hcrc.Init.InputDataInversionMode  = CRC_INPUTDATA_INVERSION_NONE;
    hcrc.Init.OutputDataInversionMode = CRC_OUTPUTDATA_INVERSION_DISABLE;
    hcrc.InputDataFormat              = CRC_INPUTDATA_FORMAT_BYTES;

    if (HAL_CRC_Init(&hcrc) != HAL_OK) {
        Error_Handler();
    }
}

/* ======================================================================== */
/*  FDCAN Interrupt Handlers                                                */
/* ======================================================================== */

void FDCAN1_IT0_IRQHandler(void)
{
    HAL_FDCAN_IRQHandler(&hfdcan1);
}

void FDCAN1_IT1_IRQHandler(void)
{
    HAL_FDCAN_IRQHandler(&hfdcan1);
}

/* ======================================================================== */
/*  Error Handler                                                           */
/* ======================================================================== */

/**
 * @brief  Fatal error handler.
 *
 * Disables interrupts and fast-blinks both LEDs indefinitely.
 * In a production build this could also write a fault code to flash.
 */
void Error_Handler(void)
{
    __disable_irq();

    while (1) {
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_6 | GPIO_PIN_7);
        for (volatile uint32_t i = 0; i < 500000U; i++) {
            /* busy wait ~50 ms at 160 MHz */
        }
    }
}

/* ======================================================================== */
/*  Cortex-M4 System Handlers                                               */
/* ======================================================================== */

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void NMI_Handler(void)
{
    /* nothing to do */
}

void HardFault_Handler(void)
{
    Error_Handler();
}

void MemManage_Handler(void)
{
    Error_Handler();
}

void BusFault_Handler(void)
{
    Error_Handler();
}

void UsageFault_Handler(void)
{
    Error_Handler();
}
