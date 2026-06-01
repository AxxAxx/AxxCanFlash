/**
 * @file    can_bootloader.h
 * @brief   CAN-based firmware update (bootloader) module for STM32G491KEU6.
 *
 * Dual-bank flash layout with A/B slot swap, metadata page, and a simple
 * block-oriented CAN protocol for reliable over-the-bus firmware transfer.
 *
 * Target MCU : STM32G491KEU6  (512 KB flash, 112 KB SRAM)
 * Peripheral : FDCAN1 via STM32 HAL
 */

#ifndef CAN_BOOTLOADER_H
#define CAN_BOOTLOADER_H

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------ */
/*  Includes                                                                */
/* ------------------------------------------------------------------------ */

#include <stdbool.h>
#include <stdint.h>
#include "stm32g4xx_hal.h"

/* ------------------------------------------------------------------------ */
/*  Flash Layout                                                            */
/* ------------------------------------------------------------------------ */

/** Bootloader region: 0x0800_0000 - 0x0800_3FFF  (16 KB) */
#define CAN_BOOT_BOOTLOADER_ADDR       0x08000000U
#define CAN_BOOT_BOOTLOADER_SIZE       0x00004000U     /* 16 KB */

/** Application Slot A: 0x0800_4000 - 0x0803_FFFF  (~240 KB) */
#define CAN_BOOT_SLOT_A_ADDR           0x08004000U
#define CAN_BOOT_SLOT_A_SIZE           0x0003C000U     /* 240 KB */

/** Application Slot B: 0x0804_0000 - 0x0807_F7FF  (~254 KB) */
#define CAN_BOOT_SLOT_B_ADDR           0x08040000U
#define CAN_BOOT_SLOT_B_SIZE           0x0003F800U     /* 254 KB */

/** Metadata page (last flash page): 0x0807_F800 - 0x0807_FFFF  (2 KB) */
#define CAN_BOOT_METADATA_ADDR         0x0807F800U
#define CAN_BOOT_METADATA_SIZE         0x00000800U     /* 2 KB */

/** Total flash */
#define CAN_BOOT_TOTAL_SIZE            0x00080000U     /* 512 KB */

/* ------------------------------------------------------------------------ */
/*  Metadata                                                                */
/* ------------------------------------------------------------------------ */

#define CAN_BOOT_METADATA_MAGIC        0xCAFEBA5EU

/** Slot identifiers */
#define CAN_BOOT_SLOT_A                0U
#define CAN_BOOT_SLOT_B                1U

/**
 * @brief Firmware metadata stored in the last flash page.
 *
 * All multi-byte fields are little-endian (native STM32 byte order).
 * @c meta_crc covers every preceding byte of this structure.
 */
typedef struct {
    uint32_t magic;             /**< Must be CAN_BOOT_METADATA_MAGIC           */
    uint8_t  active_slot;       /**< 0 = Slot A, 1 = Slot B                    */
    uint8_t  slot_a_valid;      /**< Non-zero if Slot A contains valid firmware */
    uint8_t  slot_b_valid;      /**< Non-zero if Slot B contains valid firmware */
    uint8_t  update_pending;    /**< 1 = new firmware written, needs activation */
    uint32_t slot_a_size;       /**< Firmware size in Slot A (bytes)            */
    uint32_t slot_b_size;       /**< Firmware size in Slot B (bytes)            */
    uint32_t slot_a_crc;        /**< CRC32 of Slot A firmware                  */
    uint32_t slot_b_crc;        /**< CRC32 of Slot B firmware                  */
    uint32_t slot_a_version;    /**< Packed: (major<<16) | (minor<<8) | patch  */
    uint32_t slot_b_version;    /**< Packed: (major<<16) | (minor<<8) | patch  */
    uint32_t meta_crc;          /**< CRC32 of all preceding fields             */
} flash_metadata_t;

_Static_assert(sizeof(flash_metadata_t) == 36, "metadata struct size mismatch");

/* ------------------------------------------------------------------------ */
/*  DFU Entry via RAM Flag                                                  */
/* ------------------------------------------------------------------------ */

/**
 * The application writes a two-word magic sequence to the last 8 bytes of
 * SRAM before issuing a system reset.  The bootloader checks these words
 * *before* BSS initialisation so they survive the reset.
 *
 *   0x2001BFF8 : CAN_BOOT_DFU_MAGIC
 *   0x2001BFFC : CAN_BOOT_DFU_MAGIC_INV  (bitwise inverse)
 */
#define CAN_BOOT_DFU_RAM_ADDR          0x2001BFF8U
#define CAN_BOOT_DFU_MAGIC             0xDF00DF01U
#define CAN_BOOT_DFU_MAGIC_INV         (~CAN_BOOT_DFU_MAGIC)   /* 0x20FF20FE */

/* ------------------------------------------------------------------------ */
/*  CAN Identifiers (Standard 11-bit)                                       */
/* ------------------------------------------------------------------------ */

#define CAN_BOOT_ID_HOST_CMD           0x7E0U  /**< Host -> Node commands      */
#define CAN_BOOT_ID_NODE_RSP           0x7E1U  /**< Node -> Host responses     */
#define CAN_BOOT_ID_HOST_DATA          0x7E2U  /**< Host -> Node firmware data */
#define CAN_BOOT_ID_NODE_DATA_ACK      0x7E3U  /**< Node -> Host data ACK      */

/* ------------------------------------------------------------------------ */
/*  Command Codes  (byte[0] of 0x7E0 frames; byte[1] = target node ID)     */
/* ------------------------------------------------------------------------ */

#define CAN_BOOT_CMD_SCAN_REQUEST      0x01U
#define CAN_BOOT_CMD_ENTER_DFU         0x02U
#define CAN_BOOT_CMD_FW_HEADER         0x03U
#define CAN_BOOT_CMD_FW_HEADER_EXT     0x04U
#define CAN_BOOT_CMD_FW_DATA           0x10U
#define CAN_BOOT_CMD_FW_BLOCK_DONE     0x11U
#define CAN_BOOT_CMD_FW_VERIFY         0x20U
#define CAN_BOOT_CMD_FW_ACTIVATE       0x21U
#define CAN_BOOT_CMD_FW_ABORT          0x22U
#define CAN_BOOT_CMD_GET_STATUS        0x30U

/** Broadcast node ID (targets all nodes) */
#define CAN_BOOT_NODE_ID_BROADCAST     0xFFU

/* ------------------------------------------------------------------------ */
/*  Response Codes  (byte[1] of 0x7E1 frames; byte[0] = source node ID)    */
/* ------------------------------------------------------------------------ */

#define CAN_BOOT_RSP_SCAN_RESPONSE     0x01U
#define CAN_BOOT_RSP_DFU_READY         0x02U
#define CAN_BOOT_RSP_FW_HEADER_ACK     0x03U
#define CAN_BOOT_RSP_FW_DATA_ACK       0x10U
#define CAN_BOOT_RSP_FW_BLOCK_ACK      0x11U
#define CAN_BOOT_RSP_FW_VERIFY_RESULT  0x20U
#define CAN_BOOT_RSP_FW_ACTIVATE_ACK   0x21U
#define CAN_BOOT_RSP_STATUS_RESPONSE   0x30U
#define CAN_BOOT_RSP_NACK              0xFEU
#define CAN_BOOT_RSP_ERROR             0xFFU

/* ------------------------------------------------------------------------ */
/*  Block Transfer Parameters                                               */
/* ------------------------------------------------------------------------ */

/** Bytes per block (verified individually before moving on). */
#define CAN_BOOT_BLOCK_SIZE            1024U

/** Usable data bytes per CAN frame (8-byte frame: nodeID + cmd/seq + 6 data). */
#define CAN_BOOT_DATA_PER_FRAME        6U

/**
 * Maximum CAN frames needed per block.
 * ceil(1024 / 6) = 171 frames.
 */
#define CAN_BOOT_FRAMES_PER_BLOCK      ((CAN_BOOT_BLOCK_SIZE + CAN_BOOT_DATA_PER_FRAME - 1U) \
                                          / CAN_BOOT_DATA_PER_FRAME)

/** DFU inactivity timeout in milliseconds. */
#define CAN_BOOT_DFU_TIMEOUT_MS        60000U

/* ------------------------------------------------------------------------ */
/*  Error Codes                                                             */
/* ------------------------------------------------------------------------ */

typedef enum {
    CAN_BOOT_ERR_NONE              = 0x00,
    CAN_BOOT_ERR_INVALID_CMD       = 0x01,
    CAN_BOOT_ERR_WRONG_STATE       = 0x02,
    CAN_BOOT_ERR_SEQ_MISMATCH      = 0x03,
    CAN_BOOT_ERR_BLOCK_CRC         = 0x04,
    CAN_BOOT_ERR_FULL_CRC          = 0x05,
    CAN_BOOT_ERR_FLASH_WRITE       = 0x06,
    CAN_BOOT_ERR_FLASH_ERASE       = 0x07,
    CAN_BOOT_ERR_SIZE_EXCEEDED     = 0x08,
    CAN_BOOT_ERR_METADATA          = 0x09,
    CAN_BOOT_ERR_TIMEOUT           = 0x0A,
    CAN_BOOT_ERR_UNKNOWN           = 0xFF
} can_bootloader_error_t;

/* ------------------------------------------------------------------------ */
/*  State Machine                                                           */
/* ------------------------------------------------------------------------ */

typedef enum {
    CAN_BOOT_STATE_IDLE,           /**< Normal operation / not in DFU       */
    CAN_BOOT_STATE_DFU_WAIT,      /**< DFU mode, waiting for firmware hdr  */
    CAN_BOOT_STATE_RECEIVING,      /**< Receiving firmware data blocks      */
    CAN_BOOT_STATE_VERIFYING,      /**< Computing full CRC over received fw */
    CAN_BOOT_STATE_ACTIVATING,     /**< Swapping active slot, preparing boot*/
    CAN_BOOT_STATE_ERROR           /**< Unrecoverable error encountered     */
} can_bootloader_state_t;

/* ------------------------------------------------------------------------ */
/*  Version Packing Helpers                                                 */
/* ------------------------------------------------------------------------ */

#define CAN_BOOT_PACK_VERSION(major, minor, patch) \
    (((uint32_t)(major) << 16U) | ((uint32_t)(minor) << 8U) | (uint32_t)(patch))

#define CAN_BOOT_VERSION_MAJOR(v)  (((v) >> 16U) & 0xFFU)
#define CAN_BOOT_VERSION_MINOR(v)  (((v) >>  8U) & 0xFFU)
#define CAN_BOOT_VERSION_PATCH(v)  ( (v)         & 0xFFU)

/* ------------------------------------------------------------------------ */
/*  Public API                                                              */
/* ------------------------------------------------------------------------ */

/**
 * @brief  Initialise the CAN flash-update module.
 *
 * Configures FDCAN RX filters for CAN IDs 0x7E0 and 0x7E2, stores
 * peripheral handles, and sets the local node ID.
 *
 * @param  hfdcan   Pointer to the FDCAN peripheral handle.
 * @param  hcrc     Pointer to the hardware CRC peripheral handle.
 * @param  node_id  Unique identifier for this node on the CAN bus.
 */
void can_bootloader_init(FDCAN_HandleTypeDef *hfdcan, CRC_HandleTypeDef *hcrc, uint8_t node_id);

/**
 * @brief  Main-loop processing for the CAN flash state machine.
 *
 * Must be called repeatedly from the application super-loop.  Handles
 * DFU timeout detection (60 s inactivity), deferred flash operations,
 * and state transitions that should not run in interrupt context.
 */
void can_bootloader_process(void);

/**
 * @brief  Handle a received CAN frame belonging to the flash protocol.
 *
 * Intended to be called from the FDCAN RX ISR / callback.  Decodes
 * command or data frames and drives the state machine accordingly.
 *
 * @param  header  Pointer to the received FDCAN header.
 * @param  data    Pointer to the 8-byte receive data buffer.
 */
void can_bootloader_handle_rx(FDCAN_RxHeaderTypeDef *header, uint8_t *data);

/**
 * @brief  Return the current state of the flash-update module.
 * @return Current @ref can_bootloader_state_t value.
 */
can_bootloader_state_t can_bootloader_get_state(void);

/**
 * @brief  Request entry into DFU mode from the running application.
 *
 * Writes the two-word magic sequence to the reserved RAM region at
 * @c 0x2001BFF8 and performs a system reset.  On the next boot the
 * bootloader will detect the flag and stay in DFU mode.
 *
 * @note   This function does not return.
 */
void can_bootloader_request_dfu(void);

/**
 * @brief  Check whether the DFU RAM flag is set.
 *
 * @warning MUST be called before C runtime BSS/data initialisation
 *          (i.e. very early in @c Reset_Handler or @c SystemInit)
 *          because the flag lives in uninitialized RAM that would be
 *          zeroed by the startup code.
 *
 * If the flag is present this function clears it so that a subsequent
 * reset will boot normally.
 *
 * @retval true   DFU flag was found (and has been cleared).
 * @retval false  No DFU flag present -- boot application normally.
 */
bool can_bootloader_check_dfu_flag(void);

/**
 * @brief  Jump to the application located at @p app_address.
 *
 * Deinitialises peripherals, resets the vector table, loads the
 * application stack pointer, and branches to its reset handler.
 *
 * @param  app_address  Base address of the application image
 *                      (e.g. @ref CAN_BOOT_SLOT_A_ADDR).
 *
 * @note   This function does not return.
 */
void can_bootloader_jump_to_app(uint32_t app_address);

/**
 * @brief  Read and validate the flash metadata structure.
 *
 * Checks the magic word and CRC32 of the metadata page.
 *
 * @return Pointer to the metadata structure in flash if valid,
 *         or @c NULL if the metadata is corrupt or uninitialised.
 */
flash_metadata_t* can_bootloader_read_metadata(void);

/**
 * @brief  Verify that a firmware slot contains a valid image.
 *
 * Reads the metadata for the requested slot and computes a CRC32
 * over the stored firmware bytes.
 *
 * @param  slot  Slot to check: @ref CAN_BOOT_SLOT_A or @ref CAN_BOOT_SLOT_B.
 *
 * @retval true   Slot image is present and CRC matches.
 * @retval false  Slot is empty, metadata invalid, or CRC mismatch.
 */
bool can_bootloader_is_slot_valid(uint8_t slot);

/**
 * @brief  Directly enter DFU-wait state without resetting.
 *
 * Called by the standalone bootloader when it decides to enter DFU mode
 * (e.g. DFU RAM flag was set, no valid app, or early CAN request).
 * Unlike @ref can_bootloader_request_dfu this does NOT write a RAM flag
 * or reset — it simply transitions the state machine to DFU_WAIT.
 */
void can_bootloader_set_dfu_mode(void);

#ifdef __cplusplus
}
#endif

#endif /* CAN_BOOTLOADER_H */
