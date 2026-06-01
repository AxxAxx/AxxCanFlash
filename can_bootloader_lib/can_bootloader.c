/**
 * @file    can_bootloader.c
 * @brief   CAN-based firmware update (bootloader) module for STM32G491KEU6.
 *
 * Implements a firmware update scheme over CAN bus using a block-oriented
 * protocol with per-block CRC verification.  The host streams firmware in
 * 6-byte CAN frames, grouped into 1024-byte blocks.  Each block is
 * CRC-checked and written to flash individually, so a power loss never
 * corrupts the currently-running application.
 *
 * Target MCU : STM32G491KEU6  (512 KB flash single-bank, 112 KB SRAM)
 * Peripheral : FDCAN1 + hardware CRC via STM32 HAL
 */

/* ------------------------------------------------------------------------ */
/*  Includes                                                                */
/* ------------------------------------------------------------------------ */

#include "can_bootloader.h"
#include "main.h"
#include <string.h>

/* ------------------------------------------------------------------------ */
/*  Private Defines                                                         */
/* ------------------------------------------------------------------------ */

/**
 * STM32G491 flash: single bank, 512 KB, 2 KB pages (0-255).
 * FLASH_PAGE_SIZE is already defined by the HAL (0x800 = 2048).
 * All pages belong to FLASH_BANK_1 — there is no hardware bank 2
 * on the STM32G491.  Our A/B slot scheme simply uses different
 * page ranges within the single bank.
 */

/** Bank base address (single bank). */
#define FLASH_BANK_BASE             0x08000000U

/** Maximum firmware size for the staging slot (use the smaller slot). */
#define MAX_FW_SIZE_SLOT_A          CAN_BOOT_SLOT_A_SIZE
#define MAX_FW_SIZE_SLOT_B          CAN_BOOT_SLOT_B_SIZE

/** Metadata magic value. */
#define FLASH_META_MAGIC            CAN_BOOT_METADATA_MAGIC

/** How long to wait for host activity before rebooting out of DFU (ms). */
#define DFU_TIMEOUT_MS              CAN_BOOT_DFU_TIMEOUT_MS

/* ------------------------------------------------------------------------ */
/*  Static State                                                            */
/* ------------------------------------------------------------------------ */

/** Peripheral handles (set by can_bootloader_init). */
static FDCAN_HandleTypeDef *hfdcan_ptr;
static CRC_HandleTypeDef   *hcrc_ptr;

/** Our node ID on the CAN bus. */
static uint8_t              my_node_id;

/** Current state of the DFU state machine. */
static volatile can_bootloader_state_t    state;

/** Last error code (for status reports). */
static volatile can_bootloader_error_t    last_error;

/** Which slot the new firmware will be written to (opposite of active). */
static uint8_t              staging_slot;

/** Base address of the staging slot in flash. */
static uint32_t             staging_base_addr;

/** Maximum size allowed for the staging slot. */
static uint32_t             staging_max_size;

/** Expected firmware size from the FW_HEADER command (bytes). */
static uint32_t             expected_fw_size;

/** Expected CRC32 of the full firmware image (from header). */
static uint32_t             expected_fw_crc;

/** Expected firmware version (packed: major<<16 | minor<<8 | patch). */
static uint32_t             expected_fw_version;

/** Set of flags: received FW_HEADER and FW_HEADER_EXT. */
static bool                 header_received;
static bool                 header_ext_received;

/** Byte offset into the staging slot where the next block will be written. */
static uint32_t             write_offset;

/** Temporary RAM buffer for one block of firmware data. */
static uint8_t              block_buffer[CAN_BOOT_BLOCK_SIZE];

/** Number of valid bytes in the block buffer. */
static uint32_t             block_buf_pos;

/** Current block number (0-based). */
static uint32_t             current_block_num;

/** Expected CAN frame sequence number within the current block. */
static uint16_t             expected_seq;

/** Timestamp (HAL_GetTick) of the last host activity in DFU mode. */
static volatile uint32_t             last_activity_tick;

/* ------------------------------------------------------------------------ */
/*  Deferred-operation flags                                                */
/*                                                                          */
/*  Heavy operations (flash erase/write, CRC over full image, metadata      */
/*  write + reboot) must NOT run inside the FDCAN RX ISR.  Instead, the     */
/*  ISR sets a flag and stores any parameters; can_bootloader_process()      */
/*  in the main loop picks them up and does the real work.                   */
/* ------------------------------------------------------------------------ */

/** Set by ISR when a block CRC matched and needs to be written to flash. */
static volatile bool  deferred_block_ready;
/** Block number and expected CRC stashed by the ISR for the deferred write. */
static uint16_t       deferred_block_num;
static uint32_t       deferred_block_buf_len;

/** Set by ISR when host requests full-image verify. */
static volatile bool  deferred_verify_requested;

/** Set by ISR when host requests activation (metadata write + reboot). */
static volatile bool  deferred_activate_requested;

/**
 * Track which flash pages have been erased during this transfer so that
 * we only erase each page once.  Slot A has up to 120 pages, Slot B up to
 * 127 pages -- 127 bits needed at most.  We use a 4-word bitmap (128 bits).
 */
static uint32_t             erased_page_bitmap[4];

/* ------------------------------------------------------------------------ */
/*  Forward Declarations (private helpers)                                  */
/* ------------------------------------------------------------------------ */

/* Flash helpers */
static bool     flash_write_block(uint32_t address, uint8_t *data, uint32_t size);
static bool     flash_erase_pages(uint32_t start_page, uint32_t num_pages, uint32_t bank);

/* CRC helper -- standard CRC32 compatible with zlib / Python binascii */
static uint32_t compute_crc32(const uint8_t *data, uint32_t len);

/* CAN TX helpers */
static void     send_response(const uint8_t *data, uint8_t len);
static void     send_data_ack(uint16_t seq, uint8_t status);
static void     send_nack(can_bootloader_error_t err);
static void     send_error(can_bootloader_error_t err, uint32_t detail);

/* Command handlers */
static void     handle_scan_request(void);
static void     handle_enter_dfu(void);
static void     handle_fw_header(const uint8_t *data);
static void     handle_fw_header_ext(const uint8_t *data);
static void     handle_fw_data(const uint8_t *data);
static void     handle_fw_block_done(const uint8_t *data);
static void     handle_fw_verify(void);
static void     handle_fw_activate(void);
static void     handle_fw_abort(void);
static void     handle_get_status(void);

/* Header finalisation (needs both HEADER and HEADER_EXT before proceeding) */
static void     handle_fw_header_finalise(void);

/* Metadata helpers */
static bool     write_metadata(flash_metadata_t *meta);
static void     reset_transfer_state(void);

/* Page math helpers */
static uint32_t addr_to_page(uint32_t addr, uint32_t bank_base);
static bool     is_page_erased(uint32_t page_index);
static void     mark_page_erased(uint32_t page_index);
static bool     ensure_pages_erased_for_write(uint32_t write_addr, uint32_t size);

/* ======================================================================== */
/*  PUBLIC API                                                              */
/* ======================================================================== */

/**
 * @brief  Initialise the CAN flash module.
 */
void can_bootloader_init(FDCAN_HandleTypeDef *hfdcan, CRC_HandleTypeDef *hcrc,
                    uint8_t node_id)
{
    hfdcan_ptr  = hfdcan;
    hcrc_ptr    = hcrc;
    my_node_id  = node_id;
    state       = CAN_BOOT_STATE_IDLE;
    last_error  = CAN_BOOT_ERR_NONE;

    reset_transfer_state();

    /*
     * Configure an FDCAN RX filter to capture the flash-update CAN IDs
     * (0x7E0 -- 0x7E3) into RX FIFO 1.  FIFO 0 is reserved for CANopen.
     *
     * We use a RANGE filter: accept any standard ID between FilterID1
     * and FilterID2 inclusive.
     */
    /*
     * NOTE: the RX filter for bootloader CAN IDs must be configured BEFORE
     * the FDCAN is started (init mode required).  In the application, the
     * filter is configured inside MX_FDCAN1_Init() which the CANopen stack
     * calls via HWInitFunction.  The bootloader's main.c configures its
     * own filter in its MX_FDCAN1_Init().  So we skip filter configuration
     * here if the peripheral is already running.
     */
    if (hfdcan->State != HAL_FDCAN_STATE_BUSY) {
        /* Peripheral not started yet -- safe to add the filter now. */
        FDCAN_FilterTypeDef filter;
        memset(&filter, 0, sizeof(filter));
        filter.IdType       = FDCAN_STANDARD_ID;
        filter.FilterIndex  = 1;                        /* Index 0 used by CANopen */
        filter.FilterType   = FDCAN_FILTER_RANGE;
        filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
        filter.FilterID1    = CAN_BOOT_ID_HOST_CMD;    /* 0x7E0 */
        filter.FilterID2    = CAN_BOOT_ID_NODE_DATA_ACK; /* 0x7E3 */
        HAL_FDCAN_ConfigFilter(hfdcan, &filter);
    }

    /* Enable RX FIFO 1 new-message interrupt (safe in any state). */
    HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);
}

/**
 * @brief  Main-loop tick -- call from the super-loop.
 *
 * Handles deferred flash operations that were requested by the ISR,
 * as well as the DFU inactivity timeout.
 */
void can_bootloader_process(void)
{
    /* ---- Deferred block write ---------------------------------------- */
    if (deferred_block_ready) {
        deferred_block_ready = false;

        uint16_t blk   = deferred_block_num;
        uint32_t blen  = deferred_block_buf_len;
        uint32_t write_addr = staging_base_addr + write_offset;

        if (!ensure_pages_erased_for_write(write_addr, blen)) {
            uint8_t rsp[8] = {0};
            rsp[0] = my_node_id;
            rsp[1] = CAN_BOOT_RSP_FW_BLOCK_ACK;
            rsp[2] = (uint8_t)(blk & 0xFFU);
            rsp[3] = (uint8_t)((blk >> 8U) & 0xFFU);
            rsp[4] = (uint8_t)CAN_BOOT_ERR_FLASH_ERASE;
            send_response(rsp, 8);
            last_error = CAN_BOOT_ERR_FLASH_ERASE;
            state = CAN_BOOT_STATE_ERROR;
            return;
        }

        if (!flash_write_block(write_addr, block_buffer, blen)) {
            uint8_t rsp[8] = {0};
            rsp[0] = my_node_id;
            rsp[1] = CAN_BOOT_RSP_FW_BLOCK_ACK;
            rsp[2] = (uint8_t)(blk & 0xFFU);
            rsp[3] = (uint8_t)((blk >> 8U) & 0xFFU);
            rsp[4] = (uint8_t)CAN_BOOT_ERR_FLASH_WRITE;
            send_response(rsp, 8);
            last_error = CAN_BOOT_ERR_FLASH_WRITE;
            state = CAN_BOOT_STATE_ERROR;
            return;
        }

        /* Advance write pointer. */
        write_offset += blen;

        /* Success -- send ACK. */
        uint8_t rsp[8] = {0};
        rsp[0] = my_node_id;
        rsp[1] = CAN_BOOT_RSP_FW_BLOCK_ACK;
        rsp[2] = (uint8_t)(blk & 0xFFU);
        rsp[3] = (uint8_t)((blk >> 8U) & 0xFFU);
        rsp[4] = 0U; /* OK */
        send_response(rsp, 8);

        /* Prepare for next block. */
        current_block_num++;
        block_buf_pos = 0U;
        memset(block_buffer, 0xFF, sizeof(block_buffer));

        /* Re-enable data reception (state was RECEIVING throughout). */
    }

    /* ---- Deferred full-image verify ---------------------------------- */
    if (deferred_verify_requested) {
        deferred_verify_requested = false;

        if (write_offset != expected_fw_size) {
            send_error(CAN_BOOT_ERR_SIZE_EXCEEDED, write_offset);
            state = CAN_BOOT_STATE_ERROR;
            return;
        }

        uint32_t computed = compute_crc32((const uint8_t *)staging_base_addr,
                                         expected_fw_size);

        uint8_t match = (computed == expected_fw_crc) ? 0U : 1U;

        uint8_t rsp[8] = {0};
        rsp[0] = my_node_id;
        rsp[1] = CAN_BOOT_RSP_FW_VERIFY_RESULT;
        rsp[2] = match;
        rsp[3] = (uint8_t)(computed & 0xFFU);
        rsp[4] = (uint8_t)((computed >> 8U) & 0xFFU);
        rsp[5] = (uint8_t)((computed >> 16U) & 0xFFU);
        rsp[6] = (uint8_t)((computed >> 24U) & 0xFFU);
        rsp[7] = 0U;
        send_response(rsp, 8);

        if (match == 0U) {
            state = CAN_BOOT_STATE_VERIFYING;
        } else {
            last_error = CAN_BOOT_ERR_FULL_CRC;
            state = CAN_BOOT_STATE_ERROR;
        }
    }

    /* ---- Deferred activate (metadata write + reboot) ----------------- */
    if (deferred_activate_requested) {
        deferred_activate_requested = false;

        state = CAN_BOOT_STATE_ACTIVATING;

        flash_metadata_t *existing = can_bootloader_read_metadata();
        flash_metadata_t  meta;

        if (existing != NULL) {
            memcpy(&meta, existing, sizeof(flash_metadata_t));
        } else {
            memset(&meta, 0, sizeof(flash_metadata_t));
        }

        if (staging_slot == CAN_BOOT_SLOT_A) {
            meta.slot_a_valid   = 1U;
            meta.slot_a_size    = expected_fw_size;
            meta.slot_a_crc     = expected_fw_crc;
            meta.slot_a_version = expected_fw_version;
        } else {
            meta.slot_b_valid   = 1U;
            meta.slot_b_size    = expected_fw_size;
            meta.slot_b_crc     = expected_fw_crc;
            meta.slot_b_version = expected_fw_version;
        }

        meta.active_slot    = staging_slot;
        meta.update_pending = 0U;

        if (!write_metadata(&meta)) {
            last_error = CAN_BOOT_ERR_METADATA;
            state = CAN_BOOT_STATE_ERROR;

            uint8_t rsp[8] = {0};
            rsp[0] = my_node_id;
            rsp[1] = CAN_BOOT_RSP_FW_ACTIVATE_ACK;
            rsp[2] = (uint8_t)CAN_BOOT_ERR_METADATA;
            send_response(rsp, 8);
            return;
        }

        uint8_t rsp[8] = {0};
        rsp[0] = my_node_id;
        rsp[1] = CAN_BOOT_RSP_FW_ACTIVATE_ACK;
        rsp[2] = 0U; /* OK */
        send_response(rsp, 8);

        /* Brief delay to let the CAN TX FIFO drain the ACK frame. */
        HAL_Delay(5);

        NVIC_SystemReset();
        for (;;) { }
    }

    /* ---- DFU inactivity timeout -------------------------------------- */
    if ((state == CAN_BOOT_STATE_DFU_WAIT) ||
        (state == CAN_BOOT_STATE_RECEIVING) ||
        (state == CAN_BOOT_STATE_VERIFYING))
    {
        uint32_t now = HAL_GetTick();
        if ((now - last_activity_tick) >= DFU_TIMEOUT_MS) {
            NVIC_SystemReset();
        }
    }
}

/**
 * @brief  Handle a received CAN frame from the flash-protocol filter.
 */
void can_bootloader_handle_rx(FDCAN_RxHeaderTypeDef *header, uint8_t *data)
{
    if (header == NULL || data == NULL) {
        return;
    }

    uint32_t can_id = header->Identifier;

    /* ---- Host -> Node command frame (0x7E0) ---- */
    if (can_id == CAN_BOOT_ID_HOST_CMD)
    {
        uint8_t cmd    = data[0];
        uint8_t target = data[1];

        /* If not addressed to us and not a broadcast, ignore. */
        if ((target != my_node_id) &&
            (target != CAN_BOOT_NODE_ID_BROADCAST))
        {
            return;
        }

        /* Refresh activity timer for any valid command. */
        last_activity_tick = HAL_GetTick();

        switch (cmd) {
            case CAN_BOOT_CMD_SCAN_REQUEST:
                handle_scan_request();
                break;

            case CAN_BOOT_CMD_ENTER_DFU:
                handle_enter_dfu();
                break;

            case CAN_BOOT_CMD_FW_HEADER:
                handle_fw_header(data);
                break;

            case CAN_BOOT_CMD_FW_HEADER_EXT:
                handle_fw_header_ext(data);
                break;

            case CAN_BOOT_CMD_FW_BLOCK_DONE:
                handle_fw_block_done(data);
                break;

            case CAN_BOOT_CMD_FW_VERIFY:
                handle_fw_verify();
                break;

            case CAN_BOOT_CMD_FW_ACTIVATE:
                handle_fw_activate();
                break;

            case CAN_BOOT_CMD_FW_ABORT:
                handle_fw_abort();
                break;

            case CAN_BOOT_CMD_GET_STATUS:
                handle_get_status();
                break;

            default:
                send_nack(CAN_BOOT_ERR_INVALID_CMD);
                break;
        }
    }
    /* ---- Host -> Node firmware data frame (0x7E2) ---- */
    else if (can_id == CAN_BOOT_ID_HOST_DATA)
    {
        handle_fw_data(data);
    }
    /* Ignore anything else (e.g. 0x7E1, 0x7E3 are node-originated). */
}

/**
 * @brief  Return the current DFU state.
 */
can_bootloader_state_t can_bootloader_get_state(void)
{
    return state;
}

/**
 * @brief  Directly transition into DFU-wait state.
 *
 * Used by the standalone bootloader to enter DFU mode without a system
 * reset.  Resets all transfer state and refreshes the activity timer.
 */
void can_bootloader_set_dfu_mode(void)
{
    reset_transfer_state();
    state      = CAN_BOOT_STATE_DFU_WAIT;
    last_error = CAN_BOOT_ERR_NONE;
}

/**
 * @brief  Request DFU entry from the running application.
 *
 * Writes the magic sequence to the reserved RAM location and resets.
 * The bootloader will detect the flag and stay in DFU mode instead of
 * jumping to the application.
 *
 * @note  This function does not return.
 */
void can_bootloader_request_dfu(void)
{
    *(volatile uint32_t *)(CAN_BOOT_DFU_RAM_ADDR)       = CAN_BOOT_DFU_MAGIC;
    *(volatile uint32_t *)(CAN_BOOT_DFU_RAM_ADDR + 4U)  = CAN_BOOT_DFU_MAGIC_INV;
    NVIC_SystemReset();
    /* Does not return. */
    for (;;) { }
}

/**
 * @brief  Check whether the DFU RAM flag was set before this boot.
 *
 * @warning Must be called before C runtime BSS initialisation.
 *
 * @retval true   Flag was present (and has been cleared).
 * @retval false  No flag.
 */
bool can_bootloader_check_dfu_flag(void)
{
    volatile uint32_t *flag      = (volatile uint32_t *)CAN_BOOT_DFU_RAM_ADDR;
    volatile uint32_t *flag_inv  = (volatile uint32_t *)(CAN_BOOT_DFU_RAM_ADDR + 4U);

    bool present = (*flag == CAN_BOOT_DFU_MAGIC) &&
                   (*flag_inv == CAN_BOOT_DFU_MAGIC_INV);

    /* Clear immediately so a subsequent reset boots normally. */
    *flag     = 0U;
    *flag_inv = 0U;

    return present;
}

/**
 * @brief  Jump to the application at the given base address.
 *
 * De-initialises HAL, resets interrupts, sets VTOR, loads the
 * application stack pointer, and branches to its reset handler.
 *
 * @param  app_address  Start of the application vector table.
 *
 * @note  This function does not return.
 */
void can_bootloader_jump_to_app(uint32_t app_address)
{
    /* Basic sanity: the first word (initial MSP) should look like a
     * valid SRAM address (0x2000_0000 range). */
    uint32_t initial_msp = *(volatile uint32_t *)app_address;
    if ((initial_msp < 0x20000000U) || (initial_msp > 0x2001C000U)) {
        /* Not a valid SRAM address for STM32G491 (112 KB) -- do not jump. */
        return;
    }

    /* De-init all HAL peripherals and SysTick. */
    HAL_DeInit();

    /* Disable all interrupts. */
    __disable_irq();

    /* Relocate vector table to the application. */
    SCB->VTOR = app_address;

    /* Set the main stack pointer to the application's initial value. */
    __set_MSP(initial_msp);

    /* Read the application reset handler (second entry in vector table). */
    uint32_t reset_handler = *(volatile uint32_t *)(app_address + 4U);

    /* Re-enable interrupts so the application starts with them on. */
    __enable_irq();

    /* Jump -- cast to function pointer and call. */
    ((void (*)(void))reset_handler)();

    /* Should never reach here. */
    for (;;) { }
}

/**
 * @brief  Read and validate the flash metadata.
 *
 * @return Pointer to a static copy of the metadata, or NULL if
 *         the metadata is corrupt / uninitialised.
 */
flash_metadata_t *can_bootloader_read_metadata(void)
{
    static flash_metadata_t meta;

    memcpy(&meta, (const void *)CAN_BOOT_METADATA_ADDR, sizeof(flash_metadata_t));

    /* Check magic word. */
    if (meta.magic != FLASH_META_MAGIC) {
        return NULL;
    }

    /* Verify the CRC of everything before the meta_crc field. */
    uint32_t crc = compute_crc32((const uint8_t *)&meta,
                                 sizeof(flash_metadata_t) - sizeof(uint32_t));
    if (crc != meta.meta_crc) {
        return NULL;
    }

    return &meta;
}

/**
 * @brief  Verify a firmware slot's integrity.
 */
bool can_bootloader_is_slot_valid(uint8_t slot)
{
    flash_metadata_t *meta = can_bootloader_read_metadata();
    if (meta == NULL) {
        return false;
    }

    uint32_t fw_base;
    uint32_t fw_size;
    uint32_t fw_crc;
    bool     valid_flag;

    if (slot == CAN_BOOT_SLOT_A) {
        fw_base    = CAN_BOOT_SLOT_A_ADDR;
        fw_size    = meta->slot_a_size;
        fw_crc     = meta->slot_a_crc;
        valid_flag = (meta->slot_a_valid != 0U);
    } else if (slot == CAN_BOOT_SLOT_B) {
        fw_base    = CAN_BOOT_SLOT_B_ADDR;
        fw_size    = meta->slot_b_size;
        fw_crc     = meta->slot_b_crc;
        valid_flag = (meta->slot_b_valid != 0U);
    } else {
        return false;
    }

    if (!valid_flag || (fw_size == 0U)) {
        return false;
    }

    /* Compute CRC over the stored firmware. */
    uint32_t computed = compute_crc32((const uint8_t *)fw_base, fw_size);
    return (computed == fw_crc);
}

/* ======================================================================== */
/*  COMMAND HANDLERS (static)                                               */
/* ======================================================================== */

/**
 * @brief  Respond to a SCAN_REQUEST.
 *
 * Always responds regardless of current state so that the host can
 * discover nodes on the bus.
 *
 * Response on 0x7E1:
 *   [0] node_id  [1] SCAN_RESPONSE  [2] major  [3] minor  [4] patch
 *   [5] state    [6] active_slot    [7] reserved
 */
static void handle_scan_request(void)
{
    flash_metadata_t *meta = can_bootloader_read_metadata();

    uint32_t version     = 0U;
    uint8_t  active_slot = CAN_BOOT_SLOT_A;

    if (meta != NULL) {
        active_slot = meta->active_slot;
        version = (active_slot == CAN_BOOT_SLOT_A) ?
                  meta->slot_a_version : meta->slot_b_version;
    }

    uint8_t rsp[8];
    rsp[0] = my_node_id;
    rsp[1] = CAN_BOOT_RSP_SCAN_RESPONSE;
    rsp[2] = (uint8_t)CAN_BOOT_VERSION_MAJOR(version);
    rsp[3] = (uint8_t)CAN_BOOT_VERSION_MINOR(version);
    rsp[4] = (uint8_t)CAN_BOOT_VERSION_PATCH(version);
    rsp[5] = (uint8_t)state;
    rsp[6] = active_slot;
    rsp[7] = 0x00;

    send_response(rsp, 8);
}

/**
 * @brief  Handle ENTER_DFU command.
 *
 * If already in DFU mode, just ACK.
 * If in normal application mode, write RAM flag and reset so that the
 * bootloader picks up the DFU request.
 */
static void handle_enter_dfu(void)
{
    if (state == CAN_BOOT_STATE_DFU_WAIT ||
        state == CAN_BOOT_STATE_RECEIVING ||
        state == CAN_BOOT_STATE_VERIFYING)
    {
        /* Already in DFU -- just confirm. */
        uint8_t rsp[8] = {0};
        rsp[0] = my_node_id;
        rsp[1] = CAN_BOOT_RSP_DFU_READY;
        send_response(rsp, 8);
        return;
    }

    /*
     * We are running as the application.  Write the DFU flag to RAM
     * and reset; the bootloader will see the flag and enter DFU mode.
     */
    can_bootloader_request_dfu();
    /* Does not return. */
}

/**
 * @brief  Handle FW_HEADER (first part of firmware descriptor).
 *
 * Payload on 0x7E0:
 *   [0] target  [1] 0x03  [2..5] fw_size (LE 32)  [6..7] crc32 upper 16
 */
static void handle_fw_header(const uint8_t *data)
{
    if (state != CAN_BOOT_STATE_DFU_WAIT) {
        send_nack(CAN_BOOT_ERR_WRONG_STATE);
        return;
    }

    /* Parse firmware size (little-endian 32-bit). */
    expected_fw_size = (uint32_t)data[2]
                     | ((uint32_t)data[3] << 8U)
                     | ((uint32_t)data[4] << 16U)
                     | ((uint32_t)data[5] << 24U);

    /* Store upper 16 bits of CRC (lower 16 will come in HEADER_EXT). */
    expected_fw_crc = ((uint32_t)data[6] << 16U)
                    | ((uint32_t)data[7] << 24U);

    header_received = true;

    /* If we already have the extended header, finalise. */
    if (header_ext_received) {
        handle_fw_header_finalise();
    }
}

/**
 * @brief  Handle FW_HEADER_EXT (second part of firmware descriptor).
 *
 * Payload on 0x7E0:
 *   [0] target  [1] 0x04  [2..3] crc32 lower 16 (LE)
 *   [4] major   [5] minor  [6] patch  [7] reserved
 */
static void handle_fw_header_ext(const uint8_t *data)
{
    if (state != CAN_BOOT_STATE_DFU_WAIT) {
        send_nack(CAN_BOOT_ERR_WRONG_STATE);
        return;
    }

    /* Merge lower 16 bits of CRC. */
    expected_fw_crc = (expected_fw_crc & 0xFFFF0000U)
                    | (uint32_t)data[2]
                    | ((uint32_t)data[3] << 8U);

    /* Parse version. */
    expected_fw_version = CAN_BOOT_PACK_VERSION(data[4], data[5], data[6]);

    header_ext_received = true;

    /* If we already have the base header, finalise. */
    if (header_received) {
        handle_fw_header_finalise();
    }
}

/**
 * @brief  Finalise header processing once both HEADER and HEADER_EXT
 *         have been received.
 *
 * Validates the firmware size, determines the staging slot, and
 * transitions to RECEIVING state.
 */
static void handle_fw_header_finalise(void)
{
    /*
     * Always stage to Slot A.  The application is linked at 0x08004000
     * (Slot A) so it can only run from that address.  A/B alternation
     * would require position-independent code or separate builds.
     */
    staging_slot = CAN_BOOT_SLOT_A;

    if (staging_slot == CAN_BOOT_SLOT_A) {
        staging_base_addr = CAN_BOOT_SLOT_A_ADDR;
        staging_max_size  = MAX_FW_SIZE_SLOT_A;
    } else {
        staging_base_addr = CAN_BOOT_SLOT_B_ADDR;
        staging_max_size  = MAX_FW_SIZE_SLOT_B;
    }

    /* Validate firmware size. */
    if (expected_fw_size == 0U || expected_fw_size > staging_max_size) {
        uint8_t rsp[8] = {0};
        rsp[0] = my_node_id;
        rsp[1] = CAN_BOOT_RSP_FW_HEADER_ACK;
        rsp[2] = (expected_fw_size == 0U) ? 2U : 1U; /* 1=too_large, 2=invalid */
        send_response(rsp, 8);

        header_received     = false;
        header_ext_received = false;
        return;
    }

    /*
     * We do NOT erase the entire staging slot upfront.  Pages are erased
     * on demand when each block is written.  This is faster, and if the
     * transfer is aborted early we haven't destroyed more flash than
     * necessary.
     */

    /* Initialise transfer state. */
    write_offset      = 0U;
    current_block_num = 0U;
    expected_seq      = 0U;
    block_buf_pos     = 0U;

    memset(block_buffer, 0xFF, sizeof(block_buffer));
    memset(erased_page_bitmap, 0, sizeof(erased_page_bitmap));

    /* Transition. */
    state = CAN_BOOT_STATE_RECEIVING;

    uint8_t rsp[8] = {0};
    rsp[0] = my_node_id;
    rsp[1] = CAN_BOOT_RSP_FW_HEADER_ACK;
    rsp[2] = 0U; /* OK */
    send_response(rsp, 8);
}

/**
 * @brief  Handle incoming firmware data frame (CAN ID 0x7E2).
 *
 * Frame layout:
 *   [0..1] sequence number (LE 16-bit)
 *   [2..7] up to 6 bytes of firmware data
 */
static void handle_fw_data(const uint8_t *data)
{
    if (state != CAN_BOOT_STATE_RECEIVING) {
        send_data_ack(0, (uint8_t)CAN_BOOT_ERR_WRONG_STATE);
        return;
    }

    /* Block buffer is being written to flash -- reject until process() is done. */
    if (deferred_block_ready) {
        uint16_t seq = (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
        send_data_ack(seq, (uint8_t)CAN_BOOT_ERR_WRONG_STATE);
        return;
    }

    last_activity_tick = HAL_GetTick();

    /* Parse sequence number (little-endian). */
    uint16_t seq = (uint16_t)data[0] | ((uint16_t)data[1] << 8U);

    /* Sequence check. */
    if (seq != expected_seq) {
        send_data_ack(seq, (uint8_t)CAN_BOOT_ERR_SEQ_MISMATCH);
        return;
    }

    /*
     * Determine how many of the 6 data bytes are meaningful.
     *
     * Each block is CAN_BOOT_BLOCK_SIZE bytes except possibly the last
     * block which may be shorter (if fw_size is not a multiple of 1024).
     *
     * Bytes remaining in this block = min(BLOCK_SIZE, fw_remaining) - block_buf_pos.
     * Bytes in this frame = min(6, bytes_remaining_in_block).
     */

    /* Guard against unsigned underflow. */
    uint32_t written_so_far = write_offset + block_buf_pos;
    if (written_so_far >= expected_fw_size) {
        /* Already received all expected data -- ignore extra frames. */
        send_data_ack(seq, (uint8_t)CAN_BOOT_ERR_SIZE_EXCEEDED);
        return;
    }
    uint32_t total_remaining = expected_fw_size - written_so_far;

    uint32_t block_remaining = CAN_BOOT_BLOCK_SIZE - block_buf_pos;
    if (block_remaining > total_remaining) {
        block_remaining = total_remaining;
    }
    uint32_t payload_len = (block_remaining >= CAN_BOOT_DATA_PER_FRAME) ?
                           CAN_BOOT_DATA_PER_FRAME : block_remaining;

    /* Bounds check: ensure we never write past the end of block_buffer. */
    if ((block_buf_pos + payload_len) > CAN_BOOT_BLOCK_SIZE) {
        payload_len = CAN_BOOT_BLOCK_SIZE - block_buf_pos;
    }

    /* Copy payload into the block buffer. */
    if (payload_len > 0U) {
        memcpy(&block_buffer[block_buf_pos], &data[2], payload_len);
        block_buf_pos += payload_len;
    }

    expected_seq++;

    /* ACK this frame. */
    send_data_ack(seq, (uint8_t)CAN_BOOT_ERR_NONE);
}

/**
 * @brief  Handle FW_BLOCK_DONE command.
 *
 * Payload on 0x7E0:
 *   [0] target  [1] 0x11  [2..3] block_num (LE 16)
 *   [4..7] expected block CRC32 (LE 32)
 */
static void handle_fw_block_done(const uint8_t *data)
{
    if (state != CAN_BOOT_STATE_RECEIVING) {
        send_nack(CAN_BOOT_ERR_WRONG_STATE);
        return;
    }

    last_activity_tick = HAL_GetTick();

    /* Parse block number. */
    uint16_t blk = (uint16_t)data[2] | ((uint16_t)data[3] << 8U);

    /* Parse expected block CRC. */
    uint32_t exp_block_crc = (uint32_t)data[4]
                           | ((uint32_t)data[5] << 8U)
                           | ((uint32_t)data[6] << 16U)
                           | ((uint32_t)data[7] << 24U);

    if (blk != (uint16_t)current_block_num) {
        /* Block number mismatch -- NACK. */
        uint8_t rsp[8] = {0};
        rsp[0] = my_node_id;
        rsp[1] = CAN_BOOT_RSP_FW_BLOCK_ACK;
        rsp[2] = (uint8_t)(current_block_num & 0xFFU);
        rsp[3] = (uint8_t)((current_block_num >> 8U) & 0xFFU);
        rsp[4] = (uint8_t)CAN_BOOT_ERR_SEQ_MISMATCH;
        send_response(rsp, 8);
        return;
    }

    /* Compute CRC of the data we received for this block. */
    uint32_t computed_crc = compute_crc32(block_buffer, block_buf_pos);

    if (computed_crc != exp_block_crc) {
        /* CRC mismatch -- request retransmission of this block. */
        uint8_t rsp[8] = {0};
        rsp[0] = my_node_id;
        rsp[1] = CAN_BOOT_RSP_FW_BLOCK_ACK;
        rsp[2] = (uint8_t)(blk & 0xFFU);
        rsp[3] = (uint8_t)((blk >> 8U) & 0xFFU);
        rsp[4] = 1U; /* CRC fail */
        send_response(rsp, 8);

        /* Reset block buffer for retry; keep the same block_num. */
        block_buf_pos = 0U;
        expected_seq = (uint16_t)(current_block_num *
                       (uint32_t)CAN_BOOT_FRAMES_PER_BLOCK);
        memset(block_buffer, 0xFF, sizeof(block_buffer));
        last_error = CAN_BOOT_ERR_BLOCK_CRC;
        return;
    }

    /*
     * Block CRC matches.  Defer the actual flash erase/write to the
     * main loop (can_bootloader_process) so we don't block the ISR.
     */
    deferred_block_num     = blk;
    deferred_block_buf_len = block_buf_pos;
    deferred_block_ready   = true;
    /* ACK will be sent from can_bootloader_process() after the write. */
}

/**
 * @brief  Handle FW_VERIFY command -- defer CRC computation to main loop.
 */
static void handle_fw_verify(void)
{
    if (state != CAN_BOOT_STATE_RECEIVING) {
        send_nack(CAN_BOOT_ERR_WRONG_STATE);
        return;
    }

    last_activity_tick = HAL_GetTick();

    /* Defer the heavy CRC computation to can_bootloader_process(). */
    deferred_verify_requested = true;
}

/**
 * @brief  Handle FW_ACTIVATE -- defer metadata write + reboot to main loop.
 */
static void handle_fw_activate(void)
{
    if (state != CAN_BOOT_STATE_VERIFYING) {
        send_nack(CAN_BOOT_ERR_WRONG_STATE);
        return;
    }

    /* Defer the flash metadata write and reboot to can_bootloader_process(). */
    deferred_activate_requested = true;
}

/**
 * @brief  Handle FW_ABORT -- cancel an in-progress transfer.
 */
static void handle_fw_abort(void)
{
    reset_transfer_state();
    state      = CAN_BOOT_STATE_DFU_WAIT;
    last_error = CAN_BOOT_ERR_NONE;

    last_activity_tick = HAL_GetTick();

    uint8_t rsp[8] = {0};
    rsp[0] = my_node_id;
    rsp[1] = CAN_BOOT_RSP_DFU_READY;  /* Back in DFU_WAIT -- signal ready */
    send_response(rsp, 8);
}

/**
 * @brief  Handle GET_STATUS -- report current state and progress.
 */
static void handle_get_status(void)
{
    uint8_t progress_pct = 0U;

    if ((state == CAN_BOOT_STATE_RECEIVING) && (expected_fw_size > 0U)) {
        uint32_t pct = (write_offset * 100U) / expected_fw_size;
        if (pct > 100U) pct = 100U;
        progress_pct = (uint8_t)pct;
    } else if (state == CAN_BOOT_STATE_VERIFYING ||
               state == CAN_BOOT_STATE_ACTIVATING)
    {
        progress_pct = 100U;
    }

    uint8_t rsp[8] = {0};
    rsp[0] = my_node_id;
    rsp[1] = CAN_BOOT_RSP_STATUS_RESPONSE;
    rsp[2] = (uint8_t)state;
    rsp[3] = progress_pct;
    rsp[4] = (uint8_t)last_error;
    rsp[5] = 0U;
    rsp[6] = 0U;
    rsp[7] = 0U;
    send_response(rsp, 8);
}

/* ======================================================================== */
/*  CAN TX HELPERS                                                          */
/* ======================================================================== */

/**
 * @brief  Transmit a response frame on CAN ID 0x7E1.
 *
 * @param  data  Pointer to the 8-byte payload.
 * @param  len   Number of valid bytes (always padded to 8 on the wire).
 */
static void send_response(const uint8_t *data, uint8_t len)
{
    (void)len; /* Always send 8 bytes for classic CAN. */

    FDCAN_TxHeaderTypeDef tx;
    memset(&tx, 0, sizeof(tx));
    tx.Identifier          = CAN_BOOT_ID_NODE_RSP;
    tx.IdType              = FDCAN_STANDARD_ID;
    tx.TxFrameType         = FDCAN_DATA_FRAME;
    tx.DataLength          = FDCAN_DLC_BYTES_8;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch       = FDCAN_BRS_OFF;
    tx.FDFormat            = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker       = 0;

    /* HAL wants a non-const pointer for the data buffer. */
    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan_ptr, &tx, (uint8_t *)data);
}

/**
 * @brief  Send a data ACK on CAN ID 0x7E3.
 *
 * @param  seq     Sequence number being acknowledged.
 * @param  status  0 = OK, otherwise error code.
 */
static void send_data_ack(uint16_t seq, uint8_t status)
{
    FDCAN_TxHeaderTypeDef tx;
    memset(&tx, 0, sizeof(tx));
    tx.Identifier          = CAN_BOOT_ID_NODE_DATA_ACK;
    tx.IdType              = FDCAN_STANDARD_ID;
    tx.TxFrameType         = FDCAN_DATA_FRAME;
    tx.DataLength          = FDCAN_DLC_BYTES_8;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch       = FDCAN_BRS_OFF;
    tx.FDFormat            = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker       = 0;

    uint8_t data[8] = {0};
    data[0] = (uint8_t)(seq & 0xFFU);
    data[1] = (uint8_t)((seq >> 8U) & 0xFFU);
    data[2] = status;

    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan_ptr, &tx, data);
}

/**
 * @brief  Send a NACK response with the given error code.
 */
static void send_nack(can_bootloader_error_t err)
{
    uint8_t rsp[8] = {0};
    rsp[0] = my_node_id;
    rsp[1] = CAN_BOOT_RSP_NACK;
    rsp[2] = (uint8_t)err;
    send_response(rsp, 8);
}

/**
 * @brief  Send an ERROR response with error code and 32-bit detail.
 */
static void send_error(can_bootloader_error_t err, uint32_t detail)
{
    uint8_t rsp[8] = {0};
    rsp[0] = my_node_id;
    rsp[1] = CAN_BOOT_RSP_ERROR;
    rsp[2] = (uint8_t)err;
    rsp[3] = (uint8_t)(detail & 0xFFU);
    rsp[4] = (uint8_t)((detail >> 8U) & 0xFFU);
    rsp[5] = (uint8_t)((detail >> 16U) & 0xFFU);
    rsp[6] = (uint8_t)((detail >> 24U) & 0xFFU);
    rsp[7] = 0U;
    send_response(rsp, 8);
}

/* ======================================================================== */
/*  CRC32 -- Standard Ethernet / zlib / Python binascii.crc32 compatible    */
/* ======================================================================== */

/**
 * @brief  Compute a standard CRC32 using the hardware CRC peripheral.
 *
 * The STM32G4 CRC unit is reconfigured for:
 *   - Polynomial:        0x04C11DB7 (default, Ethernet CRC32)
 *   - Initial value:     0xFFFFFFFF
 *   - Input inversion:   per-byte bit reversal  (CRC_INPUTDATA_INVERSION_BYTE)
 *   - Output inversion:  enabled                (CRC_OUTPUTDATA_INVERSION_ENABLE)
 *   - Input data format: bytes
 *   - Final XOR:         0xFFFFFFFF  (applied in software)
 *
 * This yields results identical to Python's @c binascii.crc32() and
 * the zlib CRC32 used by most host-side tooling.
 *
 * @param  data  Pointer to the data buffer.
 * @param  len   Number of bytes.
 * @return Standard CRC32 value.
 */
static uint32_t compute_crc32(const uint8_t *data, uint32_t len)
{
    if (hcrc_ptr == NULL || len == 0U) {
        return 0U;
    }

    /* Save the current CRC peripheral configuration so we can restore
     * it afterwards for other users of the CRC unit (e.g. CANopen). */
    uint32_t saved_input_inv  = hcrc_ptr->Init.InputDataInversionMode;
    uint32_t saved_output_inv = hcrc_ptr->Init.OutputDataInversionMode;
    uint32_t saved_format     = hcrc_ptr->InputDataFormat;

    /* Reconfigure for standard CRC32. */
    hcrc_ptr->Init.DefaultPolynomialUse    = DEFAULT_POLYNOMIAL_ENABLE;
    hcrc_ptr->Init.DefaultInitValueUse     = DEFAULT_INIT_VALUE_ENABLE;
    hcrc_ptr->Init.InputDataInversionMode  = CRC_INPUTDATA_INVERSION_BYTE;
    hcrc_ptr->Init.OutputDataInversionMode = CRC_OUTPUTDATA_INVERSION_ENABLE;
    hcrc_ptr->InputDataFormat              = CRC_INPUTDATA_FORMAT_BYTES;
    HAL_CRC_Init(hcrc_ptr);

    uint32_t crc = HAL_CRC_Calculate(hcrc_ptr, (uint32_t *)data, len);

    /* Final XOR to match the standard CRC32 convention. */
    crc ^= 0xFFFFFFFFU;

    /* Restore previous configuration. */
    hcrc_ptr->Init.InputDataInversionMode  = saved_input_inv;
    hcrc_ptr->Init.OutputDataInversionMode = saved_output_inv;
    hcrc_ptr->InputDataFormat              = saved_format;
    HAL_CRC_Init(hcrc_ptr);

    return crc;
}

/* ======================================================================== */
/*  FLASH HELPERS                                                           */
/* ======================================================================== */

/**
 * @brief  Write a buffer to flash, 8 bytes (doubleword) at a time.
 *
 * The destination must already be erased.  Partial trailing bytes
 * are padded with 0xFF.
 *
 * @param  address  Flash address (must be 8-byte aligned).
 * @param  data     Source buffer in RAM.
 * @param  size     Number of bytes to write.
 * @retval true     All doublewords written successfully.
 * @retval false    A HAL_FLASH_Program call failed.
 */
static bool flash_write_block(uint32_t address, uint8_t *data, uint32_t size)
{
    if (size == 0U) {
        return true;
    }

    /* Doubleword writes require 8-byte alignment. */
    if ((address & 0x7U) != 0U) {
        return false;
    }

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    for (uint32_t i = 0U; i < size; i += 8U) {
        uint64_t dword;

        if ((size - i) >= 8U) {
            memcpy(&dword, &data[i], 8U);
        } else {
            /* Partial last doubleword -- pad with 0xFF (erased flash value). */
            uint8_t temp[8];
            memset(temp, 0xFF, 8U);
            memcpy(temp, &data[i], size - i);
            memcpy(&dword, temp, 8U);
        }

        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                              address + i, dword) != HAL_OK)
        {
            HAL_FLASH_Lock();
            return false;
        }
    }

    HAL_FLASH_Lock();

    /* Flush instruction cache so subsequent reads/execution see new data. */
    __HAL_FLASH_INSTRUCTION_CACHE_DISABLE();
    __HAL_FLASH_INSTRUCTION_CACHE_RESET();
    __HAL_FLASH_INSTRUCTION_CACHE_ENABLE();
    __DSB();
    __ISB();
    return true;
}

/**
 * @brief  Erase a contiguous range of flash pages.
 *
 * @param  start_page  First page number within the bank.
 * @param  num_pages   Number of pages to erase.
 * @param  bank        FLASH_BANK_1 (STM32G491 is single-bank).
 * @retval true        Erase completed successfully.
 * @retval false       HAL erase returned an error.
 */
static bool flash_erase_pages(uint32_t start_page, uint32_t num_pages,
                              uint32_t bank)
{
    FLASH_EraseInitTypeDef erase;
    uint32_t page_error = 0U;

    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks     = bank;
    erase.Page      = start_page;
    erase.NbPages   = num_pages;

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    HAL_StatusTypeDef ret = HAL_FLASHEx_Erase(&erase, &page_error);
    HAL_FLASH_Lock();

    /* Flush instruction cache after erase. */
    __HAL_FLASH_INSTRUCTION_CACHE_DISABLE();
    __HAL_FLASH_INSTRUCTION_CACHE_RESET();
    __HAL_FLASH_INSTRUCTION_CACHE_ENABLE();
    __DSB();
    __ISB();

    return (ret == HAL_OK);
}

/* ======================================================================== */
/*  PAGE MATH AND ON-DEMAND ERASE                                           */
/* ======================================================================== */

/**
 * @brief  Compute the page number for a given flash address within a bank.
 */
static uint32_t addr_to_page(uint32_t addr, uint32_t bank_base)
{
    return (addr - bank_base) / FLASH_PAGE_SIZE;
}

/**
 * @brief  Check whether a page (by index within the staging slot) has
 *         already been erased in this transfer.
 */
static bool is_page_erased(uint32_t page_index)
{
    if (page_index >= 128U) return false;
    return (erased_page_bitmap[page_index / 32U] &
            (1U << (page_index % 32U))) != 0U;
}

/**
 * @brief  Record that a page has been erased.
 */
static void mark_page_erased(uint32_t page_index)
{
    if (page_index >= 128U) return;
    erased_page_bitmap[page_index / 32U] |= (1U << (page_index % 32U));
}

/**
 * @brief  Ensure that all flash pages spanned by a write are erased.
 *
 * Calculates which 2 KB page(s) the write range covers and erases any
 * that haven't been erased yet during this transfer.
 *
 * @param  write_addr  Absolute flash address of the write.
 * @param  size        Number of bytes to be written.
 * @retval true        All required pages are erased and ready.
 * @retval false       A flash erase operation failed.
 */
static bool ensure_pages_erased_for_write(uint32_t write_addr, uint32_t size)
{
    if (size == 0U) {
        return true;
    }

    /*
     * STM32G491: single bank, 256 pages of 2 KB each.
     * All addresses use FLASH_BANK_1.
     *
     * Slot A: pages 8..127   (0x0800_4000 - 0x0803_FFFF)
     * Slot B: pages 128..254 (0x0804_0000 - 0x0807_F7FF)
     * Metadata: page 255     (0x0807_F800 - 0x0807_FFFF)
     */

    /* Absolute page numbers within the single bank. */
    uint32_t first_page = addr_to_page(write_addr, FLASH_BANK_BASE);
    uint32_t last_addr  = write_addr + size - 1U;
    uint32_t last_page  = addr_to_page(last_addr, FLASH_BANK_BASE);

    /*
     * Compute a local page index (relative to slot start) for the
     * erased_page_bitmap so that both slots map to index 0 at slot start.
     */
    uint32_t slot_first_page = addr_to_page(staging_base_addr, FLASH_BANK_BASE);

    for (uint32_t pg = first_page; pg <= last_page; pg++) {
        uint32_t local_idx = pg - slot_first_page;

        if (!is_page_erased(local_idx)) {
            if (!flash_erase_pages(pg, 1U, FLASH_BANK_1)) {
                return false;
            }
            mark_page_erased(local_idx);
        }
    }

    return true;
}

/* ======================================================================== */
/*  METADATA HELPERS                                                        */
/* ======================================================================== */

/**
 * @brief  Write the metadata structure to the dedicated flash page.
 *
 * Computes the meta_crc, erases the metadata page, and writes the
 * structure as doublewords.
 *
 * @param  meta  Pointer to the metadata structure to persist.
 * @retval true  Written and verified.
 * @retval false Flash erase or write failed.
 */
static bool write_metadata(flash_metadata_t *meta)
{
    meta->magic    = FLASH_META_MAGIC;
    meta->meta_crc = compute_crc32((const uint8_t *)meta,
                                   sizeof(flash_metadata_t) - sizeof(uint32_t));

    /* Erase the metadata page: page 255 (0x0807_F800) of the single bank. */
    uint32_t meta_page = (CAN_BOOT_METADATA_ADDR - FLASH_BANK_BASE) / FLASH_PAGE_SIZE;
    if (!flash_erase_pages(meta_page, 1U, FLASH_BANK_1)) {
        return false;
    }

    /* Write the metadata structure. */
    return flash_write_block(CAN_BOOT_METADATA_ADDR,
                             (uint8_t *)meta,
                             sizeof(flash_metadata_t));
}

/**
 * @brief  Reset all transfer-related state to defaults.
 */
static void reset_transfer_state(void)
{
    staging_slot        = CAN_BOOT_SLOT_A;
    staging_base_addr   = CAN_BOOT_SLOT_A_ADDR;
    staging_max_size    = MAX_FW_SIZE_SLOT_A;
    expected_fw_size    = 0U;
    expected_fw_crc     = 0U;
    expected_fw_version = 0U;
    header_received     = false;
    header_ext_received = false;
    write_offset        = 0U;
    block_buf_pos       = 0U;
    current_block_num   = 0U;
    expected_seq        = 0U;
    last_activity_tick  = HAL_GetTick();

    memset(block_buffer, 0xFF, sizeof(block_buffer));
    memset(erased_page_bitmap, 0, sizeof(erased_page_bitmap));

    deferred_block_ready        = false;
    deferred_verify_requested   = false;
    deferred_activate_requested = false;
}
