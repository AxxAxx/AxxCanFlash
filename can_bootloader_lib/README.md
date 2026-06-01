# can_bootloader_lib

Drop-in CAN firmware update library for STM32G4 projects. Add these two files to any STM32G4 project to enable firmware updates over CAN bus.

## Files

- `can_bootloader.h` -- Public API and protocol constants
- `can_bootloader.c` -- Implementation (flash operations, CAN protocol, state machine)
- `STM32G491KEUX_APP.ld` -- Reference linker script for applications running under the bootloader

## Integration Checklist

| Step | What to do | Where |
|------|-----------|-------|
| 1 | Copy `can_bootloader.c` and `.h` into your project | `Core/Src/` and `Core/Inc/` |
| 2 | Enable CRC peripheral in CubeMX (or init manually) | CubeMX Peripherals > CRC |
| 3 | Add FDCAN RX filter for `0x7E0`--`0x7E3` on FIFO1 | `MX_FDCAN1_Init()` |
| 4 | Add FIFO1 RX callback | `main.c` or interrupt file |
| 5 | Call `can_bootloader_init()` after FDCAN starts | `main()` |
| 6 | Call `can_bootloader_process()` in your main loop | `while(1)` loop |
| 7 | Relocate the vector table (VTOR) | `main()`, before any interrupts |
| 8 | Set FDCAN clock to PCLK1 | FDCAN MSP init |
| 9 | Update linker script (flash at `0x08004000`, DFU flag region) | `.ld` file |
| 10 | Assign a unique node ID (1--254) | `#define MY_NODE_ID` |

Each step is detailed below.

---

## Step-by-Step Integration

### 1. Copy files into your project

```
YourProject/
  Core/
    Inc/
      can_bootloader.h    <-- copy here
    Src/
      can_bootloader.c    <-- copy here
```

If using STM32CubeIDE, right-click your project > Refresh so the IDE picks up the new files.

### 2. Enable the CRC peripheral

The library uses the STM32 hardware CRC unit for firmware verification. In **STM32CubeMX**, enable **Computing > CRC** with default settings. The library reconfigures it at runtime for standard CRC-32.

If you init CRC manually instead of CubeMX:

```c
CRC_HandleTypeDef hcrc;
hcrc.Instance = CRC;
hcrc.Init.DefaultPolynomialUse    = DEFAULT_POLYNOMIAL_ENABLE;
hcrc.Init.DefaultInitValueUse     = DEFAULT_INIT_VALUE_ENABLE;
hcrc.Init.InputDataInversionMode  = CRC_INPUTDATA_INVERSION_NONE;
hcrc.Init.OutputDataInversionMode = CRC_OUTPUTDATA_INVERSION_DISABLE;
hcrc.InputDataFormat              = CRC_INPUTDATA_FORMAT_BYTES;
HAL_CRC_Init(&hcrc);
```

The exact init values don't matter -- `compute_crc32()` reconfigures the peripheral before each calculation and restores the original settings afterward.

### 3. Add FDCAN filter in your MX_FDCAN1_Init()

The bootloader needs a CAN RX filter for IDs `0x7E0`--`0x7E3` on FIFO1. Add this **after** `HAL_FDCAN_Init()` and **before** `HAL_FDCAN_Start()`:

```c
// In MX_FDCAN1_Init(), after HAL_FDCAN_Init(&hfdcan1):
hfdcan1.Init.StdFiltersNbr = 2;  // at least 2 (index 0 for your app, index 1 for bootloader)

FDCAN_FilterTypeDef filter = {0};
filter.IdType       = FDCAN_STANDARD_ID;
filter.FilterIndex  = 1;
filter.FilterType   = FDCAN_FILTER_RANGE;
filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
filter.FilterID1    = 0x7E0;
filter.FilterID2    = 0x7E3;
HAL_FDCAN_ConfigFilter(&hfdcan1, &filter);
```

**Important:** If your CAN stack re-initializes FDCAN (e.g. CANopen's `HWInitFunction`), the filter must be inside `MX_FDCAN1_Init()` so it survives re-init.

### 4. Add FIFO1 RX callback

```c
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
```

If another library (e.g. CANopen) also defines this callback, make theirs `__weak`.

### 5. Initialize and process

```c
#include "can_bootloader.h"

#define MY_NODE_ID  1   // Unique node ID on this bus (1-254, 0xFF = broadcast)

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_CRC_Init();
    MX_FDCAN1_Init();

    // Relocate vector table (REQUIRED when app is at 0x08004000)
    SCB->VTOR = 0x08004000;

    HAL_FDCAN_Start(&hfdcan1);
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);

    can_bootloader_init(&hfdcan1, &hcrc, MY_NODE_ID);

    while (1) {
        can_bootloader_process();   // handles flash writes and DFU timeout
        // ... your application code ...
    }
}
```

**Node ID rules:**
- Valid range: `1`--`254`
- Each node on the bus must have a **unique** ID
- `0xFF` is reserved for broadcast (do not use as a node ID)
- The Python flasher discovers nodes by scanning the bus, so the ID just needs to be unique

### 6. Trigger DFU from application code (optional)

If you want your application to request a firmware update (e.g. via a button press or remote command):

```c
// This writes a magic flag to RAM and reboots into the bootloader
can_bootloader_request_dfu();
// Does not return -- MCU resets immediately
```

The bootloader detects the RAM flag on startup and enters DFU mode.

### 7. Set up your linker script

Your application must be linked at `0x08004000` (after the 16 KB bootloader region).
A complete reference linker script is provided at [`STM32G491KEUX_APP.ld`](STM32G491KEUX_APP.ld).

Key memory regions:

```
MEMORY
{
  FLASH    (rx)  : ORIGIN = 0x08004000, LENGTH = 240K
  RAM      (xrw) : ORIGIN = 0x20000000, LENGTH = 114680  /* 112K minus 8 bytes for DFU flag */
  DFU_FLAG (rw)  : ORIGIN = 0x2001BFF8, LENGTH = 8       /* DFU reboot flag (NOLOAD) */
}
```

The `DFU_FLAG` region at `0x2001BFF8` is shared with the bootloader. Add a NOLOAD section to reserve it:

```
.dfu_flag (NOLOAD) :
{
  KEEP(*(.dfu_flag))
  KEEP(*(.dfu_flag*))
} >DFU_FLAG
```

**In STM32CubeIDE:** Project > Properties > C/C++ Build > Settings > Tool Settings > MCU GCC Linker > General > Linker Script. Point to your modified `.ld` file.

### 8. FDCAN clock source

The STM32G4 FDCAN clock defaults to HSE after reset. The bootloader uses PCLK1. Add this in your FDCAN MSP init (or CubeMX RCC config):

```c
__HAL_RCC_FDCAN_CONFIG(RCC_FDCANCLKSOURCE_PCLK1);
```

### 9. Build and generate .bin

Build your project normally in STM32CubeIDE, then generate a `.bin` file:

```bash
arm-none-eabi-objcopy -O binary YourProject.elf YourProject.bin
```

The `.bin` file is what the Python flasher tool sends over CAN. Do **not** use the `.elf` or `.hex` directly with the flasher.

---

## Protocol Summary

| CAN ID | Direction | Purpose |
|--------|-----------|---------|
| `0x7E0` | Host -> Node | Commands |
| `0x7E1` | Node -> Host | Responses |
| `0x7E2` | Host -> Node | Firmware data (6 bytes/frame) |
| `0x7E3` | Node -> Host | Per-frame ACK |

Frame format: `[cmd_code, target_node_id, payload...]` for commands, `[source_node_id, response_code, payload...]` for responses. Broadcast target = `0xFF`.

## Dependencies

- STM32G4 HAL (FDCAN, FLASH, CRC, GPIO)
- Hardware CRC peripheral (any initial config is fine -- the library reconfigures it)

## Companion Components

- **Bootloader firmware** -- see `bootloader/` in the parent project
- **Python flash tool** -- see `can_flasher/` in the parent project
