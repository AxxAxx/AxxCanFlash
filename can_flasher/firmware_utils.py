"""
Firmware file loading, validation, and utility functions.

Supports raw .bin files natively.  Intel HEX (.hex) files are supported when
the ``intelhex`` package is installed.
"""

import logging
import os
import re
import zlib
from math import ceil
from typing import Dict, Optional, Tuple

logger = logging.getLogger(__name__)

try:
    from can_flasher.can_protocol import BLOCK_SIZE
except ImportError:
    from can_protocol import BLOCK_SIZE  # type: ignore[no-redef]


# ---------------------------------------------------------------------------
# Maximum firmware slot sizes (STM32 flash layout)
# ---------------------------------------------------------------------------

SLOT_A_MAX: int = 0x3C000   # 245760 bytes
SLOT_B_MAX: int = 0x3F800   # 260096 bytes
DEFAULT_MAX_SIZE: int = SLOT_A_MAX  # Conservative limit (smaller slot)


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------


def load_firmware(path: str) -> bytes:
    """Load a firmware image from *path* and return its raw bytes.

    Supports ``.bin`` files directly.  For ``.hex`` (Intel HEX) files the
    ``intelhex`` package must be installed; a clear error is raised if it
    is missing.

    Args:
        path: Filesystem path to the firmware file.

    Returns:
        The firmware image as a ``bytes`` object.

    Raises:
        FileNotFoundError: If *path* does not exist.
        ValueError: If the file is empty or has an unsupported extension.
        ImportError: If a .hex file is given but ``intelhex`` is not installed.
    """
    if not os.path.isfile(path):
        raise FileNotFoundError(f"Firmware file not found: {path}")

    ext = os.path.splitext(path)[1].lower()

    if ext == ".bin":
        with open(path, "rb") as fh:
            data = fh.read()
        if len(data) == 0:
            raise ValueError(f"Firmware file is empty: {path}")
        return data

    if ext in (".hex", ".ihex"):
        try:
            from intelhex import IntelHex  # type: ignore[import-untyped]
        except ImportError:
            raise ImportError(
                "The 'intelhex' package is required to load .hex files.  "
                "Install it with:  pip install intelhex"
            )
        ih = IntelHex(path)
        if ih.minaddr() is None:
            raise ValueError(f"HEX file contains no data records: {path}")

        min_addr = ih.minaddr()
        max_addr = ih.maxaddr()
        logger.debug(
            "HEX file %s: minaddr=0x%X, maxaddr=0x%X, span=%d bytes",
            path, min_addr, max_addr, max_addr - min_addr + 1,
        )
        if min_addr > 0:
            logger.warning(
                "HEX file start address is 0x%X (not 0x0); "
                "tobinstr() will pad %d leading zero bytes. "
                "Verify the hex file addresses are correct.",
                min_addr, min_addr,
            )

        data = ih.tobinstr()
        if isinstance(data, str):
            data = data.encode("latin-1")
        return bytes(data)

    raise ValueError(
        f"Unsupported firmware file extension '{ext}'.  "
        f"Use a .bin or .hex file."
    )


def compute_crc32(data: bytes) -> int:
    """Compute the CRC-32 checksum of *data* (unsigned 32-bit result).

    Uses the same polynomial and initial value as ``zlib.crc32`` /
    ``binascii.crc32``.

    Args:
        data: Arbitrary byte string.

    Returns:
        Unsigned 32-bit CRC-32 value.
    """
    return zlib.crc32(data) & 0xFFFFFFFF


def compute_block_crc32(block_data: bytes) -> int:
    """Compute the CRC-32 checksum of a single firmware block.

    Args:
        block_data: Raw bytes of one block (up to :data:`BLOCK_SIZE` bytes).

    Returns:
        Unsigned 32-bit CRC-32 value.
    """
    return compute_crc32(block_data)


def validate_firmware(
    fw_data: bytes,
    max_size: int = DEFAULT_MAX_SIZE,
) -> Dict:
    """Validate a firmware image and return descriptive metadata.

    Args:
        fw_data: The raw firmware bytes (as returned by :func:`load_firmware`).
        max_size: Maximum permitted image size in bytes.

    Returns:
        A dictionary with the following keys:

        - ``valid`` (bool): ``True`` if the image passes all checks.
        - ``size`` (int): Image size in bytes.
        - ``crc32`` (int): Unsigned 32-bit CRC-32.
        - ``crc32_hex`` (str): CRC-32 as a ``0x`` prefixed hex string.
        - ``num_blocks`` (int): Number of 1024-byte blocks (last may be short).
        - ``error`` (str or None): Human-readable error if ``valid`` is False.
    """
    size = len(fw_data)
    crc = compute_crc32(fw_data)
    num_blocks = ceil(size / BLOCK_SIZE)

    error: Optional[str] = None
    if size == 0:
        error = "Firmware image is empty."
    elif size > max_size:
        error = (
            f"Firmware image too large: {size} bytes "
            f"(max {max_size} / 0x{max_size:X} bytes)."
        )

    return {
        "valid": error is None,
        "size": size,
        "crc32": crc,
        "crc32_hex": f"0x{crc:08X}",
        "num_blocks": num_blocks,
        "error": error,
    }


def parse_version_from_filename(filename: str) -> Optional[Tuple[int, int, int]]:
    """Try to extract a semantic version (major, minor, patch) from a filename.

    Recognises patterns such as:

    - ``firmware_v1.2.3.bin``
    - ``app-1.0.0.bin``
    - ``stm32_fw_v2.0.1.hex``
    - ``my_fw_1_2_3.bin`` (underscore separators)

    Args:
        filename: The firmware filename (basename, not full path).

    Returns:
        A ``(major, minor, patch)`` tuple, or ``None`` if no version pattern
        is found.
    """
    basename = os.path.basename(filename)
    name_no_ext = os.path.splitext(basename)[0]

    # Pattern 1: v1.2.3 or V1.2.3
    match = re.search(r"[vV](\d{1,3})[._](\d{1,3})[._](\d{1,3})", name_no_ext)
    if match:
        return (int(match.group(1)), int(match.group(2)), int(match.group(3)))

    # Pattern 2: -1.2.3 or _1.2.3 at the end
    match = re.search(r"[-_](\d{1,3})\.(\d{1,3})\.(\d{1,3})$", name_no_ext)
    if match:
        return (int(match.group(1)), int(match.group(2)), int(match.group(3)))

    # Pattern 3: _1_2_3 at the end (underscore-separated)
    match = re.search(r"_(\d{1,3})_(\d{1,3})_(\d{1,3})$", name_no_ext)
    if match:
        return (int(match.group(1)), int(match.group(2)), int(match.group(3)))

    return None
