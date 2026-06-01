"""
CAN protocol constants, frame builders, and response parsers for STM32 DFU flashing.

All multi-byte integers use little-endian encoding on the wire.
CAN frames are standard 11-bit ID, 8 bytes max payload.
"""

import struct
from dataclasses import dataclass
from math import ceil
from typing import Any, Dict, Optional

import can


# ---------------------------------------------------------------------------
# CAN arbitration IDs (standard 11-bit)
# ---------------------------------------------------------------------------

CMD_ID: int = 0x7E0          # Host -> node commands
RESP_ID: int = 0x7E1         # Node -> host responses
DATA_ID: int = 0x7E2         # Host -> node firmware data
DATA_ACK_ID: int = 0x7E3     # Node -> host data acknowledgements

# ---------------------------------------------------------------------------
# Command codes  (byte 0 of CMD_ID frames; byte 1 = target_node_id)
# ---------------------------------------------------------------------------

SCAN_REQUEST: int = 0x01
ENTER_DFU: int = 0x02
FW_HEADER: int = 0x03
FW_HEADER_EXT: int = 0x04
FW_DATA: int = 0x10
FW_BLOCK_DONE: int = 0x11
FW_VERIFY: int = 0x20
FW_ACTIVATE: int = 0x21
FW_ABORT: int = 0x22
GET_STATUS: int = 0x30

# ---------------------------------------------------------------------------
# Response codes  (byte 1 of RESP_ID frames; byte 0 = source_node_id)
# ---------------------------------------------------------------------------

SCAN_RESPONSE: int = 0x01
DFU_READY: int = 0x02
FW_HEADER_ACK: int = 0x03
FW_DATA_ACK: int = 0x10
FW_BLOCK_ACK: int = 0x11
FW_VERIFY_RESULT: int = 0x20
FW_ACTIVATE_ACK: int = 0x21
STATUS_RESPONSE: int = 0x30
NACK: int = 0xFE
ERROR: int = 0xFF

# ---------------------------------------------------------------------------
# Block / transfer geometry
# ---------------------------------------------------------------------------

BLOCK_SIZE: int = 1024                              # bytes per block
DATA_BYTES_PER_FRAME: int = 6                       # payload bytes per DATA_ID frame
FRAMES_PER_BLOCK: int = ceil(BLOCK_SIZE / DATA_BYTES_PER_FRAME)  # 171

# Broadcast address (all nodes)
BROADCAST_NODE_ID: int = 0xFF

# ---------------------------------------------------------------------------
# Node states (as reported in SCAN_RESPONSE / STATUS_RESPONSE)
# ---------------------------------------------------------------------------

NODE_STATE_IDLE: int = 0x00
NODE_STATE_DFU: int = 0x01
NODE_STATE_RECEIVING: int = 0x02
NODE_STATE_VERIFYING: int = 0x03
NODE_STATE_ACTIVATING: int = 0x04
NODE_STATE_ERROR: int = 0x05

# Backwards-compatible alias
NODE_STATE_APP = NODE_STATE_IDLE

NODE_STATE_NAMES: Dict[int, str] = {
    NODE_STATE_IDLE: "APP",
    NODE_STATE_DFU: "DFU",
    NODE_STATE_RECEIVING: "RECEIVING",
    NODE_STATE_VERIFYING: "VERIFYING",
    NODE_STATE_ACTIVATING: "ACTIVATING",
    NODE_STATE_ERROR: "ERROR",
}

# ---------------------------------------------------------------------------
# Header ACK status codes
# ---------------------------------------------------------------------------

HEADER_OK: int = 0x00
HEADER_TOO_LARGE: int = 0x01
HEADER_INVALID: int = 0x02

HEADER_ACK_NAMES: Dict[int, str] = {
    HEADER_OK: "OK",
    HEADER_TOO_LARGE: "TOO_LARGE",
    HEADER_INVALID: "INVALID",
}

# ---------------------------------------------------------------------------
# Verify result codes
# ---------------------------------------------------------------------------

VERIFY_MATCH: int = 0x00
VERIFY_MISMATCH: int = 0x01

# ---------------------------------------------------------------------------
# Frame builders
# ---------------------------------------------------------------------------


def build_command(cmd_code: int, target_node_id: int = 0xFF, payload: bytes = b"") -> can.Message:
    """Build a command frame on CMD_ID (0x7E0).

    Layout:
        byte 0  = cmd_code
        byte 1  = target_node_id (0xFF for broadcast)
        bytes 2..7 = optional payload (up to 6 bytes)

    Args:
        cmd_code: One of the command-code constants.
        target_node_id: Destination node address (0xFF = broadcast).
        payload: Up to 6 additional payload bytes.

    Returns:
        A ``can.Message`` ready to send.

    Raises:
        ValueError: If the total frame exceeds 8 bytes.
    """
    data = bytes([cmd_code, target_node_id]) + payload
    if len(data) > 8:
        raise ValueError(
            f"Command frame too long: {len(data)} bytes (max 8). "
            f"Reduce payload to {8 - 2} bytes or fewer."
        )
    return can.Message(arbitration_id=CMD_ID, data=data, is_extended_id=False)


def build_data_frame(seq_num: int, data_bytes: bytes) -> can.Message:
    """Build a firmware data frame on DATA_ID (0x7E2).

    Layout:
        bytes 0-1 = seq_num (LE uint16)
        bytes 2-7 = firmware data (up to 6 bytes)

    Args:
        seq_num: Sequence number for this data frame.
        data_bytes: Up to 6 bytes of firmware payload.

    Returns:
        A ``can.Message`` ready to send.

    Raises:
        ValueError: If data_bytes exceeds 6 bytes.
    """
    if len(data_bytes) > DATA_BYTES_PER_FRAME:
        raise ValueError(
            f"Data payload too long: {len(data_bytes)} bytes "
            f"(max {DATA_BYTES_PER_FRAME})."
        )
    data = struct.pack("<H", seq_num) + data_bytes
    return can.Message(arbitration_id=DATA_ID, data=data, is_extended_id=False)


def build_fw_header(
    target_node_id: int,
    fw_size: int,
    crc32_value: int,
) -> can.Message:
    """Build the FW_HEADER command frame.

    Layout:
        byte 0   = FW_HEADER (0x03)
        byte 1   = target_node_id
        bytes 2-5 = fw_size  (LE uint32)
        bytes 6-7 = CRC32 upper 16 bits (LE uint16)

    Args:
        target_node_id: Destination node address.
        fw_size: Firmware image size in bytes.
        crc32_value: Full CRC32 of the firmware image (unsigned 32-bit).

    Returns:
        A ``can.Message`` ready to send.
    """
    crc_upper = (crc32_value >> 16) & 0xFFFF
    payload = struct.pack("<IH", fw_size, crc_upper)
    return build_command(FW_HEADER, target_node_id, payload)


def build_fw_header_ext(
    target_node_id: int,
    crc32_value: int,
    major: int,
    minor: int,
    patch: int,
) -> can.Message:
    """Build the FW_HEADER_EXT command frame.

    Layout:
        byte 0   = FW_HEADER_EXT (0x04)
        byte 1   = target_node_id
        bytes 2-3 = CRC32 lower 16 bits (LE uint16)
        byte 4   = major version
        byte 5   = minor version
        byte 6   = patch version

    Args:
        target_node_id: Destination node address.
        crc32_value: Full CRC32 of the firmware image (unsigned 32-bit).
        major: Firmware major version number.
        minor: Firmware minor version number.
        patch: Firmware patch version number.

    Returns:
        A ``can.Message`` ready to send.
    """
    crc_lower = crc32_value & 0xFFFF
    payload = struct.pack("<HBBB", crc_lower, major, minor, patch)
    return build_command(FW_HEADER_EXT, target_node_id, payload)


def build_fw_block_done(
    target_node_id: int,
    block_num: int,
    block_crc: int,
) -> can.Message:
    """Build the FW_BLOCK_DONE command frame.

    Layout:
        byte 0   = FW_BLOCK_DONE (0x11)
        byte 1   = target_node_id
        bytes 2-3 = block_num (LE uint16)
        bytes 4-7 = block_crc32 (LE uint32)

    Args:
        target_node_id: Destination node address.
        block_num: Zero-based block index.
        block_crc: CRC32 of the block data.

    Returns:
        A ``can.Message`` ready to send.
    """
    payload = struct.pack("<HI", block_num, block_crc)
    return build_command(FW_BLOCK_DONE, target_node_id, payload)


# ---------------------------------------------------------------------------
# Response parsers
# ---------------------------------------------------------------------------


def parse_response(msg: can.Message) -> Optional[Dict[str, Any]]:
    """Parse a response frame received on RESP_ID (0x7E1).

    Args:
        msg: The received CAN message (must have arbitration_id == RESP_ID).

    Returns:
        A dictionary describing the response, or ``None`` if the message
        cannot be parsed or has the wrong arbitration ID.  The dictionary
        always contains ``'node_id'`` and ``'response_code'``.
    """
    if msg.arbitration_id != RESP_ID:
        return None
    if len(msg.data) < 2:
        return None

    node_id: int = msg.data[0]
    resp_code: int = msg.data[1]
    result: Dict[str, Any] = {
        "node_id": node_id,
        "response_code": resp_code,
    }

    if resp_code == SCAN_RESPONSE and len(msg.data) >= 7:
        result["major"] = msg.data[2]
        result["minor"] = msg.data[3]
        result["patch"] = msg.data[4]
        result["state"] = msg.data[5]
        result["state_name"] = NODE_STATE_NAMES.get(msg.data[5], f"UNKNOWN(0x{msg.data[5]:02X})")
        result["active_slot"] = msg.data[6]

    elif resp_code == DFU_READY:
        pass  # No extra payload beyond node_id + code

    elif resp_code == FW_HEADER_ACK and len(msg.data) >= 3:
        result["status"] = msg.data[2]
        result["status_name"] = HEADER_ACK_NAMES.get(msg.data[2], f"UNKNOWN(0x{msg.data[2]:02X})")

    elif resp_code == FW_BLOCK_ACK and len(msg.data) >= 5:
        result["block_num"] = struct.unpack_from("<H", msg.data, 2)[0]
        result["status"] = msg.data[4]
        result["ok"] = msg.data[4] == 0

    elif resp_code == FW_VERIFY_RESULT and len(msg.data) >= 7:
        result["status"] = msg.data[2]
        result["match"] = msg.data[2] == VERIFY_MATCH
        result["computed_crc"] = struct.unpack_from("<I", msg.data, 3)[0]

    elif resp_code == FW_ACTIVATE_ACK and len(msg.data) >= 3:
        result["status"] = msg.data[2]
        result["ok"] = msg.data[2] == 0

    elif resp_code == STATUS_RESPONSE and len(msg.data) >= 5:
        result["state"] = msg.data[2]
        result["state_name"] = NODE_STATE_NAMES.get(msg.data[2], f"UNKNOWN(0x{msg.data[2]:02X})")
        result["progress_pct"] = msg.data[3]
        result["error"] = msg.data[4]

    elif resp_code == NACK and len(msg.data) >= 3:
        result["error_code"] = msg.data[2]

    elif resp_code == ERROR:
        pass

    return result


def parse_data_ack(msg: can.Message) -> Optional[Dict[str, Any]]:
    """Parse a data acknowledgement frame received on DATA_ACK_ID (0x7E3).

    Layout:
        bytes 0-1 = seq_num (LE uint16)
        byte 2    = status (0 = OK)

    Args:
        msg: The received CAN message (must have arbitration_id == DATA_ACK_ID).

    Returns:
        A dictionary with ``'seq'`` and ``'status'`` keys, or ``None``
        if the message cannot be parsed.
    """
    if msg.arbitration_id != DATA_ACK_ID:
        return None
    if len(msg.data) < 3:
        return None

    seq = struct.unpack_from("<H", msg.data, 0)[0]
    status = msg.data[2]
    return {
        "seq": seq,
        "status": status,
        "ok": status == 0,
    }
