#!/usr/bin/env python3
"""
AxxCanFlash -- CAN-bus firmware flasher for STM32 MCU nodes.

Communicates over CAN bus using IXXAT or Kvaser USB adapters via the
``python-can`` library.  Implements a block-based DFU (Device Firmware
Update) protocol with CRC-32 integrity checks at every stage.

Usage::

    python -m can_flasher.can_flasher

The tool guides the operator through adapter selection, node scanning,
firmware selection, transfer, verification and activation.
"""

from __future__ import annotations

import os
import sys
import struct
import time
from math import ceil
from typing import Any, Dict, List, Optional, Tuple

import can
from colorama import Fore, Style, init as colorama_init

try:
    from can_flasher.can_protocol import (
        CMD_ID, RESP_ID, DATA_ID, DATA_ACK_ID,
        SCAN_REQUEST, ENTER_DFU, FW_HEADER, FW_HEADER_EXT,
        FW_DATA, FW_BLOCK_DONE, FW_VERIFY, FW_ACTIVATE, FW_ABORT, GET_STATUS,
        SCAN_RESPONSE, DFU_READY, FW_HEADER_ACK, FW_DATA_ACK as RESP_FW_DATA_ACK,
        FW_BLOCK_ACK, FW_VERIFY_RESULT, FW_ACTIVATE_ACK, STATUS_RESPONSE,
        NACK, ERROR as RESP_ERROR,
        HEADER_OK, HEADER_TOO_LARGE, HEADER_INVALID,
        VERIFY_MATCH, VERIFY_MISMATCH,
        NODE_STATE_DFU, NODE_STATE_NAMES,
        BROADCAST_NODE_ID,
        BLOCK_SIZE, DATA_BYTES_PER_FRAME, FRAMES_PER_BLOCK,
        build_command, build_data_frame, build_fw_header, build_fw_header_ext,
        build_fw_block_done, parse_response, parse_data_ack,
    )
    from can_flasher.firmware_utils import (
        load_firmware, compute_crc32, compute_block_crc32, validate_firmware,
        parse_version_from_filename, DEFAULT_MAX_SIZE,
    )
except ImportError:
    from can_protocol import (  # type: ignore[no-redef]
        CMD_ID, RESP_ID, DATA_ID, DATA_ACK_ID,
        SCAN_REQUEST, ENTER_DFU, FW_HEADER, FW_HEADER_EXT,
        FW_DATA, FW_BLOCK_DONE, FW_VERIFY, FW_ACTIVATE, FW_ABORT, GET_STATUS,
        SCAN_RESPONSE, DFU_READY, FW_HEADER_ACK, FW_DATA_ACK as RESP_FW_DATA_ACK,
        FW_BLOCK_ACK, FW_VERIFY_RESULT, FW_ACTIVATE_ACK, STATUS_RESPONSE,
        NACK, ERROR as RESP_ERROR,
        HEADER_OK, HEADER_TOO_LARGE, HEADER_INVALID,
        VERIFY_MATCH, VERIFY_MISMATCH,
        NODE_STATE_DFU, NODE_STATE_NAMES,
        BROADCAST_NODE_ID,
        BLOCK_SIZE, DATA_BYTES_PER_FRAME, FRAMES_PER_BLOCK,
        build_command, build_data_frame, build_fw_header, build_fw_header_ext,
        build_fw_block_done, parse_response, parse_data_ack,
    )
    from firmware_utils import (  # type: ignore[no-redef]
        load_firmware, compute_crc32, compute_block_crc32, validate_firmware,
        parse_version_from_filename, DEFAULT_MAX_SIZE,
    )


# ---------------------------------------------------------------------------
# Configuration defaults
# ---------------------------------------------------------------------------

SCAN_TIMEOUT: float = 2.0           # seconds to listen for SCAN_RESPONSE
DFU_READY_TIMEOUT: float = 10.0     # seconds to wait for DFU_READY
HEADER_ACK_TIMEOUT: float = 5.0     # seconds to wait for FW_HEADER_ACK
DATA_ACK_TIMEOUT: float = 0.5       # seconds to wait for each FW_DATA_ACK
BLOCK_ACK_TIMEOUT: float = 5.0      # seconds to wait for FW_BLOCK_ACK (flash erase)
VERIFY_TIMEOUT: float = 30.0        # seconds to wait for FW_VERIFY_RESULT
ACTIVATE_TIMEOUT: float = 5.0       # seconds to wait for FW_ACTIVATE_ACK
POST_ACTIVATE_DELAY: float = 3.0    # seconds before final re-scan

TRANSFER_TIMEOUT: float = 300.0     # total transfer timeout (5 minutes)

MAX_RETRIES: int = 3                # generic retry count
BLOCK_RETRY_MAX: int = 3            # max retries per block on CRC failure

BAUD_RATES: List[int] = [125_000, 250_000, 500_000, 1_000_000]


# ---------------------------------------------------------------------------
# Pretty-printing helpers
# ---------------------------------------------------------------------------

def _info(msg: str) -> None:
    print(f"{Fore.CYAN}[INFO]{Style.RESET_ALL}  {msg}")


def _ok(msg: str) -> None:
    print(f"{Fore.GREEN}[ OK ]{Style.RESET_ALL}  {msg}")


def _warn(msg: str) -> None:
    print(f"{Fore.YELLOW}[WARN]{Style.RESET_ALL}  {msg}")


def _err(msg: str) -> None:
    print(f"{Fore.RED}[ERR ]{Style.RESET_ALL}  {msg}")


def _progress_bar(current: int, total: int, start_time: float, width: int = 40) -> str:
    """Return a text progress bar string."""
    pct = current / total if total else 0
    filled = int(width * pct)
    bar = "#" * filled + "-" * (width - filled)
    elapsed = time.monotonic() - start_time
    return f"[{bar}] {pct * 100:5.1f}%  Block {current}/{total}  ({elapsed:.1f}s)"


# ---------------------------------------------------------------------------
# CAN bus helpers
# ---------------------------------------------------------------------------

def _open_bus(interface: str, channel: int, bitrate: int) -> can.Bus:
    """Open a python-can Bus instance."""
    _info(f"Opening CAN bus: interface={interface}, channel={channel}, bitrate={bitrate}")
    try:
        bus = can.Bus(interface=interface, channel=channel, bitrate=bitrate)
    except Exception as exc:
        _err(f"Failed to open CAN bus: {exc}")
        raise
    _ok("CAN bus opened successfully.")
    return bus


def _wait_for_response(
    reader: can.BufferedReader,
    expected_code: int,
    node_id: Optional[int] = None,
    timeout: float = 5.0,
) -> Optional[Dict[str, Any]]:
    """Wait for a specific response code on RESP_ID, optionally from a specific node.

    Args:
        reader: A BufferedReader attached to the bus Notifier.
        expected_code: The response_code byte to wait for.
        node_id: If set, only accept responses from this node.
        timeout: Maximum seconds to wait.

    Returns:
        Parsed response dict, or ``None`` on timeout.
    """
    deadline = time.monotonic() + timeout
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return None
        msg = reader.get_message(timeout=remaining)
        if msg is None:
            return None
        resp = parse_response(msg)
        if resp is None:
            continue
        # Detect NACK / ERROR responses from the target node early
        if node_id is not None and resp["node_id"] == node_id:
            if resp["response_code"] in (NACK, RESP_ERROR):
                resp["error"] = (
                    f"Node 0x{node_id:02X} responded with "
                    f"{'NACK' if resp['response_code'] == NACK else 'ERROR'} "
                    f"(code 0x{resp.get('error_code', 0xFF):02X})"
                )
                return resp
        if resp["response_code"] != expected_code:
            continue
        if node_id is not None and resp["node_id"] != node_id:
            continue
        return resp


def _wait_for_data_ack(
    reader: can.BufferedReader,
    expected_seq: int,
    timeout: float = DATA_ACK_TIMEOUT,
) -> Optional[Dict[str, Any]]:
    """Wait for a FW_DATA_ACK on DATA_ACK_ID matching the expected sequence number.

    Args:
        reader: A BufferedReader attached to the bus Notifier.
        expected_seq: The sequence number we expect to be acknowledged.
        timeout: Maximum seconds to wait.

    Returns:
        Parsed data-ack dict, or ``None`` on timeout.
    """
    deadline = time.monotonic() + timeout
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return None
        msg = reader.get_message(timeout=remaining)
        if msg is None:
            return None
        ack = parse_data_ack(msg)
        if ack is None:
            continue
        if ack["seq"] == expected_seq:
            return ack


def _send_with_retry(
    bus: can.Bus,
    reader: can.BufferedReader,
    message: can.Message,
    expected_code: int,
    node_id: Optional[int] = None,
    timeout: float = 5.0,
    retries: int = MAX_RETRIES,
    description: str = "command",
) -> Dict[str, Any]:
    """Send a command and wait for a specific response, with retries.

    Raises:
        TimeoutError: If the response is not received within the allotted retries.
    """
    for attempt in range(1, retries + 1):
        try:
            bus.send(message)
        except can.CanError as exc:
            _warn(f"CAN send error for {description} (attempt {attempt}/{retries}): {exc}")
            continue
        resp = _wait_for_response(reader, expected_code, node_id=node_id, timeout=timeout)
        if resp is not None:
            return resp
        if attempt < retries:
            _warn(f"Timeout waiting for {description} (attempt {attempt}/{retries}), retrying...")
    raise TimeoutError(
        f"No response for {description} after {retries} attempts "
        f"(timeout {timeout}s each)."
    )


# ---------------------------------------------------------------------------
# Scan
# ---------------------------------------------------------------------------

def scan_nodes(
    bus: can.Bus,
    reader: can.BufferedReader,
    timeout: float = SCAN_TIMEOUT,
) -> List[Dict[str, Any]]:
    """Broadcast a SCAN_REQUEST and collect all SCAN_RESPONSE replies.

    Args:
        bus: Open CAN bus.
        reader: BufferedReader on the bus.
        timeout: How long to listen for responses.

    Returns:
        List of parsed SCAN_RESPONSE dicts.
    """
    _info("Scanning for nodes on the bus...")
    msg = build_command(SCAN_REQUEST, BROADCAST_NODE_ID)
    bus.send(msg)

    nodes: List[Dict[str, Any]] = []
    seen_ids: set = set()
    deadline = time.monotonic() + timeout

    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        rx = reader.get_message(timeout=remaining)
        if rx is None:
            break
        resp = parse_response(rx)
        if resp is None:
            continue
        if resp["response_code"] == SCAN_RESPONSE and resp["node_id"] not in seen_ids:
            seen_ids.add(resp["node_id"])
            nodes.append(resp)

    return nodes


def print_node_table(nodes: List[Dict[str, Any]]) -> None:
    """Print a formatted table of discovered nodes."""
    if not nodes:
        _warn("No nodes found on the bus.")
        return

    header = f"{'#':<4} {'Node ID':<10} {'FW Version':<14} {'State':<10} {'Slot':<6}"
    print()
    print(f"{Fore.CYAN}{header}{Style.RESET_ALL}")
    print("-" * len(header))
    for idx, n in enumerate(nodes, start=1):
        ver = f"{n.get('major', '?')}.{n.get('minor', '?')}.{n.get('patch', '?')}"
        state = n.get("state_name", "?")
        slot = n.get("active_slot", "?")
        node_id = f"0x{n['node_id']:02X}"
        print(f"{idx:<4} {node_id:<10} {ver:<14} {state:<10} {slot:<6}")
    print()


# ---------------------------------------------------------------------------
# Interactive prompts
# ---------------------------------------------------------------------------

def _prompt_choice(prompt: str, options: List[str]) -> int:
    """Display numbered options and return the 0-based index of the choice."""
    print()
    for idx, opt in enumerate(options, start=1):
        print(f"  {Fore.CYAN}{idx}{Style.RESET_ALL}) {opt}")
    while True:
        try:
            raw = input(f"\n{prompt} [1-{len(options)}]: ").strip()
            choice = int(raw)
            if 1 <= choice <= len(options):
                return choice - 1
        except (ValueError, EOFError):
            pass
        _warn(f"Please enter a number between 1 and {len(options)}.")


def _prompt_input(prompt: str, default: Optional[str] = None) -> str:
    """Prompt for free-form text input with an optional default."""
    suffix = f" [{default}]" if default else ""
    while True:
        try:
            raw = input(f"{prompt}{suffix}: ").strip()
        except EOFError:
            raw = ""
        if raw:
            return raw
        if default is not None:
            return default
        _warn("Input cannot be empty.")


def _prompt_yes_no(prompt: str, default: bool = True) -> bool:
    """Prompt for a yes/no confirmation."""
    hint = "Y/n" if default else "y/N"
    try:
        raw = input(f"{prompt} [{hint}]: ").strip().lower()
    except EOFError:
        raw = ""
    if raw in ("y", "yes"):
        return True
    if raw in ("n", "no"):
        return False
    return default


def _prompt_version() -> Tuple[int, int, int]:
    """Prompt the user to enter a firmware version (major.minor.patch)."""
    while True:
        raw = _prompt_input("Enter firmware version (major.minor.patch)")
        parts = raw.replace(",", ".").split(".")
        if len(parts) == 3:
            try:
                major, minor, patch = int(parts[0]), int(parts[1]), int(parts[2])
                if all(0 <= v <= 255 for v in (major, minor, patch)):
                    return major, minor, patch
            except ValueError:
                pass
        _warn("Invalid version.  Please use the format: major.minor.patch  (e.g. 1.2.0)")


# ---------------------------------------------------------------------------
# Adapter detection and selection
# ---------------------------------------------------------------------------


def _scan_ixxat_devices() -> List[Dict[str, Any]]:
    """Detect connected IXXAT USB-CAN adapters and enumerate their channels.

    Returns a list of dicts with keys: 'name', 'hwid', 'channels'.
    Each channel entry is an int (0-based index).
    Returns an empty list if the IXXAT driver is not available or no devices found.
    """
    devices: List[Dict[str, Any]] = []
    try:
        from can.interfaces.ixxat import IXXATBus  # noqa: F811
        from can.interfaces.ixxat.canlib_vcinpl import (  # type: ignore[import-untyped]
            vciFormatError, VCIDeviceInfo,
        )
    except (ImportError, Exception):
        pass

    # python-can >= 4.x exposes the IXXAT device list through the low-level
    # VCI API.  We try a few strategies in order of reliability.
    try:
        # Strategy 1: use ixxat's get_ixxat_hwids()
        from can.interfaces.ixxat.canlib_vcinpl import get_ixxat_hwids  # type: ignore
        hwids = get_ixxat_hwids()
        for idx, hwid in enumerate(hwids):
            devices.append({
                "name": f"IXXAT device {idx}",
                "hwid": str(hwid),
                "channels": [0, 1],  # most IXXAT adapters have 1-2 channels
            })
    except Exception:
        pass

    if not devices:
        # Strategy 2: just try opening channel 0 to see if any IXXAT exists
        for ch in range(4):
            try:
                test_bus = can.Bus(interface="ixxat", channel=ch, bitrate=250000)
                test_bus.shutdown()
                if not devices:
                    devices.append({
                        "name": "IXXAT USB-to-CAN",
                        "hwid": "auto",
                        "channels": [],
                    })
                devices[0]["channels"].append(ch)
            except Exception:
                continue

    return devices


def _scan_kvaser_devices() -> List[Dict[str, Any]]:
    """Detect connected Kvaser USB-CAN adapters and enumerate their channels.

    Returns a list of dicts with keys: 'name', 'serial', 'channels'.
    Returns an empty list if the Kvaser driver is not available or no devices found.
    """
    devices: List[Dict[str, Any]] = []

    try:
        import canlib  # type: ignore[import-untyped]
        num_channels = canlib.canlib.getNumberOfChannels()
        if num_channels == 0:
            return devices

        # Group channels by device (serial number)
        device_map: Dict[str, Dict[str, Any]] = {}
        for ch in range(num_channels):
            try:
                name = canlib.canlib.getChannelData_Name(ch)
                serial = str(canlib.canlib.getChannelData_CardSerial(ch))
                card_chan = canlib.canlib.getChannelData_Chan_No_On_Card(ch)
            except Exception:
                continue
            if serial not in device_map:
                device_map[serial] = {
                    "name": name,
                    "serial": serial,
                    "channels": [],
                }
            device_map[serial]["channels"].append(ch)

        devices = list(device_map.values())
    except (ImportError, Exception):
        pass

    if not devices:
        # Fallback: try opening channels via python-can to detect presence
        for ch in range(16):
            try:
                test_bus = can.Bus(interface="kvaser", channel=ch, bitrate=250000)
                test_bus.shutdown()
                if not devices:
                    devices.append({
                        "name": "Kvaser USB-CAN",
                        "serial": "auto",
                        "channels": [],
                    })
                devices[0]["channels"].append(ch)
            except Exception:
                continue

    return devices


def _detect_and_select_adapter() -> Tuple[str, int]:
    """Scan for IXXAT and Kvaser adapters, let the user pick one and a channel.

    Returns:
        Tuple of (interface_name, channel_number) for python-can Bus().
    """
    _info("Scanning for CAN adapters...")
    print()

    # Collect all found adapters
    all_adapters: List[Dict[str, Any]] = []  # each has 'interface', 'name', 'detail', 'channels'

    ixxat_devices = _scan_ixxat_devices()
    for dev in ixxat_devices:
        all_adapters.append({
            "interface": "ixxat",
            "name": dev["name"],
            "detail": f"HWID: {dev.get('hwid', '?')}",
            "channels": dev["channels"],
        })

    kvaser_devices = _scan_kvaser_devices()
    for dev in kvaser_devices:
        all_adapters.append({
            "interface": "kvaser",
            "name": dev["name"],
            "detail": f"S/N: {dev.get('serial', '?')}",
            "channels": dev["channels"],
        })

    if not all_adapters:
        _err("No CAN adapters found!")
        _err("Make sure an IXXAT or Kvaser USB-CAN adapter is connected and drivers are installed.")
        raise SystemExit(1)

    # --- Select adapter ---
    if len(all_adapters) == 1:
        adapter = all_adapters[0]
        _ok(f"Found 1 adapter: {adapter['name']} ({adapter['detail']})")
    else:
        _ok(f"Found {len(all_adapters)} adapter(s):")
        labels = [
            f"{a['name']}  ({a['interface'].upper()}, {a['detail']})"
            for a in all_adapters
        ]
        adapter_idx = _prompt_choice("Select CAN adapter", labels)
        adapter = all_adapters[adapter_idx]

    interface = adapter["interface"]
    channels = adapter["channels"]

    # --- Select channel ---
    if not channels:
        _warn("No channels detected. Defaulting to channel 0.")
        channel = 0
    elif len(channels) == 1:
        channel = channels[0]
        _ok(f"Using channel {channel} (only channel available)")
    else:
        _ok(f"Found {len(channels)} channel(s) on {adapter['name']}:")
        ch_labels = [f"Channel {ch}" for ch in channels]
        ch_idx = _prompt_choice("Select CAN channel", ch_labels)
        channel = channels[ch_idx]

    _info(f"Selected: {interface.upper()} channel {channel}")
    return interface, channel


# ---------------------------------------------------------------------------
# Firmware transfer
# ---------------------------------------------------------------------------

def _transfer_firmware(
    bus: can.Bus,
    reader: can.BufferedReader,
    node_id: int,
    fw_data: bytes,
    fw_crc: int,
    fw_version: Tuple[int, int, int],
) -> bool:
    """Execute the full firmware transfer sequence (header -> blocks -> verify -> activate).

    Returns True on success, False on failure.
    """
    major, minor, patch = fw_version
    num_blocks = ceil(len(fw_data) / BLOCK_SIZE)

    # ------------------------------------------------------------------
    # 1. Send firmware header (both parts, then wait for ACK)
    # ------------------------------------------------------------------
    _info("Sending firmware header...")
    hdr_msg = build_fw_header(node_id, len(fw_data), fw_crc)
    hdr_ext_msg = build_fw_header_ext(node_id, fw_crc, major, minor, patch)

    # The node ACKs only after receiving BOTH frames, so send both first.
    try:
        bus.send(hdr_msg)
        time.sleep(0.02)
        bus.send(hdr_ext_msg)
    except can.CanError as exc:
        _err(f"CAN send error during header phase: {exc}")
        return False

    hdr_resp = _wait_for_response(reader, FW_HEADER_ACK,
                                  node_id=node_id, timeout=HEADER_ACK_TIMEOUT)
    if hdr_resp is None:
        _err("Timeout waiting for FW_HEADER_ACK.")
        return False

    hdr_status = hdr_resp.get("status", 0xFF)
    if hdr_status == HEADER_TOO_LARGE:
        _err("Node rejected firmware: image too large for available slot.")
        return False
    if hdr_status == HEADER_INVALID:
        _err("Node rejected firmware header as invalid.")
        return False
    if hdr_status != HEADER_OK:
        _err(f"Unexpected header ACK status: 0x{hdr_status:02X}")
        return False
    _ok("Firmware header accepted.")

    # ------------------------------------------------------------------
    # 2. Transfer blocks
    # ------------------------------------------------------------------
    _info(f"Transferring {len(fw_data)} bytes in {num_blocks} blocks...")
    print()
    start_time = time.monotonic()
    transfer_start = time.time()

    for block_idx in range(num_blocks):
        # Check overall transfer timeout
        if time.time() - transfer_start > TRANSFER_TIMEOUT:
            _err(f"Transfer timeout exceeded ({TRANSFER_TIMEOUT:.0f}s). Aborting.")
            bus.send(build_command(FW_ABORT, node_id))
            return False

        block_offset = block_idx * BLOCK_SIZE
        block_data = fw_data[block_offset : block_offset + BLOCK_SIZE]
        # Pad the last block to BLOCK_SIZE with 0xFF so the CRC matches the
        # target side, which computes CRC over the full (erased) flash block.
        if len(block_data) < BLOCK_SIZE:
            block_data = block_data + b'\xFF' * (BLOCK_SIZE - len(block_data))
        block_crc = compute_block_crc32(block_data)

        block_ok = False
        for block_attempt in range(1, BLOCK_RETRY_MAX + 1):
            if block_attempt > 1:
                _warn(f"Retrying block {block_idx} (attempt {block_attempt}/{BLOCK_RETRY_MAX})...")

            # Split block into 6-byte chunks and send with DATA frames
            num_chunks = ceil(len(block_data) / DATA_BYTES_PER_FRAME)
            global_seq_base = block_idx * FRAMES_PER_BLOCK
            transfer_failed = False

            for chunk_idx in range(num_chunks):
                chunk_offset = chunk_idx * DATA_BYTES_PER_FRAME
                chunk = block_data[chunk_offset : chunk_offset + DATA_BYTES_PER_FRAME]
                seq = global_seq_base + chunk_idx
                data_msg = build_data_frame(seq, chunk)

                # Send data frame and wait for ACK
                ack_received = False
                for send_attempt in range(1, MAX_RETRIES + 1):
                    try:
                        bus.send(data_msg)
                    except can.CanError as exc:
                        _err(f"CAN send error on data frame seq={seq}: {exc}")
                        transfer_failed = True
                        break
                    ack = _wait_for_data_ack(reader, expected_seq=seq, timeout=DATA_ACK_TIMEOUT)
                    if ack is not None:
                        if ack["ok"]:
                            ack_received = True
                            break
                        else:
                            _warn(f"Data ACK for seq {seq} returned status {ack['status']}")
                            continue  # Retry the send on NACK
                    if send_attempt < MAX_RETRIES:
                        pass  # Silently retry to avoid flooding console

                if not ack_received:
                    _err(f"Failed to get ACK for data frame seq={seq} after {MAX_RETRIES} attempts.")
                    transfer_failed = True
                    break

            if transfer_failed:
                continue  # Retry the whole block

            # Send block-done marker
            done_msg = build_fw_block_done(node_id, block_idx, block_crc)
            try:
                block_resp = _send_with_retry(
                    bus, reader, done_msg, FW_BLOCK_ACK,
                    node_id=node_id, timeout=BLOCK_ACK_TIMEOUT,
                    description=f"FW_BLOCK_ACK (block {block_idx})",
                )
            except TimeoutError:
                _err(f"Timeout waiting for block {block_idx} ACK.")
                continue  # Retry the block

            if block_resp.get("ok", False):
                block_ok = True
                break
            else:
                _warn(f"Block {block_idx} CRC mismatch reported by node.")
                # Will retry

        if not block_ok:
            _err(f"Block {block_idx} failed after {BLOCK_RETRY_MAX} attempts.  Aborting.")
            bus.send(build_command(FW_ABORT, node_id))
            return False

        # Update progress display
        bar = _progress_bar(block_idx + 1, num_blocks, start_time)
        print(f"\r  {bar}", end="", flush=True)

    print()  # Newline after progress bar
    elapsed = time.monotonic() - start_time
    _ok(f"Firmware transfer complete ({elapsed:.1f}s).")

    # ------------------------------------------------------------------
    # 3. Verify
    # ------------------------------------------------------------------
    _info("Requesting firmware verification on node...")
    verify_msg = build_command(FW_VERIFY, node_id)
    try:
        verify_resp = _send_with_retry(
            bus, reader, verify_msg, FW_VERIFY_RESULT,
            node_id=node_id, timeout=VERIFY_TIMEOUT,
            description="FW_VERIFY_RESULT",
        )
    except TimeoutError:
        _err("Timeout waiting for firmware verification result.")
        return False

    computed_crc = verify_resp.get("computed_crc", 0)
    _info(f"Expected CRC : 0x{fw_crc:08X}")
    _info(f"Computed CRC : 0x{computed_crc:08X}")

    if not verify_resp.get("match", False):
        _err("CRC MISMATCH -- firmware verification FAILED.  Will NOT activate.")
        _err("The firmware image on the node does not match the source file.")
        bus.send(build_command(FW_ABORT, node_id))
        return False

    _ok("Firmware CRC verified successfully.")

    # ------------------------------------------------------------------
    # 4. Activate
    # ------------------------------------------------------------------
    _info("Activating new firmware on node...")
    activate_msg = build_command(FW_ACTIVATE, node_id)
    try:
        act_resp = _send_with_retry(
            bus, reader, activate_msg, FW_ACTIVATE_ACK,
            node_id=node_id, timeout=ACTIVATE_TIMEOUT,
            description="FW_ACTIVATE_ACK",
        )
    except TimeoutError:
        _err("Timeout waiting for firmware activation acknowledgement.")
        return False

    if not act_resp.get("ok", False):
        _err(f"Firmware activation failed (status=0x{act_resp.get('status', 0xFF):02X}).")
        return False

    _ok("Firmware activation acknowledged by node.")
    return True


# ---------------------------------------------------------------------------
# Main flow
# ---------------------------------------------------------------------------

def main() -> None:
    """Entry point for the interactive CAN flasher tool."""
    colorama_init(autoreset=False)

    print()
    print(f"{Fore.CYAN}{'=' * 60}{Style.RESET_ALL}")
    print(f"{Fore.CYAN}  AxxCanFlash -- STM32 CAN-Bus Firmware Flasher{Style.RESET_ALL}")
    print(f"{Fore.CYAN}{'=' * 60}{Style.RESET_ALL}")
    print()

    bus: Optional[can.Bus] = None
    notifier: Optional[can.Notifier] = None

    try:
        # ==============================================================
        # Step 1 -- Detect CAN adapters
        # ==============================================================
        interface, channel = _detect_and_select_adapter()

        # ==============================================================
        # Step 2 -- Select baud rate
        # ==============================================================
        baud_labels = [f"{r // 1000} kbit/s" for r in BAUD_RATES]
        baud_idx = _prompt_choice("Select baud rate", baud_labels)
        bitrate = BAUD_RATES[baud_idx]

        # ==============================================================
        # Step 3 -- Open CAN bus
        # ==============================================================
        bus = _open_bus(interface, channel, bitrate)
        reader = can.BufferedReader()
        notifier = can.Notifier(bus, [reader])

        # ==============================================================
        # Step 4 -- Scan for nodes
        # ==============================================================
        nodes = scan_nodes(bus, reader)
        print_node_table(nodes)

        if not nodes:
            _err("No nodes discovered.  Check wiring, baud rate, and adapter.")
            return

        # ==============================================================
        # Step 5 -- Select target node
        # ==============================================================
        if len(nodes) == 1:
            target = nodes[0]
            _info(f"Only one node found -- auto-selecting node 0x{target['node_id']:02X}.")
        else:
            node_labels = [
                f"Node 0x{n['node_id']:02X}  "
                f"(v{n.get('major','?')}.{n.get('minor','?')}.{n.get('patch','?')}, "
                f"{n.get('state_name','?')})"
                for n in nodes
            ]
            node_idx = _prompt_choice("Select target node", node_labels)
            target = nodes[node_idx]

        target_id: int = target["node_id"]
        _info(f"Target node: 0x{target_id:02X}")

        # ==============================================================
        # Step 6 -- Select firmware file
        # ==============================================================
        while True:
            fw_path = _prompt_input("Path to firmware file (.bin or .hex)")
            fw_path = fw_path.strip('"').strip("'")
            if os.path.isfile(fw_path):
                break
            _err(f"File not found: {fw_path}")

        # ==============================================================
        # Step 7 -- Pre-flight checks
        # ==============================================================
        _info(f"Loading firmware: {fw_path}")
        try:
            fw_data = load_firmware(fw_path)
        except (FileNotFoundError, ValueError, ImportError, OSError) as exc:
            _err(str(exc))
            return

        info = validate_firmware(fw_data, max_size=DEFAULT_MAX_SIZE)
        if not info["valid"]:
            _err(info["error"])
            return

        _ok(f"Firmware size  : {info['size']} bytes ({info['num_blocks']} blocks)")
        _ok(f"Firmware CRC32 : {info['crc32_hex']}")

        # Try to parse version from filename
        fw_version = parse_version_from_filename(os.path.basename(fw_path))
        if fw_version:
            _info(f"Detected version from filename: {fw_version[0]}.{fw_version[1]}.{fw_version[2]}")
            if not _prompt_yes_no("Use this version?"):
                fw_version = None

        if fw_version is None:
            fw_version = _prompt_version()

        major, minor, patch = fw_version
        _info(f"Firmware version: {major}.{minor}.{patch}")

        print()
        print(f"  {Fore.YELLOW}Target node : 0x{target_id:02X}{Style.RESET_ALL}")
        print(f"  {Fore.YELLOW}File        : {os.path.basename(fw_path)}{Style.RESET_ALL}")
        print(f"  {Fore.YELLOW}Size        : {info['size']} bytes{Style.RESET_ALL}")
        print(f"  {Fore.YELLOW}CRC-32      : {info['crc32_hex']}{Style.RESET_ALL}")
        print(f"  {Fore.YELLOW}Version     : {major}.{minor}.{patch}{Style.RESET_ALL}")
        print()

        if not _prompt_yes_no("Proceed with firmware update?"):
            _warn("Aborted by user.")
            return

        # ==============================================================
        # Step 8 -- Enter DFU mode
        # ==============================================================
        _info("Sending ENTER_DFU command...")
        enter_dfu_msg = build_command(ENTER_DFU, target_id)
        try:
            dfu_resp = _send_with_retry(
                bus, reader, enter_dfu_msg, DFU_READY,
                node_id=target_id, timeout=DFU_READY_TIMEOUT,
                description="DFU_READY",
            )
        except TimeoutError:
            _err("Node did not enter DFU mode within timeout.")
            _err("The node may need a manual reset or may not support DFU over CAN.")
            return

        _ok("Node entered DFU mode.")

        # Brief re-scan to confirm DFU state
        time.sleep(0.5)
        rescan = scan_nodes(bus, reader, timeout=1.0)
        dfu_confirmed = any(
            n["node_id"] == target_id and n.get("state") == NODE_STATE_DFU
            for n in rescan
        )
        if dfu_confirmed:
            _ok("DFU state confirmed via re-scan.")
        else:
            _warn("Could not confirm DFU state via re-scan (continuing anyway).")

        # ==============================================================
        # Step 9 -- Transfer, verify, activate
        # ==============================================================
        success = _transfer_firmware(
            bus, reader, target_id, fw_data, info["crc32"], fw_version,
        )

        if not success:
            _err("Firmware update FAILED.")
            return

        # ==============================================================
        # Step 10 -- Post-activation confirmation
        # ==============================================================
        _info(f"Waiting {POST_ACTIVATE_DELAY:.0f}s for node to reboot with new firmware...")
        time.sleep(POST_ACTIVATE_DELAY)

        confirm_nodes = scan_nodes(bus, reader, timeout=2.0)
        confirmed = False
        for n in confirm_nodes:
            if n["node_id"] == target_id:
                new_ver = f"{n.get('major','?')}.{n.get('minor','?')}.{n.get('patch','?')}"
                expected_ver = f"{major}.{minor}.{patch}"
                if new_ver == expected_ver:
                    confirmed = True
                    _ok(f"Node 0x{target_id:02X} is running firmware v{new_ver}.")
                else:
                    _warn(
                        f"Node 0x{target_id:02X} responded with v{new_ver} "
                        f"(expected v{expected_ver})."
                    )
                break

        if not confirmed and not any(n["node_id"] == target_id for n in confirm_nodes):
            _warn("Node did not respond to post-activation scan (it may still be rebooting).")

        # ==============================================================
        # Step 11 -- Done
        # ==============================================================
        print()
        print(f"{Fore.GREEN}{'=' * 60}{Style.RESET_ALL}")
        print(f"{Fore.GREEN}  Firmware update completed successfully!{Style.RESET_ALL}")
        print(f"{Fore.GREEN}  Node 0x{target_id:02X} -> v{major}.{minor}.{patch}{Style.RESET_ALL}")
        print(f"{Fore.GREEN}{'=' * 60}{Style.RESET_ALL}")
        print()

    except KeyboardInterrupt:
        print()
        _warn("Interrupted by user.")
        if bus is not None:
            _info("Sending FW_ABORT to bus (broadcast)...")
            try:
                bus.send(build_command(FW_ABORT, BROADCAST_NODE_ID))
            except Exception:
                pass

    except can.CanError as exc:
        _err(f"CAN bus error: {exc}")

    except TimeoutError as exc:
        _err(str(exc))

    except Exception as exc:
        _err(f"Unexpected error: {exc}")
        raise

    finally:
        if notifier is not None:
            try:
                notifier.stop()
            except Exception:
                pass
        if bus is not None:
            try:
                bus.shutdown()
                _info("CAN bus shut down.")
            except Exception:
                pass


if __name__ == "__main__":
    main()
