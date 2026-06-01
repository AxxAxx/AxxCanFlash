"""
Real-time CAN bus monitor with CANopen frame decoding.

Supports IXXAT and Kvaser USB-CAN adapters via python-can.
Install: pip install python-can python-can[ixxat] python-can[kvaser]

Usage: python can_monitor.py [--bitrate 250000] [--interface ixxat] [--channel 0]
"""

import argparse
import signal
import sys

import can

# CANopen function code names (upper 4 bits of 11-bit COB-ID)
CANOPEN_FUNCTIONS = {
    0x000: "NMT",
    0x080: "SYNC/EMCY",
    0x100: "TIME",
    0x180: "TPDO1",
    0x200: "RPDO1",
    0x280: "TPDO2",
    0x300: "RPDO2",
    0x380: "TPDO3",
    0x400: "RPDO3",
    0x480: "TPDO4",
    0x500: "RPDO4",
    0x580: "SDO_RX",
    0x600: "SDO_TX",
    0x700: "HB/NMT-EC",
}

NMT_COMMANDS = {
    0x01: "Start",
    0x02: "Stop",
    0x80: "Pre-Op",
    0x81: "Reset Node",
    0x82: "Reset Comm",
}

NMT_STATES = {
    0x00: "Boot-up",
    0x04: "Stopped",
    0x05: "Operational",
    0x7F: "Pre-Operational",
}


def decode_canopen(msg: can.Message) -> str:
    """Decode a CANopen message into a human-readable description."""
    cob_id = msg.arbitration_id
    node_id = cob_id & 0x7F
    func_code = cob_id & 0x780  # upper bits (minus node_id)

    # NMT command (COB-ID 0x000)
    if cob_id == 0x000 and msg.dlc >= 2:
        cmd = NMT_COMMANDS.get(msg.data[0], f"cmd=0x{msg.data[0]:02X}")
        target = "all" if msg.data[1] == 0 else f"node {msg.data[1]}"
        return f"NMT {cmd} -> {target}"

    # SYNC (COB-ID 0x080, no node_id)
    if cob_id == 0x080:
        return "SYNC"

    # EMCY (COB-ID 0x080 + node_id)
    if func_code == 0x080 and node_id != 0:
        if msg.dlc >= 3:
            eec = int.from_bytes(msg.data[0:2], "little")
            er = msg.data[2]
            return f"EMCY node={node_id} code=0x{eec:04X} reg=0x{er:02X}"
        return f"EMCY node={node_id}"

    # Heartbeat / NMT Error Control (COB-ID 0x700 + node_id)
    if func_code == 0x700:
        if msg.dlc >= 1:
            state = NMT_STATES.get(msg.data[0], f"0x{msg.data[0]:02X}")
            return f"HB node={node_id} state={state}"
        return f"HB node={node_id}"

    # SDO response (0x580 + node_id)
    if func_code == 0x580 and msg.dlc >= 4:
        cs = (msg.data[0] >> 5) & 0x07
        index = int.from_bytes(msg.data[1:3], "little")
        sub = msg.data[3]
        if cs == 2:  # upload response
            val = msg.data[4:msg.dlc]
            return f"SDO_RX node={node_id} read 0x{index:04X}:{sub} = {val.hex()}"
        elif cs == 3:  # download response
            return f"SDO_RX node={node_id} write-ack 0x{index:04X}:{sub}"
        elif cs == 4:  # abort
            if msg.dlc >= 8:
                abort_code = int.from_bytes(msg.data[4:8], "little")
                return f"SDO_RX node={node_id} ABORT 0x{index:04X}:{sub} code=0x{abort_code:08X}"
        return f"SDO_RX node={node_id} cs={cs} idx=0x{index:04X}:{sub}"

    # SDO request (0x600 + node_id)
    if func_code == 0x600 and msg.dlc >= 4:
        cs = (msg.data[0] >> 5) & 0x07
        index = int.from_bytes(msg.data[1:3], "little")
        sub = msg.data[3]
        if cs == 2:  # upload request (read)
            return f"SDO_TX node={node_id} read-req 0x{index:04X}:{sub}"
        elif cs == 1:  # download request (write)
            val = msg.data[4:msg.dlc]
            return f"SDO_TX node={node_id} write 0x{index:04X}:{sub} = {val.hex()}"
        return f"SDO_TX node={node_id} cs={cs} idx=0x{index:04X}:{sub}"

    # PDOs
    func_name = CANOPEN_FUNCTIONS.get(func_code, None)
    if func_name and func_name.startswith(("TPDO", "RPDO")):
        return f"{func_name} node={node_id} [{msg.dlc}B]"

    return ""


def format_message(msg: can.Message, start_time: float) -> str:
    """Format a CAN message for display."""
    elapsed = msg.timestamp - start_time
    direction = "Rx"

    data_hex = " ".join(f"{b:02X}" for b in msg.data[:msg.dlc])
    data_padded = f"{data_hex:<23}"  # 8 bytes * 3 chars = 24, -1

    canopen_info = decode_canopen(msg)
    decoded = f"  | {canopen_info}" if canopen_info else ""

    fd_flag = " FD" if msg.is_fd else "   "
    brs_flag = "B" if msg.bitrate_switch else " "

    return (
        f"{elapsed:10.3f}s  {direction}{fd_flag}{brs_flag}  "
        f"0x{msg.arbitration_id:03X}  [{msg.dlc}]  {data_padded}{decoded}"
    )


def print_header():
    print()
    print("=" * 90)
    print("  AxxNode CAN Monitor — IXXAT USB-to-CAN V2")
    print("=" * 90)
    print(
        f"{'Time':>11}  {'Dir':5}  {'COB-ID':6}  {'DLC':5}  "
        f"{'Data':<23}  {'Decoded'}"
    )
    print("-" * 90)


def main():
    parser = argparse.ArgumentParser(description="CAN bus monitor (IXXAT / Kvaser)")
    parser.add_argument("--bitrate", type=int, default=250_000, help="CAN bitrate (default: 250000)")
    parser.add_argument("--interface", type=str, default="ixxat",
                        choices=["ixxat", "kvaser"], help="CAN adapter type (default: ixxat)")
    parser.add_argument("--channel", type=int, default=0, help="Adapter channel index (default: 0)")
    parser.add_argument("--fd", action="store_true", help="Enable CAN-FD mode")
    args = parser.parse_args()

    print(f"\nConnecting to {args.interface} channel {args.channel} at {args.bitrate} bps...")

    bus_kwargs = {
        "interface": args.interface,
        "channel": args.channel,
        "bitrate": args.bitrate,
    }
    if args.fd:
        bus_kwargs["fd"] = True
        bus_kwargs["data_bitrate"] = 2_000_000

    try:
        bus = can.Bus(**bus_kwargs)
    except can.CanError as e:
        print(f"\nError: Could not open {args.interface} device: {e}")
        print("\nTroubleshooting:")
        print("  1. Is your USB-CAN adapter plugged in?")
        print("  2. Is the correct driver installed?")
        print("     IXXAT: VCI V4 driver from https://www.ixxat.com/support/downloads")
        print("     Kvaser: CANlib from https://www.kvaser.com/download/")
        print("  3. pip install python-can python-can[ixxat] python-can[kvaser]")
        sys.exit(1)

    print_header()

    msg_count = 0
    start_time = None
    running = True

    def stop(sig, frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)

    try:
        while running:
            msg = bus.recv(timeout=0.5)
            if msg is None:
                continue

            if start_time is None:
                start_time = msg.timestamp

            msg_count += 1
            print(format_message(msg, start_time))

    except KeyboardInterrupt:
        pass
    finally:
        bus.shutdown()
        print(f"\n{'─' * 90}")
        print(f"  Stopped. {msg_count} messages captured.")
        print()


if __name__ == "__main__":
    main()
