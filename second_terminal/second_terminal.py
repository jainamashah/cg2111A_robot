#!/usr/bin/env python3
"""
Studio 16: Robot Integration
second_terminal.py  -  Second operator terminal.

This terminal connects to pi_sensor.py over TCP.  It:
  - Displays every TPacket forwarded from the robot (via pi_sensor.py).
  - Sends a software E-Stop command when you type 'e'.

Architecture
------------
   [Arduino] <--USB serial--> [pi_sensor.py] <--TCP--> [second_terminal.py]
                                (TCP server,               (TCP client,
                                 port 65432)                localhost:65432)

Run pi_sensor.py FIRST (it starts the TCP server), then run this script.
Both scripts run on the same Raspberry Pi.

IMPORTANT: Update the TPacket constants below to match your pi_sensor.py.
---------------------------------------------------------------------------
The packet constants (PACKET_TYPE_*, COMMAND_*, RESP_*, STATE_*, sizes) are
duplicated here from pi_sensor.py.  They MUST stay in sync with your
pi_sensor.py (and with the Arduino sketch).  Update them whenever you change
your protocol.

Tip: consider abstracting all TPacket constants into a shared file (e.g.
packets.py) that both pi_sensor.py and second_terminal.py import, so there
is only one place to update them.  You do not have to do this now, but it
avoids hard-to-find bugs caused by constants getting out of sync.

Commands
--------
    e         Send a software E-Stop to the robot (same as pressing the button).
    x         Stop motion / clear E-Stop latch.
    c         Request color sensor reading.
    f,b,a,r   Forward, Backward, Left, Right.
    +,-       Speed up / slow down.
    B<angle>  Move arm base to angle (0-180).
    S<angle>  Move arm shoulder to angle (60-180).
    E<angle>  Move arm elbow to angle (110-170).
    G<angle>  Move arm gripper to angle (90-120).
    H         Home all arm servos to 90 degrees.
    V<ms>     Set arm speed (ms per degree, default 10).
    cmd N     Send raw command ID N (0..255).
    q         Quit.

Usage
-----
    source env/bin/activate
    python3 second_terminal/second_terminal.py

Press Ctrl+C to exit.
"""

import select
import struct
import sys
import time

# net_utils is imported with an absolute import because this script is designed
# to be run directly (python3 second_terminal/second_terminal.py), which adds
# this file's directory to sys.path automatically.
from net_utils import TCPClient, sendTPacketFrame, recvTPacketFrame


# ---------------------------------------------------------------------------
# Connection settings
# ---------------------------------------------------------------------------
# Both scripts run on the same Pi, so the host is 'localhost'.
# Change PI_HOST to the Pi's IP address if you run this from a different machine.
PI_HOST = 'localhost'
PI_PORT = 65432


# ---------------------------------------------------------------------------
# TPacket constants
# ---------------------------------------------------------------------------
# IMPORTANT: keep these in sync with your pi_sensor.py and the Arduino sketch.

PACKET_TYPE_COMMAND  = 0
PACKET_TYPE_RESPONSE = 1
PACKET_TYPE_MESSAGE  = 2

COMMAND_ESTOP = 0
COMMAND_COLOR = 1
COMMAND_MOVE_FWD = 10
COMMAND_MOVE_BACK = 11
COMMAND_TURN_LEFT = 12
COMMAND_TURN_RIGHT = 13
COMMAND_SPEED_UP = 14
COMMAND_SPEED_DOWN = 15
COMMAND_STOP = 16
COMMAND_ARM_BASE     = 20
COMMAND_ARM_SHOULDER = 21
COMMAND_ARM_ELBOW    = 22
COMMAND_ARM_GRIPPER  = 23
COMMAND_ARM_HOME     = 24
COMMAND_ARM_SPEED    = 25

RESP_OK     = 0
RESP_STATUS = 1
RESP_COLOR  = 4

STATE_RUNNING = 0
STATE_STOPPED = 1

MAX_STR_LEN  = 32
PARAMS_COUNT = 16
TPACKET_SIZE = 1 + 1 + 2 + MAX_STR_LEN + (PARAMS_COUNT * 4)   # = 100
TPACKET_FMT  = f'<BB2x{MAX_STR_LEN}s{PARAMS_COUNT}I'

MAGIC      = b'\xDE\xAD'
FRAME_SIZE = len(MAGIC) + TPACKET_SIZE + 1   # = 103


# ---------------------------------------------------------------------------
# TPacket helpers
# ---------------------------------------------------------------------------

def _computeChecksum(data: bytes) -> int:
    result = 0
    for b in data:
        result ^= b
    return result


def _packFrame(packetType, command, data=b'', params=None):
    """Pack a TPacket into a 103-byte framed byte string."""
    if params is None:
        params = [0] * PARAMS_COUNT
    data_padded  = (data + b'\x00' * MAX_STR_LEN)[:MAX_STR_LEN]
    packet_bytes = struct.pack(TPACKET_FMT, packetType, command,
                               data_padded, *params)
    return MAGIC + packet_bytes + bytes([_computeChecksum(packet_bytes)])


def _unpackFrame(frame: bytes):
    """Validate checksum and unpack a 103-byte frame.  Returns None if corrupt."""
    if len(frame) != FRAME_SIZE or frame[:2] != MAGIC:
        return None
    raw = frame[2:2 + TPACKET_SIZE]
    if frame[-1] != _computeChecksum(raw):
        return None
    fields = struct.unpack(TPACKET_FMT, raw)
    return {
        'packetType': fields[0],
        'command':    fields[1],
        'data':       fields[2],
        'params':     list(fields[3:]),
    }


# ---------------------------------------------------------------------------
# Packet display
# ---------------------------------------------------------------------------

_estop_active = False


def _classifyColorReading(r: int, g: int, b: int):
    total = r + g + b
    if total <= 0:
        return "Unknown", (0.0, 0.0, 0.0)

    channels = [
        ("Red", r),
        ("Green", g),
        ("Blue", b),
    ]
    channels.sort(key=lambda item: item[1], reverse=True)

    top_name, top_value = channels[0]
    second_value = channels[1][1]
    ratios = (r / total, g / total, b / total)

    if top_value < 1000:
        return "Unknown", ratios
    if top_value / max(second_value, 1) < 1.12:
        return "Unknown/Mixed", ratios

    return top_name, ratios


def _printPacket(pkt):
    """Pretty-print a TPacket forwarded from the robot."""
    global _estop_active

    ptype = pkt['packetType']
    cmd   = pkt['command']

    if ptype == PACKET_TYPE_RESPONSE:
        if cmd == RESP_OK:
            print("[robot] OK")
        elif cmd == RESP_STATUS:
            state         = pkt['params'][0]
            _estop_active = (state == STATE_STOPPED)
            print(f"[robot] Status: {'STOPPED' if _estop_active else 'RUNNING'}")
        elif cmd == RESP_COLOR:
            r, g, b = pkt['params'][0], pkt['params'][1], pkt['params'][2]
            detected, ratios = _classifyColorReading(r, g, b)
            print(f"[robot] Color (Hz): R={r} G={g} B={b}")
            print(f"[robot] Detected color: {detected}")
            print(f"[robot] Color mix: R={ratios[0]:.1%} G={ratios[1]:.1%} B={ratios[2]:.1%}")
        else:
            print(f"[robot] Response: unknown command {cmd}")
        # Print any debug string embedded in the data field.
        debug = pkt['data'].rstrip(b'\x00').decode('ascii', errors='replace')
        if debug:
            print(f"[robot] Debug: {debug}")

    elif ptype == PACKET_TYPE_MESSAGE:
        msg = pkt['data'].rstrip(b'\x00').decode('ascii', errors='replace')
        print(f"[robot] Message: {msg}")

    else:
        print(f"[robot] Packet: type={ptype}, cmd={cmd}")


# ---------------------------------------------------------------------------
# Input handling
# ---------------------------------------------------------------------------

_ARM_CMDS = {
    'B': (COMMAND_ARM_BASE, "Base"),
    'S': (COMMAND_ARM_SHOULDER, "Shoulder"),
    'E': (COMMAND_ARM_ELBOW, "Elbow"),
    'G': (COMMAND_ARM_GRIPPER, "Gripper"),
    'V': (COMMAND_ARM_SPEED, "Arm speed"),
}


def _handleArmInput(raw_line: str, client: TCPClient):
    """Handle arm commands: B<angle>, S<angle>, E<angle>, G<angle>, H, V<ms>."""
    prefix = raw_line[0]

    if prefix == 'H':
        frame = _packFrame(PACKET_TYPE_COMMAND, COMMAND_ARM_HOME)
        sendTPacketFrame(client.sock, frame)
        print("[second_terminal] Sent: ARM HOME")
        return

    if prefix not in _ARM_CMDS:
        print(f"[second_terminal] Unknown arm command: {prefix}")
        return

    cmd_id, name = _ARM_CMDS[prefix]
    angle_str = raw_line[1:]
    if not angle_str or not angle_str.isdigit():
        print(f"[second_terminal] Usage: {prefix}<angle>  (e.g. {prefix}090)")
        return

    angle = int(angle_str)
    params = [0] * PARAMS_COUNT
    params[0] = angle
    frame = _packFrame(PACKET_TYPE_COMMAND, cmd_id, params=params)
    sendTPacketFrame(client.sock, frame)
    print(f"[second_terminal] Sent: {name} -> {angle} deg")


def _handleInput(line: str, client: TCPClient):
    """Handle one line of keyboard input."""
    raw_line = line.strip()
    if not raw_line:
        return
    line = raw_line.lower()

    if line == 'help':
        print("[second_terminal] Commands: e x c f b a r + - B S E G H V cmd <id> q")
        print("  Arm: B<angle> base, S<angle> shoulder, E<angle> elbow, G<angle> gripper")
        print("       H home, V<ms> arm speed")
        return

    if line == 'e':
        frame = _packFrame(PACKET_TYPE_COMMAND, COMMAND_ESTOP)
        sendTPacketFrame(client.sock, frame)
        print("[second_terminal] Sent: E-STOP")

    elif line == 'x':
        frame = _packFrame(PACKET_TYPE_COMMAND, COMMAND_STOP)
        sendTPacketFrame(client.sock, frame)
        print("[second_terminal] Sent: STOP")

    elif line == 'c':
        frame = _packFrame(PACKET_TYPE_COMMAND, COMMAND_COLOR)
        sendTPacketFrame(client.sock, frame)
        print("[second_terminal] Sent: COLOR")

    elif line == 'f':
        frame = _packFrame(PACKET_TYPE_COMMAND, COMMAND_MOVE_FWD)
        sendTPacketFrame(client.sock, frame)
        print("[second_terminal] Sent: FWD")

    elif line == 'b':
        frame = _packFrame(PACKET_TYPE_COMMAND, COMMAND_MOVE_BACK)
        sendTPacketFrame(client.sock, frame)
        print("[second_terminal] Sent: BACK")

    elif line == 'a':
        frame = _packFrame(PACKET_TYPE_COMMAND, COMMAND_TURN_LEFT)
        sendTPacketFrame(client.sock, frame)
        print("[second_terminal] Sent: LEFT")

    elif line == 'r':
        frame = _packFrame(PACKET_TYPE_COMMAND, COMMAND_TURN_RIGHT)
        sendTPacketFrame(client.sock, frame)
        print("[second_terminal] Sent: RIGHT")

    elif line == '+':
        frame = _packFrame(PACKET_TYPE_COMMAND, COMMAND_SPEED_UP)
        sendTPacketFrame(client.sock, frame)
        print("[second_terminal] Sent: SPEED_UP")

    elif line == '-':
        frame = _packFrame(PACKET_TYPE_COMMAND, COMMAND_SPEED_DOWN)
        sendTPacketFrame(client.sock, frame)
        print("[second_terminal] Sent: SPEED_DOWN")

    # Arm commands — use raw_line to preserve case for B/S/E/G/H/V prefix
    elif raw_line[0] in 'BSEGHV' and (len(raw_line) == 1 or raw_line[1:].isdigit()):
        _handleArmInput(raw_line, client)

    elif line.startswith('cmd '):
        parts = line.split()
        if len(parts) != 2 or not parts[1].isdigit():
            print("[second_terminal] Usage: cmd <0..255>")
            return
        cmd = int(parts[1])
        if cmd < 0 or cmd > 255:
            print("[second_terminal] Command ID must be 0..255")
            return
        frame = _packFrame(PACKET_TYPE_COMMAND, cmd)
        sendTPacketFrame(client.sock, frame)
        print(f"[second_terminal] Sent: RAW CMD {cmd}")

    elif line == 'q':
        print("[second_terminal] Quitting.")
        raise KeyboardInterrupt

    else:
        print(f"[second_terminal] Unknown: '{line}'.  Type 'help' for commands.")


# ---------------------------------------------------------------------------
# Main loop
# ---------------------------------------------------------------------------

def run():
    client = TCPClient(host=PI_HOST, port=PI_PORT)
    print(f"[second_terminal] Connecting to pi_sensor.py at {PI_HOST}:{PI_PORT}...")

    if not client.connect(timeout=10.0):
        print("[second_terminal] Could not connect.")
        print("  Make sure pi_sensor.py is running and waiting for a"
              " second terminal connection.")
        sys.exit(1)

    print("[second_terminal] Connected!")
    print("[second_terminal] Commands: e x c f b a r + - B S E G H V cmd <id> q")
    print("[second_terminal] Incoming robot packets will be printed below.\n")

    try:
        while True:
            # Check for forwarded TPackets from pi_sensor.py (non-blocking).
            if client.hasData():
                frame = recvTPacketFrame(client.sock)
                if frame is None:
                    print("[second_terminal] Connection to pi_sensor.py closed.")
                    break
                pkt = _unpackFrame(frame)
                if pkt:
                    _printPacket(pkt)

            # Check for keyboard input (non-blocking via select).
            rlist, _, _ = select.select([sys.stdin], [], [], 0)
            if rlist:
                line = sys.stdin.readline()
                _handleInput(line, client)

            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\n[second_terminal] Exiting.")
    finally:
        client.close()


if __name__ == '__main__':
    run()
