#!/usr/bin/env python3
"""
pi_sensor.py — Main operator terminal (Operator 1: movement + sensors)
Runs TCP relay for second_terminal.py (Operator 2: arm)
"""

import importlib.util, os, struct, serial, time, sys, select, logging

_MOTION_STATE_FILE = '/tmp/alex_motion'

def _write_motion(state: str):
    """Write the current motion state and speed for the SLAM process to read."""
    try:
        with open(_MOTION_STATE_FILE, 'w') as _f:
            _f.write(f'{state} {_cur_speed} {time.time():.6f}\n')
    except Exception:
        pass

os.environ["LIBCAMERA_LOG_LEVELS"] = "*:FATAL"
logging.getLogger("picamera2").setLevel(logging.ERROR)

def ensureSystemPython():
    in_venv = os.environ.get("VIRTUAL_ENV") or getattr(sys, "base_prefix", sys.prefix) != sys.prefix
    if not in_venv:
        return
    try:
        import picamera2  # noqa: F401
        return
    except Exception:
        pass
    sp = "/usr/bin/python3"
    if os.path.exists(sp):
        os.execv(sp, [sp, os.path.abspath(__file__)])

ensureSystemPython()

from alex_camera import cameraOpen, cameraClose, captureGreyscaleFrame, renderGreyscaleFrame
from second_terminal import relay

# ---- Serial ----
PORT = os.environ.get("ROBOT_PORT")
if not PORT:
    for _cand in ("/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB0", "/dev/ttyUSB1"):
        if os.path.exists(_cand):
            PORT = _cand
            break
if not PORT:
    PORT = "/dev/ttyACM0"

BAUDRATE = 9600
_ser = None

def openSerial():
    global _ser
    _ser = serial.Serial(PORT, BAUDRATE, timeout=5)
    print(f"[serial] Connected to {PORT}")
    time.sleep(2)

def closeSerial():
    if _ser and _ser.is_open:
        _ser.close()

# ---- TPacket constants (must match Arduino + second_terminal.py) ----
PACKET_TYPE_COMMAND  = 0
PACKET_TYPE_RESPONSE = 1

COMMAND_ESTOP      = 0
COMMAND_COLOR      = 1
COMMAND_MOVE_FWD   = 10
COMMAND_MOVE_BACK  = 11
COMMAND_TURN_LEFT  = 12
COMMAND_TURN_RIGHT = 13
COMMAND_SPEED_UP   = 14
COMMAND_SPEED_DOWN = 15
COMMAND_STOP       = 16
COMMAND_ARM_BASE     = 20
COMMAND_ARM_SHOULDER = 21
COMMAND_ARM_ELBOW    = 22
COMMAND_ARM_GRIPPER  = 23
COMMAND_ARM_HOME     = 24

RESP_OK     = 0
RESP_STATUS = 1
RESP_SPEED  = 2
RESP_COLOR  = 4

STATE_RUNNING = 0
STATE_STOPPED = 1

MAX_STR_LEN  = 32
PARAMS_COUNT = 16
TPACKET_SIZE = 100
TPACKET_FMT  = f'<BB2x{MAX_STR_LEN}s{PARAMS_COUNT}I'
MAGIC        = b'\xDE\xAD'
FRAME_SIZE   = 103

def xor(data):
    cs = 0
    for b in data:
        cs ^= b
    return cs

def packFrame(packetType, command, data=b'', params=None):
    if params is None:
        params = [0] * PARAMS_COUNT
    dp = (data + b'\x00' * MAX_STR_LEN)[:MAX_STR_LEN]
    pkt = struct.pack(TPACKET_FMT, packetType, command, dp, *params)
    return MAGIC + pkt + bytes([xor(pkt)])

def sendCommand(cmd, params=None):
    _ser.write(packFrame(PACKET_TYPE_COMMAND, cmd, params=params))

def receiveFrame():
    while True:
        b = _ser.read(1)
        if not b: return None
        if b[0] != 0xDE: continue
        b = _ser.read(1)
        if not b or b[0] != 0xAD: continue
        raw = b''
        while len(raw) < TPACKET_SIZE:
            chunk = _ser.read(TPACKET_SIZE - len(raw))
            if not chunk: return None
            raw += chunk
        cs = _ser.read(1)
        if not cs or cs[0] != xor(raw): continue
        f = struct.unpack(TPACKET_FMT, raw)
        return {'packetType': f[0], 'command': f[1], 'data': f[2], 'params': list(f[3:])}

# ---- State ----
_estop = STATE_RUNNING
_camera = None
_frames = 10
_cur_speed = 170  # mirrors g_speed on the Arduino (initial value matches robotlib.ino)

def processPacket(pkt):
    global _estop, _cur_speed
    cmd = pkt['command']
    if pkt['packetType'] == PACKET_TYPE_RESPONSE:
        if cmd == RESP_STATUS:
            _estop = pkt['params'][0]
            print(f"  -> {'STOPPED' if _estop else 'RUNNING'}")
        elif cmd == RESP_COLOR:
            r, g, b = pkt['params'][0], pkt['params'][1], pkt['params'][2]
            print(f"  R={r} Hz  G={g} Hz  B={b} Hz")
        elif cmd == RESP_SPEED:
            _cur_speed = pkt['params'][0]
            print(f"  Speed: {_cur_speed}")
        elif cmd == RESP_OK:
            debug = pkt['data'].rstrip(b'\x00').decode('ascii', errors='replace')
            if debug:
                print(f"  {debug}")

def handleInput(line):
    global _frames, _camera

    # Movement and speed commands: send TPacket frames
    if line in ('w', 'f'):
        sendCommand(COMMAND_MOVE_FWD)
        _write_motion('forward')
        print("going front")
    elif line in ('s', 'b'):
        sendCommand(COMMAND_MOVE_BACK)
        _write_motion('backward')
        print("going back")
    elif line in ('a',):
        sendCommand(COMMAND_TURN_LEFT)
        _write_motion('left')
        print("turning left")
    elif line in ('d', 'r'):
        sendCommand(COMMAND_TURN_RIGHT)
        _write_motion('right')
        print("turning right")
    elif line == 'x':
        sendCommand(COMMAND_STOP)
        _write_motion('stop')
        print("stopping")
    elif line in ('+', '='):
        sendCommand(COMMAND_SPEED_UP)
        print("speeding up")
    elif line == '-':
        sendCommand(COMMAND_SPEED_DOWN)
        print("slowing down")
    elif line == 'e':
        sendCommand(COMMAND_ESTOP)
        _write_motion('stop')
        print("emergency stop")
    elif line == 'c':
        if _estop: print("  Refused: E-Stop"); return
        sendCommand(COMMAND_COLOR)
    elif line == 'p':
        if _estop: print("  Refused: E-Stop"); return
        if _frames <= 0: print("  No frames left"); return
        if not _camera:
            try: _camera = cameraOpen()
            except Exception as e: print(f"  Camera: {e}"); return
        renderGreyscaleFrame(captureGreyscaleFrame(_camera))
        _frames -= 1
        print(f"  Frames left: {_frames}")
    elif line == 'h':
        sendCommand(COMMAND_ARM_HOME)
        print("arm homing")
    elif len(line) >= 2 and line[0] in ('b', 's', 'e', 'g') and line[1:].isdigit():
        angle = int(line[1:])
        cmd_map = {'b': COMMAND_ARM_BASE, 's': COMMAND_ARM_SHOULDER,
                   'e': COMMAND_ARM_ELBOW, 'g': COMMAND_ARM_GRIPPER}
        sendCommand(cmd_map[line[0]], params=[angle] + [0] * (PARAMS_COUNT - 1))
        print(f"  arm {line[0]} -> {angle} deg")
    elif line == 'q':
        raise KeyboardInterrupt
    else:
        print("  w/s/a/d=move x=stop +/-=speed e=estop c=color p=camera q=quit")
        print("  h=arm home  b/s/e/g<angle>=arm (e.g. b090 s120 e145 g100)")

# ---- Main ----
if __name__ == '__main__':
    openSerial()
    relay.start()

    print("Ready. w/s/a/d=move x=stop +/-=speed e=estop c=color p=camera q=quit")
    try:
        _camera = cameraOpen()
    except:
        pass

    try:
        while True:
            if _ser.in_waiting >= FRAME_SIZE:
                pkt = receiveFrame()
                if pkt:
                    processPacket(pkt)
                    relay.onPacketReceived(packFrame(
                        pkt['packetType'], pkt['command'],
                        data=pkt['data'], params=pkt['params']))

            relay.checkSecondTerminal(_ser)

            r, _, _ = select.select([sys.stdin], [], [], 0)
            if r:
                line = sys.stdin.readline().strip()
                if line:
                    handleInput(line)
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        if _camera:
            try: cameraClose(_camera)
            except: pass
        relay.shutdown()
        closeSerial()
        print("Done.")
