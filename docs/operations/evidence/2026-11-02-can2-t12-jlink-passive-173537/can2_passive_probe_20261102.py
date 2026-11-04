"""Passive J-Link attach. No halt, resume, reset, Flash or target-memory writes."""
import ctypes
import datetime
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
STAMP = datetime.datetime.now(datetime.timezone(datetime.timedelta(hours=8))).strftime('%Y-%m-%d-can2-passive-%H%M%S-%f')
OUT = ROOT / 'out' / 'flash' / STAMP
OUT.mkdir(parents=True, exist_ok=False)
j = ctypes.WinDLL('E:/SEGGER/JLink_V984/JLink_x64.dll')
j.JLINKARM_ExecCommand.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int]
j.JLINKARM_ExecCommand.restype = ctypes.c_int
j.JLINKARM_Open.restype = ctypes.c_char_p
j.JLINKARM_EMU_SelectByUSBSN.argtypes = [ctypes.c_uint32]
j.JLINKARM_EMU_SelectByUSBSN.restype = ctypes.c_int
j.JLINKARM_Connect.restype = ctypes.c_int
j.JLINKARM_TIF_Select.argtypes = [ctypes.c_int]
j.JLINKARM_SetSpeed.argtypes = [ctypes.c_uint32]
j.JLINKARM_ReadMemEx.argtypes = [ctypes.c_uint32, ctypes.c_uint32, ctypes.c_void_p, ctypes.c_uint32]
j.JLINKARM_ReadMemEx.restype = ctypes.c_int
result = {'started_at': datetime.datetime.now().astimezone().isoformat(), 'probe_serial': 69730334,
          'mode': 'ForceAttachTarget; inhibit retries; background reads only; no halt/reset/go/write',
          'private_directory': str(OUT)}

def command(value):
    assert value in ('DisableAutoUpdateFW', 'SuppressGUI 1', 'InhibitConnectRetries = 1', 'ForceAttachTarget = 1', 'Device = Cortex-M3')
    error = ctypes.create_string_buffer(1024)
    rc = j.JLINKARM_ExecCommand(value.encode('ascii'), error, len(error))
    if rc < 0:
        raise RuntimeError(value + ': ' + error.value.decode(errors='replace'))

def read(address, size):
    buffer = (ctypes.c_uint8 * size)()
    rc = j.JLINKARM_ReadMemEx(address, size, buffer, 0)
    if rc != size:
        raise RuntimeError(f'Read failed at {address:#x}: {rc}/{size}')
    return bytes(buffer)

opened = False
try:
    for value in ('DisableAutoUpdateFW', 'SuppressGUI 1', 'InhibitConnectRetries = 1', 'ForceAttachTarget = 1'):
        command(value)
    if j.JLINKARM_EMU_SelectByUSBSN(result['probe_serial']) < 0:
        raise RuntimeError('Requested J-Link probe is unavailable')
    error = j.JLINKARM_Open()
    if error:
        raise RuntimeError(error.decode(errors='replace'))
    opened = True
    command('Device = Cortex-M3')
    j.JLINKARM_TIF_Select(1)
    j.JLINKARM_SetSpeed(1000)
    if j.JLINKARM_Connect() < 0:
        raise RuntimeError('SWD attach failed; no reset retry attempted')
    result['dhcsr_before'] = hex(int.from_bytes(read(0xE000EDF0, 4), 'little'))
    result['cpu_halted'] = bool(int(result['dhcsr_before'], 16) & (1 << 17))
    result['vtor'] = hex(int.from_bytes(read(0xE000ED08, 4), 'little'))
    for name, address, size in [('flash', 0x08000000, 0x40000), ('ram', 0x20000000, 0x10000)]:
        data = read(address, size)
        (OUT / (name + '.bin')).write_bytes(data)
        result[name] = {'bytes': size, 'sha256': hashlib.sha256(data).hexdigest()}
        if name == 'flash':
            marker = b'PATROL_VEHICLE_CHASSIS_FW_VERSION='
            offset = data.find(marker)
            result['version_marker'] = data[offset:offset+100].split(b'\0')[0].decode('ascii', errors='replace') if offset >= 0 else None
    result['can2_registers'] = {name: hex(int.from_bytes(read(address, 4), 'little')) for name, address in
                              [('MCR', 0x40006800), ('MSR', 0x40006804), ('RF0R', 0x4000680C), ('ESR', 0x40006818), ('BTR', 0x4000681C)]}
    result['dhcsr_after'] = hex(int.from_bytes(read(0xE000EDF0, 4), 'little'))
except Exception as exc:
    result['error'] = f'{type(exc).__name__}: {exc}'
finally:
    if opened:
        j.JLINKARM_Close()
    result['finished_at'] = datetime.datetime.now().astimezone().isoformat()
    (OUT / 'preflight.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    (ROOT / 'out/logs/can2-passive-latest.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
if 'error' in result:
    sys.exit(1)
