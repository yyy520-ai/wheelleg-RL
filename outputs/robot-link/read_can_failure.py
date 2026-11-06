"""Attach without reset/halt and read the existing failure counters. No motor writes."""
import hashlib
import json
from pathlib import Path
import re
import struct
import sys

ROOT = Path('E:/RL')
sys.path.insert(0, str(ROOT/'outputs/robot-link/debug-python'))
from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper

build = ROOT/'下位机/RM_Ground_Template/MDK-ARM/Build/default'
mapping = (build/'RM_Ground_Template.map').read_text(encoding='utf-8')
def symbol(name):
    m = re.search(r'^\s+'+re.escape(name)+r'\s+(0x[0-9a-fA-F]+)\s+Data\s+(\d+)\s', mapping, re.M)
    if not m:
        raise ValueError(name)
    return int(m[1], 16), int(m[2])

result = {'connect_mode':'attach', 'reset_requested':False, 'halt_requested':False}
session = ConnectHelper.session_with_chosen_probe(unique_id='507211366013',
    target_override='cortex_m', connect_mode='attach', auto_unlock=False,
    resume_on_disconnect=False, frequency=1000000, no_config=True)
if session is None:
    raise RuntimeError('CMSIS-DAP not available')
with session:
    target = session.target
    result['cpu_state_before'] = str(target.get_state())
    flash_checks = []
    with (build/'RM_Ground_Template.axf').open('rb') as stream:
        elf = ELFFile(stream)
        for segment in elf.iter_segments():
            address = segment['p_paddr']
            if segment['p_type']=='PT_LOAD' and 0x08000000 <= address < 0x08100000 and segment['p_filesz']:
                expected = segment.data()
                actual = bytes(target.read_memory_block8(address, len(expected)))
                same = actual==expected
                flash_checks.append({'address':hex(address),'bytes':len(actual),'matches_axf':same,
                    'sha256':hashlib.sha256(actual).hexdigest()})
    result['flash_checks'] = flash_checks
    if not flash_checks or not all(r['matches_axf'] for r in flash_checks):
        raise RuntimeError('Running flash does not match the local AXF; do not use its symbol addresses')
    for name in ('MC02_HipControl','MC02_WheelControl','MC02_WheelTorque','MC02_Remote','hfdcan1','hfdcan2'):
        address,size = symbol(name)
        data = bytes(target.read_memory_block8(address,size))
        result[name] = {'address':hex(address), 'bytes':size, 'raw_hex':data.hex(),
            'words':list(struct.unpack('<'+'I'*(size//4), data))}
    result['cpu_state_after'] = str(target.get_state())

out = Path(sys.argv[1]) if len(sys.argv)>1 else ROOT/'outputs/robot-link/first-wheel-run-20261102-01-debug.json'
if out.exists():
    raise FileExistsError('Use a new output filename to preserve earlier failure evidence: '+str(out))
out.write_text(json.dumps(result,indent=2),encoding='utf-8')
print(json.dumps(result,indent=2))
