"""Read wheel command/current/rpm via attach; never halt, reset or write target RAM.

The field layout comes from the matching AXF's DWARF. Flash is compared before
using symbols. Samples are asynchronous debugger reads, not atomic MCU snapshots.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import struct
import sys
import time

ROOT = Path('E:/RL')
sys.path.insert(0, str(ROOT / 'outputs/robot-link/debug-python'))
from elftools.elf.elffile import ELFFile
from elftools.dwarf.dwarf_expr import DWARFExprParser
from pyocd.core.helpers import ConnectHelper

BUILD = ROOT / '下位机/RM_Ground_Template/MDK-ARM/Build/default'
TYPES = {'MC02_WheelControl': 'MC02_WheelControlState',
         'MC02_Feedback': 'MC02_FeedbackState'}
FIELDS = {
    'MC02_WheelControl': {
        'cycles': 'I', 'confirmed_batches': 'I', 'tx_errors': 'I',
        'expiry_zero_count': 'I', 'mode_epoch': 'I', 'zero_epoch': 'I',
        'submitted_current': '2h', 'state': 'B', 'owned': 'B',
        'stop_reason': 'B', 'can_fault_stage': 'B'},
    'MC02_Feedback': {
        'sample_time_ms': 'I', 'sequence': 'I', 'zero_epoch': 'I',
        'wheel_rotor_rpm': '2h', 'wheel_raw_current': '2h',
        'wheel_age_ms': '2I', 'wheel_feedback_count': '2I',
        'wheel_valid_mask': 'B', 'valid': 'B'},
}


def metadata():
    mapping = (BUILD / 'RM_Ground_Template.map').read_text(encoding='utf-8')
    symbols, layouts, flash = {}, {}, []
    for name in TYPES:
        match = re.search(r'^\s+' + re.escape(name) +
                          r'\s+(0x[0-9a-fA-F]+)\s+Data\s+(\d+)\s', mapping, re.M)
        if not match:
            raise ValueError('Missing symbol: ' + name)
        symbols[name] = (int(match[1], 16), int(match[2]))
    with (BUILD / 'RM_Ground_Template.axf').open('rb') as stream:
        elf = ELFFile(stream)
        for segment in elf.iter_segments():
            address = segment['p_paddr']
            if (segment['p_type'] == 'PT_LOAD' and 0x08000000 <= address < 0x08100000
                    and segment['p_filesz']):
                flash.append((address, segment.data()))
        dwarf = elf.get_dwarf_info()
        expr = DWARFExprParser(dwarf.structs)
        for cu in dwarf.iter_CUs():
            for die in cu.iter_DIEs():
                attr = die.attributes.get('DW_AT_name')
                name = attr.value.decode() if attr else None
                if name not in TYPES.values() or name in layouts:
                    continue
                obj = die.get_DIE_from_attribute('DW_AT_type') if die.tag == 'DW_TAG_typedef' else die
                members = {}
                for child in obj.iter_children():
                    if child.tag != 'DW_TAG_member':
                        continue
                    loc = child.attributes['DW_AT_data_member_location'].value
                    if not isinstance(loc, int):
                        ops = expr.parse_expr(loc)
                        if len(ops) != 1 or ops[0].op_name != 'DW_OP_plus_uconst':
                            raise ValueError('Unsupported member location')
                        loc = ops[0].args[0]
                    members[child.attributes['DW_AT_name'].value.decode()] = loc
                layouts[name] = (obj.attributes['DW_AT_byte_size'].value, members)
    for name, typename in TYPES.items():
        size, members = layouts[typename]
        if size != symbols[name][1]:
            raise ValueError('Map/DWARF size mismatch: ' + name)
        for field, fmt in FIELDS[name].items():
            if members[field] + struct.calcsize('<' + fmt) > size:
                raise ValueError('Out-of-bounds field: ' + field)
    if not flash:
        raise ValueError('No firmware flash segment')
    return symbols, layouts, flash


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--seconds', type=float, default=15)
    parser.add_argument('--offline-layout-only', action='store_true')
    args = parser.parse_args()
    if not 0 < args.seconds <= 30:
        parser.error('--seconds must be in (0, 30]')
    symbols, layouts, flash = metadata()
    if args.offline_layout_only:
        print(json.dumps({'symbols': symbols, 'layouts': layouts}, ensure_ascii=False))
        return
    # Exclusive create keeps all earlier evidence intact.
    with args.output.open('x', encoding='utf-8') as log:
        def record(value):
            log.write(json.dumps(value) + '\n')
            log.flush()
        session = ConnectHelper.session_with_chosen_probe(
            unique_id='507211366013', target_override='cortex_m',
            connect_mode='attach', auto_unlock=False, resume_on_disconnect=False,
            frequency=1000000, no_config=True)
        if session is None:
            raise RuntimeError('CMSIS-DAP unavailable')
        with session:
            target = session.target
            state = str(target.get_state())
            if state != 'State.RUNNING':
                raise RuntimeError('CPU is not running; no resume attempted')
            checks = []
            for address, expected in flash:
                actual = bytes(target.read_memory_block8(address, len(expected)))
                checks.append({'address': hex(address), 'bytes': len(actual),
                               'matches_axf': actual == expected,
                               'sha256': hashlib.sha256(actual).hexdigest()})
            if not all(item['matches_axf'] for item in checks):
                raise RuntimeError('Flash mismatch; refusing symbol reads')
            record({'kind': 'start', 'cpu_state': state, 'flash_checks': checks,
                    'read_only_attach': True, 'atomic_snapshot': False,
                    'raw_current_units': 'C620 raw feedback, not measured Nm',
                    'symbols': symbols, 'layouts': layouts})
            print('TRACE_READY', flush=True)
            start = time.perf_counter()
            count = 0
            while time.perf_counter() - start < args.seconds:
                row = {'kind': 'sample', 'pc_monotonic_ns': time.perf_counter_ns(),
                       'elapsed_s': time.perf_counter() - start}
                for name, typename in TYPES.items():
                    address, size = symbols[name]
                    raw = bytes(target.read_memory_block8(address, size))
                    fields = {}
                    for field, fmt in FIELDS[name].items():
                        values = struct.unpack_from('<' + fmt, raw, layouts[typename][1][field])
                        fields[field] = values[0] if len(values) == 1 else list(values)
                    row[name] = fields
                row['read_duration_ms'] = (time.perf_counter_ns() - row['pc_monotonic_ns']) / 1e6
                record(row)
                count += 1
                time.sleep(.05)
            record({'kind': 'end', 'samples': count, 'cpu_state': str(target.get_state())})
            print('TRACE_COMPLETE', count, flush=True)


if __name__ == '__main__':
    main()
