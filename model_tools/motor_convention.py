"""Hardware directions: DM3519 output CW; M3508 output CCW."""
import xml.etree.ElementTree as ET

DRIVEN_JOINTS = ('1腿大腿_joint', '2腿大腿_joint', '3大腿_joint', '4大腿_joint',
                 '1腿轮_joint', '2腿轮_joint')
MARKER = 'motor_hardware_directions_v2'


def apply_motor_directions(root):
    """CAD local +Z points out of every motor: CCW seen from the output end.

    DM3519 positive torque is CW -> local -Z. M3508 positive current is
    CCW -> retain local +Z. Left/right body rotations already contain the
    mirror. Passive coordinates, geometry, inertias and gear=1 are unchanged.
    """
    if root.find(f"./custom/numeric[@name='{MARKER}']") is not None:
        assert all(root.find(f".//joint[@name='{n}']").get('axis') == ('0 0 -1' if i < 4 else '0 0 1')
                   for i, n in enumerate(DRIVEN_JOINTS))
        return
    for key in root.findall('./keyframe/key'):
        # Existing CAD and working scenes use only the zero driven-joint pose.
        # Refuse unknown nonzero keyframes rather than silently relabel them.
        for field in ('qvel', 'ctrl'):
            if any(float(v) for v in key.get(field, '').split()):
                raise ValueError('Nonzero keyframe needs explicit sign migration')
        qpos = [float(v) for v in key.get('qpos', '').split()]
        offset = 7 if root.find('.//freejoint') is not None else 0
        if any(qpos[offset:]):
            raise ValueError('Nonzero joint keyframe needs explicit sign migration')
    for index, name in enumerate(DRIVEN_JOINTS):
        joint = root.find(f".//joint[@name='{name}']")
        if joint is None or joint.get('axis') != '0 0 1':
            raise ValueError(f'Unexpected CAD joint axis: {name}')
        if index >= 4:
            continue
        joint.set('axis', '0 0 -1')
        for field in ('ref', 'springref'):
            if field in joint.attrib:
                joint.set(field, str(-float(joint.get(field))))
        if 'range' in joint.attrib:
            lo, hi = map(float, joint.get('range').split())
            joint.set('range', f'{-hi:.10g} {-lo:.10g}')
    custom = root.find('custom')
    if custom is None:
        custom = ET.SubElement(root, 'custom')
    ET.SubElement(custom, 'numeric', name=MARKER, data='1')
