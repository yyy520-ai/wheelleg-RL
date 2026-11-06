"""Mechanical corrections confirmed by the user, applied to working scenes."""

PASSIVE_JOINTS = ('1腿小腿_joint', '2腿小腿_joint', '3小腿_joint', '4小腿_joint')


def apply_passive_joint_correction(root):
    """2026-10-31: physical passive hinges have no CAD-export angle stops."""
    for name in PASSIVE_JOINTS:
        joint = root.find(f".//joint[@name='{name}']")
        if joint is None:
            raise ValueError(f'Missing passive hinge: {name}')
        joint.set('limited', 'false')
        joint.attrib.pop('range', None)
