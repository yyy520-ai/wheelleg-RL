"""Exclude only the two assembled loop brackets from their mounted motor housings."""
import copy
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from calibrate_mass import ROOT, TARGET, load_model
from joint_constraints import apply_passive_joint_correction
from motor_convention import apply_motor_directions

MOTION_TARGET = ROOT / "robot.motion-test.xml"
EXCLUSIONS = [("1轮毂电机", "2腿小腿"), ("2轮毂电机", "3小腿")]


def prepare():
    source = ET.fromstring(TARGET.read_text(encoding="utf-8"))
    apply_passive_joint_correction(source)
    apply_motor_directions(source)
    result = copy.deepcopy(source)
    contact = result.find("contact")
    if contact is None:
        contact = ET.SubElement(result, "contact")
    existing = {frozenset((x.get("body1"), x.get("body2"))) for x in contact.findall("exclude")}
    for a, b in EXCLUSIONS:
        if frozenset((a, b)) not in existing:
            ET.SubElement(contact, "exclude", {"body1": a, "body2": b})
    check = copy.deepcopy(result)
    for element in list(check.find("contact")):
        if element.tag == "exclude" and (element.get("body1"), element.get("body2")) in EXCLUSIONS:
            check.find("contact").remove(element)
    assert ET.tostring(source) == ET.tostring(check), "Unexpected model changes"
    xml = ET.tostring(result, encoding="unicode", xml_declaration=True)
    load_model(xml, ROOT)
    MOTION_TARGET.write_text(xml + "\n", encoding="utf-8")
    return MOTION_TARGET


if __name__ == "__main__":
    print(prepare())
