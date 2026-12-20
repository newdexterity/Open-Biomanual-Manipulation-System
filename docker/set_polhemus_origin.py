#!/usr/bin/env python3
"""Print the MOAH URDF with the map->polhemus_base origin replaced.

The tracked dual_arm.xacro uses a placeholder origin (xyz 0 -0.1 0.1, rpy 0 0 0) and keeps
the authors' calibrated origins only as comments. Usage:
    set_polhemus_origin.py <urdf_in> <cal2|cal1|upstream>
"""
import sys
# Only parses the URDF that xacro has just generated inside the container (trusted input).
import xml.etree.ElementTree as ET  # nosec B405

ORIGINS = {
    # second commented origin in dual_arm.xacro (the last one before the placeholder)
    "cal2": ("0.0 -0.8713903671815142 -0.57955828188952143",
             "3.1413906536877003 -0.023347360933134446 1.5912305218964726"),
    # first commented origin in dual_arm.xacro
    "cal1": ("0.0 -0.8713903671815142 -0.57955828188952143",
             "3.1413906536877003 -0.023347360933134446 1.6412305218964726"),
}


def main():
    tree = ET.parse(sys.argv[1])  # nosec B314
    choice = sys.argv[2]
    if choice in ORIGINS:
        for joint in tree.getroot().iter("joint"):
            if joint.get("name") == "map_2_polhemus":
                origin = joint.find("origin")
                origin.set("xyz", ORIGINS[choice][0])
                origin.set("rpy", ORIGINS[choice][1])
    elif choice != "upstream":
        sys.exit("unknown origin choice: " + choice)
    sys.stdout.write(ET.tostring(tree.getroot(), encoding="unicode"))


if __name__ == "__main__":
    main()
