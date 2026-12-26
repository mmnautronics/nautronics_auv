#!/usr/bin/env python3
"""xacro -> SDF file for spawning in Gazebo, adding what URDF cannot express.

    urdf_to_sdf.py MODEL.xacro OUT.sdf [--collide-bitmask N] [name:=value ...]

Prints OUT.sdf (without a newline), so launch files can use it as a Command substitution and hand
the path to `ros_gz_sim create -file`.

On top of the plain `gz sdf -p` conversion it:
  * moves <fluid_added_mass> from <gazebo reference="link"> into that link's
    <inertial>, where SDF wants it (URDF has no added-mass tag; the
    converter copies unknown <gazebo> children straight under <link>);
  * optionally sets one <collide_bitmask> on every collision, so the vehicle
    and the torpedoes it carries do not collide with each other while both
    still collide with the world (default mask 0xffff).
"""

import argparse
import os
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import xacro

GZ_NS = 'http://gazebosim.org/schema'
ET.register_namespace('gz', GZ_NS)


def convert(xacro_file, mappings, collide_bitmask=None):
    urdf = xacro.process_file(xacro_file, mappings=mappings).toxml()
    with tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False) as f:
        f.write(urdf)
        tmp = f.name
    try:
        res = subprocess.run(['gz', 'sdf', '-p', tmp], capture_output=True, text=True,
                             check=False)
    finally:
        os.unlink(tmp)
    if res.returncode != 0 or '<sdf' not in res.stdout:
        sys.exit(f'gz sdf -p failed for {xacro_file}:\n{res.stderr}')
    text = res.stdout
    # gz sdf -p keeps gz:-prefixed elements (the DVL's <gz:dvl>) but drops the
    # namespace declaration; declare it so the XML parses and is written back
    # with the same prefix.
    if 'gz:' in text and 'xmlns:gz' not in text:
        text = text.replace('<sdf ', f'<sdf xmlns:gz="{GZ_NS}" ', 1)
    root = ET.fromstring(text)

    for link in root.iter('link'):
        fam = link.find('fluid_added_mass')
        if fam is None:
            continue
        link.remove(fam)
        inertial = link.find('inertial')
        if inertial is None:
            sys.exit(f'link {link.get("name")} has fluid_added_mass but no inertial')
        inertial.append(fam)

    if collide_bitmask is not None:
        for col in root.iter('collision'):
            surface = col.find('surface')
            if surface is None:
                surface = ET.SubElement(col, 'surface')
            contact = surface.find('contact')
            if contact is None:
                contact = ET.SubElement(surface, 'contact')
            mask = contact.find('collide_bitmask')
            if mask is None:
                mask = ET.SubElement(contact, 'collide_bitmask')
            mask.text = hex(collide_bitmask)
    return ET.tostring(root, encoding='unicode')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('xacro_file')
    ap.add_argument('out')
    ap.add_argument('--collide-bitmask', type=lambda s: int(s, 0))
    ap.add_argument('mappings', nargs='*', help='xacro arguments, name:=value')
    args = ap.parse_intermixed_args()
    mappings = dict(m.split(':=', 1) for m in args.mappings)
    sdf = convert(args.xacro_file, mappings, args.collide_bitmask)
    with open(args.out, 'w') as f:
        f.write('<?xml version="1.0"?>\n' + sdf)
    # No trailing newline: launch's Command substitution passes stdout through
    # verbatim, and 'file.sdf\n' is not a file gz can find.
    sys.stdout.write(args.out)


if __name__ == '__main__':
    main()
