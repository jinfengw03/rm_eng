#!/usr/bin/env python3
"""Update the fixed mine_joint origin (and optional cube box geometry) in robotic_arm.urdf."""

import argparse
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Optional, Tuple

NOMINAL_XYZ: Tuple[float, float, float] = (0.0, 0.0, 0.08895)
NOMINAL_RPY: Tuple[float, float, float] = (0.0, 0.0, 0.0)


def quat_to_rpy(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
    """Convert a quaternion (x, y, z, w) to standard URDF ZYX Euler angles (roll, pitch, yaw)."""
    vals = (qx, qy, qz, qw)
    if not all(math.isfinite(v) for v in vals):
        raise ValueError('Quaternion components must be finite')
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-12:
        raise ValueError('Quaternion norm is too close to zero')
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (roll, pitch, yaw)


def _format_vec3(values: Tuple[float, float, float]) -> str:
    return ' '.join(f'{v:.6f}' for v in values)


def update_mine_joint_urdf(
    urdf_xml: str,
    xyz: Tuple[float, float, float],
    rpy: Tuple[float, float, float],
    joint_name: str = 'mine_joint',
    box_side_length: Optional[float] = None,
    link_name: str = 'mine_link',
) -> str:
    """Return updated URDF XML with mine_joint origin (and optional box geometry) modified."""
    if not all(math.isfinite(v) for v in xyz) or not all(math.isfinite(v) for v in rpy):
        raise ValueError('xyz and rpy values must be finite numbers')
    if box_side_length is not None and (not math.isfinite(box_side_length) or box_side_length <= 0.0):
        raise ValueError('box_side_length must be a positive finite number')

    root = ET.fromstring(urdf_xml)
    joint = root.find(f"./joint[@name='{joint_name}']")
    if joint is None:
        raise ValueError(f"Joint '{joint_name}' not found in URDF")

    origin = joint.find('origin')
    if origin is None:
        origin = ET.SubElement(joint, 'origin')
    origin.set('xyz', _format_vec3(xyz))
    origin.set('rpy', _format_vec3(rpy))

    if box_side_length is not None:
        link = root.find(f"./link[@name='{link_name}']")
        if link is None:
            raise ValueError(f"Link '{link_name}' not found in URDF")
        size_str = _format_vec3((box_side_length, box_side_length, box_side_length))
        for tag in ('visual', 'collision'):
            elem = link.find(tag)
            if elem is None:
                continue
            elem_origin = elem.find('origin')
            if elem_origin is None:
                elem_origin = ET.SubElement(elem, 'origin')
            elem_origin.set('xyz', '0 0 0')
            elem_origin.set('rpy', '0 0 0')
            geometry = elem.find('geometry')
            if geometry is None:
                geometry = ET.SubElement(elem, 'geometry')
            geometry.clear()
            box = ET.SubElement(geometry, 'box')
            box.set('size', size_str)

    return ET.tostring(root, encoding='unicode', xml_declaration=True) + '\n'


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description='Update mine_joint origin (and optional cube box geometry) in a URDF file.'
    )
    parser.add_argument('--urdf', required=True, type=Path, help='Input URDF file path')
    parser.add_argument('--joint-name', default='mine_joint', help='Joint name to update')
    parser.add_argument('--link-name', default='mine_link', help='Link name for optional box geometry')
    parser.add_argument('--xyz', nargs=3, type=float, metavar=('X', 'Y', 'Z'),
                        help='Joint origin offset in meters')
    orient_group = parser.add_mutually_exclusive_group()
    orient_group.add_argument('--rpy', nargs=3, type=float, metavar=('R', 'P', 'Y'),
                              help='Joint origin roll/pitch/yaw in radians')
    orient_group.add_argument('--quat', nargs=4, type=float, metavar=('QX', 'QY', 'QZ', 'QW'),
                              help='Joint origin quaternion (x, y, z, w)')
    parser.add_argument('--side-length', type=float, default=None,
                        help='Optional cube side length in meters to replace mine_link visual/collision with a box')
    parser.add_argument('--reset', action='store_true',
                        help='Reset mine_joint origin to nominal (0 0 0.08895, rpy 0 0 0)')
    out_group = parser.add_mutually_exclusive_group(required=True)
    out_group.add_argument('--output', type=Path, help='Output URDF file path')
    out_group.add_argument('--in-place', action='store_true', help='Overwrite input URDF file')
    args = parser.parse_args(argv)

    if args.reset:
        xyz = NOMINAL_XYZ
        rpy = NOMINAL_RPY
    else:
        if args.xyz is None:
            parser.error('--xyz is required unless --reset is specified')
        xyz = tuple(args.xyz)
        if args.quat is not None:
            rpy = quat_to_rpy(*args.quat)
        elif args.rpy is not None:
            rpy = tuple(args.rpy)
        else:
            rpy = NOMINAL_RPY

    urdf_xml = args.urdf.read_text(encoding='utf-8')
    updated = update_mine_joint_urdf(
        urdf_xml,
        xyz=xyz,
        rpy=rpy,
        joint_name=args.joint_name,
        box_side_length=args.side_length,
        link_name=args.link_name,
    )
    out_path = args.urdf if args.in_place else args.output
    out_path.write_text(updated, encoding='utf-8')
    print(f"Updated '{args.joint_name}' in {out_path}: xyz={_format_vec3(xyz)} rpy={_format_vec3(rpy)}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
