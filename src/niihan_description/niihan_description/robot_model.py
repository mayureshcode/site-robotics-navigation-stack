"""Preflight a trusted, measured robot description before starting ROS nodes."""
from pathlib import Path
import re
import subprocess
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


def triple(origin, key):
    values = [float(v) for v in origin.get(key, '').split()]
    if len(values) != 3 or not np.isfinite(values).all():
        raise ValueError(f'expected three finite values for {key}')
    return values


def one(element, tag):
    children = element.findall(tag)
    if len(children) != 1:
        raise ValueError(f"{element.get('name')} requires one {tag}")
    return children[0]


def validate_model(xml, extrinsic):
    if re.search(r'<!DOCTYPE|<!ENTITY|\$\{|\$\(', xml, re.I):
        raise ValueError('unresolved substitution or XML declarations in robot description')
    robot = ET.fromstring(xml)
    if robot.tag != 'robot' or not robot.get('name'):
        raise ValueError('expected a named URDF robot')
    names = [element.get('name', '') for element in robot.findall('link')]
    links = set(names)
    required = {'base_footprint', 'base_link', 'imu_link', 'unitree_l2_link'}
    if (len(links) != len(names) or not required <= links or links & {'map', 'odom', 'base_nav'}
            or any(not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', name) for name in links)):
        raise ValueError('invalid, duplicate, missing or reserved URDF links')
    parents, joints = {}, set()
    for joint in robot.findall('joint'):
        name = joint.get('name')
        parent = one(joint, 'parent').get('link')
        child = one(joint, 'child').get('link')
        if not name or name in joints or parent not in links or child not in links or child in parents:
            raise ValueError(f'invalid joint or conflicting parent for {child}')
        kind = joint.get('type')
        if kind not in ('fixed', 'revolute', 'continuous', 'prismatic'):
            raise ValueError(f'unsupported joint {name}')
        joints.add(name)
        parents[child] = (parent, joint)
    if links - parents.keys() != {'base_footprint'}:
        raise ValueError('base_footprint must be the single root')
    for link in links:
        seen = set()
        while link in parents:
            if link in seen:
                raise ValueError('URDF cycle')
            seen.add(link)
            link = parents[link][0]

    def mount(child):
        parent, joint = parents[child]
        expected = 'base_footprint' if child == 'base_link' else 'base_link'
        if parent != expected or joint.get('type') != 'fixed':
            raise ValueError(f'{child} requires fixed parent {expected}')
        origin = one(joint, 'origin')
        pose = np.eye(4)
        pose[:3, 3] = triple(origin, 'xyz')
        pose[:3, :3] = Rotation.from_euler('xyz', triple(origin, 'rpy')).as_matrix()
        return pose

    mount('base_link')
    actual = np.linalg.inv(mount('unitree_l2_link')) @ mount('imu_link')
    expected = Rotation.from_quat(extrinsic[3:]).as_matrix()
    if (not np.allclose(actual[:3, 3], extrinsic[:3], atol=.001, rtol=0)
            or not np.allclose(actual[:3, :3], expected, atol=.001, rtol=0)):
        raise ValueError('URDF lidar <- imu disagrees with GLIM T_lidar_imu')
    return {child: (parent, joint.get('type') == 'fixed')
            for child, (parent, joint) in parents.items()}


def load_model(path, extrinsic):
    path = Path(path).expanduser().resolve()
    try:
        if not path.is_file() or path.suffix not in ('.urdf', '.xacro'):
            raise ValueError('supply a measured .urdf or .xacro file')
        if path.suffix == '.xacro':
            result = subprocess.run(['xacro', str(path)], capture_output=True, text=True, timeout=15)
            if result.returncode:
                raise ValueError(f'Xacro expansion failed: {result.stderr[:500]}')
            xml = result.stdout
        else:
            xml = path.read_text()
        return xml, validate_model(xml, extrinsic)
    except (OSError, ET.ParseError, ValueError, subprocess.TimeoutExpired) as exc:
        raise ValueError(f'Invalid robot_model_urdf {path}: {exc}') from exc
