"""Offline and isolated Docker smoke data only. Never distribute as site calibration."""
import json
from pathlib import Path
import shutil
import sys

import yaml


def fixture(config, repo):
    # Use the synthetic model's *relative* transform from the repository fixture.
    data = json.loads((config/'glim/config_sensors.json').read_text())
    mount = data['sensors']['T_lidar_imu']
    assert mount[3:] == [0, 0, 0, 1]
    example = config/'robot/robot_model.urdf.xacro.example'
    model = example.read_text()
    for part in ('BASE', 'LIDAR', 'IMU'):
        xyz = ' '.join(map(str, mount[:3])) if part == 'IMU' else '0 0 0'
        model = model.replace(f'MEASURE_{part}_XYZ', xyz).replace(f'MEASURE_{part}_RPY', '0 0 0')
    path = config/'robot/robot_model.urdf.xacro'
    path.write_text(model)
    settings = config/'ros_nodes.yaml'
    nodes = yaml.safe_load(settings.read_text())
    nodes['measurements_verified'] = True
    settings.write_text(yaml.safe_dump(nodes))
    (config/'site_identity.txt').write_text('Isolated synthetic fixture only')
    shutil.copyfile(repo/'src/niihan_slam/tuning/robot_params.yaml', config/'tuning/robot_params.yaml')
    return path


if __name__ == '__main__':
    fixture(Path(sys.argv[1]), Path(__file__).resolve().parents[2])
