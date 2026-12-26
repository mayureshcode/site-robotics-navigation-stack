"""Build public templates, then install missing files without replacing site data."""
import argparse
import json
from pathlib import Path
import shutil
import tempfile

import yaml


class Strict(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        value = super().construct_mapping(node, deep)
        if len(value) != len(node.value):
            raise ValueError('Duplicate YAML keys')
        return value


def read(path):
    try:
        data = yaml.load(path.read_text(), Loader=Strict)
        if type(data) is not dict:
            raise ValueError('expected a mapping')
        return data
    except (ValueError, yaml.YAMLError) as error:
        raise ValueError(f'{path}: {error}') from error


def dump(path, data):
    path.write_text(yaml.safe_dump(data, sort_keys=False))


def split_topics(tuning, topics):
    for filename, ports in (
        ('odometry', dict(wheel_topic='wheel_odom', glim_topic='glim_odom', filtered_topic='filtered')),
        ('sensor_params', dict(imu_topic='imu', cloud_topic='lidar_points')),
    ):
        path = tuning/(filename+'.yaml')
        data = read(path)
        for key, port in ports.items():
            value = data.pop(key)
            if value != '' or key != 'cloud_topic':
                topics[port] = value
        dump(path, data)


def bundle(repo, dest):
    """Build from public, tracked inputs only. Never export a live config tree."""
    src = repo/'src'
    slam = src/'niihan_slam'
    dest.mkdir()
    for directory in ('nav2', 'bringup', 'glim', 'robot', 'tuning'):
        (dest/directory).mkdir()
    for path in ('topics.yaml', 'ros_nodes.yaml', 'tuning/robot_params.yaml', 'site_identity.txt'):
        shutil.copyfile(repo/'deploy/pi5/reference_config'/path, dest/path)
    for name in ('odometry', 'sensor_params', 'ekf'):
        shutil.copyfile(slam/'tuning'/f'{name}.yaml', dest/'tuning'/f'{name}.yaml')
    topics = read(dest/'topics.yaml')['topics']
    split_topics(dest/'tuning', topics)
    if topics != read(dest/'topics.yaml')['topics']:
        raise ValueError('Check template topics against legacy defaults')
    shutil.copyfile(slam/'tuning/nav2_params.yaml', dest/'nav2/nav2.yaml')
    shutil.copyfile(src/'niihan_bringup/config/hardware_pi5.yaml', dest/'bringup/hardware_pi5.yaml')
    example = 'robot_model.urdf.xacro.example'
    shutil.copyfile(src/'niihan_description/urdf'/example, dest/'robot'/example)
    index = slam/'config/config.json'
    shutil.copyfile(index, dest/'glim/config.json')
    for key, filename in json.loads(index.read_text())['global'].items():
        if key != 'config_path':
            if Path(filename).name != filename or not filename.endswith('.json'):
                raise ValueError(f'Unexpected GLIM template {filename}')
            shutil.copyfile(slam/'config'/filename, dest/'glim'/filename)
    # GLIM reads a generated copy. Only topics.yaml supplies the raw inputs.
    ros = dest/'glim/config_ros.json'
    data = json.loads(ros.read_text())
    for key in ('imu_topic', 'points_topic'):
        data['glim_ros'].pop(key, None)
    ros.write_text(json.dumps(data, indent=2)+'\n')


def migrate(reference, target):
    """Stage a v1 split. Leave a byte-for-byte rollback copy of affected files."""
    old = target/'tuning'
    if (target/'topics.yaml').exists() or (target/'nav2/nav2.yaml').exists():
        raise ValueError('Conflicting v2 files. Reconcile existing topics and Nav2 manually')
    backup = target.parent/'pi5-v1-backup'
    if backup.exists():
        raise ValueError(f'Preserve earlier backup {backup} separately before retry')
    with tempfile.TemporaryDirectory(dir=target.parent) as tmp:
        stage = Path(tmp)
        names = ['odometry.yaml', 'sensor_params.yaml', 'nav2_params.yaml']
        for name in names:
            read(old/name)
            shutil.copyfile(old/name, stage/name)
        topics = read(reference/'topics.yaml')
        split_topics(stage, topics['topics'])
        dump(stage/'topics.yaml', topics)
        backup.mkdir(mode=0o700)
        for name in names:
            shutil.copy2(old/name, backup/name)
        (target/'nav2').mkdir(exist_ok=True)
        (stage/'topics.yaml').replace(target/'topics.yaml')
        for name in names[:2]:
            (stage/name).replace(old/name)
        (old/names[2]).replace(target/'nav2/nav2.yaml')
    print(f'Migrated v1 tuning. Retained originals in {backup}. Review topics and calibration.')


def install(reference, target, upgrade=False):
    target.mkdir(parents=True, exist_ok=True)
    if (target/'tuning/nav2_params.yaml').exists():
        if not upgrade:
            raise ValueError('v1 tuning found. Back up the site and use bash manage.sh install --migrate')
        migrate(reference, target)
    existing_glim = (target/'glim').exists()
    for file in sorted(reference.rglob('*')):
        if file.is_symlink():
            raise ValueError(f'Unexpected template symlink {file}')
        if not file.is_file():
            continue
        relative = file.relative_to(reference)
        if existing_glim and relative.parts[0] == 'glim':
            continue  # Never fill holes in site calibration with example values.
        path = target/relative
        path.parent.mkdir(parents=True, exist_ok=True)
        if not path.exists():
            with path.open('xb') as output:
                output.write(file.read_bytes())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['bundle', 'install'])
    parser.add_argument('source', type=Path)
    parser.add_argument('dest', type=Path)
    parser.add_argument('--migrate', action='store_true')
    args = parser.parse_args()
    if args.action == 'bundle':
        bundle(args.source, args.dest)
    else:
        install(args.source, args.dest, args.migrate)
