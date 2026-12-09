from pathlib import Path
import ast
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]

def test_no_simulation_assets_or_ros_gz_dependencies():
    for p in (ROOT/'src').rglob('*'):
        if p.is_file():
            assert p.suffix.lower() not in {'.sdf','.glb','.dae','.stl','.mcap','.db3'}
        if p.name=='package.xml':
            assert all(not (el.text or '').startswith('ros_gz') for el in ET.parse(p).getroot())

def test_preview_is_motion_disabled_and_common_monitor_is_in_path():
    p=ROOT/'src/niihan_slam/launch/navigation_preview.launch.py'
    text=p.read_text(); ast.parse(text)
    assert "'drive_enabled':False" in text
    assert "('/niihan/drive/cmd_vel','/niihan/preview/drive/cmd_vel')" in text
    assert "cmd_vel_in_topic='/niihan/cmd_vel/selected'" in text
    assert "cmd_vel_out_topic='/niihan/cmd_vel/safe'" in text
    assert "('/niihan/cmd_vel/nav','/cmd_vel_smoothed')" in text
    assert "('/niihan/cmd_vel','/niihan/cmd_vel/safe')" in text
    assert 'gazebo_drive' not in text

def test_python_syntax():
    for p in (ROOT/'src').rglob('*.py'):
        ast.parse(p.read_text(),filename=str(p))
