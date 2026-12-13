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

def test_dashboard_simulation_security_contract():
    ui=(ROOT/'src/niihan_dashboard/web/js/dashboard.js').read_text()
    server=(ROOT/'src/niihan_dashboard/niihan_dashboard/dashboard_node.py').read_text()
    docker=(ROOT/'Dockerfile').read_text()
    assert "action:'authenticate'" in ui and "crypto.randomUUID()" in ui
    assert "mapData?.map_id !== latestTelemetry.map_id" in ui
    assert "action:'renew_control'" in ui and "action:'reset_simulation_guard'" in ui
    assert 'data.clock_type === \'simulation\'' in ui
    assert 'elif action == "reset_simulation_guard"' in server
    assert '"/simulation_motion_gateway/reset_fault"' in server
    assert 'not self.security.owns(connection)' in server
    assert 'await self.secured_command' in server
    assert 'amd64|arm64' in docker and 'install/share/niihan_dashboard/web/js/dashboard.js' in docker

def test_pi5_observer_and_stationary_packaging_contract():
    ui=(ROOT/'src/niihan_dashboard/web/js/dashboard.js').read_text()
    compose=(ROOT/'deploy/pi5/compose.yaml').read_text()
    manage=(ROOT/'deploy/pi5/manage.sh').read_text()
    package=(ROOT/'scripts/package_pi5.sh').read_text()
    assert "principal === 'observer'" in ui and "data.role === 'viewer'" in ui
    assert "['simulation','ros_system'].includes(data.clock_type)" in ui
    assert "if (!simulationOperator && !readOnlyActions.has(action))" in ui
    assert 'use_sim_time:=false' in compose and 'network_mode: host' in compose
    assert 'pull_policy: never' in compose and 'build:' not in compose
    assert 'privileged:' not in compose and 'devices:' not in compose
    assert 'credentials/security.json config/security.json' in manage
    assert '-L 8080:127.0.0.1:8080 -L 8081:127.0.0.1:8081' in manage
    assert 'sha256sum -c SHA256SUMS.txt' in manage
    assert 'docker buildx build --platform linux/arm64' in package
    assert 'auth["role"] == "viewer"' in package and 'docker save' in package
