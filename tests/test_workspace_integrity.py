import ast
import importlib.util
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
CORE_PACKAGES = [
    'msg_interfaces',
    'robotic_arm',
    'robotic_arm_moveit_config',
    'rm_eng_auto_control',
    'rm_eng_action_server',
    'serial_port',
    'front_sign_detector',
    'mine_detector',
    'goal_state_publisher',
    'global_launch',
]
CANONICAL_JOINTS = {
    'yaw_joint_1',
    'pitch_joint_1',
    'pitch_joint_2',
    'roll_joint_1',
    'pitch_joint_3',
    'roll_joint_2',
}


def test_hygiene_no_artifacts_or_proprietary_sdk():
    for forbidden in [
        'src/robotic_arm/build',
        'src/robotic_arm/install',
        'src/robotic_arm/log',
        'src/robotic_arm_moveit_config/build',
        'src/robotic_arm_moveit_config/install',
        'src/robotic_arm_moveit_config/log',
        'src/third_party/hik_camera/hikSDK',
        'src/experimental/mine_detector_python/best.pt',
        'src/experimental/mine_detector',
    ]:
        assert not (REPO_ROOT / forbidden).exists(), f'Unexpected path exists: {forbidden}'

    assert not list((REPO_ROOT / 'src').rglob('*.pyc'))
    assert not list((REPO_ROOT / 'examples').rglob('*.pyc'))
    assert (REPO_ROOT / 'src/experimental/COLCON_IGNORE').is_file()
    assert (REPO_ROOT / 'src/third_party/hik_camera/COLCON_IGNORE').is_file()
    assert (REPO_ROOT / 'src/mine_detector/best.pt').is_file()
    assert (REPO_ROOT / 'src/mine_detector/best.onnx').is_file()
    assert (REPO_ROOT / 'src/mine_detector/config/camera.yaml').is_file()


def test_no_hardcoded_machine_paths():
    patterns = ['/home/engineer', '~/code/rm_eng', r'D:\Pycharm Projects']
    for path in (REPO_ROOT / 'src').rglob('*'):
        if not path.is_file():
            continue
        if path.suffix not in {'.cpp', '.hpp', '.h', '.py', '.xml', '.yaml', '.txt', '.cmake'}:
            continue
        text = path.read_text(encoding='utf-8', errors='ignore')
        for pat in patterns:
            assert pat not in text, f'Hardcoded path {pat!r} found in {path.relative_to(REPO_ROOT)}'


def test_package_xml_valid_and_core_metadata_complete():
    pkg_files = sorted((REPO_ROOT / 'src').rglob('package.xml'))
    assert len(pkg_files) == 16
    for pkg_xml in pkg_files:
        tree = ET.parse(pkg_xml)
        root = tree.getroot()
        name = root.findtext('name')
        assert name, f'Missing <name> in {pkg_xml}'
        if name in CORE_PACKAGES:
            text = pkg_xml.read_text(encoding='utf-8')
            assert 'TODO:' not in text, f'Unresolved TODO in core package.xml: {pkg_xml}'
            assert root.findtext('license'), f'Missing <license> in {pkg_xml}'
            maintainer = root.find('maintainer')
            assert maintainer is not None
            assert maintainer.attrib.get('email') == 'jinfeng.wang25@gmail.com'


def test_payload_state_msg_and_onnx_output_shape():
    msg_path = REPO_ROOT / 'src/msg_interfaces/msg/PayloadState.msg'
    assert msg_path.is_file()
    msg_text = msg_path.read_text(encoding='utf-8')
    for field in ['bool attached', 'string object_id', 'string attach_link',
                  'float64 side_length', 'geometry_msgs/Pose pose_in_link']:
        assert field in msg_text

    import cv2
    import numpy as np

    net = cv2.dnn.readNetFromONNX(str(REPO_ROOT / 'src/mine_detector/best.onnx'))
    blob = np.zeros((1, 3, 640, 640), dtype=np.float32)
    net.setInput(blob)
    out = net.forward()
    assert out.shape == (1, 5, 8400), f'Unexpected ONNX output shape: {out.shape}'
    assert out.dtype == np.float32


def test_update_mine_urdf_script(tmp_path):
    script_path = REPO_ROOT / 'src/robotic_arm/scripts/update_mine_urdf.py'
    urdf_path = REPO_ROOT / 'src/robotic_arm/urdf/robotic_arm.urdf'
    out_urdf = tmp_path / 'updated.urdf'

    # Test CLI with quaternion & 224 mm box geometry
    res = subprocess.run(
        [
            sys.executable, str(script_path),
            '--urdf', str(urdf_path),
            '--xyz', '0.035', '-0.020', '0.112',
            '--quat', '0.0', '0.0', '0.70710678', '0.70710678',
            '--side-length', '0.224',
            '--output', str(out_urdf),
        ],
        capture_output=True, text=True, check=True,
    )
    assert 'mine_joint' in res.stdout

    root = ET.parse(out_urdf).getroot()
    origin = root.find("./joint[@name='mine_joint']/origin")
    assert origin is not None
    assert origin.attrib['xyz'] == '0.035000 -0.020000 0.112000'
    rpy_vals = [float(v) for v in origin.attrib['rpy'].split()]
    assert abs(rpy_vals[2] - 1.5707963267948966) < 1e-4

    box = root.find("./link[@name='mine_link']/collision/geometry/box")
    assert box is not None
    assert box.attrib['size'] == '0.224000 0.224000 0.224000'

    # Test reset mode preserves valid URDF XML and restores nominal origin
    reset_urdf = tmp_path / 'reset.urdf'
    subprocess.run(
        [
            sys.executable, str(script_path),
            '--urdf', str(out_urdf),
            '--reset',
            '--output', str(reset_urdf),
        ],
        capture_output=True, text=True, check=True,
    )
    reset_origin = ET.parse(reset_urdf).getroot().find("./joint[@name='mine_joint']/origin")
    assert reset_origin.attrib['xyz'] == '0.000000 0.000000 0.088950'
    assert reset_origin.attrib['rpy'] == '0.000000 0.000000 0.000000'

    # Also test Python module API error handling
    spec = importlib.util.spec_from_file_location('update_mine_urdf', script_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    try:
        mod.update_mine_joint_urdf(urdf_path.read_text(encoding='utf-8'), (0, 0, 0), (0, 0, 0), joint_name='missing')
        assert False, 'Expected ValueError for missing joint'
    except ValueError:
        pass


def test_urdf_srdf_and_controllers_joint_consistency():
    urdf_path = REPO_ROOT / 'src/robotic_arm/urdf/robotic_arm.urdf'
    srdf_path = REPO_ROOT / 'src/robotic_arm_moveit_config/config/robotic_arm.srdf'
    urdf_root = ET.parse(urdf_path).getroot()
    srdf_root = ET.parse(srdf_path).getroot()

    revolute_joints = {
        j.attrib['name'] for j in urdf_root.findall('joint') if j.attrib.get('type') == 'revolute'
    }
    assert revolute_joints == CANONICAL_JOINTS

    for mesh in urdf_root.findall('.//mesh'):
        filename = mesh.attrib['filename']
        prefix = 'package://robotic_arm/'
        assert filename.startswith(prefix)
        mesh_path = REPO_ROOT / 'src/robotic_arm' / filename[len(prefix):]
        assert mesh_path.is_file(), f'Missing mesh: {mesh_path}'

    group = srdf_root.find("./group[@name='robotic_arm']")
    assert group is not None
    srdf_joints = {j.attrib['name'] for j in group.findall('joint')}
    assert CANONICAL_JOINTS.issubset(srdf_joints)

    moveit_ctrl = yaml.safe_load(
        (REPO_ROOT / 'src/robotic_arm_moveit_config/config/moveit_controllers.yaml').read_text()
    )
    assert set(moveit_ctrl['moveit_simple_controller_manager']['robotic_arm_controller']['joints']) == CANONICAL_JOINTS

    ros2_ctrl = yaml.safe_load(
        (REPO_ROOT / 'src/robotic_arm_moveit_config/config/ros2_controllers.yaml').read_text()
    )
    assert set(ros2_ctrl['robotic_arm_controller']['ros__parameters']['joints']) == CANONICAL_JOINTS

    joint_limits = yaml.safe_load(
        (REPO_ROOT / 'src/robotic_arm_moveit_config/config/joint_limits.yaml').read_text()
    )
    assert set(joint_limits['joint_limits'].keys()) == CANONICAL_JOINTS

    init_pos = yaml.safe_load(
        (REPO_ROOT / 'src/robotic_arm_moveit_config/config/initial_positions.yaml').read_text()
    )
    assert set(init_pos['initial_positions'].keys()) == CANONICAL_JOINTS


def test_all_yaml_and_python_files_parse():
    yaml_files = list((REPO_ROOT / 'src').rglob('*.yaml')) + list((REPO_ROOT / 'examples').rglob('*.yaml'))
    assert yaml_files
    for yf in yaml_files:
        yaml.safe_load(yf.read_text(encoding='utf-8'))

    py_files = list((REPO_ROOT / 'src').rglob('*.py')) + list((REPO_ROOT / 'tests').rglob('*.py'))
    assert py_files
    for pf in py_files:
        ast.parse(pf.read_text(encoding='utf-8'), filename=str(pf))


def test_global_launch_defaults():
    content = (REPO_ROOT / 'src/global_launch/launch/global.launch.py').read_text(encoding='utf-8')
    for expected in [
        "'use_hik_camera'",
        "'use_serial_port'",
        "'use_front_sign_detector'",
        "'use_mine_detector'",
        "'mine_side_length_m'",
        "'update_urdf_on_payload_change'",
        "'auto_replan_on_payload_change'",
        "'execute_trajectory'",
        "'publish_default_slot'",
        'FindPackageShare',
        'mine_detector_node',
    ]:
        assert expected in content
    assert '/home/' not in content


def test_markdown_relative_links_exist():
    link_re = re.compile(r'\[[^\]]+\]\(([^)]+)\)')
    for md_name in ['README.md', 'THIRD_PARTY_NOTICES.md', 'examples/bags/README.md']:
        md_path = REPO_ROOT / md_name
        assert md_path.is_file(), f'Missing {md_name}'
        text = md_path.read_text(encoding='utf-8')
        for target in link_re.findall(text):
            if target.startswith(('http://', 'https://', '#', 'mailto:')):
                continue
            target_path = (md_path.parent / target.split('#')[0]).resolve()
            assert target_path.exists(), f'Broken link {target!r} in {md_name}'
