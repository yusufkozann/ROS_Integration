"""Unit and static validation tests for robotcraft2024_driver_g2 and robotcraft_robot_description."""

from __future__ import annotations

import math
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET
import yaml

PKG_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = PKG_ROOT.parent
sys.path.insert(0, str(PKG_ROOT / "src"))

from robotcraft2024_driver_g2.driver_core import (  # noqa: E402
    DEFAULT_IR_SENSORS,
    normalize_quaternion,
    sanitize_ir_distance,
)


def test_sanitize_ir_distance_meters_and_millimeters():
    spec = DEFAULT_IR_SENSORS["front"]
    assert math.isclose(sanitize_ir_distance(0.35, spec), 0.35, rel_tol=1e-6)
    assert math.isclose(sanitize_ir_distance(350.0, spec, input_in_millimeters=True), 0.35, rel_tol=1e-6)
    assert math.isclose(sanitize_ir_distance(0.05, spec), spec.min_range_m, rel_tol=1e-6)
    assert math.isinf(sanitize_ir_distance(1.20, spec))
    assert math.isinf(sanitize_ir_distance(float("nan"), spec))
    assert math.isinf(sanitize_ir_distance(-0.2, spec))


def test_normalize_quaternion_unit_and_degenerate_fallback():
    qx, qy, qz, qw = normalize_quaternion(0.0, 0.0, 2.0, 2.0)
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    assert math.isclose(norm, 1.0, rel_tol=1e-6)
    assert normalize_quaternion(0.0, 0.0, 0.0, 0.0) == (0.0, 0.0, 0.0, 1.0)
    assert normalize_quaternion(float("nan"), 0.0, 0.0, 1.0) == (0.0, 0.0, 0.0, 1.0)


def test_package_name_matches_cmake_and_launch_files():
    pkg_xml = ET.parse(PKG_ROOT / "package.xml").getroot()
    pkg_name = pkg_xml.findtext("name")
    assert pkg_name == "robotcraft2024_driver_g2"

    cmake_text = (PKG_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
    assert f"project({pkg_name})" in cmake_text
    assert "add_executable(square_test src/square_test.cpp)" in cmake_text
    assert (PKG_ROOT / "src" / "square_test.cpp").is_file()

    for launch_file in (PKG_ROOT / "launch").glob("*.launch"):
        ET.parse(launch_file)
        text = launch_file.read_text(encoding="utf-8")
        assert "ros_interface_ws" not in text


def test_cpp_and_python_nodes_have_no_known_regressions():
    cpp_text = (PKG_ROOT / "src" / "square_test.cpp").read_text(encoding="utf-8")
    assert "Rangex" not in cpp_text
    assert "stop_cmd.angular.z = 0.0;" in cpp_text
    assert "hasCollisionRisk(" in cpp_text

    py_text = (PKG_ROOT / "scripts" / "robot_driver.py").read_text(encoding="utf-8")
    assert py_text.startswith("#!/usr/bin/env python3")
    assert "rospy.spin()" in py_text
    assert "child_frame_id" in py_text


def test_urdf_and_yaml_configs_are_valid():
    urdf_path = REPO_ROOT / "robotcraft_robot_description" / "urdf" / "robotcraft.urdf"
    root = ET.parse(urdf_path).getroot()
    assert root.tag == "robot"
    links = {el.attrib["name"] for el in root.findall("link")}
    assert {"base_link", "front_ir", "right_ir", "left_ir"}.issubset(links)

    params = yaml.safe_load((PKG_ROOT / "config" / "driver_params.yaml").read_text(encoding="utf-8"))
    assert params["square_test"]["safety_distance_m"] > 0.0
    assert not re.search(r"/home/", (PKG_ROOT / "launch" / "robot_bringup.launch").read_text(encoding="utf-8"))
