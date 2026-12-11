# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from collections.abc import Callable
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
from pytest_mock import MockerFixture

from dimos.protocol.encode.cbor import decode, encode
import dimos.robot.assets.model as robot_model
from dimos.robot.assets.model import UsdDescription, UsdModel
from dimos.utils.data import LfsPath


def _planar_base() -> robot_model.PlanarBaseDefinition:
    return robot_model.PlanarBaseDefinition(
        velocity_limits=(0.5, 0.6, 1.0),
        acceleration_limits=(1.0, 1.2, 2.0),
    )


def test_model_load_is_lazy_and_memoized(
    tmp_path: Path,
    mocker: MockerFixture,
) -> None:
    xacro = tmp_path / "robot.xacro"
    xacro.write_text("<robot/>")
    expand_xacro = mocker.patch.object(
        robot_model,
        "expand_xacro",
        return_value="<robot name='expanded'><link name='base'/></robot>",
    )

    model = robot_model.RobotModel.from_file(xacro, xacro_args={"dof": "6"})

    expand_xacro.assert_not_called()
    first = model.load()
    second = model.load()

    assert first is second
    assert first.xml == "<robot name='expanded'><link name='base'/></robot>"
    expand_xacro.assert_called_once_with(xacro.resolve(), {}, {"dof": "6"})


def test_model_construction_does_not_materialize_lazy_source(mocker: MockerFixture) -> None:
    source_path = LfsPath("robot_description/model.urdf")
    ensure_downloaded = mocker.patch.object(LfsPath, "_ensure_downloaded")

    model = robot_model.RobotModel.from_file(source_path)

    assert model.source_path is source_path
    ensure_downloaded.assert_not_called()


def test_model_load_resolves_package_uris_without_writing_a_derived_urdf(
    tmp_path: Path,
) -> None:
    package = tmp_path / "description"
    mesh = package / "meshes" / "link.stl"
    mesh.parent.mkdir(parents=True)
    mesh.write_text("solid link")
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        '<robot name="r"><link name="base"><visual><geometry>'
        '<mesh filename="package://description/meshes/link.stl"/>'
        "</geometry></visual></link></robot>"
    )

    loaded = robot_model.RobotModel.from_file(
        urdf,
        package_paths={"description": package},
    ).load()

    assert "package://" not in loaded.xml
    assert str(mesh) in loaded.xml
    assert set(tmp_path.iterdir()) == {package, urdf}


def test_model_load_resolves_relative_assets_from_source_directory(tmp_path: Path) -> None:
    meshes = tmp_path / "meshes"
    meshes.mkdir()
    mesh = meshes / "link.stl"
    mesh.write_text("mesh")
    texture = tmp_path / "surface.png"
    texture.write_text("texture")
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        "<robot name='r'><link name='base'><visual><geometry>"
        '<mesh filename="meshes/link.stl"/></geometry><material name="m">'
        '<texture filename="surface.png"/></material></visual></link></robot>'
    )

    loaded = robot_model.RobotModel.from_file(urdf).load()
    root = ET.fromstring(loaded.xml)
    loaded_mesh = root.find(".//mesh")
    loaded_texture = root.find(".//texture")

    assert loaded_mesh is not None
    assert loaded_texture is not None
    assert loaded_mesh.get("filename") == str(mesh)
    assert loaded_texture.get("filename") == str(texture)


def test_loaded_model_exposes_cached_urdf_topology(tmp_path: Path) -> None:
    loaded = robot_model.LoadedRobotModel(
        """
        <robot name="test">
          <link name="base"/>
          <link name="tool"/>
          <joint name="tool_joint" type="fixed">
            <origin xyz="0.1 0.2 0.3" rpy="0.0 0.0 1.57"/>
            <parent link="base"/>
            <child link="tool"/>
          </joint>
        </robot>
        """,
        tmp_path / "robot.urdf",
        {},
    )

    joints = loaded.joints

    assert joints is loaded.joints
    assert joints == (
        robot_model.JointDescription(
            name="tool_joint",
            type="fixed",
            parent_link="base",
            child_link="tool",
            origin_xyz=(0.1, 0.2, 0.3),
            origin_rpy=(0.0, 0.0, 1.57),
        ),
    )
    assert loaded.root_link == "base"
    assert loaded.get_joint("tool_joint") == joints[0]
    assert loaded.get_joint("missing") is None


def test_loaded_model_reads_every_joint_limit(tmp_path: Path) -> None:
    loaded = robot_model.LoadedRobotModel(
        """
        <robot name="test">
          <link name="base"/>
          <link name="arm"/>
          <joint name="shoulder" type="revolute">
            <parent link="base"/>
            <child link="arm"/>
            <limit lower="-1.5" upper="2.5" velocity="3.0" effort="40.0"/>
          </joint>
        </robot>
        """,
        tmp_path / "robot.urdf",
        {},
    )

    joint = loaded.get_joint("shoulder")

    assert joint is not None
    assert (joint.lower, joint.upper, joint.velocity, joint.effort) == (-1.5, 2.5, 3.0, 40.0)


def test_with_fixed_frame_builds_ordered_model_chain_and_preserves_extensions(
    tmp_path: Path,
) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        "<robot name='r'><link name='base'/><gazebo reference='base'/>"
        "<transmission name='drive'/><ros2_control name='control'/></robot>"
    )
    model = (
        robot_model.RobotModel.from_file(urdf)
        .with_fixed_frame("tool", "base", xyz=(0.1, 0.2, 0.3))
        .with_fixed_frame("camera", "tool", rpy=(0.0, 0.0, 1.57))
    )

    root = ET.fromstring(model.load().xml)

    assert [link.get("name") for link in root.findall("link")] == [
        "base",
        "tool",
        "camera",
    ]
    joints = root.findall("joint")
    assert [joint.get("name") for joint in joints] == ["tool_joint", "camera_joint"]
    assert joints[0].find("origin").attrib == {"xyz": "0.1 0.2 0.3", "rpy": "0.0 0.0 0.0"}
    assert joints[1].find("parent").attrib == {"link": "tool"}
    assert [element.tag for element in root if element.tag not in {"link", "joint"}] == [
        "gazebo",
        "transmission",
        "ros2_control",
    ]


def test_with_planar_base_prepends_unbounded_translation_and_continuous_yaw(
    tmp_path: Path,
) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        "<robot name='r'><link name='base'/><link name='tool'/>"
        "<joint name='arm' type='revolute'><parent link='base'/><child link='tool'/>"
        "<limit lower='-1' upper='1' effort='1' velocity='1'/></joint></robot>"
    )
    planar = _planar_base()

    model = robot_model.RobotModel.from_file(urdf).with_planar_base(planar)
    loaded = model.load()
    root = ET.fromstring(loaded.xml)

    assert model.planar_base is planar
    assert loaded.root_link == "planar_base_root"
    assert [loaded.get_joint(name).type for name in planar.joint_names] == [
        "prismatic",
        "prismatic",
        "continuous",
    ]
    assert [
        (
            loaded.get_joint(name).parent_link,
            loaded.get_joint(name).child_link,
        )
        for name in planar.joint_names
    ] == [
        ("planar_base_root", "planar_base_root_x"),
        ("planar_base_root_x", "planar_base_root_xy"),
        ("planar_base_root_xy", "base"),
    ]
    assert [root.find(f"joint[@name='{name}']/axis").get("xyz") for name in planar.joint_names] == [
        "1 0 0",
        "0 1 0",
        "0 0 1",
    ]
    assert root.find("joint[@name='base/x']/limit").attrib == {
        "effort": "1",
        "velocity": "0.5",
        "acceleration": "1.0",
    }
    assert "planar_base_root" not in urdf.read_text()


def test_planar_base_can_be_extended_by_other_model_transforms(tmp_path: Path) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text("<robot name='r'><link name='base'/></robot>")

    loaded = (
        robot_model.RobotModel.from_file(urdf)
        .with_planar_base(_planar_base())
        .with_fixed_frame("map_origin", "planar_base_root")
        .with_joint_position_limits("base/x", lower=-1.0, upper=1.0)
        .load()
    )
    root = ET.fromstring(loaded.xml)

    assert root.find("joint[@name='map_origin_joint']/parent").get("link") == "planar_base_root"
    assert root.find("joint[@name='base/x']/limit").get("lower") == "-1.0"


@pytest.mark.parametrize(
    ("update", "message"),
    [
        ({"workspace_lower": (-1.0, -1.0, -1.0)}, "Unexpected keyword argument"),
        ({"workspace_upper": (1.0, 1.0, 1.0)}, "Unexpected keyword argument"),
        ({"velocity_limits": (0.5, 0.0, 1.0)}, "greater than 0"),
        ({"acceleration_limits": (1.0, float("nan"), 2.0)}, "finite number"),
        ({"acceleration_limits": (1.0, float("inf"), 2.0)}, "finite number"),
        ({"root_link": ""}, "at least 1 character"),
        ({"joint_names": ("base/x", "", "base/yaw")}, "at least 1 character"),
        ({"joint_names": ("base/x", "base/x", "base/yaw")}, "unique"),
    ],
)
def test_planar_base_rejects_invalid_configuration(
    update: dict[str, object],
    message: str,
) -> None:
    values: dict[str, object] = {
        "velocity_limits": (0.5, 0.6, 1.0),
        "acceleration_limits": (1.0, 1.2, 2.0),
    }
    values.update(update)

    with pytest.raises(ValueError, match=message):
        robot_model.PlanarBaseDefinition(**values)


def test_planar_base_definition_coerces_config_values() -> None:
    definition = robot_model.PlanarBaseDefinition(
        **{
            "velocity_limits": [1, 1, 2],
            "acceleration_limits": [2, 2, 4],
        }
    )

    assert definition.velocity_limits == (1.0, 1.0, 2.0)
    assert definition.acceleration_limits == (2.0, 2.0, 4.0)


@pytest.mark.parametrize(
    ("urdf_xml", "message"),
    [
        ("<robot name='r'><link name='one'/><link name='two'/></robot>", "one URDF root"),
        (
            "<robot name='r'><link name='base'/><link name='planar_base_root'/></robot>",
            "one URDF root",
        ),
        (
            "<robot name='r'><link name='base'/><joint name='base/x' type='fixed'>"
            "<parent link='base'/><child link='tool'/></joint><link name='tool'/></robot>",
            "joint names already exist",
        ),
    ],
)
def test_with_planar_base_rejects_incompatible_model(
    tmp_path: Path,
    urdf_xml: str,
    message: str,
) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(urdf_xml)
    model = robot_model.RobotModel.from_file(urdf).with_planar_base(_planar_base())

    with pytest.raises(ValueError, match=message):
        model.load()


def test_with_planar_base_rejects_duplicate_application(tmp_path: Path) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text("<robot name='r'><link name='base'/></robot>")
    model = robot_model.RobotModel.from_file(urdf).with_planar_base(_planar_base())

    with pytest.raises(ValueError, match="already has"):
        model.with_planar_base(_planar_base())


def test_with_joint_position_limits_preserves_model_content(tmp_path: Path) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        "<robot name='r'><link name='base'/><link name='finger'/>"
        "<joint name='finger_joint' type='prismatic'>"
        "<parent link='base'/><child link='finger'/>"
        "<limit lower='0.018' upper='0.06' effort='10' velocity='2'/>"
        "<mimic joint='driver' multiplier='-1'/></joint>"
        "<gazebo reference='finger'/><transmission name='drive'/>"
        "<ros2_control name='control'/></robot>"
    )

    loaded = (
        robot_model.RobotModel.from_file(urdf)
        .with_joint_position_limits(
            "finger_joint",
            lower=0.0,
            upper=0.06,
        )
        .load()
    )
    root = ET.fromstring(loaded.xml)
    joint = root.find("joint[@name='finger_joint']")

    assert joint is not None
    assert joint.find("limit").attrib == {
        "lower": "0.0",
        "upper": "0.06",
        "effort": "10",
        "velocity": "2",
    }
    assert joint.find("mimic").attrib == {"joint": "driver", "multiplier": "-1"}
    assert [element.tag for element in root if element.tag not in {"link", "joint"}] == [
        "gazebo",
        "transmission",
        "ros2_control",
    ]
    assert "lower='0.018'" in urdf.read_text()


def test_with_fixed_joints_preserves_topology_and_removes_movable_elements(
    tmp_path: Path,
) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        "<robot name='r'><link name='base'/><link name='finger'/>"
        "<joint name='finger_joint' type='revolute'>"
        "<origin xyz='0.1 0.2 0.3'/><parent link='base'/><child link='finger'/>"
        "<axis xyz='0 0 1'/><calibration rising='0'/><dynamics damping='0.1'/>"
        "<limit lower='0' upper='1' effort='10' velocity='2'/>"
        "<mimic joint='driver'/><safety_controller soft_lower_limit='0'/>"
        "</joint><gazebo reference='finger'/><ros2_control name='control'/></robot>"
    )

    loaded = robot_model.RobotModel.from_file(urdf).with_fixed_joints("finger_joint").load()
    root = ET.fromstring(loaded.xml)
    joint = root.find("joint[@name='finger_joint']")

    assert joint is not None
    assert joint.get("type") == "fixed"
    assert [element.tag for element in joint] == ["origin", "parent", "child"]
    assert joint.find("origin").attrib == {"xyz": "0.1 0.2 0.3"}
    assert joint.find("parent").attrib == {"link": "base"}
    assert joint.find("child").attrib == {"link": "finger"}
    assert [element.tag for element in root if element.tag not in {"link", "joint"}] == [
        "gazebo",
        "ros2_control",
    ]
    assert "type='revolute'" in urdf.read_text()


def test_with_subtree_rooted_at_selects_existing_descendants(tmp_path: Path) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        "<robot name='r'><material name='dark'/><link name='world'/><link name='pelvis'/>"
        "<link name='leg'/><link name='torso'/><joint name='floating' type='floating'>"
        "<parent link='world'/><child link='pelvis'/></joint>"
        "<joint name='hip' type='revolute'><parent link='pelvis'/><child link='leg'/></joint>"
        "<joint name='waist' type='revolute'><parent link='pelvis'/><child link='torso'/></joint>"
        "<gazebo reference='leg'/></robot>"
    )

    loaded = robot_model.RobotModel.from_file(urdf).with_subtree_rooted_at("pelvis").load()
    root = ET.fromstring(loaded.xml)

    assert loaded.root_link == "pelvis"
    assert [link.get("name") for link in root.findall("link")] == ["pelvis", "leg", "torso"]
    assert [joint.get("name") for joint in root.findall("joint")] == ["hip", "waist"]
    assert root.find("material[@name='dark']") is not None
    assert root.find("gazebo[@reference='leg']") is not None
    assert "<link name='world'" in urdf.read_text()


def test_planar_base_wraps_selected_subtree_root(tmp_path: Path) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        "<robot name='r'><link name='world'/><link name='pelvis'/><link name='torso'/>"
        "<joint name='floating' type='floating'>"
        "<parent link='world'/><child link='pelvis'/></joint>"
        "<joint name='waist' type='revolute'>"
        "<parent link='pelvis'/><child link='torso'/></joint></robot>"
    )

    loaded = (
        robot_model.RobotModel.from_file(urdf)
        .with_subtree_rooted_at("pelvis")
        .with_planar_base(_planar_base())
        .load()
    )
    root = ET.fromstring(loaded.xml)

    assert loaded.root_link == "planar_base_root"
    assert root.find("link[@name='world']") is None
    assert root.find("joint[@name='base/yaw']/child").attrib == {"link": "pelvis"}


def test_without_joint_subtrees_removes_complete_descendant_branches(tmp_path: Path) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        "<robot name='r'><link name='pelvis'/><link name='hip'/><link name='knee'/>"
        "<link name='torso'/><joint name='hip_joint' type='revolute'>"
        "<parent link='pelvis'/><child link='hip'/></joint>"
        "<joint name='knee_joint' type='revolute'><parent link='hip'/><child link='knee'/></joint>"
        "<joint name='waist_joint' type='revolute'>"
        "<parent link='pelvis'/><child link='torso'/></joint></robot>"
    )

    loaded = (
        robot_model.RobotModel.from_file(urdf)
        .with_subtree_rooted_at("pelvis")
        .without_joint_subtrees("hip_joint")
        .load()
    )
    root = ET.fromstring(loaded.xml)

    assert loaded.root_link == "pelvis"
    assert [link.get("name") for link in root.findall("link")] == ["pelvis", "torso"]
    assert [joint.get("name") for joint in root.findall("joint")] == ["waist_joint"]


@pytest.mark.parametrize(
    ("configure", "message"),
    [
        (lambda model: model.with_subtree_rooted_at("missing"), "root link not found"),
        (lambda model: model.without_joint_subtrees("missing"), "subtree not found"),
        (
            lambda model: model.with_subtree_rooted_at("torso").without_joint_subtrees("hip_joint"),
            "outside selected root",
        ),
    ],
)
def test_structural_model_views_reject_unknown_or_out_of_scope_topology(
    tmp_path: Path,
    configure: Callable[[robot_model.RobotModel], robot_model.RobotModel],
    message: str,
) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        "<robot name='r'><link name='pelvis'/><link name='leg'/><link name='torso'/>"
        "<joint name='hip_joint' type='revolute'>"
        "<parent link='pelvis'/><child link='leg'/></joint>"
        "<joint name='waist_joint' type='revolute'>"
        "<parent link='pelvis'/><child link='torso'/></joint></robot>"
    )

    with pytest.raises(ValueError, match=message):
        configure(robot_model.RobotModel.from_file(urdf)).load()


def test_structural_model_view_validates_later_transformations(tmp_path: Path) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        "<robot name='r'><link name='pelvis'/><link name='leg'/><link name='torso'/>"
        "<joint name='hip_joint' type='revolute'>"
        "<parent link='pelvis'/><child link='leg'/></joint>"
        "<joint name='waist_joint' type='revolute'>"
        "<parent link='pelvis'/><child link='torso'/></joint></robot>"
    )
    model = (
        robot_model.RobotModel.from_file(urdf)
        .without_joint_subtrees("hip_joint")
        .with_fixed_joints("hip_joint")
    )

    with pytest.raises(ValueError, match="Joint not found: hip_joint"):
        model.load()


def test_structural_model_view_rejects_duplicate_configuration(tmp_path: Path) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text("<robot name='r'><link name='pelvis'/></robot>")
    model = robot_model.RobotModel.from_file(urdf)

    with pytest.raises(ValueError, match="already selected"):
        model.with_subtree_rooted_at("pelvis").with_subtree_rooted_at("pelvis")
    with pytest.raises(ValueError, match="already requested"):
        model.without_joint_subtrees("hip", "hip")


@pytest.mark.parametrize(
    ("joint_xml", "names", "message"),
    [
        ("", ("missing",), "Joint not found"),
        (
            "<joint name='tool_joint' type='fixed'>"
            "<parent link='base'/><child link='tool'/></joint>",
            ("tool_joint",),
            "already fixed",
        ),
        (
            "<joint name='tool_joint' type='revolute'>"
            "<parent link='base'/><child link='tool'/></joint>",
            ("tool_joint", "tool_joint"),
            "already requested",
        ),
    ],
)
def test_with_fixed_joints_rejects_invalid_model(
    tmp_path: Path,
    joint_xml: str,
    names: tuple[str, ...],
    message: str,
) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(f"<robot name='r'><link name='base'/><link name='tool'/>{joint_xml}</robot>")
    model = robot_model.RobotModel.from_file(urdf).with_fixed_joints(*names)

    with pytest.raises(ValueError, match=message):
        model.load()


def test_with_fixed_joints_requires_a_joint(tmp_path: Path) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text("<robot name='r'><link name='base'/></robot>")

    with pytest.raises(ValueError, match="At least one joint"):
        robot_model.RobotModel.from_file(urdf).with_fixed_joints()


def test_with_mimic_joint_makes_one_finger_copy_the_other(tmp_path: Path) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        "<robot name='r'><link name='hand'/><link name='left'/><link name='right'/>"
        "<joint name='left_finger' type='prismatic'><parent link='hand'/><child link='left'/>"
        "<limit lower='0' upper='0.04' effort='1' velocity='1'/></joint>"
        "<joint name='right_finger' type='prismatic'><parent link='hand'/><child link='right'/>"
        "<limit lower='-0.04' upper='0' effort='1' velocity='1'/></joint></robot>"
    )

    loaded = (
        robot_model.RobotModel.from_file(urdf)
        .with_renamed_joints({"left_finger": "arm/left_finger", "right_finger": "arm/right_finger"})
        .with_mimic_joint("arm/right_finger", "arm/left_finger", multiplier=-1.0, offset=0.01)
        .load()
    )

    assert loaded.get_joint("arm/left_finger").mimic is None
    assert loaded.get_joint("arm/right_finger").mimic == ("arm/left_finger", -1.0, 0.01)
    with pytest.raises(ValueError, match="mimic"):
        robot_model.RobotModel.from_file(urdf).with_mimic_joint(
            "right_finger", "left_finger"
        ).with_mimic_joint("left_finger", "right_finger").load()


def test_with_renamed_joints_updates_model_references(tmp_path: Path) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        "<robot name='r'><link name='base'/><link name='first'/><link name='second'/>"
        "<joint name='source' type='revolute'><parent link='base'/><child link='first'/></joint>"
        "<joint name='follower' type='revolute'><parent link='first'/><child link='second'/>"
        "<mimic joint='source'/></joint></robot>"
    )

    loaded = (
        robot_model.RobotModel.from_file(urdf)
        .with_renamed_joints({"source": "robot/source"})
        .load()
    )
    root = ET.fromstring(loaded.xml)

    assert [joint.get("name") for joint in root.findall("joint")] == [
        "robot/source",
        "follower",
    ]
    assert root.find("joint[@name='follower']/mimic").get("joint") == "robot/source"


@pytest.mark.parametrize(
    ("names", "message"),
    [
        ({"missing": "robot/missing"}, "Joint not found"),
        ({"source": "follower"}, "unique"),
        ({"source": "robot/joint", "follower": "robot/joint"}, "unique"),
    ],
)
def test_with_renamed_joints_rejects_invalid_model(
    tmp_path: Path,
    names: dict[str, str],
    message: str,
) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        "<robot name='r'><link name='base'/><link name='first'/><link name='second'/>"
        "<joint name='source' type='revolute'><parent link='base'/><child link='first'/></joint>"
        "<joint name='follower' type='revolute'><parent link='first'/><child link='second'/></joint>"
        "</robot>"
    )

    with pytest.raises(ValueError, match=message):
        robot_model.RobotModel.from_file(urdf).with_renamed_joints(names).load()


@pytest.mark.parametrize(
    ("lower", "upper", "message"),
    [
        (1.0, 0.0, "inverted"),
        (float("nan"), 1.0, "finite"),
    ],
)
def test_with_joint_position_limits_rejects_invalid_range(
    tmp_path: Path,
    lower: float,
    upper: float,
    message: str,
) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text("<robot name='r'><link name='base'/></robot>")

    with pytest.raises(ValueError, match=message):
        robot_model.RobotModel.from_file(urdf).with_joint_position_limits(
            "joint",
            lower=lower,
            upper=upper,
        )


@pytest.mark.parametrize(
    ("joint_xml", "name", "message"),
    [
        ("", "missing", "Joint not found"),
        (
            "<joint name='fixed' type='fixed'><parent link='base'/><child link='tool'/></joint>",
            "fixed",
            "has no position limits",
        ),
    ],
)
def test_with_joint_position_limits_rejects_unsupported_model(
    tmp_path: Path,
    joint_xml: str,
    name: str,
    message: str,
) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(f"<robot name='r'><link name='base'/><link name='tool'/>{joint_xml}</robot>")
    model = robot_model.RobotModel.from_file(urdf).with_joint_position_limits(
        name,
        lower=0.0,
        upper=1.0,
    )

    with pytest.raises(ValueError, match=message):
        model.load()


@pytest.mark.parametrize(
    ("name", "parent", "message"),
    [
        ("base", "base", "link already exists"),
        ("tool", "missing", "unknown parent link"),
    ],
)
def test_with_fixed_frame_rejects_invalid_model(
    tmp_path: Path,
    name: str,
    parent: str,
    message: str,
) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text("<robot name='r'><link name='base'/></robot>")
    model = robot_model.RobotModel.from_file(urdf).with_fixed_frame(name, parent)

    with pytest.raises(ValueError, match=message):
        model.load()


def test_roundtrip_keeps_model_edits_but_not_materialized_xml(tmp_path: Path) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        "<robot name='before'><link name='base'/><link name='slider'/><link name='camera'/>"
        "<joint name='slider_joint' type='prismatic'><parent link='base'/>"
        "<child link='slider'/><limit lower='0.1' upper='1' effort='1' velocity='1'/>"
        "</joint><joint name='camera_joint' type='revolute'><parent link='slider'/>"
        "<child link='camera'/><axis xyz='0 0 1'/>"
        "<limit lower='-1' upper='1' effort='1' velocity='1'/></joint></robot>"
    )
    model = (
        robot_model.RobotModel.from_file(urdf)
        .with_joint_position_limits("slider_joint", lower=0.0, upper=1.0)
        .with_fixed_joints("camera_joint")
        .with_fixed_frame("tool", "camera")
    )
    assert ET.fromstring(model.load().xml).get("name") == "before"

    restored = decode(encode(model))
    urdf.write_text(urdf.read_text().replace("name='before'", "name='after'"))
    root = ET.fromstring(restored.load().xml)

    assert root.get("name") == "after"
    assert root.find("link[@name='tool']") is not None
    assert root.find("joint[@name='slider_joint']/limit").get("lower") == "0.0"
    assert root.find("joint[@name='camera_joint']").get("type") == "fixed"


def test_model_rejects_non_urdf_source(tmp_path: Path) -> None:
    mjcf = tmp_path / "robot.xml"
    model = robot_model.RobotModel.from_file(mjcf)

    with pytest.raises(ValueError, match="must reference a .urdf or .xacro"):
        model.load()


def test_prefix_preserves_mimic_references_and_fixed_mounts(tmp_path):
    path = tmp_path / "robot.urdf"
    path.write_text("""<robot name="test"><link name="root"/><link name="arm"/>
    <link name="finger"/><joint name="drive" type="revolute">
    <parent link="root"/><child link="arm"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="5" velocity="2"/></joint>
    <joint name="copy" type="revolute"><parent link="arm"/><child link="finger"/>
    <mimic joint="drive" multiplier="-1"/></joint></robot>""")
    model = robot_model.RobotModel.from_file(path).with_fixed_frame(
        "camera", "arm", xyz=(0.1, 0.2, 0.3)
    )
    namespaced = model.with_prefix("robot_a/")
    # Worker serialization must preserve variants without materializing a second source file.
    loaded = decode(encode(namespaced)).load()
    assert loaded.root_link == "robot_a/root"
    assert loaded.get_joint("robot_a/copy").mimic == ("robot_a/drive", -1.0, 0.0)
    parent, mount = loaded.resolve_frame("robot_a/camera")
    assert parent == "robot_a/arm"
    assert mount[:3, 3] == pytest.approx([0.1, 0.2, 0.3])
    assert model.load().root_link == "root"
    with pytest.raises(ValueError, match="Unknown model frame"):
        loaded.resolve_frame("camera")


@pytest.mark.parametrize("value", [0.0, -1.0, float("nan"), float("inf")])
def test_joint_velocity_limits_reject_invalid_values(tmp_path: Path, value: float) -> None:
    with pytest.raises(ValueError, match="positive and finite"):
        robot_model.RobotModel.from_file(tmp_path / "robot.urdf").with_joint_velocity_limits(
            {"slide": value}
        )


def test_joint_velocity_limits_replace_only_requested_limits(tmp_path: Path) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        "<robot name='r'><link name='base'/><link name='tip'/>"
        "<joint name='slide' type='prismatic'><parent link='base'/><child link='tip'/>"
        "<limit lower='0' upper='1' effort='10' velocity='50'/></joint></robot>"
    )
    loaded = (
        robot_model.RobotModel.from_file(urdf).with_joint_velocity_limits({"slide": 0.2}).load()
    )
    limit = ET.fromstring(loaded.xml).find("joint/limit")
    assert limit is not None
    assert limit.attrib == {"lower": "0", "upper": "1", "effort": "10", "velocity": "0.2"}
    assert "velocity='50'" in urdf.read_text()
    with pytest.raises(ValueError, match="Joint not found"):
        robot_model.RobotModel.from_file(urdf).with_joint_velocity_limits({"missing": 0.2}).load()
    with pytest.raises(ValueError, match="already replaced"):
        robot_model.RobotModel.from_file(urdf).with_joint_velocity_limits(
            {"slide": 0.2}
        ).with_joint_velocity_limits({"slide": 0.3}).load()


_URDF_WITH_FILES = """<?xml version="1.0"?>
<robot name="box_robot">
  <link name="base"/>
  <link name="arm">
    <visual>
      <geometry><mesh filename="meshes/arm.stl"/></geometry>
      <material name="skin"><texture filename="textures/skin.png"/></material>
    </visual>
  </link>
  <joint name="shoulder" type="fixed">
    <parent link="base"/><child link="arm"/>
  </joint>
</robot>
"""

_SCENE_USDA = """#usda 1.0
(
    defaultPrim = "room"
)

def Xform "room" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI"]
)
{
}
"""


def _urdf(tmp_path: Path) -> robot_model.RobotModel:
    (tmp_path / "meshes").mkdir()
    (tmp_path / "meshes" / "arm.stl").write_text("mesh")
    (tmp_path / "textures").mkdir()
    (tmp_path / "textures" / "skin.png").write_text("texture")
    source = tmp_path / "robot.urdf"
    source.write_text(_URDF_WITH_FILES)
    return robot_model.RobotModel.from_file(source)


def test_to_usd_keeps_what_the_layer_cannot_answer(tmp_path: Path) -> None:
    model = _urdf(tmp_path).to_usd()

    assert [joint.name for joint in model.joints] == ["shoulder"]
    assert model.root_link == "base"
    assert model.source_path == tmp_path / "robot.urdf"
    assert model.referenced_files() == {
        str(tmp_path / "meshes/arm.stl"),
        str(tmp_path / "textures/skin.png"),
    }


def test_to_usd_does_not_convert_until_the_layer_is_asked_for(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    import dimos.robot.assets.usd_utils.from_urdf as conversion

    convert = mocker.patch.object(conversion, "urdf_to_usd", return_value="#usda 1.0\n")

    model = _urdf(tmp_path).to_usd()
    assert model.joints
    assert model.referenced_files()
    convert.assert_not_called()

    assert model.usd == "#usda 1.0\n"
    convert.assert_called_once()


def test_a_usd_model_from_a_file_is_read_lazily(tmp_path: Path) -> None:
    scene = tmp_path / "room.usda"
    model = robot_model.UsdDescription.from_file(scene)

    scene.write_text(_SCENE_USDA)

    assert model.usd == _SCENE_USDA


def test_a_usd_model_from_a_file_names_its_root_link(tmp_path: Path) -> None:
    pytest.importorskip("pxr")
    scene = tmp_path / "room.usda"
    scene.write_text(_SCENE_USDA)

    assert robot_model.UsdDescription.from_file(scene).root_link == "room"


_JOINTED_USDA = """#usda 1.0
(
    defaultPrim = "arm"
)

def Xform "arm"
{
    def Xform "base" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI"]
    )
    {
        def Xform "forearm" (
            prepend apiSchemas = ["PhysicsRigidBodyAPI"]
        )
        {
            double3 xformOp:translate = (0, 0, 0.5)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }

        def PhysicsRevoluteJoint "shoulder"
        {
            uniform token physics:axis = "Z"
            float physics:lowerLimit = -90
            float physics:upperLimit = 90
            rel physics:body0 = </arm/base>
            rel physics:body1 = </arm/base/forearm>
            point3f physics:localPos0 = (0, 0, 0.5)
            point3f physics:localPos1 = (0, 0, 0)
        }
    }
}
"""


def test_a_usd_native_model_poses_itself_from_the_layer(tmp_path: Path) -> None:
    pytest.importorskip("pxr")
    source = tmp_path / "arm.usda"
    source.write_text(_JOINTED_USDA)
    model = robot_model.UsdDescription.from_file(source)

    (joint,) = model.joints
    assert joint.name == "shoulder"
    assert joint.type == "revolute"
    assert joint.parent_link == "base"
    assert joint.child_link == "forearm"
    assert model.get_joint("shoulder") is joint


def test_a_usd_model_converted_from_a_urdf_never_reads_the_layer_to_pose(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    import dimos.robot.assets.usd_utils.to_urdf_mask as usd_to_urdf_module

    convert = mocker.patch.object(usd_to_urdf_module, "usd_to_urdf")
    model = _urdf(tmp_path).to_usd()

    assert [joint.name for joint in model.joints] == ["shoulder"]
    convert.assert_not_called()


def test_a_usd_model_from_a_file_is_its_own_loaded_form(tmp_path: Path) -> None:
    scene = tmp_path / "room.usda"
    scene.write_text(_SCENE_USDA)
    model = robot_model.UsdDescription.from_file(scene)

    assert model.load() is model


def test_a_usd_model_wants_a_usd_file(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="RobotModel.from_file"):
        robot_model.UsdDescription.from_file(tmp_path / "robot.urdf")


def test_a_missing_usd_file_says_so_when_the_layer_is_asked_for(tmp_path: Path) -> None:
    model = robot_model.UsdDescription.from_file(tmp_path / "gone.usda")

    with pytest.raises(FileNotFoundError, match="no USD file at"):
        model.usd  # noqa: B018 - reading the property is what reads the file


def test_a_binary_usd_layer_is_refused_with_what_to_do(tmp_path: Path) -> None:
    crate = tmp_path / "room.usd"
    crate.write_bytes(b"PXR-USDC\x00\x81\xff\xfe")
    model = robot_model.UsdDescription.from_file(crate)

    with pytest.raises(ValueError, match="export it as .usda"):
        model.usd  # noqa: B018 - reading the property is what reads the file


def test_joint_velocity_limits_compose_with_loaded_renamed_views(tmp_path: Path) -> None:
    urdf = tmp_path / "robot.urdf"
    urdf.write_text(
        "<robot name='r'><link name='base'/><link name='tip'/>"
        "<joint name='slide' type='prismatic'><parent link='base'/><child link='tip'/>"
        "<limit lower='0' upper='1' effort='10' velocity='50'/></joint></robot>"
    )
    original = robot_model.RobotModel.from_file(urdf)
    renamed = original.with_renamed_joints({"slide": "arm/slide"})
    renamed.load()
    limited = renamed.with_joint_velocity_limits({"arm/slide": 0.2})
    limited_joint = limited.load().get_joint("arm/slide")
    renamed_joint = renamed.load().get_joint("arm/slide")
    original_joint = original.load().get_joint("slide")
    assert limited_joint is not None
    assert renamed_joint is not None
    assert original_joint is not None
    assert limited_joint.velocity == 0.2
    assert renamed_joint.velocity == 50.0
    assert original_joint.velocity == 50.0
    transferred_joint = decode(encode(limited)).load().get_joint("arm/slide")
    assert transferred_joint is not None
    assert transferred_joint.velocity == 0.2


def test_an_added_frame_is_a_joint_of_the_description_too(tmp_path: Path) -> None:
    """with_frames welds the frame into the layer, so joints and frame_names have to say so."""
    source = tmp_path / "arm.urdf"
    source.write_text('<robot name="arm"><link name="base_link"/></robot>')
    model = (
        robot_model.RobotModel.from_file(source)
        .to_usd()
        .with_frames({"tool": ("base_link", (0.1, 0.0, 0.2), (0.0, 0.0, 0.0))})
    )

    joint = model.get_joint("tool_joint")
    assert joint is not None, "the added frame is welded in the layer but absent from joints"
    assert (joint.type, joint.parent_link, joint.child_link) == ("fixed", "base_link", "tool")
    assert joint.origin_xyz == (0.1, 0.0, 0.2)
    assert {"tool", "tool_joint"} <= model.frame_names()


def test_a_usd_model_can_grow_frames_without_reading_the_file_yet(tmp_path: Path) -> None:
    scene = tmp_path / "room.usda"
    model = UsdDescription.from_file(scene).with_frames(
        {"spot": ("room", (1.0, 2.0, 0.0), (0.0, 0.0, 0.0))}
    )

    assert not scene.exists()

    scene.write_text(
        '#usda 1.0\n(\n    defaultPrim = "room"\n)\n\n'
        'def Xform "room" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])\n{\n}\n'
    )
    pytest.importorskip("pxr")

    assert 'displayName = "spot"' in model.usd


_ARM_USDA = """#usda 1.0
(defaultPrim = "arm")
def Xform "arm" {
    def Xform "base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        def Xform "forearm" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
            double3 xformOp:translate = (0, 0, 0.5)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }
        def PhysicsRevoluteJoint "shoulder" {
            uniform token physics:axis = "Z"
            rel physics:body0 = </arm/base>
            rel physics:body1 = </arm/base/forearm>
            float physics:lowerLimit = -90
            float physics:upperLimit = 90
            point3f physics:localPos0 = (0, 0, 0.5)
        }
    }
}
"""


def test_a_usd_model_file_is_only_read_when_its_layer_is_asked_for(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="RobotModel.from_file"):
        UsdModel.from_file(tmp_path / "robot.urdf")
    scene = tmp_path / "arm.usda"
    model = UsdModel.from_file(scene)
    with pytest.raises(FileNotFoundError, match="no USD file at"):
        model.usd  # noqa: B018 - reading the property is what reads the file
    scene.write_text(_ARM_USDA)
    assert model.usd == _ARM_USDA
    crate = tmp_path / "arm.usd"
    crate.write_bytes(b"PXR-USDC\x00\x81\xff\xfe")
    with pytest.raises(ValueError, match="export it as .usda"):
        UsdModel.from_file(crate).usd  # noqa: B018 - reading the property is what reads the file

    pytest.importorskip("pxr")
    assert model.root_link == "arm/base"
    (joint,) = model.joints
    assert (joint.name, joint.type, joint.parent_link, joint.child_link) == (
        "shoulder",
        "revolute",
        "arm/base",
        "arm/base/forearm",
    )
    assert UsdModel.from_layer(_ARM_USDA, scene).source_path == scene
    assert UsdModel.from_layer(_ARM_USDA).source_path is None


def test_a_usd_model_names_prims_as_frames_and_says_which_tf_edges_move() -> None:
    pytest.importorskip("pxr")
    import numpy as np

    from dimos.utils.usd_utils.frames import usd_frame_pose

    # Fixed joints, named frames and prim edges never move; a floating child keeps its rest pose.
    body = '(prepend apiSchemas = ["PhysicsRigidBodyAPI"])'
    bare = UsdModel.from_layer(f"""#usda 1.0
(defaultPrim = "leg")
def Xform "leg" {{
    def Xform "world" {body} {{
        def Xform "hip" {body} {{
            def Xform "knee" {body} {{
                double3 xformOp:translate = (0, 0, -0.3)
                uniform token[] xformOpOrder = ["xformOp:translate"]
                def Xform "foot" {body} {{
                    double3 xformOp:translate = (0, 0, -0.3)
                    uniform token[] xformOpOrder = ["xformOp:translate"]
                    def Xform "toe" {{
                        double3 xformOp:translate = (0.1, 0, 0.2)
                        float3 xformOp:rotateXYZ = (0, 0, 90)
                        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
                    }}
                }}
            }}
        }}
    }}
    def PhysicsJoint "float" {{
        rel physics:body0 = </leg/world>
        rel physics:body1 = </leg/world/hip>
    }}
    def PhysicsRevoluteJoint "bend" {{
        uniform token physics:axis = "Y"
        rel physics:body0 = </leg/world/hip>
        rel physics:body1 = </leg/world/hip/knee>
        point3f physics:localPos0 = (0, 0, -0.3)
    }}
    def PhysicsFixedJoint "ankle" {{
        rel physics:body0 = </leg/world/hip/knee>
        rel physics:body1 = </leg/world/hip/knee/foot>
        point3f physics:localPos0 = (0, 0, -0.3)
    }}
}}
""")
    foot = "leg/world/hip/knee/foot"
    toe = f"{foot}/toe"
    assert toe not in bare.frame_names(), (
        "a prim no body, spawn point or hardware names is no frame"
    )
    model = bare.with_named_frames([toe])
    assert toe in model.frame_names()
    pose = usd_frame_pose(model.usd, toe)
    # The pose is above the scene's root: the foot hangs 0.6 below it.
    np.testing.assert_allclose(pose[:3, 3], [0.1, 0.0, -0.4], atol=1e-6)
    np.testing.assert_allclose(pose[:3, 0], [0.0, 1.0, 0.0], atol=1e-6)

    static = {(edge.parent, edge.child): edge for edge in model.static_transforms()}
    assert set(static) == {
        ("leg", "leg/world"),
        ("leg/world", "leg/world/hip"),
        ("leg/world/hip/knee", foot),
        (foot, toe),
    }
    np.testing.assert_allclose(static["leg/world/hip/knee", foot].translation, [0, 0, -0.3])
    np.testing.assert_allclose(static[foot, toe].translation, [0.1, 0.0, 0.2], atol=1e-9)
    (bend,) = model.moving_transforms({"bend": np.pi / 2})
    assert (bend.parent, bend.child) == ("leg/world/hip", "leg/world/hip/knee")
    np.testing.assert_allclose(bend.rotation, [0.0, np.sqrt(0.5), 0.0, np.sqrt(0.5)], atol=1e-9)
    assert set(model.tf_edges) == {*static, (bend.parent, bend.child)}
    assert "leg/world/hip" in model.tf_frames
