# giro 셀을 Gazebo(Fortress)로 띄운다. colcon 빌드 없이 파일 경로로 실행한다.
#
#   ros2 launch sim/launch/giro_sim.launch.py
#   ros2 launch sim/launch/giro_sim.launch.py gui:=false        # 화면 없이 물리만
#   ros2 launch sim/launch/giro_sim.launch.py rviz:=true        # RViz로 관절·좌표도 본다
# 처음에는 ./sim/fetch_mirobot.sh로 Mirobot 메시를 받아 둔다. ./sim.sh는 이 둘을 같이 해 준다.
#
# 띄우는 것
#   Gazebo               sim/worlds/giro_cell.sdf (조명·바닥·시험 부품)
#   robot_state_publisher  sim/urdf/cell.urdf.xacro를 sim/config/cell.yaml 치수로 푼 셀 모델
#   create               그 모델을 Gazebo에 넣는다. 모델 안의 gz_ros2_control이 컨트롤러 관리자를 띄운다
#   spawner              joint_state_broadcaster, arm1_controller, arm2_controller (sim/config/controllers.yaml)
#   create               머플러 롤러 스테이션(sim/models/roller_station)을 cell.yaml의 roller_station 자리에 넣는다
#   parameter_bridge     /clock, 카메라 화면 /sim/camera/image_raw, 롤러 속도 /sim/roller/cmd_vel
# 팔은 /arm1_controller/joint_trajectory, /arm2_controller/joint_trajectory로 움직인다(sim/sim_move.py).
# 롤러는 /sim/roller/cmd_vel(std_msgs/Float64, rad/s)로 돈다.
# 실물 라인과 같은 ROS_DOMAIN_ID에서 돌려도 토픽이 겹치지 않게 카메라는 /sim 아래에 둔다.

import math
from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM = Path(__file__).resolve().parent.parent
MESHES = SIM / "mirobot" / "meshes"


def robot_description(cell_file):
    if not (MESHES / "base_link.STL").exists():
        raise RuntimeError("Mirobot 메시가 없다. 먼저 ./sim/fetch_mirobot.sh를 실행한다")
    doc = xacro.process_file(str(SIM / "urdf" / "cell.urdf.xacro"), mappings={
        "cell_file": cell_file,
        "mesh_dir": str(MESHES),
        "controllers_file": str(SIM / "config" / "controllers.yaml"),
    })
    return doc.toxml()


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    description = robot_description(arg("cell"))
    world = str(SIM / "worlds" / "giro_cell.sdf")
    # -r는 바로 재생, -s는 화면 없이 서버만 띄운다.
    gz_args = "-r " + world if arg("gui") == "true" else "-r -s " + world

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory("ros_gz_sim")) / "launch" / "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args}.items(),
    )
    state_publisher = Node(
        package="robot_state_publisher", executable="robot_state_publisher", output="screen",
        parameters=[{"robot_description": description, "use_sim_time": True}],
    )
    create = Node(
        package="ros_gz_sim", executable="create", output="screen",
        arguments=["-topic", "robot_description", "-name", "giro_cell"],
    )
    # 롤러 스테이션. 원점이 롤러 아랫면이라 벨트 윗면(z = 0)보다 1 mm 띄워 롤러가 벨트에 끌리지 않게 한다.
    station = yaml.safe_load(Path(arg("cell")).read_text(encoding="utf-8"))["roller_station"]
    roller_station = Node(
        package="ros_gz_sim", executable="create", output="screen",
        arguments=["-file", str(SIM / "models" / "roller_station" / "model.sdf"), "-name", "roller_station",
                   "-x", str(station["x"]), "-y", str(station["y"]), "-z", "0.001",
                   "-Y", str(math.radians(station["yaw"]))],
    )
    broadcaster = Node(
        package="controller_manager", executable="spawner", output="screen",
        arguments=["joint_state_broadcaster", "--controller-manager-timeout", "60"],
    )
    arms = Node(
        package="controller_manager", executable="spawner", output="screen",
        arguments=["arm1_controller", "arm2_controller", "--controller-manager-timeout", "60"],
    )
    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
            "/sim/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image",
            "/sim/roller/cmd_vel@std_msgs/msg/Float64]ignition.msgs.Double",
        ],
        remappings=[("/sim/camera/image", "/sim/camera/image_raw")],
        parameters=[{"use_sim_time": True}],
    )
    rviz = Node(
        package="rviz2", executable="rviz2", output="screen",
        arguments=["-d", str(SIM / "config" / "giro_sim.rviz")],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(arg("rviz")),
    )
    # 모델이 들어가야 컨트롤러 관리자가 생기고, 상태 방송이 먼저 떠야 팔 컨트롤러가 관절 상태를 받는다.
    after_create = RegisterEventHandler(OnProcessExit(target_action=create, on_exit=[broadcaster]))
    after_broadcaster = RegisterEventHandler(OnProcessExit(target_action=broadcaster, on_exit=[arms]))
    return [gazebo, state_publisher, create, roller_station, bridge, rviz, after_create, after_broadcaster]


def generate_launch_description():
    return LaunchDescription([
        # model://roller_station 메시를 찾게 한다. Fortress는 IGN_, 새 판은 GZ_SIM_ 이름을 읽는다.
        AppendEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", str(SIM / "models")),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(SIM / "models")),
        DeclareLaunchArgument("gui", default_value="true", description="Gazebo 화면을 띄울지"),
        DeclareLaunchArgument("rviz", default_value="false", description="RViz를 같이 띄울지"),
        DeclareLaunchArgument("cell", default_value=str(SIM / "config" / "cell.yaml"),
                              description="셀 치수 파일. 실측값을 다른 파일로 둘 때 바꾼다"),
        OpaqueFunction(function=setup),
    ])
