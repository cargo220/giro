# 여러 라인(벨트 + 팔 + 카메라)을 한 번에 띄운다. colcon 빌드 없이 파일 경로로 실행한다.
#
#   ros2 launch launch/giro_cell.launch.py                         # line1 하나
#   ros2 launch launch/giro_cell.launch.py lines:=line1,line2      # 두 라인
#   ros2 launch launch/giro_cell.launch.py lines:=line1,line2 arms:=false camera:=false
#   ros2 launch launch/giro_cell.launch.py lines:=line1,line2 inspect:=true   # 롤러 검사 사진도 같이 모은다
# lines는 config/devices.json의 lines 이름을 쉼표로 이은 것이다. 라인마다 namespace, 컨트롤러, 카메라를 쓴다.
# 같은 컨트롤러를 두 라인이 쓰거나 없는 라인 이름이면 이유를 알리고 아무것도 띄우지 않는다.
# 키보드 창은 띄우지 않는다. 조작은 conveyor_teleop.py·arm_teleop.py를 따로 연다.
# 시작 전: OpenMV IDE 연결을 끊고, Mirobot이 Alarm이면 팔 주변을 비운 뒤 원점 복귀를 해 둔다.
#
# 띄우는 것(라인마다, 이름 뒤에 라인 이름이 붙는다)
#   cell_node.py          belt_mode:=exbox(기본)일 때. 컨트롤러 하나의 벨트(D축)와 그 컨트롤러의 팔.
#                         arms:=false거나 그 컨트롤러에 팔이 없으면 벨트만 둔다
#   conveyor_node.py      belt_mode:=ms4220일 때. RS485 직결 벨트
#   block_bridge_node.py  USB로 OpenMV에 camera-ros.py(detect:=obj면 camera-obj.py)를 올려 /blocks·이미지 발행
#                         camera:=false면 띄우지 않는다
#   line_controller_node.py  블럭을 카메라 쪽으로 보내 측정 범위 중앙에 세운다. auto:=true면 켜진 채로 시작한다
#   rqt_image_view        카메라 화면. image_view:=false면 띄우지 않는다
#   inspect_record.py     inspect:=true일 때 롤러 검사(라인 설정 roller_inspect)가 켜진 라인(지금 line1)에 띄운다.
#                         롤러 위 원기둥을 돌리는 동안 카메라 화면을 벨트 위치·각도와 함께 dataset/inspect/에 저장한다.
#                         camera:=false면 찍을 화면이 없어 띄우지 않는다

import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "launch"))
import devices  # noqa: E402  저장소·launch 폴더를 경로에 넣은 뒤에 불러온다
import line_parts  # noqa: E402


def generate_launch_description():
    args = [
        DeclareLaunchArgument("lines", default_value="line1",
                              description="띄울 라인 이름들(쉼표). config/devices.json의 lines"),
        DeclareLaunchArgument("arms", default_value="true",
                              description="컨트롤러의 팔을 같이 다룰지(exbox일 때)"),
        DeclareLaunchArgument("camera", default_value="true",
                              description="카메라 중계 노드를 띄울지"),
        DeclareLaunchArgument("image_view", default_value="true",
                              description="rqt_image_view로 카메라 화면을 띄울지"),
        DeclareLaunchArgument("auto", default_value="false",
                              description="자동 라인을 켠 채로 시작할지"),
        DeclareLaunchArgument("belt_mode", default_value="exbox",
                              description="exbox(다기능 컨트롤러 D축) 또는 ms4220(RS485 직결)"),
        DeclareLaunchArgument("detect", default_value="block",
                              description="block: 다섯 색 블럭(camera-ros.py), obj: 벨트보다 밝은 물건(camera-obj.py), "
                                          "color: 색으로 찾는 부품(camera-color.py)"),
        DeclareLaunchArgument("inspect", default_value="false",
                              description="롤러 검사 사진(inspect_record.py)을 롤러 라인에 같이 띄울지"),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=cell_actions)])


def check_lines(names, cfg):
    """라인 이름들의 문제를 글로 돌려준다. 문제가 없으면 None이다."""
    if not names:
        return "lines가 비었다"
    known = cfg.get("lines", {})
    for name in names:
        if name not in known:
            return "모르는 라인: %s (config/devices.json의 lines: %s)" % (name, ", ".join(known))
    seen = {}
    for name in names:
        ctrl = known[name]["controller"]
        if ctrl in seen:
            return "라인 %s와 %s가 같은 컨트롤러 %s를 쓴다" % (seen[ctrl], name, ctrl)
        seen[ctrl] = name
    return None


def cell_actions(context):
    names = [n.strip() for n in LaunchConfiguration("lines").perform(context).split(",") if n.strip()]
    problem = check_lines(names, devices.load())
    if problem:
        return [LogInfo(msg="giro_cell: %s. 아무것도 띄우지 않는다." % problem)]
    nodes = []
    for name in names:
        nodes += line_parts.actions(context, name)
    if LaunchConfiguration("inspect").perform(context) == "true":
        if LaunchConfiguration("camera").perform(context) != "true":
            nodes.append(LogInfo(msg="giro_cell: inspect:=true지만 camera:=false라 롤러 검사 사진을 찍지 않는다."))
        elif not line_parts.inspect_lines(names):
            nodes.append(LogInfo(msg="giro_cell: inspect:=true지만 띄운 라인(%s)에 롤러 검사(roller_inspect)나 "
                                     "앞뒤 촬영(sweep_inspect)이 켜진 라인이 없어 사진을 찍지 않는다." % ",".join(names)))
    return nodes
