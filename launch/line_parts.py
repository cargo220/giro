# 라인 한 줄이 띄우는 노드 목록. giro_line.launch.py와 giro_cell.launch.py가 같이 쓴다.
# describe()는 ROS 없이 시험할 수 있는 순수 함수이고, actions()가 그것을 ExecuteProcess로 바꾼다.
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
import devices  # noqa: E402  저장소 폴더를 경로에 넣은 뒤에 불러온다
import mirobot  # noqa: E402

# block 다섯 색 블럭, obj 벨트보다 밝은 물건, color 벨트 색에서 벗어난 빨강·파랑·초록·노랑 부품(보라 없음)
CAMERA_SCRIPTS = {"block": "camera-ros.py", "obj": "camera-obj.py", "color": "camera-color.py"}
LIVE_KEEP = 5            # line2 판정용 앞뒤 촬영 폴더(state/panel_live)를 이만큼만 남긴다
# describe()가 받는 opts 키. 런치 인자 이름과 같다.
OPT_KEYS = ("belt_mode", "belt_port", "address", "pause_sec", "auto", "camera", "cam_port",
            "image_view", "arms", "detect", "inspect")
# 런치 파일이 선언하지 않은 인자의 처음 값.
DEFAULTS = {"belt_port": "", "address": "10", "pause_sec": "0.0", "cam_port": "", "arms": "true",
            "detect": "block", "inspect": "false"}


def line_params(path):
    """라인 설정 파일(config/line*.yaml)의 line_controller 파라미터를 -p로 넘길 (이름, 값 글) 목록으로 바꾼다.
    --params-file로 넘기면 파일의 `line_controller:` 키가 이름공간 없는 노드에만 맞아, /line2/line_controller는
    파일 값을 못 받고 노드 기본값(축 x, 1.0 px/mm, 카메라 쪽 D-)으로 돌았다(2026-12-10 발견). 글은 YAML로 읽히니
    문자열은 따옴표를 붙인다(따옴표 없는 y는 참이 된다)."""
    import yaml
    with open(path, encoding="utf-8") as f:
        params = yaml.safe_load(f)["line_controller"]["ros__parameters"]
    out = []
    for key, value in params.items():
        if isinstance(value, bool):
            text = "true" if value else "false"
        elif isinstance(value, str):
            text = json.dumps(value)
        else:
            text = repr(value)
        out.append((key, text))
    return out


def describe(line_name, opts, devices_cfg=None, arms_cfg=None):
    """라인의 노드 목록. 항목은 {name, script, namespace, params, extra}다."""
    line = devices.line(line_name, devices_cfg)
    ns = line.get("namespace", "")
    controller = opts.get("belt_port") or line["controller"]
    nodes = []
    if opts["belt_mode"] == "exbox":
        arm = "none"
        if opts.get("arms", "true") != "false":
            cfg = arms_cfg if arms_cfg is not None else mirobot.load_config()
            arm = mirobot.arm_for_controller(cfg, controller) or "none"
        nodes.append({"name": "cell_" + line_name, "script": "cell_node.py", "namespace": ns,
                      "params": [("controller", controller), ("line", line_name), ("arm", arm),
                                 ("pause_sec", opts["pause_sec"])],
                      "extra": []})
    else:
        nodes.append({"name": "conveyor_" + line_name, "script": "conveyor_node.py", "namespace": ns,
                      "params": [("mode", opts["belt_mode"]), ("port", controller),
                                 ("address", opts["address"]), ("pause_sec", opts["pause_sec"])],
                      "extra": []})
    if opts["camera"] == "true":
        detect = opts.get("detect", "block")
        if detect not in CAMERA_SCRIPTS:
            raise RuntimeError("detect는 %s 가운데 하나다: %s" % ("·".join(CAMERA_SCRIPTS), detect))
        nodes.append({"name": "block_bridge_" + line_name, "script": "block_bridge_node.py", "namespace": ns,
                      "params": [("port", opts.get("cam_port") or line["camera"]),
                                 ("script", str(ROOT / CAMERA_SCRIPTS[detect]))],
                      "extra": []})
    params = line_params(ROOT / line["params"])
    nodes.append({"name": "line_controller_" + line_name, "script": "line_controller_node.py", "namespace": ns,
                  "params": [("auto", opts["auto"])] + params,
                  "extra": []})
    if opts["image_view"] == "true":
        topic = "/%s/camera/image_raw" % ns if ns else "/camera/image_raw"
        nodes.append({"name": "image_view_" + line_name, "script": "rqt_image_view", "namespace": ns,
                      "params": [], "extra": [topic]})
    settings = dict(params)
    if opts.get("inspect", "false") == "true" and opts["camera"] == "true" and settings.get("roller_inspect") == "true":
        # 롤러 검사 사진(inspect_record.py). 자기 인자를 argparse로 읽고 토픽 이름공간도 --line으로 스스로 정해
        # --ros-args를 붙이지 않는다. 한 바퀴 거리는 라인 자동 정렬과 같은 rev_mm을 쓴다.
        extra = ["--line", line_name]
        if "rev_mm" in settings:
            extra += ["--rev-mm", settings["rev_mm"]]
        if "photo_max_gap_deg" in settings:
            extra += ["--max-gap-deg", settings["photo_max_gap_deg"]]
        nodes.append({"name": "inspect_record_" + line_name, "script": "inspect_record.py", "namespace": ns,
                      "params": [], "extra": extra, "ros": False})
    elif opts.get("inspect", "false") == "true" and opts["camera"] == "true" and settings.get("sweep_inspect") == "true":
        # 앞뒤 촬영(line2 패널). 같은 사진 도구를 띄운다. 벨트가 천천히 앞뒤로 가니 1 mm마다 한 장.
        # 평소(sweep_save 없음·false)는 판정용으로 state/panel_live에 찍고 가장 최근 LIVE_KEEP개만 남긴다(사진을 모으지 않음,
        # 2026-12-16 Lee). sweep_save: true면 예전처럼 dataset/sweep에 모은다(판정 자료 더 찍기).
        if settings.get("sweep_save") == "true":
            out = ["--out", str(ROOT / "dataset" / "sweep")]
        else:
            out = ["--out", str(ROOT / "state" / "panel_live"), "--keep", str(LIVE_KEEP)]
        nodes.append({"name": "inspect_record_" + line_name, "script": "inspect_record.py", "namespace": ns,
                      "params": [], "extra": ["--line", line_name] + out + ["--step-mm", "1.0"], "ros": False})
    return nodes


def inspect_lines(names, devices_cfg=None):
    """라인 이름들 가운데 검사 사진을 찍는 라인(롤러 검사 roller_inspect나 앞뒤 촬영 sweep_inspect가 켜짐)."""
    out = []
    for name in names:
        line = devices.line(name, devices_cfg)
        settings = dict(line_params(ROOT / line["params"]))
        if settings.get("roller_inspect") == "true" or settings.get("sweep_inspect") == "true":
            out.append(name)
    return out


def command(node):
    """describe()의 노드 하나를 실행 명령으로 바꾼다."""
    if not node["script"].endswith(".py"):
        return ["ros2", "run", "rqt_image_view", node["script"]] + node["extra"]
    if node.get("ros", True):
        return script(node["script"], node["namespace"], *node["params"]) + node["extra"]
    return ["python3", str(ROOT / node["script"])] + node["extra"]


def script(name, namespace, *params):
    # 노드 스크립트를 python3로 돌리고 namespace와 ROS 파라미터를 붙인다.
    cmd = ["python3", str(ROOT / name), "--ros-args"]
    if namespace:
        cmd += ["-r", "__ns:=/" + namespace]
    for key, value in params:
        cmd += ["-p", [key, ":=", value]]
    return cmd


def actions(context, line_name):
    """describe() 결과를 ExecuteProcess로 바꾼다. 런치 인자는 context에서 읽는다."""
    from launch.actions import ExecuteProcess
    from launch.substitutions import LaunchConfiguration

    opts = dict(DEFAULTS)
    for key in OPT_KEYS:
        try:
            opts[key] = LaunchConfiguration(key).perform(context)
        except Exception:
            pass  # 런치 파일이 선언하지 않은 인자는 DEFAULTS를 쓴다
    result = []
    for node in describe(line_name, opts):
        # Qt 창은 SIGINT에 잘 반응하지 않는다. 오래 기다리지 않고 1초 뒤 SIGTERM으로 닫는다.
        kwargs = {} if node["script"].endswith(".py") else {"sigterm_timeout": "1"}
        result.append(ExecuteProcess(name=node["name"], cmd=command(node), output="screen", **kwargs))
    return result
