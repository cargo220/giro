# 시험이 실제 셀 상태 파일(state/cell_state.json: 롤러 상태, 벨트 2 순서 기록)을 건드리지 않게 하는 도구.
# 셀 컨트롤러를 만드는 시험 모듈은 맨 위에 다음 두 줄을 둔다.
#   from tests import temp_cell_state
#   setUpModule, tearDownModule = temp_cell_state()
# 2026-12-11: 이것이 없을 때 시험을 돌릴 때마다 실제 파일의 line2 순서 기록에 가짜 줄이 쌓였다.
import tempfile
from pathlib import Path


def temp_cell_state():
    """모듈 동안 cell_state.STATE를 임시 파일로 바꾸는 (setUpModule, tearDownModule)."""
    import cell_state
    saved = {}

    def setup():
        saved["tmp"] = tempfile.TemporaryDirectory()
        saved["old"] = cell_state.STATE
        cell_state.STATE = Path(saved["tmp"].name) / "cell_state.json"

    def teardown():
        cell_state.STATE = saved["old"]
        saved["tmp"].cleanup()
    return setup, teardown
