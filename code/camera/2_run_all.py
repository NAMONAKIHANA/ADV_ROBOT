"""앱이 쓰는 촬영·검출·좌표변환 단계 목록과 단계 실행 함수. 단독 실행 없음.

FIND_BY_HEIGHT가 True면 앱이 find_cylinder.py를 앱 안에서 돌리고, False면 단계마다 따로 실행한다.
"""

import codecs
import os
import subprocess
import sys
from pathlib import Path

FIND_BY_HEIGHT = True
STAGES = ("촬영", "검출", "좌표변환", "모션+DO")


def stage_plan() -> list[tuple[str, Path, list[str], list[Path]]]:
    """(단계 이름, 실행 폴더, 스크립트와 인자, 출력 파일) 3개."""
    here = Path(".")
    captures = Path("captures")
    return [
        ("촬영", here, ["camera/find_cylinder.py", "capture"], [captures / "scene_color.png", captures / "scene_depth.tiff"]),
        ("검출", here, ["camera/find_cylinder.py", "detect"], [Path("captures/target.json")]),
        ("좌표변환", here, ["camera/find_cylinder.py", "base"], [Path("captures/base_target.json")]),
    ]


def run_stage(folder: Path, args: list[str], outputs: list[Path]) -> str:
    """한 단계를 실행한다. 통과하면 "", 멈추면 멈춘 이유 한 줄."""
    script = folder / args[0]
    if not script.exists():
        return f"{script.as_posix()}가 없습니다"
    if any("_" * 4 in line.split("#")[0] for line in script.read_text(encoding="utf-8").splitlines()):
        return f"{script.as_posix()}에 빈칸(밑줄 4개)이 남아 있습니다. 그 파일의 TODO 빈칸을 먼저 채우세요"
    for out in outputs:
        out.unlink(missing_ok=True)
    env = {**os.environ, "PYTHONIOENCODING": "utf-8"}  # 멈춘 이유(stderr, 오류 메시지를 내보내는 통로)를 한글 그대로 읽는다
    proc = subprocess.Popen([sys.executable, *args], cwd=folder, env=env, stderr=subprocess.PIPE)
    # input()의 안내 문구(「…Enter >」)는 stderr로 나온다. 모아 두기만 하면 화면에 안 보여 멈춘 것처럼 보이므로, 받는 대로 화면에도 낸다
    decoder = codecs.getincrementaldecoder("utf-8")(errors="replace")
    parts = []
    while chunk := proc.stderr.read1(4096):
        text = decoder.decode(chunk)
        sys.stderr.write(text)
        sys.stderr.flush()
        parts.append(text)
    proc.wait()
    lines = "".join(parts).splitlines()
    last = max((i for i, line in enumerate(lines) if line.strip()), default=None)
    if proc.returncode != 0 and last is not None:
        reason = lines[last]
        if "No module named 'mecheye'" in reason:
            reason += " (카메라 SDK가 없다. 연습 노트북에서 real을 돌렸다면 정상이다)"
        elif "No module named" in reason:
            reason += " (필요한 패키지가 없다. uv sync를 실행하세요)"
    elif proc.returncode != 0:
        reason = f"종료 코드 {proc.returncode}"
    else:
        reason = ""
    if reason:
        return reason
    missing = [out.as_posix() for out in outputs if not out.exists()]
    if missing:
        return f"출력 파일이 만들어지지 않았습니다: {', '.join(missing)}"
    return ""
