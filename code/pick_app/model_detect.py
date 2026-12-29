"""AI 모델(model.pt)로 물체를 찾는다. 2_run_all.py의 FIND_BY_HEIGHT가 False일 때 쓴다.

  python model_detect.py capture [new]    장면을 찍는다. new는 빈 작업대부터 다시 찍는다
  python model_detect.py detect [sample]  물체를 찾아 target.json에 저장한다
"""

import csv
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import torch
from torchvision.models.detection import (
    MaskRCNN_ResNet50_FPN_Weights,
    maskrcnn_resnet50_fpn,
)
from torchvision.models.detection.faster_rcnn import FastRCNNPredictor
from torchvision.models.detection.mask_rcnn import MaskRCNNPredictor

MODEL_PATH = Path("model.pt")
SCORE_MIN = 0.5  # 이 점수보다 낮은 검출은 버린다 (0~1)
# 두 마스크가 작은 쪽 넓이의 이 비율 이상 겹치면 같은 물체로 보고 점수 낮은 쪽을 버린다 (0~1).
# 모델은 클래스마다 따로 겹침을 걸러서, 한 물체를 두 클래스로 찾으면 둘 다 남는다. 붙어 놓인 다른 물체끼리는
# 마스크가 거의 겹치지 않으므로 절반을 경계로 잡았다.
DUP_OVERLAP = 0.5


def device() -> torch.device:
    if torch.cuda.is_available():
        return torch.device("cuda")
    print("GPU를 쓸 수 없어 CPU로 돌립니다. 매우 느립니다. torch가 CPU판일 수 있습니다. "
          "python -m pip uninstall -y torch torchvision 후 D4 README 실습 1의 3번 설치 명령으로 다시 설치하세요.")
    return torch.device("cpu")


def build_model(num_classes: int, pretrained: bool) -> torch.nn.Module:
    """num_classes = 가장 큰 클래스 번호 + 1 (0번은 배경). pretrained=True면 COCO 가중치에서 시작한다."""
    weights = MaskRCNN_ResNet50_FPN_Weights.DEFAULT if pretrained else None
    model = maskrcnn_resnet50_fpn(weights=weights, weights_backbone=None)  # 저장한 모델을 읽을 때는 아무것도 받지 않는다
    box_in = model.roi_heads.box_predictor.cls_score.in_features
    model.roi_heads.box_predictor = FastRCNNPredictor(box_in, num_classes)
    mask_in = model.roi_heads.mask_predictor.conv5_mask.in_channels
    model.roi_heads.mask_predictor = MaskRCNNPredictor(mask_in, 256, num_classes)
    return model


def to_tensor(color: np.ndarray, dev: torch.device) -> torch.Tensor:
    """OpenCV 컬러(BGR, 세로×가로×3, 0~255) -> 모델 입력(RGB, 3×세로×가로, 0~1)."""
    rgb = np.ascontiguousarray(color[:, :, ::-1].transpose(2, 0, 1))
    return torch.from_numpy(rgb).to(dev).float() / 255


def save_model(model: torch.nn.Module, classes: dict[int, str]) -> None:
    torch.save({"state_dict": model.state_dict(), "classes": classes}, MODEL_PATH)


def load_model(dev: torch.device) -> tuple[torch.nn.Module, dict[int, str]]:
    """D4에서 학습한 model.pt를 읽는다. (모델, 클래스 번호 → 이름)."""
    if not MODEL_PATH.exists():
        raise SystemExit("model.pt가 없습니다. D4의 model.pt나 강사의 예비 model.pt를 code/pick_app에 복사하세요.")
    saved = torch.load(MODEL_PATH, map_location=dev)
    classes = {int(k): name for k, name in saved["classes"].items()}
    model = build_model(max(classes) + 1, pretrained=False)
    model.load_state_dict(saved["state_dict"])
    return model.to(dev).eval(), classes


def same_object(a: np.ndarray, b: np.ndarray) -> bool:
    """두 bool 마스크가 작은 쪽 넓이의 DUP_OVERLAP 이상 겹치면 True."""
    smaller = min(a.sum(), b.sum())
    return bool(smaller > 0 and (a & b).sum() >= DUP_OVERLAP * smaller)


@torch.no_grad()
def detect(model: torch.nn.Module, color: np.ndarray, dev: torch.device):
    """사진 한 장에서 물체를 찾는다. (마스크들 bool 물체 수×세로×가로, 클래스 번호들, 점수들), 점수 높은 순.

    같은 물체를 두 번 찾은 검출은 점수 높은 것 하나만 남긴다(DUP_OVERLAP).
    """
    out = model([to_tensor(color, dev)])[0]
    keep = out["scores"] >= SCORE_MIN
    masks = (out["masks"][keep, 0] > 0.5).cpu().numpy()  # 모델 마스크는 0~1 값이라 0.5에서 자른다
    labels, scores = out["labels"][keep].cpu().numpy(), out["scores"][keep].cpu().numpy()
    kept: list[int] = []  # 점수 높은 순으로 보므로 먼저 남긴 검출이 점수가 더 높다
    for i in range(len(masks)):
        if not any(same_object(masks[i], masks[j]) for j in kept):
            kept.append(i)
    return masks[kept], labels[kept], scores[kept]


def long_side_angle(w: float, h: float, angle: float) -> float:
    """minAreaRect의 각도를 '긴 변 방향, −90°~90°'로 바꾼다. 화면에서 +는 시계 방향.

    OpenCV 버전마다 minAreaRect의 각도 범위와 w·h 기준이 달라서 하나로 맞춘다.
    """
    if w < h:
        angle += 90
    return (angle + 90) % 180 - 90


TARGET = 1  # 목표 물체의 클래스 번호. 실행하면 model.pt의 클래스 번호와 이름이 화면에 나온다
ROI_PX: tuple[int, int, int, int] | None = None  # 작업대 사각형 (u0, v0, u1, v1) px. None이면 사진 전체에서 고른다. 1d_roi.py도 이 값을 쓴다
PRACTICE = sys.argv[1:3] == ["detect", "sample"]  # 카메라 없이 연습: 실제 captures 파일과 target.json, objects.csv, runs.csv는 건드리지 않는다
CAP = Path("captures/sample") if PRACTICE else Path("captures")
OUT_DIR = CAP if PRACTICE else Path(".")  # target.json, objects.csv, runs.csv를 쓰는 폴더
COLOR_PATH = CAP / "scene_color.png"
DEPTH_PATH = CAP / "scene_depth.tiff"
RESULT_PATH = CAP / "target.png"
MASK_PATH = CAP / "target_mask.png"  # 목표 물체 마스크(가장 큰 조각을 채운 것). D6가 마스크 안 점 전체를 베이스 좌표로 바꾼다
TARGET_PATH = OUT_DIR / "target.json"
OBJECTS_PATH = OUT_DIR / "objects.csv"
RUNS_PATH = OUT_DIR / "runs.csv"
GRAY, ORANGE = (90, 90, 90), (0, 120, 255)  # BGR
TOP_NEAR_PCT = 5  # 위Z: 마스크 안 depth의 이 백분위. 최솟값 대신 5%를 써서 튀는 픽셀 하나에 끌려가지 않는다


def measure(mask: np.ndarray, depth: np.ndarray) -> dict | None:
    """모델 마스크 하나에서 (u, v, Z, 각도, 면적)을 구한다. 마스크 안에 depth 값이 하나도 없으면 None."""
    contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)  # 마스크가 여러 조각이면 가장 큰 조각만 쓴다
    rect = cv2.minAreaRect(contour)
    (u, v), (w, h), angle = rect
    region = np.zeros(mask.shape, np.uint8)
    cv2.drawContours(region, [contour], -1, 1, cv2.FILLED)
    valid = np.isfinite(depth) & (depth > 0)  # 빈 픽셀(NaN, 0)은 False
    # TODO(빈칸 1): 조각 안이면서 depth 값이 있는 픽셀만 True인 식을 쓴다. region과 valid를 둘 다 쓴다.
    # 사용법: `&`는 bool 배열 두 개를 칸마다 AND 한다. 예: (a > 3) & (b < 5). region은 0/1 숫자 배열이므로 먼저 `region > 0`처럼 bool로 바꾼다.
    inside = (region > 0) & valid
    if not inside.any():
        return None
    return {
        "u": u,
        "v": v,
        "z": float(np.median(depth[inside])),  # 중심 한 점 대신 마스크 안 중앙값
        "z_top": float(np.percentile(depth[inside], TOP_NEAR_PCT)),  # 카메라에서 가장 가까운 쪽 = 가장 높은 곳 근처
        "angle": long_side_angle(w, h, angle),
        "area": cv2.contourArea(contour),
        "nan_pct": 100 * (1 - float(inside.sum()) / float(region.sum())),  # 조각 안에서 depth가 빈 픽셀 비율(%). 옆면·번들거리는 면이 크면 커진다
        "contour": contour,
        "rect": rect,
        "region": region,
    }


def choose(objects: list[dict]) -> dict | None:
    """클래스가 TARGET인 물체 중 점수가 가장 높은 것. 없으면 None."""
    # TODO(빈칸 2): 클래스 번호 o["label"]가 TARGET과 같은 물체만 남기는 조건을 쓴다.
    candidates = [o for o in objects if o["label"] == TARGET]
    kept = [o for o in candidates if in_roi(o["contour"])]
    if len(kept) < len(candidates):
        print(f"ROI 밖이라 목표 후보에서 뺀 물체: {len(candidates) - len(kept)}개 (ROI_PX {ROI_PX})")
    if not kept:
        return None
    return max(kept, key=lambda o: o["score"])


def in_roi(contour: np.ndarray) -> bool:
    """외곽선 점이 모두 ROI_PX 안인가(왼쪽·위 경계는 안, 오른쪽·아래 경계는 밖). ROI_PX가 None이면 늘 True."""
    if ROI_PX is None:
        return True
    u0, v0, u1, v1 = ROI_PX
    pts = contour.reshape(-1, 2)
    return bool(((pts[:, 0] >= u0) & (pts[:, 0] < u1) & (pts[:, 1] >= v0) & (pts[:, 1] < v1)).all())


def label_y(x: int, y0: int, w: int, h: int, used: list[tuple[int, int, int]]) -> int:
    """앞서 쓴 글자와 겹치지 않는 글자 높이. 겹치면 한 줄씩 아래·위로 옮겨 본다."""
    for k in (0, 1, -1, 2, -2, 3, -3):
        y = y0 + k * (h + 12)
        if all(abs(x - ux) >= max(w, uw) or abs(y - uy) >= h + 10 for ux, uy, uw in used):
            return y
    return y0


def draw(color: np.ndarray, objects: list[dict], target: dict | None) -> np.ndarray:
    out = color.copy()
    if ROI_PX is not None:
        cv2.rectangle(out, ROI_PX[:2], ROI_PX[2:], (255, 255, 255), 4)
    used = []  # 이미 쓴 글자 자리. 같은 물체를 두 번 찾으면 글자가 겹치므로 한 줄씩 아래·위로 옮긴다
    for i, o in enumerate(objects):
        line, width = (ORANGE, 5) if o is target else (GRAY, 3)
        cv2.drawContours(out, [o["contour"]], -1, (0, 0, 0), 2)
        cv2.polylines(out, [cv2.boxPoints(o["rect"]).astype(np.int32)], True, line, width)
        center = (round(o["u"]), round(o["v"]))
        cv2.circle(out, center, 8, line, -1)
        label = f"#{i} {o['label']} {o['angle']:.0f}deg"
        (w, h), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.9, 5)
        x, y0 = min(center[0] + 12, out.shape[1] - w - 4), center[1] - 12  # 오른쪽 끝에서 잘리지 않게
        y = label_y(x, y0, w, h, used)
        used.append((x, y, w))
        cv2.putText(out, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 5)  # 흰 바탕 글자: 물체 색과 겹쳐도 보이게
        cv2.putText(out, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.9, line, 2)
    return out


def save_objects(objects: list[dict]) -> None:
    """물체 표를 objects.csv로 저장한다 (제출 파일)."""
    with open(OBJECTS_PATH, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["no", "class", "score", "u", "v", "z_mm", "z_top_mm", "angle_deg", "area_px", "nan_pct"])
        for i, o in enumerate(objects):
            w.writerow([i, o["label"], round(o["score"], 2), round(o["u"], 1), round(o["v"], 1), round(o["z"], 1), round(o["z_top"], 1), round(o["angle"], 1), int(o["area"]), round(o["nan_pct"], 1)])


def log_run(objects: list[dict], target: dict | None) -> None:
    """실행 한 번의 결과를 runs.csv 끝에 한 줄 덧붙인다 (제출 파일). 목표 물체가 없으면 뒤 칸을 비운다."""
    new = not RUNS_PATH.exists()
    with open(RUNS_PATH, "a", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["score_min", "found", "target_found", "class", "score", "u", "v", "z_mm", "angle_deg"])
        row = [SCORE_MIN, len(objects), int(target is not None)]
        if target is not None:
            row += [target["label"], round(target["score"], 2), round(target["u"], 1), round(target["v"], 1), round(target["z"], 1), round(target["angle"], 1)]
        w.writerow(row)


def main_detect() -> None:
    """D5 실습 — 섞어 놓은 장면에서 모델로 물체를 찾고, 목표 물체 하나의 (u, v, Z, 각도)를 target.json에 저장한다.

픽앤플레이스 1단계(vision 검출). D6 좌표변환이 target.json을 읽는다.
실행: python model_detect.py detect   (model_detect.py capture를 먼저 실행한다)
연습: python model_detect.py detect sample   (카메라 없이. python 0_make_sample.py 번호로 만든 captures/sample의 연습 장면을 쓰고, 결과 파일도 모두 captures/sample 폴더에 쓴다. D6는 python 2_to_base.py sample로 그 target.json을 읽는다)
준비: 조에서 고른 model.pt를 code/pick_app 폴더에 복사한다. TARGET을 목표 물체의 클래스 번호로 고친다.
결과: 화면에 물체 표(점수 높은 순), captures/target.png, captures/target_mask.png(목표 물체 마스크, D6가 읽는다), target.json
      objects.csv(물체 표, 실행할 때마다 덮어쓴다), runs.csv(실행마다 한 줄씩 덧붙인다. 제출 파일)
- u, v: 마스크를 감싼 가장 작은 회전 사각형(minAreaRect)의 중심 (px)
- Z: 마스크 안에서 depth 값이 있는 픽셀의 depth 중앙값 (mm, 카메라에서 물체 표면까지 거리). 빈칸(%)은 마스크 안에서 depth가 빈 픽셀의 비율이다
- 위Z: 같은 픽셀 depth의 TOP_NEAR_PCT 백분위 (mm). 카메라에서 가장 가까운 쪽, 곧 물체의 가장 높은 곳 근처다. 윗면이 평평하지 않은 물체는 Z와 위Z가 크게 다르다
  카메라가 비스듬하면 가까운 쪽 가장자리로 치우치므로, 로봇이 쓸 가장 높은 곳은 D6가 이 마스크의 점 전체를 베이스 좌표로 바꿔 다시 구한다(captures/target_mask.png)
- 각도: 사각형 긴 변 방향, −90°~90° (화면에서 +는 시계 방향). D2와 같은 기준이다
target.png: 물체마다 마스크 외곽선(검정)과 사각형·중심(회색), 목표 물체는 주황. 글자는 '#번호 클래스 각도'
목표 물체를 못 찾으면 target.json을 만들지 않는다. 지난번 target.json도 지운다(옛 결과로 로봇이 움직이지 않게).
ROI_PX를 정하면 외곽선이 ROI 사각형 안에 다 들어온 물체(1d_roi.py의 「안」)만 목표 후보로 남긴다. target.png에 흰 사각형으로 그린다.
    """
    TARGET_PATH.unlink(missing_ok=True)  # 이번에 못 찾거나 장면이 없으면 지난 결과가 남지 않게 먼저 지운다
    MASK_PATH.unlink(missing_ok=True)
    color = cv2.imread(str(COLOR_PATH))
    depth = cv2.imread(str(DEPTH_PATH), cv2.IMREAD_UNCHANGED)
    if color is None or depth is None:
        how = "python 0_make_sample.py 번호를 먼저 실행하세요" if PRACTICE else "model_detect.py capture를 먼저 실행하세요. 카메라가 없으면 python 0_make_sample.py 다음 python model_detect.py detect sample로 연습합니다"
        raise SystemExit(f"{CAP.as_posix()} 폴더에 장면이 없습니다. {how}. 터미널이 code/pick_app 폴더인지도 확인하세요.")
    if color.shape[:2] != depth.shape:
        raise SystemExit("컬러와 depth map 크기가 다릅니다. 강사에게 알려 주세요.")

    dev = device()
    model, classes = load_model(dev)
    if TARGET not in classes:
        raise SystemExit(f"TARGET = {TARGET}이 model.pt의 클래스에 없습니다. 클래스: {classes}")
    masks, labels, scores = detect(model, color, dev)

    objects = []
    for mask, label, score in zip(masks, labels, scores):
        o = measure(mask, depth)
        if o is None:
            print(f"제외: 클래스 {label} 점수 {score:.2f} (마스크 안이 모두 빈 픽셀)")
            continue
        o["label"], o["score"] = int(label), float(score)
        objects.append(o)

    print(f"찾은 물체: {len(objects)}개  (SCORE_MIN={SCORE_MIN}, 클래스 {classes})")
    print(" #  클래스  점수       u       v   Z(mm)  위Z(mm)  각도(°)  면적(px)  빈칸(%)")
    for i, o in enumerate(objects):
        print(f"{i:2d} {o['label']:6d} {o['score']:5.2f} {o['u']:7.1f} {o['v']:7.1f} {o['z']:7.1f} {o['z_top']:8.1f} {o['angle']:8.1f} {o['area']:9.0f} {o['nan_pct']:8.1f}")

    save_objects(objects)
    target = choose(objects)
    log_run(objects, target)
    cv2.imwrite(str(RESULT_PATH), draw(color, objects, target))
    print("저장:", RESULT_PATH.as_posix())
    if target is None:
        raise SystemExit(f"목표 물체(클래스 {TARGET} {classes[TARGET]})가 없습니다. target.json을 만들지 않았습니다.")

    k = next(i for i, o in enumerate(objects) if o is target)
    result = {
        "class": target["label"],
        "name": classes[target["label"]],
        "score": round(target["score"], 2),
        "u": round(target["u"], 1),
        "v": round(target["v"], 1),
        "z_mm": round(target["z"], 1),
        "z_top_mm": round(target["z_top"], 1),
        "angle_deg": round(target["angle"], 1),
        "color": COLOR_PATH.as_posix(),
        "depth": DEPTH_PATH.as_posix(),
        "mask": MASK_PATH.as_posix(),
    }
    cv2.imwrite(str(MASK_PATH), target["region"] * 255)
    TARGET_PATH.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"목표 물체: #{k} {result['name']}  u {result['u']}  v {result['v']}  Z {result['z_mm']} mm  각도 {result['angle_deg']}°  위Z {result['z_top_mm']} mm")
    print("저장:", MASK_PATH.as_posix())
    print("저장:", TARGET_PATH.as_posix())


SAVE_DIR = Path("captures")
FLOOR = SAVE_DIR / "floor_depth.tiff"


def capture(camera):
    """컬러와 depth를 한 번 찍는다. 실패하면 None."""
    from mecheye.area_scan_3d_camera import Frame2DAnd3D
    from mecheye.shared import show_error

    frame = Frame2DAnd3D()
    status = camera.capture_2d_and_3d(frame)
    if not status.is_ok():
        show_error(status)
        return None
    color = frame.frame_2d().get_color_image().data()  # H x W x 3, uint8 (BGR)
    depth = frame.frame_3d().get_depth_map().data()  # H x W, float32, 단위 mm
    return color, depth


def main_capture() -> None:
    """D5 실습 — 물체를 섞어 놓은 장면을 찍어 저장한다. D2 1_capture_pair.py와 같은 방식이다.

실행: python model_detect.py capture
      python model_detect.py capture new   빈 작업대부터 다시 찍어 floor_depth.tiff를 덮어쓴다(카메라나 작업대가 움직였을 때)
- captures/floor_depth.tiff가 없으면 빈 작업대를 먼저 찍는다. 3_check_with_depth.py가 이 바닥을 쓴다
- 실행할 때마다 지난 scene_color.png, scene_depth.tiff를 먼저 지우고 장면을 새로 찍는다. 카메라 연결이나 촬영에 실패하면 장면 파일이 없어 model_detect.py가 멈춘다
촬영은 조에서 노트북 한 대로 하고, captures 폴더를 조원에게 나눈다.
결과: captures/floor_depth.tiff, captures/scene_color.png, captures/scene_depth.tiff
    """
    from mecheye.area_scan_3d_camera import Camera
    from mecheye.area_scan_3d_camera_utils import find_and_connect

    if sys.argv[1:] not in ([], ["new"]):
        raise SystemExit(f"'{' '.join(sys.argv[1:])}'는 쓸 수 없다. 장면만 찍기는 python model_detect.py capture, 빈 작업대부터 다시 찍기는 python model_detect.py capture new")
    for name in ("scene_color.png", "scene_depth.tiff"):  # 촬영에 실패했을 때 지난 장면으로 다음 단계가 돌지 않게 먼저 지운다
        (SAVE_DIR / name).unlink(missing_ok=True)
    camera = Camera()
    if not find_and_connect(camera):
        return
    SAVE_DIR.mkdir(exist_ok=True)
    try:
        if sys.argv[1:] == ["new"] or not FLOOR.exists():
            input("작업대 위를 모두 치우고 Enter > ")
            shot = capture(camera)
            if shot is None:
                return
            cv2.imwrite(str(FLOOR), shot[1])  # float32 그대로 저장 (mm 값 보존)
            print("저장:", FLOOR)
        input("물체를 섞어 놓되 서로 떨어뜨리고 Enter > ")
        shot = capture(camera)
        if shot is None:
            return
        cv2.imwrite(str(SAVE_DIR / "scene_color.png"), shot[0])
        cv2.imwrite(str(SAVE_DIR / "scene_depth.tiff"), shot[1])
        print("저장:", SAVE_DIR / "scene_color.png", SAVE_DIR / "scene_depth.tiff")
    finally:
        camera.disconnect()


def main() -> None:
    steps = {"capture": main_capture, "detect": main_detect}
    args = sys.argv[1:]
    if not args or args[0] not in steps:
        raise SystemExit(__doc__)
    sys.argv = [sys.argv[0], *args[1:]]
    steps[args[0]]()


if __name__ == "__main__":
    main()
