from __future__ import annotations

import hashlib
import json
import re
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

STEP_MAX_BYTES = 30 * 1024 * 1024
TRIANGLES_MAX = 200_000
TIMEOUT_S = 90.0
HEIGHT_MAX_MM = 350.0
MIN_WIDTH_MM = 5.0
MIN_HEIGHT_MM = 10.0
MODEL_ID = re.compile(r"[0-9a-f]{16}")
TOLERANCES = ((0.2, 0.5), (1.0, 0.8), (3.0, 1.2))
CONVERT = "import sys, cascadio; sys.exit(cascadio.step_to_glb(sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])))"
DTYPES = {5121: "<u1", 5123: "<u2", 5125: "<u4", 5126: "<f4"}


def valid_model_id(value) -> bool:
    return isinstance(value, str) and MODEL_ID.fullmatch(value) is not None


def _node_matrix(node: dict) -> np.ndarray:
    if "matrix" in node:
        return np.array(node["matrix"], dtype=float).reshape(4, 4).T
    out = np.eye(4)
    x, y, z, w = node.get("rotation", (0.0, 0.0, 0.0, 1.0))
    out[:3, :3] = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]) @ np.diag(node.get("scale", (1.0, 1.0, 1.0)))
    out[:3, 3] = node.get("translation", (0.0, 0.0, 0.0))
    return out


def read_glb(data: bytes) -> tuple[np.ndarray, np.ndarray]:
    json_len = struct.unpack_from("<I", data, 12)[0]
    doc = json.loads(data[20:20 + json_len])
    blob = data[28 + json_len:]

    def accessor(index: int) -> np.ndarray:
        acc = doc["accessors"][index]
        view = doc["bufferViews"][acc["bufferView"]]
        width = {"SCALAR": 1, "VEC3": 3}[acc["type"]]
        dtype = np.dtype(DTYPES[acc["componentType"]])
        stride = view.get("byteStride") or dtype.itemsize * width
        start = view.get("byteOffset", 0) + acc.get("byteOffset", 0)
        return np.ndarray((acc["count"], width), dtype, blob, start, (stride, dtype.itemsize)).copy()

    vertices, faces, offset = [], [], 0
    scene = doc["scenes"][doc.get("scene", 0)]
    stack = [(index, np.eye(4)) for index in scene.get("nodes", [])]
    while stack:
        index, parent = stack.pop()
        node = doc["nodes"][index]
        matrix = parent @ _node_matrix(node)
        stack.extend((child, matrix) for child in node.get("children", []))
        if "mesh" not in node:
            continue
        for part in doc["meshes"][node["mesh"]]["primitives"]:
            if part.get("mode", 4) != 4:
                continue
            points = accessor(part["attributes"]["POSITION"]).astype(float)
            index_list = accessor(part["indices"]).reshape(-1, 3).astype(np.int64) if "indices" in part else np.arange(len(points)).reshape(-1, 3)
            vertices.append(points @ matrix[:3, :3].T + matrix[:3, 3])
            faces.append(index_list + offset)
            offset += len(points)
    if not vertices:
        raise ValueError("STEP 파일에서 입체 모양을 찾지 못했습니다.")
    return np.vstack(vertices) * 1000.0, np.vstack(faces)


def convert_step(data: bytes) -> tuple[np.ndarray, np.ndarray]:
    if not data.lstrip()[:12].upper().startswith(b"ISO-10303-21"):
        raise ValueError("STEP 파일(.step, .stp)이 아닙니다.")
    with tempfile.TemporaryDirectory() as folder:
        source, target = Path(folder) / "in.step", Path(folder) / "out.glb"
        source.write_bytes(data)
        for linear, angular in TOLERANCES:
            target.unlink(missing_ok=True)
            try:
                done = subprocess.run(
                    [sys.executable, "-c", CONVERT, str(source), str(target), str(linear), str(angular)],
                    stdin=subprocess.DEVNULL, capture_output=True, timeout=TIMEOUT_S,
                )
            except subprocess.TimeoutExpired as error:
                raise ValueError("STEP 파일이 너무 복잡해서 읽지 못했습니다. 모양을 단순하게 줄여 주세요.") from error
            if b"No module named 'cascadio'" in done.stderr:
                raise ValueError("STEP을 읽는 프로그램이 없습니다. uv sync를 실행한 뒤 앱을 다시 켜세요.")
            if done.returncode != 0 or not target.is_file():
                raise ValueError("STEP 파일을 읽지 못했습니다. 파일이 손상되지 않았는지 확인하세요.")
            vertices, faces = read_glb(target.read_bytes())
            if len(faces) <= TRIANGLES_MAX:
                return vertices, faces
    raise ValueError("STEP 파일의 모양이 너무 복잡합니다. 부품 수를 줄여 다시 저장해 주세요.")


class StepModelStore:
    def __init__(self, folder: Path) -> None:
        self.folder = folder

    def add(self, data: bytes, span_mm: tuple[float, float]) -> dict:
        if len(data) > STEP_MAX_BYTES:
            raise ValueError(f"STEP 파일은 {STEP_MAX_BYTES // 1024 // 1024} MB까지 넣을 수 있습니다.")
        model_id = hashlib.sha256(data).hexdigest()[:16]
        if self.size(model_id) is None:
            vertices, faces = convert_step(data)
            low, high = vertices.min(axis=0), vertices.max(axis=0)
            vertices = vertices - np.array([(low[0] + high[0]) / 2, (low[1] + high[1]) / 2, low[2]])
            x, y, z = high - low
            if x > span_mm[0] or y > span_mm[1] or z > HEIGHT_MAX_MM:
                raise ValueError(
                    f"물체가 너무 큽니다: {x:.0f} × {y:.0f} × {z:.0f} mm. "
                    f"{span_mm[0]:.0f} × {span_mm[1]:.0f} × {HEIGHT_MAX_MM:.0f} mm 안에 들어와야 합니다."
                )
            self.folder.mkdir(parents=True, exist_ok=True)
            temp = self.folder / f"{model_id}.tmp.npz"
            np.savez_compressed(temp, v=vertices.astype(np.float32), f=faces.astype(np.uint32), size=np.array([x, y, z]))
            temp.replace(self.folder / f"{model_id}.npz")
        return {"model": model_id, **self.size(model_id)}

    def _load(self, model_id: str):
        path = self.folder / f"{model_id}.npz"
        return np.load(path) if valid_model_id(model_id) and path.is_file() else None

    def size(self, model_id: str) -> dict | None:
        data = self._load(model_id)
        if data is None:
            return None
        with data:
            x, y, z = (float(value) for value in data["size"])
        return {
            "width_x_mm": round(max(MIN_WIDTH_MM, x), 2),
            "width_y_mm": round(max(MIN_WIDTH_MM, y), 2),
            "height_mm": round(max(MIN_HEIGHT_MM, z), 2),
        }

    def mesh(self, model_id: str) -> dict | None:
        data = self._load(model_id)
        if data is None:
            return None
        with data:
            return {"v": data["v"].astype(float).round(2).ravel().tolist(), "f": data["f"].ravel().tolist()}
