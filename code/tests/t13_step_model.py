import json
import struct
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

CODE_ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(CODE_ROOT / folder) for folder in ("", "camera", "robot", "twin", "tools")]

import step_model
import twin_obstacles
import twin_planner

HEADER = b"ISO-10303-21;\n"


def make_glb(points, faces, node):
    v, f = np.asarray(points, "<f4").tobytes(), np.asarray(faces, "<u2").tobytes()
    f += b"\0" * (-len(f) % 4)
    doc = json.dumps({
        "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [node, {"mesh": 0}],
        "meshes": [{"primitives": [{"attributes": {"POSITION": 0}, "indices": 1}]}],
        "accessors": [
            {"bufferView": 0, "componentType": 5126, "count": len(points), "type": "VEC3"},
            {"bufferView": 1, "componentType": 5123, "count": len(faces) * 3, "type": "SCALAR"},
        ],
        "bufferViews": [{"byteOffset": 0, "byteLength": len(v)}, {"byteOffset": len(v), "byteLength": len(f)}],
    }).encode()
    doc += b" " * (-len(doc) % 4)
    blob = v + f
    return struct.pack("<III", 0x46546C67, 2, 28 + len(doc) + len(blob)) + struct.pack("<II", len(doc), 0x4E4F534A) + doc + struct.pack("<II", len(blob), 0x004E4942) + blob


class StepModelTests(unittest.TestCase):
    def test_glb_is_read_in_mm_with_assembly_transform(self):
        half = 0.5 ** 0.5
        node = {"children": [1], "translation": [1.0, 0.0, 0.0], "rotation": [0.0, 0.0, half, half]}
        vertices, faces = step_model.read_glb(make_glb([[0.1, 0, 0], [0, 0.2, 0], [0, 0, 0.3]], [[0, 1, 2]], node))
        np.testing.assert_allclose(vertices, [[1000, 100, 0], [800, 0, 0], [1000, 0, 300]], atol=1e-3)
        self.assertEqual(faces.tolist(), [[0, 1, 2]])

    def test_store_puts_model_on_floor_and_rejects_large_one(self):
        points = np.array([[10.0, 20, -5], [50, 20, -5], [10, 80, 25]])
        with tempfile.TemporaryDirectory() as folder, mock.patch.object(step_model, "convert_step", return_value=(points, np.array([[0, 1, 2]]))):
            store = step_model.StepModelStore(Path(folder))
            size = store.add(HEADER, (510.0, 510.0))
            self.assertEqual((size["width_x_mm"], size["width_y_mm"], size["height_mm"]), (40.0, 60.0, 30.0))
            mesh = np.array(store.mesh(size["model"])["v"]).reshape(-1, 3)
            np.testing.assert_allclose(mesh.min(axis=0), [-20, -30, 0])
            with self.assertRaisesRegex(ValueError, "너무 큽니다"):
                store.add(HEADER + b"2", (30.0, 510.0))
            self.assertIsNone(store.mesh("../../robot"))

    def test_other_and_broken_files_are_refused(self):
        with self.assertRaisesRegex(ValueError, "STEP 파일"):
            step_model.convert_step(b"solid stl")
        with self.assertRaisesRegex(ValueError, "읽지 못했습니다"):
            step_model.convert_step(HEADER + b"broken")

    def test_obstacle_keeps_model_and_is_not_a_landing_place(self):
        raw = {"id": "s", "label": "부품", "model": "0123456789abcdef", "width_x_mm": 200, "width_y_mm": 200}
        obs = twin_obstacles.normalize_obstacle(raw)
        self.assertEqual(obs["model"], raw["model"])
        self.assertNotIn("model", twin_obstacles.normalize_obstacle({**raw, "model": "../x"}))
        self.assertIn("STEP", twin_planner._check_landing_footprint({"size_mm": 40}, 0.0, 0.0, obs))


if __name__ == "__main__":
    unittest.main()
