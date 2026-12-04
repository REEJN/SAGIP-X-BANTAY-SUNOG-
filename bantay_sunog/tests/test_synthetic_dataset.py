"""
Unit tests for bantay_sunog.training.synthetic_fire_dataset.
"""

import json
import os
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np

from bantay_sunog.training.capture_gui import create_capture_app
from bantay_sunog.training.collect_and_mix_dataset import (
    build_mixed_dataset,
    propose_candle_boxes,
)
from bantay_sunog.training.synthetic_fire_dataset import (
    DatasetConfig,
    WebcamNoiseProfile,
    apply_webcam_degradation,
    estimate_webcam_profile,
    generate_dataset,
    generate_synthetic_sample,
)


class TestSyntheticFireDataset(unittest.TestCase):
    """Verify synthetic grainy-webcam fire dataset generation and exports."""

    def test_positive_and_negative_sample_generation(self):
        rng = np.random.default_rng(123)
        profile = WebcamNoiseProfile.for_grain_level("high")

        pos_img, pos_boxes = generate_synthetic_sample(
            width=640, height=360, profile=profile, rng=rng, is_negative=False
        )
        self.assertEqual(pos_img.shape, (360, 640, 3))
        self.assertEqual(pos_img.dtype, np.uint8)
        self.assertGreater(len(pos_boxes), 0)
        for box in pos_boxes:
            self.assertEqual(box.class_name, "fire")
            self.assertGreaterEqual(box.xmin, 0)
            self.assertGreaterEqual(box.ymin, 0)
            self.assertLessEqual(box.xmax, 640)
            self.assertLessEqual(box.ymax, 360)
            self.assertGreater(box.width, 0)
            self.assertGreater(box.height, 0)

        neg_img, neg_boxes = generate_synthetic_sample(
            width=640, height=360, profile=profile, rng=rng, is_negative=True
        )
        self.assertEqual(neg_img.shape, (360, 640, 3))
        self.assertEqual(len(neg_boxes), 0)

    def test_webcam_degradation_adds_grain(self):
        clean = np.full((180, 320, 3), 120, dtype=np.uint8)
        rng = np.random.default_rng(7)
        profile = WebcamNoiseProfile.for_grain_level("high")
        noisy = apply_webcam_degradation(clean, profile, rng)

        self.assertEqual(noisy.shape, clean.shape)
        self.assertEqual(noisy.dtype, np.uint8)
        # Grainy output must exhibit measurable pixel variance on a flat patch
        self.assertGreater(float(np.std(noisy.astype(np.float32))), 4.0)

    def test_estimate_webcam_profile_from_real_sample(self):
        repo_root = Path(__file__).resolve().parents[2]
        sample_path = repo_root / "real_camera_sample.jpg"
        if not sample_path.is_file():
            self.skipTest("real_camera_sample.jpg not present")

        profile = estimate_webcam_profile(str(sample_path))
        self.assertGreater(profile.luma_noise_std[1], profile.luma_noise_std[0])
        self.assertGreater(profile.chroma_noise_std[1], 1.5)

    def test_full_dataset_export_formats(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            cfg = DatasetConfig(
                output_dir=tmpdir,
                width=320,
                height=180,
                num_train=6,
                num_val=2,
                num_test=2,
                num_calibration=4,
                negative_ratio=0.33,
                grain_level="medium",
                seed=99,
            )
            manifest = generate_dataset(cfg)
            root = Path(tmpdir)

            self.assertEqual(manifest["splits"]["train"]["images"], 6)
            self.assertEqual(manifest["splits"]["val"]["images"], 2)
            self.assertEqual(manifest["splits"]["test"]["images"], 2)
            self.assertEqual(manifest["calibration_samples"], 4)

            # labels.txt
            self.assertEqual((root / "labels.txt").read_text(encoding="utf-8").strip(), "fire")

            # Preview grid
            self.assertTrue((root / "preview_grid.jpg").is_file())

            # Calibration images are 300x300
            calib_files = sorted((root / "representative_calibration").glob("calib_*.jpg"))
            self.assertEqual(len(calib_files), 4)
            calib_img = cv2.imread(str(calib_files[0]))
            self.assertEqual(calib_img.shape[:2], (300, 300))

            # Pascal VOC XML check
            voc_files = sorted((root / "annotations" / "pascal_voc" / "train").glob("*.xml"))
            self.assertEqual(len(voc_files), 6)
            tree = ET.parse(str(voc_files[0]))
            self.assertEqual(tree.findtext("size/width"), "320")
            self.assertEqual(tree.findtext("size/height"), "180")

            # COCO JSON check
            coco = json.loads((root / "annotations" / "coco_train.json").read_text(encoding="utf-8"))
            self.assertEqual(len(coco["images"]), 6)
            self.assertEqual(coco["categories"][0]["name"], "fire")

            # YOLO TXT + data.yaml check
            yolo_files = sorted((root / "annotations" / "yolo" / "train").glob("*.txt"))
            self.assertEqual(len(yolo_files), 6)
            self.assertTrue((root / "annotations" / "yolo" / "data.yaml").is_file())

    def test_propose_candle_boxes_and_mixed_dataset(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            real_dir = Path(tmpdir) / "real"
            out_dir = Path(tmpdir) / "mixed"
            (real_dir / "candle_raw").mkdir(parents=True)
            (real_dir / "negatives").mkdir(parents=True)

            # Synthetic candle frame with bright white-yellow core & orange halo
            candle_img = np.full((360, 640, 3), 55, dtype=np.uint8)
            cv2.ellipse(candle_img, (320, 210), (14, 24), 0, 0, 360, (30, 130, 245), -1)
            cv2.ellipse(candle_img, (320, 216), (6, 12), 0, 0, 360, (220, 248, 255), -1)
            cv2.imwrite(str(real_dir / "candle_raw" / "candle_00000.jpg"), candle_img)

            proposals = propose_candle_boxes(candle_img)
            self.assertGreaterEqual(len(proposals), 1)
            self.assertTrue(280 <= proposals[0].xmin <= 330)

            neg_img = np.full((360, 640, 3), 90, dtype=np.uint8)
            cv2.imwrite(str(real_dir / "negatives" / "neg_00000.jpg"), neg_img)

            anns = {
                "candle_raw/candle_00000.jpg": [
                    {
                        "xmin": proposals[0].xmin,
                        "ymin": proposals[0].ymin,
                        "xmax": proposals[0].xmax,
                        "ymax": proposals[0].ymax,
                        "class_name": "fire",
                    }
                ],
                "negatives/neg_00000.jpg": [],
            }
            (real_dir / "real_annotations.json").write_text(json.dumps(anns), encoding="utf-8")

            manifest = build_mixed_dataset(
                real_dir=str(real_dir),
                output_dir=str(out_dir),
                num_synth_train=6,
                num_synth_val=2,
                num_synth_test=2,
                num_calibration=4,
                create_zip=False,
            )
            self.assertEqual(manifest["real_positive_images"], 1)
            self.assertEqual(manifest["real_negative_images"], 1)
            self.assertEqual(manifest["splits"]["train"]["images"], 8)
            self.assertTrue((out_dir / "preview_grid.jpg").is_file())

    def test_capture_gui_endpoints(self):
        class _FakeFrameSource:
            def __init__(self, frame):
                self._frame = frame

            def read(self):
                return self._frame.copy()

            def close(self):
                pass

        candle_img = np.full((360, 640, 3), 50, dtype=np.uint8)
        cv2.ellipse(candle_img, (300, 220), (14, 24), 0, 0, 360, (30, 130, 245), -1)
        cv2.ellipse(candle_img, (300, 226), (6, 12), 0, 0, 360, (220, 248, 255), -1)

        with tempfile.TemporaryDirectory() as tmpdir:
            app = create_capture_app(
                real_dir=tmpdir,
                mixed_dir=str(Path(tmpdir) / "mixed"),
                frame_source=_FakeFrameSource(candle_img),
            )
            client = app.test_client()

            home = client.get("/")
            self.assertEqual(home.status_code, 200)
            self.assertIn("BANTAY-SUNOG", home.get_data(as_text=True))

            prev = client.get("/api/preview_frame").get_json()
            self.assertTrue(prev["ok"])
            self.assertGreaterEqual(len(prev["boxes"]), 1)

            save_c = client.post("/api/save_sample", json={
                "token": prev["token"],
                "kind": "candle",
                "boxes": prev["boxes"],
            }).get_json()
            self.assertTrue(save_c["ok"])

            save_n = client.post("/api/save_sample", json={
                "token": prev["token"],
                "kind": "negative",
            }).get_json()
            self.assertTrue(save_n["ok"])

            stats = client.get("/api/stats").get_json()
            self.assertEqual(stats["candle_count"], 1)
            self.assertEqual(stats["negative_count"], 1)

            img_res = client.get(f"/api/sample_img?key={save_c['key']}")
            self.assertEqual(img_res.status_code, 200)

            del_res = client.post("/api/delete_sample", json={"key": save_n["key"]}).get_json()
            self.assertTrue(del_res["ok"])
            stats2 = client.get("/api/stats").get_json()
            self.assertEqual(stats2["negative_count"], 0)


if __name__ == "__main__":
    unittest.main()
