import os
import tempfile
import time
import unittest

import bantay_sunog.pi_telemetry_bridge as bridge


class _FakeSerial:
    def __init__(self, is_open: bool = True):
        self.is_open = is_open
        self.written = []
        self.flushed = 0

    def write(self, data: bytes):
        self.written.append(data.decode("utf-8"))

    def flush(self):
        self.flushed += 1


class MobileCommandsApiTests(unittest.TestCase):
    def setUp(self):
        self.orig_ser = bridge.ser_conn
        self.orig_last = bridge.last_esp_packet_time
        bridge.recent_logs.clear()
        bridge.latest_telemetry.clear()
        self.client = bridge.create_flask_app().test_client()

    def tearDown(self):
        bridge.ser_conn = self.orig_ser
        bridge.last_esp_packet_time = self.orig_last

    def test_commands_page_and_manifest_served_without_video_stream(self):
        res = self.client.get("/commands")
        self.assertEqual(res.status_code, 200)
        body = res.get_data(as_text=True)
        self.assertIn("BANTAY-SUNOG", body)
        self.assertNotIn("/video_feed", body)

        mf = self.client.get("/manifest.webmanifest")
        self.assertEqual(mf.status_code, 200)
        self.assertIn("standalone", mf.get_data(as_text=True))

        icon = self.client.get("/icon.svg")
        self.assertEqual(icon.status_code, 200)

        orig_clean = bridge.latest_clean_jpeg_frame
        try:
            bridge.latest_clean_jpeg_frame = b"fake-jpeg-bytes"
            snap = self.client.get("/snapshot_clean")
            self.assertEqual(snap.status_code, 200)
            self.assertEqual(snap.data, b"fake-jpeg-bytes")
        finally:
            bridge.latest_clean_jpeg_frame = orig_clean

    def test_telemetry_endpoint_reports_state_and_logs(self):
        bridge.ser_conn = _FakeSerial(is_open=True)
        bridge.last_esp_packet_time = time.time()
        bridge.latest_telemetry.update({"robot_state": "IDLE", "dist_front": 42.5, "yaw": 12.0})
        bridge.recent_logs.append("[CMD] Robot halted")

        res = self.client.get("/api/telemetry")
        self.assertEqual(res.status_code, 200)
        data = res.get_json()
        self.assertTrue(data["esp_alive"])
        self.assertEqual(data["telemetry"]["robot_state"], "IDLE")
        self.assertEqual(data["logs"], ["[CMD] Robot halted"])

    def test_command_dispatch_and_validation(self):
        fake = _FakeSerial(is_open=True)
        bridge.ser_conn = fake

        res = self.client.post("/api/command", json={"cmd": "start"})
        self.assertEqual(res.status_code, 200)
        self.assertTrue(res.get_json()["ok"])
        self.assertEqual(fake.written, ["start\n", "START_PATROL\n"])

        bad = self.client.post("/api/command", json={"cmd": "start\nmalicious"})
        self.assertEqual(bad.status_code, 400)
        self.assertFalse(bad.get_json()["ok"])

    def test_command_returns_503_when_uart_closed(self):
        bridge.ser_conn = None
        res = self.client.post("/api/command", json={"cmd": "pause"})
        self.assertEqual(res.status_code, 503)
        self.assertFalse(res.get_json()["ok"])

    def test_detector_options_and_switching(self):
        orig_det = bridge.fire_detector
        orig_trk = bridge.confirmation_tracker
        orig_cam = dict(bridge.camera_status)
        try:
            get_res = self.client.get("/api/detector")
            self.assertEqual(get_res.status_code, 200)
            gdata = get_res.get_json()
            self.assertTrue(gdata["ok"])
            ids = [o["id"] for o in gdata["options"]]
            self.assertEqual(ids, ["hsv_fallback", "tflite"])

            # Requesting tflite without model/runtime falls back safely to hsv_fallback with explicit reason
            post_tf = self.client.post("/api/detector", json={"backend": "tflite"})
            self.assertEqual(post_tf.status_code, 200)
            tdata = post_tf.get_json()
            self.assertTrue(tdata["ok"])
            self.assertEqual(tdata["requested_backend"], "tflite")
            self.assertIn(tdata["backend_id"], ("tflite", "hsv_fallback"))
            if tdata["backend_id"] == "hsv_fallback":
                self.assertTrue(bool(tdata["fallback_reason"]))

            post_hsv = self.client.post("/api/detector", json={"backend": "hsv_fallback"})
            self.assertEqual(post_hsv.status_code, 200)
            hdata = post_hsv.get_json()
            self.assertEqual(hdata["backend_id"], "hsv_fallback")
            self.assertIsNone(hdata["fallback_reason"])

            bad = self.client.post("/api/detector", json={"backend": "yolov99"})
            self.assertEqual(bad.status_code, 400)
            self.assertFalse(bad.get_json()["ok"])
        finally:
            bridge.fire_detector = orig_det
            bridge.confirmation_tracker = orig_trk
            bridge.camera_status.clear()
            bridge.camera_status.update(orig_cam)

    def test_camera_calibration_mapping_legacy_vs_native_esp32(self):
        orig_cal = dict(bridge.camera_cal)
        orig_native = bridge._esp32_has_native_tilt_cal
        orig_esp_cal = dict(bridge.esp32_cal_data)
        orig_path = bridge.CAMERA_CAL_PATH
        fake = _FakeSerial(is_open=True)
        bridge.ser_conn = fake

        with tempfile.TemporaryDirectory() as td:
            bridge.CAMERA_CAL_PATH = os.path.join(td, "camera_calibration.json")
            try:
                # 1. Legacy ESP32 firmware: fire below center (y=0.80) must map to y_tx < 0.50
                # so legacy ESP32's inverted -yError formula increases angle and tilts DOWN.
                bridge._esp32_has_native_tilt_cal = False
                res = self.client.post("/api/camera_cal", json={
                    "opt_center_x": 0.50,
                    "opt_center_y": 0.50,
                    "invert_x": False,
                    "tilt_invert": False,
                    "tilt_home": 100,
                    "tilt_min": 55,
                    "tilt_max": 135,
                })
                self.assertEqual(res.status_code, 200)
                data = res.get_json()
                self.assertTrue(data["ok"])
                self.assertEqual(data["tilt_home"], 100)
                self.assertEqual(data["tilt_min"], 55)
                self.assertEqual(data["tilt_max"], 135)
                self.assertIn("cal stage tilt_home 100\n", fake.written)
                self.assertIn("cal save\n", fake.written)

                x_tx, y_tx = bridge.map_target_for_esp32(0.30, 0.80)
                self.assertAlmostEqual(x_tx, 0.30, places=3)
                self.assertAlmostEqual(y_tx, 0.20, places=3)

                # 2. Updated native ESP32 firmware: must NOT double-invert! Passes y_cam verbatim and syncs NVS.
                fake.written.clear()
                bridge._esp32_has_native_tilt_cal = True
                res2 = self.client.post("/api/camera_cal", json={
                    "opt_center_y": 0.54,
                    "tilt_invert": False,
                    "tilt_home": 102,
                    "tilt_min": 60,
                    "tilt_max": 130,
                })
                self.assertEqual(res2.status_code, 200)
                x2, y2 = bridge.map_target_for_esp32(0.30, 0.80)
                self.assertAlmostEqual(x2, 0.30, places=3)
                self.assertAlmostEqual(y2, 0.80, places=3)
                self.assertIn("cal stage tilt_home 102\n", fake.written)
                self.assertIn("cal stage tilt_min 60\n", fake.written)
                self.assertIn("cal stage tilt_max 130\n", fake.written)
                self.assertIn("cal stage opt_center_y 0.54\n", fake.written)
                self.assertIn("cal stage tilt_invert 0\n", fake.written)
                self.assertIn("cal save\n", fake.written)
            finally:
                bridge.camera_cal.clear()
                bridge.camera_cal.update(orig_cal)
                bridge._esp32_has_native_tilt_cal = orig_native
                bridge.esp32_cal_data.clear()
                bridge.esp32_cal_data.update(orig_esp_cal)
                bridge.CAMERA_CAL_PATH = orig_path


if __name__ == "__main__":
    unittest.main()
