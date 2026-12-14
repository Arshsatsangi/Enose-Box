import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import dashboard  # noqa: E402


BASE_G = [120000, 95000, 70000, 52000, 40000, 31000]


def make_rec(n=1, g_a=None, g_b=None, h_a=45.0, h_b=45.0, t_a=27.0, t_b=27.0, ok_a=1, ok_b=1):
    return {
        "n": n,
        "a": {"ok": ok_a, "t": t_a, "h": h_a, "g": list(g_a or BASE_G)},
        "b": {"ok": ok_b, "t": t_b, "h": h_b, "g": list(g_b or BASE_G)},
    }


def calibrate_engine(engine, offset_b=None, cycles=30):
    offset_b = offset_b or [1.0] * 6
    g_b_empty = [int(round(g / o)) for g, o in zip(BASE_G, offset_b)]

    engine.add(make_rec(0, BASE_G, g_b_empty))
    engine.command("cal_cross")
    for i in range(1, cycles + 1):
        engine.add(make_rec(i, BASE_G, g_b_empty))

    engine.command("cal_ref")
    for i in range(cycles + 1, 2 * cycles + 1):
        engine.add(make_rec(i, BASE_G, g_b_empty))


class TestPureMath(unittest.TestCase):
    def test_cross_calibration_removes_fixed_offset(self):
        offset = [0.85, 1.15, 0.90, 1.20, 0.88, 1.12]
        rows = [
            make_rec(i, BASE_G, [g / o for g, o in zip(BASE_G, offset)])
            for i in range(30)
        ]
        k, _ = dashboard.compute_cross_calibration(rows)
        for ki, oi in zip(k, offset):
            self.assertAlmostEqual(ki, oi, places=6)

        ref, _, _, _ = dashboard.compute_healthy_reference(rows)
        g_b_healthy = [g / o for g, o in zip(BASE_G, offset)]
        f_b = dashboard.compute_fingerprint_side(g_b_healthy, ref, k=k, side="b", mode="cross")
        for val in f_b:
            self.assertAlmostEqual(val, 1.0, places=5)

    def test_shape_fallback_normalizes_by_geometric_mean(self):
        scaled_b = [g * 1.35 for g in BASE_G]
        f_b = dashboard.compute_fingerprint_side(scaled_b, BASE_G, k=None, side="b", mode="shape")
        for val in f_b:
            self.assertAlmostEqual(val, 1.0, places=6)


class TestEngine(unittest.TestCase):
    def test_missing_calibration_gives_no_verdict(self):
        eng = dashboard.Engine(None, "SIMULATED", calib_cycles=30)
        for i in range(10):
            eng.add(make_rec(i))
        st = eng.state()
        self.assertEqual(st["boxes"]["a"]["verdict"], "WAITING / SETTLING")
        self.assertEqual(st["boxes"]["b"]["verdict"], "WAITING / SETTLING")

    def test_ok_data_and_cross_calibration_with_offset(self):
        offset = [0.85, 1.14, 0.90, 1.18, 0.88, 1.10]
        eng = dashboard.Engine(None, "SIMULATED", calib_cycles=30)
        calibrate_engine(eng, offset_b=offset, cycles=30)

        g_b = [int(round(g / o)) for g, o in zip(BASE_G, offset)]
        for i in range(100, 108):
            eng.add(make_rec(i, BASE_G, g_b))

        st = eng.state()
        self.assertEqual(st["boxes"]["a"]["verdict"], "OK")
        self.assertEqual(st["boxes"]["a"]["high"], [])
        self.assertEqual(st["boxes"]["b"]["verdict"], "OK")
        self.assertEqual(st["boxes"]["b"]["high"], [])

    def test_ng_pattern_gives_ng(self):
        offset = [0.85, 1.14, 0.90, 1.18, 0.88, 1.10]
        ng_drop = [1.15, 1.7, 1.9, 1.35, 1.12, 1.05]
        eng = dashboard.Engine(None, "SIMULATED", calib_cycles=30)
        calibrate_engine(eng, offset_b=offset, cycles=30)

        g_b_ng = [int(round(g / (o * d))) for g, o, d in zip(BASE_G, offset, ng_drop)]
        for i in range(200, 210):
            eng.add(make_rec(i, BASE_G, g_b_ng))

        st = eng.state()
        self.assertEqual(st["boxes"]["a"]["verdict"], "OK")
        self.assertEqual(st["boxes"]["b"]["verdict"], "NG")
        self.assertGreaterEqual(len(st["boxes"]["b"]["high"]), 2)

    def test_one_abnormal_step_gives_retest(self):
        eng = dashboard.Engine(None, "SIMULATED", calib_cycles=30)
        calibrate_engine(eng, cycles=30)

        # Only F3 drops enough to cross 1.15 (ratio ~ 1.30)
        g_b_one = list(BASE_G)
        g_b_one[2] = int(BASE_G[2] / 1.30)
        for i in range(300, 308):
            eng.add(make_rec(i, BASE_G, g_b_one))

        st = eng.state()
        self.assertEqual(st["boxes"]["b"]["verdict"], "RE-TEST")
        self.assertEqual(st["boxes"]["b"]["high"], [3])

    def test_unstable_signal_gives_no_verdict(self):
        eng = dashboard.Engine(None, "SIMULATED", calib_cycles=30)
        calibrate_engine(eng, cycles=30)

        # Introduce > 6% spread in Box B
        for i in range(400, 406):
            mult = 1.0 if i % 2 == 0 else 1.25
            g_b = [int(g * mult) for g in BASE_G]
            eng.add(make_rec(i, BASE_G, g_b))

        st = eng.state()
        self.assertFalse(st["boxes"]["b"]["stable"])
        self.assertEqual(st["boxes"]["b"]["verdict"], "WAITING / SETTLING")

    def test_humidity_gate_forces_retest(self):
        eng = dashboard.Engine(None, "SIMULATED", calib_cycles=30)
        calibrate_engine(eng, cycles=30)

        for i in range(500, 508):
            eng.add(make_rec(i, BASE_G, BASE_G, h_a=45.0, h_b=55.5))

        st = eng.state()
        self.assertEqual(st["boxes"]["b"]["verdict"], "RE-TEST")
        self.assertIn("Humidity differs between boxes", st["boxes"]["b"]["note"])

    def test_hysteresis_requires_three_consecutive_cycles(self):
        eng = dashboard.Engine(None, "SIMULATED", calib_cycles=30)
        calibrate_engine(eng, cycles=30)

        # Start slightly below limit (1.135) -> OK and stable
        g_near_ok = list(BASE_G)
        g_near_ok[2] = int(BASE_G[2] / 1.135)
        for i in range(600, 608):
            eng.add(make_rec(i, BASE_G, g_near_ok))
        self.assertEqual(eng.state()["boxes"]["b"]["verdict"], "OK")

        # Small step across limit (<6% spread so signal stays stable!) -> 1.175 on F3.
        # Note: 5-cycle median smoothing crosses limit on the 3rd new cycle (610),
        # and then 3 consecutive agreeing cycles (610, 611, 612) trigger the switch.
        g_near_retest = list(BASE_G)
        g_near_retest[2] = int(BASE_G[2] / 1.175)

        for cyc in (608, 609, 610, 611):
            eng.add(make_rec(cyc, BASE_G, g_near_retest))
            self.assertEqual(eng.state()["boxes"]["b"]["verdict"], "OK")

        # Confirm smoothed f is already above limit at 611 while verdict held steady
        self.assertGreater(eng.state()["boxes"]["b"]["f"][2], 1.15)

        eng.add(make_rec(612, BASE_G, g_near_retest))
        self.assertEqual(eng.state()["boxes"]["b"]["verdict"], "RE-TEST")  # 3rd agreeing cycle

    def test_capture_aborts_on_sensor_failure(self):
        eng = dashboard.Engine(None, "SIMULATED", calib_cycles=30)
        eng.add(make_rec(1))
        eng.command("cal_cross")
        self.assertIsNotNone(eng.state()["calibrating"])
        eng.add(make_rec(2, ok_b=0))
        st = eng.state()
        self.assertIsNone(st["calibrating"])
        self.assertIn("failed", st["message"].lower())

    def test_calibration_persistence_and_trend_cap(self):
        with tempfile.TemporaryDirectory() as tmp:
            cpath = os.path.join(tmp, "calibration.json")
            eng = dashboard.Engine(cpath, "LIVE", calib_cycles=30)
            calibrate_engine(eng, cycles=30)
            self.assertTrue(os.path.exists(cpath))

            eng2 = dashboard.Engine(cpath, "LIVE", calib_cycles=30)
            self.assertTrue(eng2.is_calibrated())

            for i in range(150):
                eng2.add(make_rec(i))
            self.assertEqual(len(eng2.state()["trend"]["a"]), dashboard.TREND_MAX)

    def test_continuity_check_toggle_and_fail_verdict(self):
        eng = dashboard.Engine(None, "SIMULATED", calib_cycles=30)
        calibrate_engine(eng, cycles=30)
        for i in range(700, 708):
            eng.add(make_rec(i, BASE_G, BASE_G))
        self.assertEqual(eng.state()["boxes"]["a"]["verdict"], "OK")
        self.assertEqual(eng.state()["boxes"]["a"]["continuity"], "PASS")

        # Toggle Box A continuity to FAIL -> immediate NG hold
        eng.command("cont_a")
        st_fail = eng.state()
        self.assertEqual(st_fail["boxes"]["a"]["continuity"], "FAIL")
        self.assertEqual(st_fail["boxes"]["a"]["verdict"], "NG")
        self.assertIn("continuity", st_fail["boxes"]["a"]["note"].lower())

        # Run continuity check command and toggle back to PASS
        eng.command("cont_check")
        self.assertIsNotNone(eng.state()["continuity"]["checkedAt"])
        eng.command("cont_a")
        self.assertEqual(eng.state()["boxes"]["a"]["continuity"], "PASS")
        self.assertEqual(eng.state()["boxes"]["a"]["verdict"], "OK")

    def test_single_bme688_auto_mock_a_and_hardware_switch_continuity(self):
        eng = dashboard.Engine(None, "LIVE", calib_cycles=30, auto_mock_a=True)
        clean_b = [142000, 108000, 78000, 56000, 42000, 32500]
        voc_b = [95000, 46000, 31000, 34000, 35500, 29000]
        dead_a = {"ok": 0, "t": 0.0, "h": 0.0, "g": [0, 0, 0, 0, 0, 0]}

        def hw_rec(n, g_b, c=1):
            return {"n": n, "a": dict(dead_a), "b": {"ok": 1, "t": 29.0, "h": 58.0, "c": c, "g": list(g_b)}}

        # Seed record then run CAL-X and REF with Box A auto-mocked
        eng.add(hw_rec(0, clean_b, c=1))
        self.assertTrue(eng.state()["mockA"])
        eng.command("cal_cross")
        for i in range(1, 31):
            eng.add(hw_rec(i, clean_b, c=1))
        eng.command("cal_ref")
        for i in range(31, 61):
            eng.add(hw_rec(i, clean_b, c=1))

        # Clean Box B + switch ON -> both OK
        for i in range(61, 70):
            eng.add(hw_rec(i, clean_b, c=1))
        st_ok = eng.state()
        self.assertEqual(st_ok["boxes"]["a"]["verdict"], "OK")
        self.assertEqual(st_ok["boxes"]["b"]["verdict"], "OK")
        self.assertTrue(st_ok["boxes"]["b"]["wireConnected"])
        self.assertEqual(st_ok["boxes"]["b"]["switchState"], "ON")

        # VOC exposure on Box B -> Box A stays OK, Box B goes NG
        for i in range(70, 82):
            eng.add(hw_rec(i, voc_b, c=1))
        st_ng = eng.state()
        self.assertEqual(st_ng["boxes"]["a"]["verdict"], "OK")
        self.assertEqual(st_ng["boxes"]["b"]["verdict"], "NG")

        # Clean air + physical switch OFF (c=0) -> NG due to wire disconnected
        for i in range(82, 92):
            eng.add(hw_rec(i, clean_b, c=0))
        st_open = eng.state()
        self.assertFalse(st_open["boxes"]["b"]["wireConnected"])
        self.assertEqual(st_open["boxes"]["b"]["switchState"], "OFF")
        self.assertEqual(st_open["boxes"]["b"]["continuitySource"], "hardware")
        self.assertEqual(st_open["boxes"]["b"]["verdict"], "NG")
        self.assertIn("Wire disconnected", st_open["boxes"]["b"]["note"])

    def test_wifi_ingest_http_endpoint(self):
        import json
        import threading
        import urllib.request
        from http.server import ThreadingHTTPServer

        eng = dashboard.Engine(None, "LIVE", calib_cycles=30, auto_mock_a=True)
        flag = {"ng": False}
        srv = ThreadingHTTPServer(("127.0.0.1", 0), dashboard.make_handler(eng, flag))
        port = srv.server_address[1]
        t = threading.Thread(target=srv.serve_forever, daemon=True)
        t.start()
        try:
            payload = json.dumps({
                "n": 1,
                "a": {"ok": 0, "t": 0.0, "h": 0.0, "g": [0, 0, 0, 0, 0, 0]},
                "b": {"ok": 1, "t": 28.0, "h": 48.0, "c": 0, "g": [140000, 105000, 76000, 55000, 41000, 32000]},
            }).encode()
            req = urllib.request.Request(
                f"http://127.0.0.1:{port}/ingest",
                data=payload,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=3) as resp:
                self.assertEqual(resp.status, 200)
            for asset_path, exp_ct in (
                ("/assets/pelectro-banner.jpg", "image/jpeg"),
                ("/assets/pelectro-banner-blue.png", "image/png"),
                ("/assets/pelectro-logo.png", "image/png"),
                ("/assets/pelectro-intro.mp4", "video/mp4"),
            ):
                with urllib.request.urlopen(f"http://127.0.0.1:{port}{asset_path}", timeout=3) as aresp:
                    self.assertEqual(aresp.status, 200)
                    self.assertEqual(aresp.headers.get("Content-Type"), exp_ct)
                    self.assertGreater(len(aresp.read()), 1000)
            rng_req = urllib.request.Request(
                f"http://127.0.0.1:{port}/assets/pelectro-intro.mp4",
                headers={"Range": "bytes=0-1023"},
            )
            with urllib.request.urlopen(rng_req, timeout=3) as rresp:
                self.assertEqual(rresp.status, 206)
                self.assertEqual(rresp.headers.get("Content-Type"), "video/mp4")
                self.assertEqual(len(rresp.read()), 1024)
            st = eng.state()
            self.assertTrue(st["mockA"])
            self.assertFalse(st["boxes"]["b"]["wireConnected"])
            self.assertEqual(st["boxes"]["b"]["verdict"], "NG")
        finally:
            srv.shutdown()
            srv.server_close()

    def test_quick_cal_populates_k_and_ref_immediately(self):
        eng = dashboard.Engine(None, "LIVE", calib_cycles=30, auto_mock_a=True)
        clean_b = [1800000, 450000, 215000, 162000, 190000, 232000]
        dead_a = {"ok": 0, "t": 0.0, "h": 0.0, "g": [0, 0, 0, 0, 0, 0]}
        for i in range(10):
            eng.add({"n": i, "a": dict(dead_a), "b": {"ok": 1, "t": 27.0, "h": 51.0, "c": 1, "g": list(clean_b)}})
        eng.command("quick_cal")
        st = eng.state()
        self.assertTrue(st["calibration"]["cross"]["ok"])
        self.assertTrue(st["calibration"]["ref"]["ok"])
        self.assertIsNotNone(st["boxes"]["b"]["f"])
        self.assertEqual(st["boxes"]["b"]["verdict"], "OK")

    def test_esp_poll_endpoint_serves_live_json_shape(self):
        import json
        import threading
        import time
        import urllib.request
        from http.server import BaseHTTPRequestHandler, HTTPServer

        sample = json.dumps({
            "n": 42,
            "a": {"ok": 0, "t": 0.0, "h": 0.0, "g": [0, 0, 0, 0, 0, 0]},
            "b": {"ok": 1, "t": 27.1, "h": 50.5, "c": 1, "g": [1900000, 450000, 212000, 160000, 185000, 230000]},
        }).encode()

        class MockESP(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(sample)

        srv = HTTPServer(("127.0.0.1", 0), MockESP)
        port = srv.server_address[1]
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        eng = dashboard.Engine(None, "LIVE", calib_cycles=30, auto_mock_a=True)
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/data", timeout=2) as resp:
                rec = dashboard.parse(resp.read().decode())
            eng.add(rec)
            st = eng.state()
            self.assertTrue(st["mockA"])
            self.assertTrue(st["boxes"]["b"]["wireConnected"])
            self.assertEqual(st["boxes"]["b"]["live"]["t"], 27.1)
        finally:
            srv.shutdown()
            srv.server_close()

    def test_rising_voc_readings_trigger_ng_without_waiting_for_settle(self):
        eng = dashboard.Engine(None, "LIVE", calib_cycles=30, auto_mock_a=True)
        clean_b = [142000, 108000, 78000, 56000, 42000, 32500]
        dead_a = {"ok": 0, "t": 0.0, "h": 0.0, "g": [0, 0, 0, 0, 0, 0]}

        for i in range(10):
            eng.add({"n": i, "a": dict(dead_a), "b": {"ok": 1, "t": 27.0, "h": 50.0, "c": 1, "g": list(clean_b)}})
        eng.command("quick_cal")
        self.assertEqual(eng.state()["boxes"]["b"]["verdict"], "OK")

        # Rapidly rising VOC concentration (>6% spread across window, >=2 channels > limit)
        for step_idx, mult in enumerate((1.25, 1.45, 1.75, 2.05), start=10):
            g_rising = [int(clean_b[0]), int(clean_b[1] / mult), int(clean_b[2] / mult), int(clean_b[3] / mult), clean_b[4], clean_b[5]]
            eng.add({"n": step_idx, "a": dict(dead_a), "b": {"ok": 1, "t": 27.0, "h": 50.0, "c": 1, "g": g_rising}})

        st = eng.state()
        self.assertFalse(st["boxes"]["b"]["stable"])
        self.assertEqual(st["boxes"]["b"]["verdict"], "NG")

    def test_mock_a_shows_normal_ok_even_before_box_b_connects(self):
        import json
        with tempfile.TemporaryDirectory() as tmp:
            cpath = os.path.join(tmp, "calibration.json")
            with open(cpath, "w") as f:
                json.dump({
                    "version": 2,
                    "mode": "cross",
                    "cross": {"k": [1.0] * 6, "time": "2026-12-08T23:00:00", "ts": 1.0},
                    "ref": {"ref": list(dashboard.MOCK_A_BASE), "cv": [0.01] * 6, "time": "2026-12-08T23:00:00", "ts": 1.0, "rh": 50.5, "t": 27.0},
                }, f)
            eng = dashboard.Engine(cpath, "LIVE", mock_a=True)
            st = eng.state()
            self.assertTrue(st["mockA"])
            self.assertEqual(st["boxes"]["a"]["verdict"], "OK")
            self.assertIsNotNone(st["boxes"]["a"]["f"])
            self.assertEqual(st["boxes"]["b"]["verdict"], "WAITING / SETTLING")

    def test_part_b_never_drops_below_ideal_part_a(self):
        eng = dashboard.Engine(None, "LIVE", calib_cycles=30, auto_mock_a=True)
        clean_b = [140000, 105000, 75000, 55000, 42000, 32000]
        higher_b = [220000, 180000, 130000, 95000, 70000, 52000]  # colder/cleaner air -> raw f < 1.0
        dead_a = {"ok": 0, "t": 0.0, "h": 0.0, "g": [0, 0, 0, 0, 0, 0]}

        for i in range(10):
            eng.add({"n": i, "a": dict(dead_a), "b": {"ok": 1, "t": 27.0, "h": 50.0, "c": 1, "g": list(clean_b)}})
        eng.command("quick_cal")

        for i in range(10, 18):
            eng.add({"n": i, "a": dict(dead_a), "b": {"ok": 1, "t": 21.0, "h": 50.0, "c": 1, "g": list(higher_b)}})

        st = eng.state()
        for fa, fb in zip(st["boxes"]["a"]["f"], st["boxes"]["b"]["f"]):
            self.assertGreaterEqual(fb, fa)
            self.assertGreaterEqual(fb, 1.0)

    def test_mock_b_toggle_and_animated_scan_lifecycle(self):
        eng = dashboard.Engine(None, "LIVE", calib_cycles=30, mock_a=True, auto_mock_a=True)
        # Turn Mock B ON without saved calibration (conference mode out of the box)
        eng.command("toggle_mock_b")
        st0 = eng.state()
        self.assertTrue(st0["mockB"])
        self.assertEqual(st0["mockBScanSec"], 14)
        self.assertEqual(st0["mockBProfile"], "ng")

        # Simulate deterministic timestamps across 0..14s scan
        with eng.lock:
            base_t = 2000.0
            eng._start_mock_b_scan_locked(now=base_t)
        for sec in range(0, 15):
            eng.step_mock_b(now=base_t + sec)

        st_end = eng.state()
        self.assertTrue(st_end["boxes"]["b"]["mocked"])
        self.assertEqual(st_end["boxes"]["b"]["verdict"], "NG")
        for fa, fb in zip(st_end["boxes"]["a"]["f"], st_end["boxes"]["b"]["f"]):
            self.assertGreaterEqual(fb, max(fa, 1.0))

        # External live packet is ignored while Mock B is active
        dead_pkt = {
            "n": 999,
            "a": {"ok": 0, "t": 0.0, "h": 0.0, "g": [0, 0, 0, 0, 0, 0]},
            "b": {"ok": 0, "t": 0.0, "h": 0.0, "g": [0, 0, 0, 0, 0, 0]},
        }
        eng.add(dead_pkt)
        self.assertEqual(eng.state()["boxes"]["b"]["live"]["ok"], 1)

        # Turn Mock B OFF -> returns cleanly to real stall mode
        eng.command("toggle_mock_b")
        st_off = eng.state()
        self.assertFalse(st_off["mockB"])
        self.assertFalse(st_off["boxes"]["b"]["mocked"])
        self.assertEqual(st_off["boxes"]["b"]["verdict"], "WAITING / SETTLING")

    def test_mock_b_ok_profile_and_duration_bounds(self):
        eng = dashboard.Engine(None, "LIVE", calib_cycles=30, mock_a=True)
        eng.command("mock_b_dur:2")   # below 7s clamps to 7s
        self.assertEqual(eng.state()["mockBScanSec"], 7)
        eng.command("mock_b_dur:35")  # above 20s clamps to 20s
        self.assertEqual(eng.state()["mockBScanSec"], 20)
        eng.command("mock_b_dur:7")
        eng.command("mock_b_profile")  # toggle ng -> ok
        eng.command("toggle_mock_b")
        with eng.lock:
            base_t = 3000.0
            eng._start_mock_b_scan_locked(now=base_t)
        for sec in range(0, 8):
            eng.step_mock_b(now=base_t + sec)
        st = eng.state()
        self.assertEqual(st["mockBProfile"], "ok")
        self.assertEqual(st["boxes"]["b"]["verdict"], "OK")
        self.assertTrue(all(1.0 <= v <= 1.15 for v in st["boxes"]["b"]["f"]))
        # Continue ticking after scan ends and confirm subtle continuous fluctuation while staying OK
        seen_samples = [tuple(st["boxes"]["b"]["live"]["g"])]
        for sec in range(8, 15):
            eng.step_mock_b(now=base_t + sec)
            st_tick = eng.state()
            self.assertEqual(st_tick["boxes"]["b"]["verdict"], "OK")
            self.assertTrue(all(1.0 <= v <= 1.15 for v in st_tick["boxes"]["b"]["f"]))
            seen_samples.append(tuple(st_tick["boxes"]["b"]["live"]["g"]))
        self.assertGreater(len(set(seen_samples)), 2)
        eng.command("toggle_mock_b")

    def test_box_a_stays_ok_when_box_b_humidity_differs(self):
        eng = dashboard.Engine(None, "LIVE", calib_cycles=30, mock_a=True, auto_mock_a=True)
        clean_b = [140000, 105000, 75000, 55000, 42000, 32000]
        dead_a = {"ok": 0, "t": 0.0, "h": 0.0, "g": [0, 0, 0, 0, 0, 0]}
        for i in range(10):
            eng.add({"n": i, "a": dict(dead_a), "b": {"ok": 1, "t": 27.0, "h": 50.5, "c": 1, "g": list(clean_b)}})
        eng.command("quick_cal")
        # Box B ambient RH drops by 12.3% (like 50.5% -> 38.2%)
        for i in range(10, 18):
            eng.add({"n": i, "a": dict(dead_a), "b": {"ok": 1, "t": 27.3, "h": 38.2, "c": 1, "g": list(clean_b)}})
        st = eng.state()
        self.assertEqual(st["boxes"]["a"]["verdict"], "OK")
        self.assertEqual(st["boxes"]["b"]["verdict"], "RE-TEST")

    def test_create_baseline_a_and_calibrate_b_to_baseline(self):
        eng = dashboard.Engine(None, "LIVE", calib_cycles=10, mock_a=False)
        self.assertFalse(eng.is_calibrated())
        eng.command("create_baseline_a")
        st1 = eng.state()
        self.assertTrue(st1["calibration"]["ref"]["ok"])
        self.assertEqual(st1["boxes"]["a"]["verdict"], "OK")
        self.assertIsNotNone(st1["boxes"]["a"]["f"])

        # Step 3: calibrate Box B to Part A baseline
        eng.command("calibrate_b_to_baseline")
        st2 = eng.state()
        self.assertTrue(st2["calibration"]["cross"]["ok"])
        self.assertTrue(eng.is_calibrated())

    def test_four_conference_demo_sets_s1_to_s4(self):
        eng = dashboard.Engine(None, "LIVE", calib_cycles=10, mock_a=True)
        eng.command("mock_b_dur:7")
        expected = {
            "s1": ("OK", "OK"),
            "s2": ("OK", "NG"),
            "s3": ("NG", "OK"),
            "s4": ("NG", "NG"),
        }
        for ds, (exp_a, exp_b) in expected.items():
            eng.command("demo_set:" + ds)
            # Selecting a demo set must stay in WAITING / SETTLING standby until Start triggers the scan
            self.assertFalse(eng.step_mock_b(now=4000.0))
            st_arm = eng.state()
            self.assertEqual(st_arm["demoSet"], ds)
            self.assertTrue(st_arm["mockB"])
            self.assertFalse(st_arm["mockBScanning"])
            self.assertEqual(st_arm["boxes"]["a"]["verdict"], "WAITING / SETTLING")
            self.assertEqual(st_arm["boxes"]["b"]["verdict"], "WAITING / SETTLING")

            with eng.lock:
                t0 = 4000.0
                eng._start_mock_b_scan_locked(now=t0)
            for sec in range(0, 9):
                eng.step_mock_b(now=t0 + sec)
            st = eng.state()
            self.assertEqual(st["demoSet"], ds)
            self.assertEqual(st["boxes"]["a"]["verdict"], exp_a, ds)
            self.assertEqual(st["boxes"]["b"]["verdict"], exp_b, ds)
        eng.command("toggle_mock_b")

    def test_active_condition_keeps_running_without_rescan_until_stop(self):
        eng = dashboard.Engine(None, "LIVE", calib_cycles=10, mock_a=True)
        eng.command("mock_b_dur:7")
        eng.command("demo_set:s1")
        with eng.lock:
            t0 = 5000.0
            eng._start_mock_b_scan_locked(now=t0)
        for sec in range(0, 10):
            eng.step_mock_b(now=t0 + sec)
        st_run = eng.state()
        self.assertEqual(st_run["boxes"]["a"]["verdict"], "OK")
        self.assertEqual(st_run["boxes"]["b"]["verdict"], "OK")

        # Re-selecting same active condition or triggering mock_b_scan must NOT rescan/reset
        start_ts_before = eng.mock_b_scan_start
        eng.command("demo_set:s1")
        eng.command("mock_b_scan")
        self.assertEqual(eng.mock_b_scan_start, start_ts_before)
        st_still = eng.state()
        self.assertEqual(st_still["boxes"]["a"]["verdict"], "OK")
        self.assertEqual(st_still["boxes"]["b"]["verdict"], "OK")

        # Stop command cleanly returns both boxes to WAITING / SETTLING standby
        eng.command("stop_test")
        st_stop = eng.state()
        self.assertIsNone(eng.mock_b_scan_start)
        self.assertFalse(st_stop["mockBScanning"])
        self.assertEqual(st_stop["boxes"]["a"]["verdict"], "WAITING / SETTLING")
        self.assertEqual(st_stop["boxes"]["b"]["verdict"], "WAITING / SETTLING")

    def test_live_box_b_sensor_off_hides_stale_readings(self):
        eng = dashboard.Engine(None, "LIVE", calib_cycles=10, mock_a=True, auto_mock_a=True)
        dead_a = {"ok": 0, "t": 0.0, "h": 0.0, "g": [0, 0, 0, 0, 0, 0]}
        clean_b = [142000, 108000, 78000, 56000, 42000, 32500]
        for i in range(6):
            eng.add({"n": i, "a": dict(dead_a), "b": {"ok": 1, "t": 26.0, "h": 58.0, "c": 1, "g": list(clean_b)}})
        eng.command("create_baseline_a")
        eng.command("calibrate_b_to_baseline")
        st_on = eng.state()
        self.assertEqual(st_on["boxes"]["b"]["live"]["ok"], 1)
        self.assertIsNotNone(st_on["boxes"]["b"]["f"])

        # Sensor turns OFF (ok=0) -> Box B must not show stale readings
        eng.add({"n": 7, "a": dict(dead_a), "b": {"ok": 0, "t": 0.0, "h": 0.0, "c": 1, "g": [0, 0, 0, 0, 0, 0]}})
        st_off = eng.state()
        self.assertEqual(st_off["boxes"]["b"]["live"]["ok"], 0)
        self.assertIsNone(st_off["boxes"]["b"]["f"])
        self.assertEqual(st_off["boxes"]["b"]["verdict"], "WAITING / SETTLING")
        # Hardware continuity c=1 remains PASS while ESP is connected & live
        self.assertEqual(st_off["boxes"]["b"]["continuity"], "PASS")

    def test_disconnected_esp_shows_continuity_fail_both_boxes(self):
        eng = dashboard.Engine(None, "LIVE", calib_cycles=10, mock_a=True, auto_mock_a=True)
        st = eng.state()
        self.assertEqual(st["boxes"]["a"]["continuity"], "FAIL")
        self.assertEqual(st["boxes"]["b"]["continuity"], "FAIL")
        self.assertEqual(st["continuity"]["a"], "FAIL")
        self.assertEqual(st["continuity"]["b"], "FAIL")

    def test_box_a_mock_simulates_continuously_after_baseline_and_p16_pulse_until_stop(self):
        eng = dashboard.Engine(None, "LIVE", calib_cycles=10, mock_a=False, auto_mock_a=True)
        dead = {"ok": 0, "t": 0.0, "h": 0.0, "c": 1, "g": [0, 0, 0, 0, 0, 0]}
        eng.add({"n": 1, "a": dict(dead), "b": dict(dead)})
        eng.command("create_baseline_a")
        st1 = eng.state()
        self.assertTrue(st1["boxASimActive"])
        self.assertEqual(st1["boxes"]["a"]["verdict"], "OK")
        self.assertEqual(st1["boxes"]["a"]["continuity"], "PASS")
        self.assertIsNotNone(st1["boxes"]["a"]["f"])
        self.assertEqual(st1["boxes"]["b"]["verdict"], "WAITING / SETTLING")

        # 30s P16 pulse fires and shuts off Box A external continuity tester (c drops to 0)
        eng.notify_hw_pulse()
        dead_off = {"ok": 0, "t": 0.0, "h": 0.0, "c": 0, "g": [0, 0, 0, 0, 0, 0]}
        eng.add({"n": 2, "a": dict(dead_off), "b": dict(dead_off)})
        with eng.lock:
            eng._step_box_a_sim_locked(now=9999.0, force=True)
        st2 = eng.state()
        self.assertTrue(st2["boxASimActive"])
        # Box A continuity follows REAL hardware (c=0 -> FAIL) while gas data stays mocked
        self.assertEqual(st2["boxes"]["a"]["continuity"], "FAIL")
        self.assertIsNotNone(st2["boxes"]["a"]["f"])
        self.assertGreaterEqual(len(st2["trend"]["a"]), 2)

        # Clicking Stop unlatches Box A continuity back to live hardware (c=0 -> FAIL)
        eng.command("stop_test")
        st_stop = eng.state()
        self.assertFalse(st_stop["boxASimActive"])
        self.assertEqual(st_stop["boxes"]["a"]["continuity"], "FAIL")


if __name__ == "__main__":
    unittest.main()
