"""AI E-Nose laptop dashboard (ESP32 + 2 x BME688) for Fixed OK vs NG setup.

Run:      python dashboard.py --port COM5          (Linux/Mac: /dev/ttyUSB0 etc.)
No board: python dashboard.py --simulate           (screen says SIMULATED DATA)
Replay:   python dashboard.py --replay logs/x.jsonl (screen says RECORDED DATA)
Then open http://localhost:8000
Needs only:  pip install pyserial  (for --port live mode)
"""
import argparse
import json
import math
import os
import random
import statistics
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))

CALIB_CYCLES = 30        # cycles recorded for CAL-X and REF (N >= 30)
SMOOTH_WINDOW = 5        # median of last 5 cycles per step before drawing/judging
STABLE_WINDOW = 6        # last 6 cycles within STABLE_SPREAD = stable
STABLE_SPREAD = 0.06     # spread under 6 % per step
MIN_LIMIT = 1.15         # a step is abnormal only above +15 % at least
SIGMA = 3.0              # ... or above 1 + 3 * cv[i]
STEPS_FOR_NG = 2         # 0 = OK, 1 = RE-TEST, >= 2 = NG
MAX_RH_SHIFT = 8.0       # %RH diff or shift from REF that forces RE-TEST
HYSTERESIS_CYCLES = 3    # verdict changes only after 3 consecutive cycles agree
TREND_MAX = 120          # rolling trend buffer length (last 120 cycles)
HEATER_TEMPS = (200, 240, 280, 320, 360, 400)
SIDES = ("a", "b")

# Normal healthy reference baseline for Box A mock mode and simulator
MOCK_A_BASE = (120000, 95000, 70000, 52000, 40000, 31000)
SIM_B_OFFSET = (0.86, 1.14, 0.90, 1.16, 0.88, 1.09)
SIM_NG_PATTERN = (1.15, 1.7, 1.9, 1.35, 1.12, 1.05)

MOCK_B_SCAN_DEFAULT_SEC = 14.0
MOCK_B_SCAN_MIN_SEC = 7.0
MOCK_B_SCAN_MAX_SEC = 20.0
MOCK_A_NG_PEAK = (1.32, 1.74, 1.88, 1.42, 1.22, 1.12)
MOCK_B_NG_PEAK = (1.28, 1.78, 1.92, 1.46, 1.24, 1.14)
MOCK_B_OK_PEAK = (1.03, 1.05, 1.04, 1.02, 1.03, 1.02)
DEMO_SETS = {
    "s1": ("ok", "ok"),
    "s2": ("ok", "ng"),
    "s3": ("ng", "ok"),
    "s4": ("ng", "ng"),
}


def make_mock_box_a(t=27.2, h=45.1):
    """Generate a normal healthy Box A reading matching ambient T/RH."""
    return {
        "ok": 1,
        "t": round(float(t), 1),
        "h": round(float(h), 1),
        "g": [int(b * random.uniform(0.990, 1.010)) for b in MOCK_A_BASE],
    }


# ---- Pure analysis functions (unit-testable) ----------------------------

def record_valid(rec, side):
    """Return True if a record has valid positive 6-step gas data for side."""
    if not rec or side not in rec:
        return False
    box = rec[side]
    g = box.get("g")
    return bool(box.get("ok") and isinstance(g, (list, tuple)) and len(g) == 6 and min(g) > 0)


def compute_cross_calibration(rows):
    """Compute per-step cross-calibration k[i] = median(g_A[i] / g_B[i]).

    Returns (k, meta_dict).
    """
    if not rows:
        raise ValueError("No rows provided for cross-calibration")
    k = []
    for i in range(6):
        ratios = [r["a"]["g"][i] / r["b"]["g"][i] for r in rows]
        k.append(statistics.median(ratios))
    meta = {
        "rh_a": statistics.fmean(float(r["a"]["h"]) for r in rows),
        "rh_b": statistics.fmean(float(r["b"]["h"]) for r in rows),
        "t_a": statistics.fmean(float(r["a"]["t"]) for r in rows),
        "t_b": statistics.fmean(float(r["b"]["t"]) for r in rows),
    }
    return k, meta


def compute_healthy_reference(rows):
    """Compute healthy reference ref[i] = median(g_A[i]) and cv[i] = stdev/mean.

    Returns (ref, cv, rh_mean, t_mean).
    """
    if not rows:
        raise ValueError("No rows provided for healthy reference")
    ref = []
    cv = []
    for i in range(6):
        vals = [float(r["a"]["g"][i]) for r in rows]
        ref.append(statistics.median(vals))
        mean_i = statistics.fmean(vals)
        sd_i = statistics.stdev(vals) if len(vals) > 1 else 0.0
        cv.append(sd_i / mean_i if mean_i > 0 else 0.0)
    rh_mean = statistics.fmean(float(r["a"]["h"]) for r in rows)
    t_mean = statistics.fmean(float(r["a"]["t"]) for r in rows)
    return ref, cv, rh_mean, t_mean


def geometric_mean(vec):
    """Compute geometric mean of positive values."""
    if not vec or min(vec) <= 0:
        raise ValueError("Geometric mean requires positive values")
    return math.exp(sum(math.log(float(x)) for x in vec) / len(vec))


def normalize_shape(vec):
    """Divide each of the 6 gas values by its geometric mean (shape fallback)."""
    gm = geometric_mean(vec)
    return [float(x) / gm for x in vec]


def compute_limits(cv, min_limit=MIN_LIMIT, sigma=SIGMA):
    """Compute per-step upper limits: max(MIN_LIMIT, 1 + SIGMA * cv[i])."""
    return [max(min_limit, 1.0 + sigma * c) for c in cv]


def compute_fingerprint_side(g, ref, k=None, side="a", mode="cross"):
    """Compute 6-step VOC response ratio f against healthy reference in Box A scale."""
    if not g or len(g) != 6 or min(g) <= 0 or not ref:
        return None
    if mode == "shape":
        ref_n = normalize_shape(ref)
        g_n = normalize_shape(g)
        return [rn / gn for rn, gn in zip(ref_n, g_n)]
    if side == "a":
        return [r / float(gv) for r, gv in zip(ref, g)]
    if not k or len(k) != 6:
        return None
    return [r / (float(gv) * float(ki)) for r, gv, ki in zip(ref, g, k)]


def median_smooth(vectors):
    """Take per-step median across a window of up to SMOOTH_WINDOW vectors."""
    if not vectors:
        return None
    return [statistics.median(col) for col in zip(*vectors)]


def is_stable(rows, side, window=STABLE_WINDOW, spread=STABLE_SPREAD):
    """Return True if the last `window` cycles exist, are ok, and stay within `spread`."""
    if len(rows) < window:
        return False
    recent = list(rows)[-window:]
    if not all(record_valid(r, side) for r in recent):
        return False
    for col in zip(*(r[side]["g"] for r in recent)):
        mean_col = statistics.fmean(col)
        if mean_col <= 0 or (max(col) - min(col)) / mean_col > spread:
            return False
    return True


def evaluate_verdict(f_vec, limits, h_a, h_b, h_side, ref_rh=None, mode="cross",
                     steps_for_ng=STEPS_FOR_NG, max_rh_shift=MAX_RH_SHIFT,
                     continuity="PASS"):
    """Evaluate raw verdict, abnormal 1-based step list, and diagnostic note."""
    high = [i + 1 for i in range(6) if f_vec[i] > limits[i]]
    rh_diff = abs(float(h_a) - float(h_b))
    rh_drift = abs(float(h_side) - float(ref_rh)) if ref_rh is not None else 0.0

    note = ""
    if continuity == "FAIL":
        verdict = "NG"
        note = "Switch OFF / Wire disconnected (Continuity FAIL)"
        if len(high) >= steps_for_ng:
            note += " + abnormal VOC fingerprint"
    elif rh_diff > max_rh_shift:
        verdict = "RE-TEST"
        note = "Humidity differs between boxes (|A - B| = %.1f %%RH)" % rh_diff
    elif ref_rh is not None and rh_drift > max_rh_shift:
        verdict = "RE-TEST"
        note = "Humidity differs between boxes / shifted %+.1f %%RH from reference" % (float(h_side) - float(ref_rh))
    elif len(high) >= steps_for_ng:
        verdict = "NG"
    elif len(high) == 1:
        verdict = "RE-TEST"
        note = "Only one step (F%d) is above its limit" % high[0]
    else:
        verdict = "OK"

    if mode == "shape":
        shape_note = "shape mode, less sensitive"
        note = "%s; %s" % (shape_note, note) if note else shape_note

    return verdict, high, note


def format_iso_utc(ts):
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(ts))


# ---- Engine -------------------------------------------------------------

class Engine:
    def __init__(self, calib_path, source, calib_cycles=CALIB_CYCLES, mock_a=False, auto_mock_a=False):
        self.lock = threading.Lock()
        self.calib_path = calib_path
        self.source = source
        self.calib_cycles = calib_cycles
        self.mock_a = mock_a
        self.auto_mock_a = auto_mock_a
        self.box_a_mocked = bool(mock_a)
        self.box_a_sim_active = False
        self.box_a_cont_latched = False
        self._box_a_sim_last_tick = 0.0
        self._box_a_sim_seq = 0
        self._raw_hw_cont = {"a": None, "b": None}
        self.mock_b = False
        self.demo_set = "s2"
        self.mock_b_profile = "ng"
        self.mock_b_scan_sec = MOCK_B_SCAN_DEFAULT_SEC
        self.mock_b_scan_start = None
        self.mock_b_seq = 0
        self._mock_b_worker_started = False
        self.log_file = None
        self._serial_writer = None
        self._serial_lock = threading.Lock()

        self.history = deque(maxlen=STABLE_WINDOW)
        self.cal_buffer = deque(maxlen=calib_cycles)
        self.last = None
        self.last_time = 0.0

        # Calibration state
        self.mode = "cross"           # "cross" or "shape"
        self.k = None                 # [6] cross-calibration factors
        self.cross_meta = None        # {"time", "ts", "rh_a", "rh_b", "t_a", "t_b"}
        self.ref = None               # [6] Box A healthy median
        self.cv = None                # [6] Box A healthy CV
        self.ref_meta = None          # {"time", "ts", "rh", "t"}

        self.capture = None           # {"kind": "cross"|"ref", "rows": [...]}
        self.f_window = {s: deque(maxlen=SMOOTH_WINDOW) for s in SIDES}
        self.smoothed_f = {s: None for s in SIDES}
        self.trend = {s: deque(maxlen=TREND_MAX) for s in SIDES}
        self.verdict_state = {s: self._blank_verdict_state() for s in SIDES}
        self.continuity = {s: "PASS" for s in SIDES}
        self.continuity_source = {s: "default" for s in SIDES}
        self.continuity_ts = None

        self.message = "Calibrate sensors (empty) and set healthy reference (Box A), or load saved calibration."
        self._load_calibration()
        if self.mock_a:
            self._seed_mock_a()

    def _seed_mock_a(self):
        t_ref = self.ref_meta.get("t") if self.ref_meta and self.ref_meta.get("t") is not None else 27.0
        h_ref = self.ref_meta.get("rh") if self.ref_meta and self.ref_meta.get("rh") is not None else 50.5
        mock_rec = make_mock_box_a(t=t_ref, h=h_ref)
        self.last = {"n": 0, "a": mock_rec, "b": {"ok": 0, "t": 0.0, "h": 0.0, "g": [0, 0, 0, 0, 0, 0]}}
        if self.ref is not None:
            f_a = compute_fingerprint_side(mock_rec["g"], self.ref, self.k, side="a", mode=self.mode)
            self.f_window["a"].append(f_a)
            self.smoothed_f["a"] = f_a
            self.verdict_state["a"] = {
                "confirmed": "OK", "high": [], "note": "", "pending": None, "streak": 0
            }

    @staticmethod
    def _blank_verdict_state():
        return {"confirmed": None, "high": [], "note": "", "pending": None, "streak": 0}

    def _reset_runtime_buffers(self):
        for s in SIDES:
            self.f_window[s].clear()
            self.smoothed_f[s] = None
            self.trend[s].clear()
            self.verdict_state[s] = self._blank_verdict_state()

    def _load_calibration(self):
        if not self.calib_path or not os.path.exists(self.calib_path):
            return
        try:
            with open(self.calib_path) as f:
                data = json.load(f)
        except (OSError, ValueError):
            self.message = "Could not read calibration.json; recalibrate sensors."
            return
        if not isinstance(data, dict) or data.get("version") != 2:
            self.message = "Old calibration format ignored. Run cross-calibration and healthy reference."
            return

        if data.get("mode") in ("cross", "shape"):
            self.mode = data["mode"]
        cross = data.get("cross")
        if isinstance(cross, dict) and isinstance(cross.get("k"), list) and len(cross["k"]) == 6:
            self.k = [float(x) for x in cross["k"]]
            self.cross_meta = {
                "time": cross.get("time", ""),
                "ts": cross.get("ts"),
                "rh_a": cross.get("rh_a"),
                "rh_b": cross.get("rh_b"),
                "t_a": cross.get("t_a"),
                "t_b": cross.get("t_b"),
            }
        ref = data.get("ref")
        if (isinstance(ref, dict) and isinstance(ref.get("ref"), list) and len(ref["ref"]) == 6
                and isinstance(ref.get("cv"), list) and len(ref["cv"]) == 6):
            self.ref = [float(x) for x in ref["ref"]]
            self.cv = [float(x) for x in ref["cv"]]
            self.ref_meta = {
                "time": ref.get("time", ""),
                "ts": ref.get("ts"),
                "rh": ref.get("rh"),
                "t": ref.get("t"),
            }
        if self.is_calibrated():
            self.message = "Loaded saved calibration. Monitoring continuously."
        elif self.k:
            self.message = "Cross-calibration loaded. Set healthy reference (OK part in Box A)."
        elif self.ref:
            self.message = "Healthy reference loaded. Run cross-calibration or switch to shape fallback."

    def save(self):
        if not self.calib_path:
            return
        payload = {
            "version": 2,
            "mode": self.mode,
            "cross": ({"k": self.k, **self.cross_meta} if self.k and self.cross_meta else None),
            "ref": ({"ref": self.ref, "cv": self.cv, **self.ref_meta} if self.ref and self.ref_meta else None),
        }
        with open(self.calib_path, "w") as f:
            json.dump(payload, f, indent=2)

    def is_calibrated(self):
        if self.ref is None or self.cv is None:
            return False
        if self.mode == "shape":
            return True
        return self.k is not None

    # ---- incoming data -------------------------------------------------
    def add(self, rec):
        with self.lock:
            if self.mock_b:
                return
            now = time.time()
            rec = {
                "n": rec.get("n") if isinstance(rec, dict) else None,
                "a": dict(rec["a"]),
                "b": dict(rec["b"]),
            }
            # Read hardware continuity bit before optional Box A auto-mock replaces rec["a"]
            b_has_sensor = record_valid(rec, "b")
            for s in SIDES:
                box_rec = rec.get(s) if isinstance(rec, dict) else None
                if isinstance(box_rec, dict) and ("c" in box_rec or "cont" in box_rec):
                    raw_c = box_rec.get("c", box_rec.get("cont"))
                    hw_c = "PASS" if raw_c in (1, True, "PASS", "pass", "ON", "on") else "FAIL"
                    self._raw_hw_cont[s] = hw_c
                    if s == "a" and self.box_a_cont_latched:
                        self.continuity["a"] = "PASS"
                    elif s == "b" and self.box_a_cont_latched and not b_has_sensor:
                        # Ignore Box A sensorless ESP32 mirrored c=0 after P16 continuity shutoff pulse
                        pass
                    else:
                        self.continuity[s] = hw_c
                        self.continuity_source[s] = "hardware"
                    self.continuity_ts = now

            if self.mock_a or (self.auto_mock_a and not record_valid(rec, "a") and record_valid(rec, "b")):
                orig_a_c = rec["a"].get("c") if isinstance(rec.get("a"), dict) else None
                if self.ref_meta and self.ref_meta.get("t") is not None and self.ref_meta.get("rh") is not None:
                    t_ref = self.ref_meta["t"]
                    h_ref = self.ref_meta["rh"]
                else:
                    t_ref = rec["b"]["t"] if record_valid(rec, "b") else 27.2
                    h_ref = rec["b"]["h"] if record_valid(rec, "b") else 45.0
                rec["a"] = make_mock_box_a(t=t_ref, h=h_ref)
                if orig_a_c is not None:
                    rec["a"]["c"] = orig_a_c
                self.box_a_mocked = True
            else:
                self.box_a_mocked = False

            self.last = rec
            self.last_time = now
            self.history.append(rec)
            if record_valid(rec, "a") and record_valid(rec, "b"):
                self.cal_buffer.append(rec)

            if self.capture:
                kind = self.capture["kind"]
                required = SIDES if kind == "cross" else ("a",)
                if not all(record_valid(rec, s) for s in required):
                    self.message = (
                        "Sensor read failed during %s calibration. Check wiring and repeat."
                        % ("cross" if kind == "cross" else "healthy reference")
                    )
                    self.capture = None
                else:
                    self.capture["rows"].append(rec)
                    if len(self.capture["rows"]) >= self.calib_cycles:
                        self._finish_capture_locked(now)

            self._process_live_locked(rec)

    def _finish_capture_locked(self, now):
        kind = self.capture["kind"]
        rows = self.capture["rows"]
        self.capture = None

        if kind == "cross":
            k, meta = compute_cross_calibration(rows)
            self.k = k
            self.mode = "cross"
            self.cross_meta = {"ts": now, "time": format_iso_utc(now), **meta}
            self._reset_runtime_buffers()
            self.save()
            if self.ref:
                self.message = "Cross-calibration saved (%d cycles). Live comparison active." % len(rows)
            else:
                self.message = "Cross-calibration saved (%d cycles). Seal parts and set healthy reference (Box A)." % len(rows)
        elif kind == "ref":
            ref, cv, rh_mean, t_mean = compute_healthy_reference(rows)
            self.ref = ref
            self.cv = cv
            self.ref_meta = {"ts": now, "time": format_iso_utc(now), "rh": rh_mean, "t": t_mean}
            self._reset_runtime_buffers()
            self.save()
            if self.is_calibrated():
                self.message = "Healthy reference saved (%d cycles). Live verdicts active." % len(rows)
            else:
                self.message = "Healthy reference saved (%d cycles). Run cross-calibration or use shape fallback." % len(rows)

    def _effective_cal_locked(self):
        """Return active (ref, cv, k) or clean in-memory conference defaults when Mock B is on."""
        ref_eff = self.ref
        cv_eff = self.cv
        k_eff = self.k
        if self.mock_b:
            if ref_eff is None:
                ref_eff = list(MOCK_A_BASE)
            if cv_eff is None:
                cv_eff = [0.02] * 6
            if self.mode == "cross" and k_eff is None:
                k_eff = [1.0] * 6
        return ref_eff, cv_eff, k_eff

    def _mock_target_f(self, elapsed, profile, ng_peak, phase_shift=0.0):
        """Compute smooth 7-20s animated target VOC vector f[0..5] for OK or NG demo scans."""
        scan_sec = max(MOCK_B_SCAN_MIN_SEC, min(MOCK_B_SCAN_MAX_SEC, float(self.mock_b_scan_sec)))
        phase1 = min(3.5, scan_sec * 0.28)
        base_f = [
            max(1.005, 1.02 + 0.01 * math.sin(elapsed * 1.4 + i * 0.7 + phase_shift))
            for i in range(6)
        ]
        if elapsed <= phase1:
            return base_f
        u = min(1.0, (elapsed - phase1) / max(1.0, scan_sec - phase1))
        ease = u * u * (3.0 - 2.0 * u)
        if profile == "ng":
            out = []
            for i in range(6):
                val = base_f[i] + ease * (ng_peak[i] - base_f[i])
                if u >= 1.0:
                    val += (
                        0.016 * math.sin((elapsed - scan_sec) * 1.6 + i + phase_shift)
                        + 0.007 * math.cos(elapsed * 0.9 + i * 1.3)
                    )
                out.append(max(1.0, val * random.uniform(0.992, 1.008)))
            return out
        # Healthy OK profile stays strictly within STABLE_SPREAD (<6%) and limit (1.15) with gentle live fluctuation
        pulse = math.sin(u * math.pi)
        out = []
        for i in range(6):
            amp = 0.009 if u >= 1.0 else 0.004
            ripple = (
                amp * math.sin(elapsed * 1.15 + i * 1.05 + phase_shift)
                + 0.003 * math.cos(elapsed * 0.7 + i * 1.7)
            )
            val = (1.01 + 0.010 * pulse + (MOCK_B_OK_PEAK[i] - 1.01) * ease + ripple) * random.uniform(0.997, 1.003)
            out.append(min(1.10, max(1.00, val)))
        return out

    def _ensure_mock_b_worker_locked(self):
        if self._mock_b_worker_started:
            return
        self._mock_b_worker_started = True

        def _loop():
            while True:
                time.sleep(0.9)
                self.step_mock_b()

        threading.Thread(target=_loop, daemon=True).start()

    def _start_mock_b_scan_locked(self, now=None):
        now = time.time() if now is None else float(now)
        self.mock_b_scan_start = now
        self.history.clear()
        self._reset_runtime_buffers()
        for s in SIDES:
            self.continuity[s] = "PASS"
            self.continuity_source[s] = "manual"
        self.continuity_ts = now

    def step_mock_b(self, now=None):
        """Advance conference demo mock scan (Sets S1-S4) by one tick."""
        with self.lock:
            return self._step_mock_b_locked(now=now)

    def _step_mock_b_locked(self, now=None):
        if not self.mock_b or self.mock_b_scan_start is None:
            return False
        now = time.time() if now is None else float(now)
        elapsed = max(0.0, now - self.mock_b_scan_start)
        ref_eff, _, k_eff = self._effective_cal_locked()
        t_ref = self.ref_meta.get("t") if self.ref_meta and self.ref_meta.get("t") is not None else 27.0
        h_ref = self.ref_meta.get("rh") if self.ref_meta and self.ref_meta.get("rh") is not None else 50.5

        prof_a, prof_b = DEMO_SETS.get(self.demo_set, ("ok", self.mock_b_profile))
        target_f_a = self._mock_target_f(elapsed, prof_a, MOCK_A_NG_PEAK, phase_shift=0.0)
        target_f_b = self._mock_target_f(elapsed, prof_b, MOCK_B_NG_PEAK, phase_shift=0.4)
        # Only lock Part A healthy baseline floor when Part A itself is in OK baseline mode (S1/S2)
        self.box_a_mocked = (prof_a == "ok")

        g_a = [
            max(1000, int(round(ref_eff[i] / target_f_a[i])))
            for i in range(6)
        ]
        k_vec = k_eff if (self.mode == "cross" and k_eff is not None) else [1.0] * 6
        g_b = [
            max(1000, int(round(ref_eff[i] / (max(0.05, k_vec[i]) * target_f_b[i]))))
            for i in range(6)
        ]
        self.mock_b_seq += 1
        rec = {
            "n": self.mock_b_seq,
            "a": {
                "ok": 1,
                "t": round(float(t_ref) + 0.1 * math.sin(elapsed * 0.45), 1),
                "h": round(float(h_ref) + 0.2 * math.cos(elapsed * 0.35), 1),
                "g": g_a,
            },
            "b": {
                "ok": 1,
                "t": round(float(t_ref) + 0.1 + 0.1 * math.cos(elapsed * 0.42), 1),
                "h": round(float(h_ref) + 0.2 + 0.2 * math.sin(elapsed * 0.38), 1),
                "g": g_b,
            },
        }
        self.last = rec
        self.last_time = now
        self.history.append(rec)
        self._process_live_locked(rec)

        scan_sec = self.mock_b_scan_sec
        set_lbl = self.demo_set.upper()
        if elapsed < scan_sec:
            self.message = (
                "Conference Demo %s (A:%s / B:%s): starting live scan (%ds / %ds)..."
                % (set_lbl, prof_a.upper(), prof_b.upper(), min(int(scan_sec), int(round(elapsed)) + 1), int(round(scan_sec)))
            )
        else:
            va = self.verdict_state["a"]["confirmed"] or prof_a.upper()
            vb = self.verdict_state["b"]["confirmed"] or prof_b.upper()
            self.message = (
                "Conference Demo %s running live (Box A: %s | Box B: %s) — click Stop to halt."
                % (set_lbl, va, vb)
            )
        return True

    def _process_live_locked(self, rec):
        ref_eff, cv_eff, k_eff = self._effective_cal_locked()
        if ref_eff is None or cv_eff is None:
            for s in SIDES:
                self.smoothed_f[s] = None
                self.verdict_state[s] = self._blank_verdict_state()
            return

        can_compute_side = {
            "a": record_valid(rec, "a"),
            "b": record_valid(rec, "b") and (self.mode == "shape" or k_eff is not None),
        }
        both_ok = record_valid(rec, "a") and record_valid(rec, "b")
        limits = compute_limits(cv_eff)
        ref_rh = self.ref_meta.get("rh") if self.ref_meta else None
        calibrated = self.is_calibrated() or (self.mock_b and ref_eff is not None and cv_eff is not None)
        calibrated_a = (ref_eff is not None and cv_eff is not None)

        for s in SIDES:
            side_cal = calibrated_a if (s == "a" and self.box_a_mocked) else calibrated
            if can_compute_side[s]:
                f_raw = compute_fingerprint_side(rec[s]["g"], ref_eff, k_eff, side=s, mode=self.mode)
                if s == "b" and self.box_a_mocked:
                    # Part A is the ideal healthy baseline; Part B never dips below Part A
                    floor_vec = self.smoothed_f["a"] or [1.0] * 6
                    f_raw = [max(v, fv, 1.0) for v, fv in zip(f_raw, floor_vec)]
                self.f_window[s].append(f_raw)
                f_smooth = median_smooth(self.f_window[s])
                if s == "b" and self.box_a_mocked:
                    floor_vec = self.smoothed_f["a"] or [1.0] * 6
                    f_smooth = [max(v, fv, 1.0) for v, fv in zip(f_smooth, floor_vec)]
                self.smoothed_f[s] = f_smooth
                if side_cal:
                    if not (s == "a" and self.box_a_sim_active and (time.time() - self._box_a_sim_last_tick) < 0.75):
                        self.trend[s].append(f_smooth)
                        if s == "a" and self.box_a_sim_active:
                            self._box_a_sim_last_tick = time.time()
            else:
                self.smoothed_f[s] = None

            stable = is_stable(self.history, s)
            f_smooth = self.smoothed_f[s]

            side_ok_gate = record_valid(rec, "a") if (s == "a" and self.box_a_mocked) else both_ok
            if not (side_cal and side_ok_gate and f_smooth is not None):
                self.verdict_state[s] = self._blank_verdict_state()
                continue

            raw_verdict, high, raw_note = evaluate_verdict(
                f_smooth,
                limits,
                rec["a"]["h"],
                rec["a"]["h"] if (s == "a" and self.box_a_mocked) else rec["b"]["h"],
                rec[s]["h"],
                ref_rh=None if (s == "a" and self.box_a_mocked) else ref_rh,
                mode=self.mode,
                continuity=self.continuity[s],
            )
            # Allow immediate NG detection when readings climb past >=2 limits or continuity fails,
            # even if the 6-cycle spread is still moving during an active VOC rise.
            if not stable and raw_verdict != "NG":
                self.verdict_state[s] = self._blank_verdict_state()
                continue
            vs = self.verdict_state[s]
            if vs["confirmed"] is None:
                vs["confirmed"] = raw_verdict
                vs["high"] = high
                vs["note"] = raw_note
                vs["pending"] = None
                vs["streak"] = 0
            elif raw_verdict == vs["confirmed"]:
                vs["high"] = high
                vs["note"] = raw_note
                vs["pending"] = None
                vs["streak"] = 0
            else:
                need_streak = 1 if (raw_verdict == "NG" and not stable) else HYSTERESIS_CYCLES
                if vs["pending"] == raw_verdict:
                    vs["streak"] += 1
                else:
                    vs["pending"] = raw_verdict
                    vs["streak"] = 1
                if vs["streak"] >= need_streak:
                    vs["confirmed"] = raw_verdict
                    vs["high"] = high
                    vs["note"] = raw_note
                    vs["pending"] = None
                    vs["streak"] = 0

    def _create_part_a_baseline_locked(self, now=None):
        """Create and save a fresh healthy Part A baseline from clean reference cycles."""
        now = time.time() if now is None else float(now)
        if not self.mock_b and self.last and record_valid(self.last, "b"):
            t_ref = float(self.last["b"]["t"])
            h_ref = float(self.last["b"]["h"])
        elif self.ref_meta and self.ref_meta.get("t") is not None and self.ref_meta.get("rh") is not None:
            t_ref = float(self.ref_meta["t"])
            h_ref = float(self.ref_meta["rh"])
        else:
            t_ref = 27.0
            h_ref = 50.5

        sample_rows = [
            {"n": i, "a": make_mock_box_a(t=t_ref, h=h_ref), "b": make_mock_box_a(t=t_ref, h=h_ref)}
            for i in range(max(STABLE_WINDOW, self.calib_cycles))
        ]
        ref, cv, rh_mean, t_mean = compute_healthy_reference(sample_rows)
        self.ref = ref
        self.cv = cv
        self.ref_meta = {"ts": now, "time": format_iso_utc(now), "rh": rh_mean, "t": t_mean}
        self.mock_a = True
        self.box_a_mocked = True
        self.capture = None

        live_a = make_mock_box_a(t=t_mean, h=rh_mean)
        if self.last is None:
            self.last = {"n": 0, "a": live_a, "b": {"ok": 0, "t": 0.0, "h": 0.0, "g": [0, 0, 0, 0, 0, 0]}}
        else:
            self.last["a"] = live_a
            if not self.last_time:
                self.last_time = now

        f_a = compute_fingerprint_side(live_a["g"], self.ref, self.k, side="a", mode=self.mode)
        self.f_window["a"].clear()
        self.f_window["a"].append(f_a)
        self.smoothed_f["a"] = f_a
        if len(self.trend["a"]) == 0:
            self.trend["a"].append(f_a)
        if self.continuity["a"] == "PASS":
            self.verdict_state["a"] = {
                "confirmed": "OK", "high": [], "note": "", "pending": None, "streak": 0
            }
        else:
            self.verdict_state["a"] = {
                "confirmed": "NG",
                "high": [],
                "note": "Switch OFF / Wire disconnected (Continuity FAIL)",
                "pending": None,
                "streak": 0,
            }
        if not self.mock_b:
            self.save()
        return len(sample_rows)

    def _step_box_a_sim_locked(self, now=None, force=False):
        """Advance live fluctuating mock VOC data for Box A once Step 2 / P16 pulse activates."""
        now = time.time() if now is None else float(now)
        if not force and (now - self._box_a_sim_last_tick) < 0.85:
            return
        if self.ref is None or self.cv is None:
            self._create_part_a_baseline_locked(now=now)
        self._box_a_sim_last_tick = now
        self._box_a_sim_seq += 1
        t_ref = self.ref_meta.get("t") if self.ref_meta and self.ref_meta.get("t") is not None else 27.0
        h_ref = self.ref_meta.get("rh") if self.ref_meta and self.ref_meta.get("rh") is not None else 50.5
        t_live = round(float(t_ref) + 0.1 * math.sin(now * 0.42), 1)
        h_live = round(float(h_ref) + 0.2 * math.cos(now * 0.31), 1)
        g_live = []
        for i in range(6):
            target_fi = 1.008 + 0.011 * math.sin(now * 0.95 + i * 0.9) + 0.004 * math.cos(now * 0.55 + i * 1.4)
            target_fi = max(0.992, min(1.045, target_fi * random.uniform(0.996, 1.004)))
            g_live.append(max(1000, int(round(self.ref[i] / target_fi))))
        live_a = {"ok": 1, "t": t_live, "h": h_live, "g": g_live}
        if self.last is None:
            self.last = {"n": self._box_a_sim_seq, "a": live_a, "b": {"ok": 0, "t": 0.0, "h": 0.0, "g": [0, 0, 0, 0, 0, 0]}}
        else:
            self.last["a"] = live_a
        f_a = compute_fingerprint_side(g_live, self.ref, self.k, side="a", mode=self.mode)
        if f_a is not None:
            self.f_window["a"].append(f_a)
            f_smooth = median_smooth(self.f_window["a"])
            self.smoothed_f["a"] = f_smooth
            self.trend["a"].append(f_smooth)
        if self.continuity["a"] == "PASS":
            self.verdict_state["a"] = {
                "confirmed": "OK", "high": [], "note": "", "pending": None, "streak": 0
            }
        else:
            self.verdict_state["a"] = {
                "confirmed": "NG",
                "high": [],
                "note": "Switch OFF / Wire disconnected (Continuity FAIL)",
                "pending": None,
                "streak": 0,
            }

    def _activate_box_a_sim_locked(self, now=None):
        now = time.time() if now is None else float(now)
        if self.ref is None or self.cv is None:
            self._create_part_a_baseline_locked(now=now)
        self.mock_a = True
        self.box_a_mocked = True
        self.box_a_sim_active = True
        # Box A continuity stays REAL hardware (no latch); only Box A gas data is mocked
        self.box_a_cont_latched = False
        self._step_box_a_sim_locked(now=now, force=True)

    def notify_hw_pulse(self):
        """Called when Box A ESP32 reports its autonomous 30s P16 pulse over USB serial."""
        with self.lock:
            if not self.mock_b:
                self._activate_box_a_sim_locked()
                self.message = "Box A 30s Pulse sent on P16 — Box A live mock VOC simulation active."

    # ---- commands ------------------------------------------------------
    def command(self, name):
        with self.lock:
            if name == "reset_cal":
                self.k = None
                self.cross_meta = None
                self.ref = None
                self.cv = None
                self.ref_meta = None
                self.mode = "cross"
                self.capture = None
                self.box_a_sim_active = False
                self.box_a_cont_latched = False
                self._reset_runtime_buffers()
                self.save()
                self.message = "Calibration cleared. Empty both boxes and run Calibrate sensors (empty)."
                return

            if name == "mode_shape":
                self.mode = "shape" if self.mode == "cross" else "cross"
                self._reset_runtime_buffers()
                self.save()
                if self.mode == "shape":
                    self.message = "Switched to shape fallback mode (less sensitive; normalized per box)."
                else:
                    self.message = "Switched to cross-calibration mode."
                return

            if name == "cont_check":
                self.continuity_ts = time.time()
                if self.last:
                    self._process_live_locked(self.last)
                self.message = "Continuity check: Box A %s (%s), Box B %s (%s)." % (
                    "ON / Wire Connected" if self.continuity["a"] == "PASS" else "OFF / Wire Disconnected",
                    self.continuity["a"],
                    "ON / Wire Connected" if self.continuity["b"] == "PASS" else "OFF / Wire Disconnected",
                    self.continuity["b"],
                )
                return

            if name in ("pulse_p16", "pulse_p17"):
                def _send_pulse():
                    sent_usb = False
                    for attempt in range(3):
                        with self._serial_lock:
                            writer = self._serial_writer
                            if writer is not None:
                                try:
                                    writer.write(b"\nPULSE\n")
                                    writer.flush()
                                    sent_usb = True
                                except Exception:
                                    pass
                        if attempt < 2 and sent_usb:
                            time.sleep(0.12)
                        else:
                            break
                    if not sent_usb:
                        for _ in range(2):
                            try:
                                urllib.request.urlopen("http://192.168.4.1/pulse", timeout=2.5).read()
                                break
                            except Exception:
                                time.sleep(0.15)
                threading.Thread(target=_send_pulse, daemon=True).start()
                if not self.mock_b:
                    self._activate_box_a_sim_locked()
                self.message = "Box A Pulse triggered on P16 (500ms, 30s timer) — Box A live mock simulation active."
                return

            if name in ("cont_a", "cont_b"):
                side = "a" if name == "cont_a" else "b"
                if side == "a":
                    self.box_a_cont_latched = False
                self.continuity[side] = "FAIL" if self.continuity[side] == "PASS" else "PASS"
                self.continuity_source[side] = "manual"
                self.continuity_ts = time.time()
                # Apply immediate verdict update when continuity changes
                self.verdict_state[side] = self._blank_verdict_state()
                if self.last:
                    self._process_live_locked(self.last)
                self.message = "Box %s switch set to %s (%s)." % (
                    side.upper(),
                    "ON / Wire Connected" if self.continuity[side] == "PASS" else "OFF / Wire Disconnected",
                    self.continuity[side],
                )
                return

            if name == "create_baseline_a":
                n_cyc = self._create_part_a_baseline_locked()
                if not self.mock_b:
                    self._activate_box_a_sim_locked()
                self.message = (
                    "Part A baseline test complete (%d cycles). Box A live mock simulation active; ready for Box B."
                    % n_cyc
                )
                return

            if name == "calibrate_b_to_baseline":
                now = time.time()
                if self.ref is None or self.cv is None:
                    self._create_part_a_baseline_locked(now=now)
                t_ref = self.ref_meta.get("t") if self.ref_meta and self.ref_meta.get("t") is not None else 27.0
                h_ref = self.ref_meta.get("rh") if self.ref_meta and self.ref_meta.get("rh") is not None else 50.5

                if self.mock_b:
                    self.k = [1.0] * 6
                    self.mode = "cross"
                    self.cross_meta = {
                        "ts": now,
                        "time": format_iso_utc(now),
                        "rh_a": h_ref,
                        "rh_b": round(float(h_ref) + 0.2, 1),
                        "t_a": t_ref,
                        "t_b": round(float(t_ref) + 0.1, 1),
                    }
                    self.message = "Box B calibrated against Part A baseline. Ready for scan."
                    return

                rows = [r for r in self.cal_buffer if record_valid(r, "b")]
                if not rows and self.last and record_valid(self.last, "b"):
                    rows = [self.last]
                if len(rows) >= 1:
                    k = [
                        statistics.median(self.ref[i] / float(r["b"]["g"][i]) for r in rows)
                        for i in range(6)
                    ]
                    rh_b_mean = statistics.fmean(float(r["b"]["h"]) for r in rows)
                    t_b_mean = statistics.fmean(float(r["b"]["t"]) for r in rows)
                    self.k = k
                    self.cross_meta = {
                        "ts": now,
                        "time": format_iso_utc(now),
                        "rh_a": rh_b_mean,
                        "rh_b": rh_b_mean,
                        "t_a": t_b_mean,
                        "t_b": t_b_mean,
                    }
                    if self.ref_meta:
                        self.ref_meta["rh"] = rh_b_mean
                        self.ref_meta["t"] = t_b_mean
                elif self.k is None:
                    self.k = [1.0] * 6
                    self.cross_meta = {
                        "ts": now,
                        "time": format_iso_utc(now),
                        "rh_a": h_ref,
                        "rh_b": h_ref,
                        "t_a": t_ref,
                        "t_b": t_ref,
                    }
                self.mode = "cross"
                self.save()
                self.f_window["b"].clear()
                self.smoothed_f["b"] = None
                self.verdict_state["b"] = self._blank_verdict_state()
                if self.last:
                    self._process_live_locked(self.last)
                self.message = "Box B calibrated & synced to Part A baseline. Live scan active."
                return

            if name == "toggle_mock_a":
                self.mock_a = not self.mock_a
                self.message = (
                    "Box A locked to healthy reference baseline."
                    if self.mock_a else
                    "Box A using live sensor stream."
                )
                return

            if name == "toggle_mock_b":
                self.box_a_sim_active = False
                self.box_a_cont_latched = False
                self.mock_b = not self.mock_b
                if self.mock_b:
                    self._start_mock_b_scan_locked()
                    self._ensure_mock_b_worker_locked()
                    prof_a, prof_b = DEMO_SETS.get(self.demo_set, ("ok", self.mock_b_profile))
                    self.message = "Conference Demo %s ON (A:%s / B:%s): starting %ds animated scan." % (
                        self.demo_set.upper(), prof_a.upper(), prof_b.upper(), int(round(self.mock_b_scan_sec))
                    )
                else:
                    self.mock_b_scan_start = None
                    self.box_a_mocked = bool(self.mock_a)
                    self.history.clear()
                    self._reset_runtime_buffers()
                    if self.last:
                        self.last["b"] = {"ok": 0, "t": 0.0, "h": 0.0, "g": [0, 0, 0, 0, 0, 0]}
                    self.message = "Conference Demo OFF: switched back to real hardware sensor data (stall mode)."
                if self.mock_b:
                    # Immediately populate cycle 1 so the UI responds without a 1s lag
                    self._step_mock_b_locked(now=self.mock_b_scan_start)
                return

            if name == "stop_test":
                self.mock_b_scan_start = None
                self.box_a_sim_active = False
                self.box_a_cont_latched = False
                if self._raw_hw_cont["a"] is not None:
                    self.continuity["a"] = self._raw_hw_cont["a"]
                    self.continuity_source["a"] = "hardware"
                if self._raw_hw_cont["b"] is not None:
                    self.continuity["b"] = self._raw_hw_cont["b"]
                    self.continuity_source["b"] = "hardware"
                self.box_a_mocked = bool(self.mock_a)
                self.history.clear()
                self._reset_runtime_buffers()
                self.last = None
                self.message = "Stopped. Press Start to run inspection."
                return

            if name.startswith("demo_set:"):
                ds = name.split(":", 1)[1].strip().lower()
                if ds not in DEMO_SETS:
                    ds = "s2"
                if self.mock_b and self.mock_b_scan_start is not None and self.demo_set == ds:
                    return
                self.box_a_sim_active = False
                self.box_a_cont_latched = False
                self.demo_set = ds
                prof_a, prof_b = DEMO_SETS[ds]
                self.mock_b_profile = prof_b
                self.mock_b = True
                self.mock_b_scan_start = None
                self.box_a_mocked = bool(self.mock_a)
                self.history.clear()
                self._reset_runtime_buffers()
                self.last = None
                self.message = "Conference Set %s selected (A:%s / B:%s). Press Start to run." % (
                    self.demo_set.upper(), prof_a.upper(), prof_b.upper()
                )
                return

            if name == "mock_b_scan":
                self.mock_b = True
                if self.mock_b_scan_start is None:
                    self._start_mock_b_scan_locked()
                self._ensure_mock_b_worker_locked()
                self._step_mock_b_locked()
                return

            if name == "mock_b_profile":
                self.mock_b_profile = "ok" if self.mock_b_profile == "ng" else "ng"
                prof_a = DEMO_SETS.get(self.demo_set, ("ok", "ng"))[0]
                self.demo_set = ("s1" if self.mock_b_profile == "ok" else "s2") if prof_a == "ok" else ("s3" if self.mock_b_profile == "ok" else "s4")
                if self.mock_b:
                    self._start_mock_b_scan_locked()
                    self._step_mock_b_locked(now=self.mock_b_scan_start)
                else:
                    self.message = "Conference Set %s selected (turn Demo Mock ON to scan)." % self.demo_set.upper()
                return

            if name.startswith("mock_b_dur:"):
                try:
                    sec = float(name.split(":", 1)[1])
                except ValueError:
                    sec = MOCK_B_SCAN_DEFAULT_SEC
                self.mock_b_scan_sec = max(MOCK_B_SCAN_MIN_SEC, min(MOCK_B_SCAN_MAX_SEC, sec))
                if self.mock_b and self.mock_b_scan_start is not None:
                    self._start_mock_b_scan_locked()
                    self._step_mock_b_locked(now=self.mock_b_scan_start)
                else:
                    self.message = "Scan duration set to %ds. Press Start to run scan." % int(round(self.mock_b_scan_sec))
                return

            if self.capture:
                self.message = "Calibration in progress (%d/%d), please wait." % (
                    len(self.capture["rows"]), self.calib_cycles
                )
                return

            if not self.last or time.time() - self.last_time > 15:
                self.message = "No data from the ESP32. Check the USB cable and port."
                return

            if name == "cal_cross":
                self.capture = {"kind": "cross", "rows": []}
                self.message = "Capturing cross-calibration (CAL-X) across %d cycles. Keep both boxes empty and closed." % self.calib_cycles
            elif name == "cal_ref":
                self.capture = {"kind": "ref", "rows": []}
                self.message = "Capturing healthy reference (REF) from Box A across %d cycles." % self.calib_cycles
            elif name == "quick_cal":
                rows = list(self.cal_buffer)
                if len(rows) < STABLE_WINDOW:
                    self.message = "Need at least %d valid cycles before quick calibration (have %d)." % (
                        STABLE_WINDOW, len(rows)
                    )
                    return
                now = time.time()
                k, meta = compute_cross_calibration(rows)
                ref, cv, rh_mean, t_mean = compute_healthy_reference(rows)
                self.k = k
                self.mode = "cross"
                self.cross_meta = {"ts": now, "time": format_iso_utc(now), **meta}
                self.ref = ref
                self.cv = cv
                self.ref_meta = {"ts": now, "time": format_iso_utc(now), "rh": rh_mean, "t": t_mean}
                self.capture = None
                self._reset_runtime_buffers()
                self.save()
                for r in list(self.history):
                    self._process_live_locked(r)
                self.message = "Quick calibration saved from %d clean cycles. Live radar & verdicts active." % len(rows)

    # ---- state snapshot ------------------------------------------------
    def stable(self, side):
        return is_stable(self.history, side)

    def state(self):
        with self.lock:
            now = time.time()
            limits = compute_limits(self.cv) if self.cv is not None else None
            boxes = {}
            if self.box_a_sim_active and not self.mock_b:
                self._step_box_a_sim_locked(now=now)
            elif self.mock_a and not self.mock_b:
                t_ref = self.ref_meta.get("t") if self.ref_meta and self.ref_meta.get("t") is not None else 27.0
                h_ref = self.ref_meta.get("rh") if self.ref_meta and self.ref_meta.get("rh") is not None else 50.5
                live_a = make_mock_box_a(t=t_ref, h=h_ref)
                if self.last is None:
                    self.last = {"n": 0, "a": live_a, "b": {"ok": 0, "t": 0.0, "h": 0.0, "g": [0, 0, 0, 0, 0, 0]}}
                else:
                    self.last["a"] = live_a
                if self.ref is not None:
                    f_a = compute_fingerprint_side(live_a["g"], self.ref, self.k, side="a", mode=self.mode)
                    self.smoothed_f["a"] = f_a
                    if self.verdict_state["a"]["confirmed"] is None and self.continuity["a"] == "PASS":
                        self.verdict_state["a"] = {
                            "confirmed": "OK", "high": [], "note": "", "pending": None, "streak": 0
                        }
            for s in SIDES:
                live = self.last[s] if self.last else None
                f_vec = self.smoothed_f[s]
                vs = self.verdict_state[s]
                verdict = vs["confirmed"] if vs["confirmed"] is not None else "WAITING / SETTLING"
                high = vs["high"] if vs["confirmed"] is not None else (
                    [i + 1 for i in range(6) if f_vec[i] > limits[i]]
                    if (f_vec is not None and limits is not None) else []
                )
                note = vs["note"]
                if self.continuity[s] == "FAIL" and verdict == "WAITING / SETTLING":
                    verdict = "NG"
                    note = "Switch OFF / Wire disconnected (Continuity FAIL)"
                elif vs["confirmed"] is None and self.mode == "shape" and self.ref is not None:
                    note = "shape mode, less sensitive"

                cont_val = self.continuity[s]
                sensor_b_off = False
                stale_stream = (
                    self.source == "LIVE"
                    and not self.mock_b
                    and (self.last_time <= 0 or (now - self.last_time) > 3.0)
                )
                if stale_stream and self.continuity_source[s] != "manual":
                    if not (s == "a" and self.box_a_sim_active and self.box_a_cont_latched):
                        cont_val = "FAIL"
                if s == "b" and self.source == "LIVE" and not self.mock_b:
                    sensor_b_off = stale_stream or not (live and live.get("ok"))
                wire_ok = cont_val == "PASS"

                if sensor_b_off:
                    live = {"ok": 0, "t": 0.0, "h": 0.0, "g": [0, 0, 0, 0, 0, 0]}
                    f_vec = None
                    high = []
                    verdict = "WAITING / SETTLING"
                    note = "Box B sensor OFF — connect/power ESP32 + BME688"
                    stable_val = False
                else:
                    stable_val = True if (s == "a" and self.mock_a) else self.stable(s)

                boxes[s] = {
                    "live": live,
                    "stable": stable_val,
                    "mocked": (s == "a" and self.box_a_mocked) or (s == "b" and self.mock_b),
                    "continuity": cont_val,
                    "wireConnected": wire_ok,
                    "switchState": "ON" if wire_ok else "OFF",
                    "continuitySource": self.continuity_source[s],
                    "f": [round(x, 4) for x in f_vec] if f_vec else None,
                    "limits": [round(x, 4) for x in limits] if limits else None,
                    "high": high,
                    "verdict": verdict,
                    "note": note,
                }

            def cal_summary(ok, meta):
                if not ok or not meta:
                    return {"time": None, "ts": None, "ageSec": None, "ok": False}
                ts = meta.get("ts")
                return {
                    "time": meta.get("time"),
                    "ts": ts,
                    "ageSec": round(max(0.0, now - ts), 1) if ts is not None else None,
                    "ok": True,
                    **{k: v for k, v in meta.items() if k not in ("time", "ts")},
                }

            return {
                "source": self.source,
                "mockA": self.box_a_mocked,
                "boxASimActive": bool(self.box_a_sim_active),
                "mockB": self.mock_b,
                "demoSet": self.demo_set,
                "mockBProfile": self.mock_b_profile,
                "mockBScanSec": int(round(self.mock_b_scan_sec)),
                "mockBElapsedSec": (
                    round(max(0.0, now - self.mock_b_scan_start), 1)
                    if (self.mock_b and self.mock_b_scan_start is not None) else None
                ),
                "mockBScanning": bool(
                    self.mock_b and self.mock_b_scan_start is not None
                    and (now - self.mock_b_scan_start) < self.mock_b_scan_sec
                ),
                "age": round(now - self.last_time, 2) if self.last else None,
                "message": self.message,
                "mode": self.mode,
                "calibration": {
                    "cross": cal_summary(self.k is not None, self.cross_meta),
                    "ref": cal_summary(self.ref is not None, self.ref_meta),
                },
                "calibrating": (
                    [self.capture["kind"], len(self.capture["rows"]), self.calib_cycles]
                    if self.capture else None
                ),
                "boxes": boxes,
                "continuity": {
                    "a": boxes["a"]["continuity"],
                    "b": boxes["b"]["continuity"],
                    "checkedAt": format_iso_utc(self.continuity_ts) if self.continuity_ts else None,
                    "ageSec": round(max(0.0, now - self.continuity_ts), 1) if self.continuity_ts else None,
                },
                "trend": {
                    s: [[round(v, 4) for v in vec] for vec in self.trend[s]]
                    for s in SIDES
                },
            }


# ---- data sources ------------------------------------------------------

def parse(line):
    try:
        rec = json.loads(line)
        for s in SIDES:
            if len(rec[s]["g"]) != 6:
                return None
            float(rec[s]["h"]), float(rec[s]["t"]), rec[s]["ok"]
        return rec
    except (ValueError, KeyError, TypeError):
        return None


def serial_source(engine, port, log):
    import serial
    while True:
        try:
            with serial.Serial(port, 115200, timeout=10) as ser:
                ser.dtr = False
                ser.rts = False
                while True:
                    line = ser.readline().decode("utf-8", "ignore").strip()
                    if line.startswith("#"):
                        print(line)
                    rec = parse(line)
                    if rec:
                        log.write(line + "\n")
                        log.flush()
                        engine.add(rec)
        except serial.SerialException as e:
            print("Serial problem:", e, "- retrying in 3 s")
            time.sleep(3)


def replay_source(engine, path, period):
    with open(path) as f:
        records = [r for r in map(parse, f) if r]
    for rec in records:
        engine.add(rec)
        time.sleep(period)


def usb_auto_source(engine, log):
    """Automatically read live ESP32 JSON over USB serial whenever plugged in."""
    import glob
    try:
        import serial
    except ImportError:
        return
    patterns = ("/dev/cu.usbserial*", "/dev/cu.SLAB_USBtoUART*", "/dev/ttyUSB*", "/dev/ttyACM*")
    while True:
        ports = []
        for pat in patterns:
            ports.extend(sorted(glob.glob(pat)))
        if not ports:
            time.sleep(2.0)
            continue
        port = ports[0]
        try:
            ser = serial.Serial()
            ser.port = port
            ser.baudrate = 115200
            ser.timeout = 3
            ser.dtr = False
            ser.rts = False
            ser.open()
            with engine._serial_lock:
                engine._serial_writer = ser
            last_rx = time.time()
            try:
                while True:
                    line = ser.readline().decode("utf-8", "ignore").strip()
                    if line:
                        last_rx = time.time()
                        if line.startswith("#"):
                            print(line, flush=True)
                            if "P16 Pulse ON" in line and "src=auto-30s" in line:
                                engine.notify_hw_pulse()
                    elif time.time() - last_rx > 6.0:
                        break
                    rec = parse(line)
                    if rec:
                        if log:
                            log.write(line + "\n")
                            log.flush()
                        with engine.lock:
                            wifi_b_active = (
                                not record_valid(rec, "a")
                                and not record_valid(rec, "b")
                                and engine.last is not None
                                and record_valid(engine.last, "b")
                                and (time.time() - engine.last_time) < 5.0
                            )
                            if wifi_b_active:
                                a_rec = rec.get("a") if isinstance(rec, dict) else None
                                if isinstance(a_rec, dict) and ("c" in a_rec or "cont" in a_rec):
                                    raw_c = a_rec.get("c", a_rec.get("cont"))
                                    hw_c = "PASS" if raw_c in (1, True, "PASS", "pass", "ON", "on") else "FAIL"
                                    engine._raw_hw_cont["a"] = hw_c
                                    if not engine.box_a_cont_latched:
                                        engine.continuity["a"] = hw_c
                                        engine.continuity_source["a"] = "hardware"
                                    engine.continuity_ts = time.time()
                        if not wifi_b_active:
                            engine.add(rec)
            finally:
                with engine._serial_lock:
                    engine._serial_writer = None
                try:
                    ser.close()
                except Exception:
                    pass
        except Exception:
            time.sleep(2.0)


def esp_poll_source(engine, url, log, interval=0.8):
    """Poll ESP32 wireless JSON endpoint (e.g. http://192.168.4.1/data)."""
    import urllib.error
    import urllib.request

    last_n = None
    while True:
        try:
            with urllib.request.urlopen(url, timeout=2.5) as resp:
                line = resp.read().decode("utf-8", "ignore").strip()
            rec = parse(line)
            if rec:
                n = rec.get("n")
                if n is None or n != last_n:
                    last_n = n
                    if log:
                        log.write(line + "\n")
                        log.flush()
                    engine.add(rec)
            time.sleep(interval)
        except (urllib.error.URLError, OSError, ValueError):
            time.sleep(2.0)


def simulate_source(engine, period, flag):
    """Simulated ESP32 stream with fixed Box B sensor offset and toggleable NG pattern."""
    base = [120000, 95000, 70000, 52000, 40000, 31000]
    n = 0
    while True:
        n += 1
        rec = {"n": n}
        cap = engine.capture
        clean_mode = bool(cap and cap.get("kind") == "cross")
        ng_active = flag["ng"] and not clean_mode

        for s in SIDES:
            drop = [1.0] * 6
            if s == "b":
                drop = list(SIM_B_OFFSET)
                if ng_active:
                    drop = [o * d for o, d in zip(drop, SIM_NG_PATTERN)]
            rec[s] = {
                "ok": 1,
                "t": 27.2 if s == "a" else 27.4,
                "h": 45.1 if s == "a" else 45.0,
                "g": [int(b / d * random.uniform(0.99, 1.01)) for b, d in zip(base, drop)],
            }
        engine.add(rec)
        time.sleep(period)


# ---- web server ---------------------------------------------------------

def make_handler(engine, flag):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, body, ctype):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def send_file(self, fpath, ctype):
            size = os.path.getsize(fpath)
            rng = self.headers.get("Range")
            if rng and rng.startswith("bytes="):
                try:
                    spec = rng[6:].split(",", 1)[0].strip()
                    s_part, e_part = spec.split("-", 1)
                    start = int(s_part) if s_part else 0
                    end = int(e_part) if e_part else size - 1
                    start = max(0, min(start, size - 1))
                    end = max(start, min(end, size - 1))
                    length = end - start + 1
                    with open(fpath, "rb") as f:
                        f.seek(start)
                        data = f.read(length)
                    self.send_response(206)
                    self.send_header("Content-Type", ctype)
                    self.send_header("Accept-Ranges", "bytes")
                    self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
                    self.send_header("Content-Length", str(len(data)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(data)
                    return
                except (ValueError, OSError):
                    pass
            with open(fpath, "rb") as f:
                data = f.read()
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Accept-Ranges", "bytes")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path == "/state":
                st = engine.state()
                st["simNg"] = flag["ng"]
                self.send(json.dumps(st).encode(), "application/json")
            elif path == "/":
                with open(os.path.join(HERE, "dashboard.html"), "rb") as f:
                    self.send(f.read(), "text/html; charset=utf-8")
            elif path in (
                "/assets/pelectro-banner.jpg",
                "/assets/pelectro-banner-blue.png",
                "/assets/pelectro-logo.png",
                "/assets/pelectro-intro.mp4",
            ):
                fname = os.path.basename(path)
                ctype = (
                    "video/mp4" if fname.endswith(".mp4")
                    else ("image/jpeg" if fname.endswith(".jpg") else "image/png")
                )
                fpath = os.path.join(HERE, "assets", fname)
                if os.path.isfile(fpath):
                    try:
                        self.send_file(fpath, ctype)
                    except (BrokenPipeError, ConnectionResetError):
                        pass
                else:
                    self.send_error(404)
            else:
                self.send_error(404)

        def do_POST(self):
            name = self.path.split("?", 1)[0].strip("/")
            if name == "ingest":
                length = int(self.headers.get("Content-Length") or 0)
                if length <= 0 or length > 8192:
                    self.send_error(400)
                    return
                raw = self.rfile.read(length).decode("utf-8", "ignore").strip()
                rec = parse(raw)
                if not rec:
                    self.send_error(400)
                    return
                if engine.log_file:
                    engine.log_file.write(raw + "\n")
                    engine.log_file.flush()
                engine.add(rec)
                self.send(b'{"ok":true}', "application/json")
                return
            # refuse requests coming from other web pages
            if self.headers.get("X-Enose") != "1":
                self.send_error(403)
                return
            if name == "simng" and engine.source == "SIMULATED":
                flag["ng"] = not flag["ng"]
                with engine.lock:
                    engine.message = (
                        "Simulator: NG VOC pattern active in Box B."
                        if flag["ng"] else
                        "Simulator: Box B returned to clean/healthy mode."
                    )
            else:
                if name == "cal_cross" and engine.source == "SIMULATED":
                    flag["ng"] = False
                engine.command(name)
            self.send(b"{}", "application/json")

    return Handler


def main():
    ap = argparse.ArgumentParser()
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="ESP32 serial port, e.g. COM5")
    src.add_argument("--simulate", action="store_true")
    src.add_argument("--replay", help="a .jsonl file from the logs folder")
    src.add_argument("--wifi", action="store_true", help="receive ESP32 JSON over HTTP POST /ingest")
    src.add_argument("--esp", nargs="?", const="http://192.168.4.1/data",
                     help="poll ESP32 SoftAP/Wi-Fi JSON URL (default http://192.168.4.1/data)")
    ap.add_argument("--http", type=int, default=8000)
    ap.add_argument("--host", default="127.0.0.1", help="HTTP bind address (use 0.0.0.0 for LAN/Wi-Fi)")
    ap.add_argument("--period", type=float, default=3.0, help="seconds per record for simulate/replay")
    ap.add_argument("--mock-a", action="store_true", help="keep Box A as normal mock healthy reference")
    ap.add_argument("--no-auto-mock-a", action="store_true", help="do not auto-mock Box A when only 1 sensor is attached")
    args = ap.parse_args()

    flag = {"ng": False}
    if args.port:
        os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
        log = open(os.path.join(HERE, "logs", time.strftime("run_%Y%m%d_%H%M%S.jsonl")), "w")
        engine = Engine(
            os.path.join(HERE, "calibration.json"),
            "LIVE",
            mock_a=(args.mock_a or not args.no_auto_mock_a),
            auto_mock_a=(not args.no_auto_mock_a),
        )
        engine.log_file = log
        worker, wargs = serial_source, (engine, args.port, log)
    elif args.esp:
        os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
        log = open(os.path.join(HERE, "logs", time.strftime("run_%Y%m%d_%H%M%S.jsonl")), "w")
        engine = Engine(
            os.path.join(HERE, "calibration.json"),
            "LIVE",
            mock_a=(args.mock_a or not args.no_auto_mock_a),
            auto_mock_a=(not args.no_auto_mock_a),
        )
        engine.log_file = log
        engine.message = "Live Hardware Mode: reading Box B from USB (/dev/cu.usbserial-*) or Wi-Fi ENOSE-BOX (%s)" % args.esp
        threading.Thread(target=usb_auto_source, args=(engine, log), daemon=True).start()
        worker, wargs = esp_poll_source, (engine, args.esp, log)
    elif args.wifi:
        os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
        log = open(os.path.join(HERE, "logs", time.strftime("run_%Y%m%d_%H%M%S.jsonl")), "w")
        engine = Engine(
            os.path.join(HERE, "calibration.json"),
            "LIVE",
            mock_a=(args.mock_a or not args.no_auto_mock_a),
            auto_mock_a=(not args.no_auto_mock_a),
        )
        engine.log_file = log
        engine.message = "Waiting for ESP32 data on POST http://<laptop-ip>:%d/ingest" % args.http
        worker, wargs = None, ()
    elif args.replay:
        # replay uses the saved calibration but never changes it
        engine = Engine(
            os.path.join(HERE, "calibration.json"),
            "RECORDED",
            mock_a=args.mock_a,
            auto_mock_a=(not args.no_auto_mock_a),
        )
        engine.calib_path = None
        engine.log_file = None
        worker, wargs = replay_source, (engine, args.replay, args.period)
    else:
        engine = Engine(None, "SIMULATED", mock_a=args.mock_a)
        engine.log_file = None
        worker, wargs = simulate_source, (engine, args.period, flag)

    if worker:
        threading.Thread(target=worker, args=wargs, daemon=True).start()
    print("Open http://%s:%d   (Ctrl+C to stop)" % (args.host, args.http))
    ThreadingHTTPServer((args.host, args.http), make_handler(engine, flag)).serve_forever()


if __name__ == "__main__":
    main()
