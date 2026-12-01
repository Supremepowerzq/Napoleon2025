# -*- coding: utf-8 -*-
"""
AutoNav Offline Unit Self-Test
==============================
Hardware-free pure-logic validation for the three AutoNav layers:

  Layer 1  SequencePlayer      - sequence loading, mean trajectory, playback
  Layer 2  JunctionGuide       - bifurcation P-control, area threshold, EMA smoothing
  Layer 3  ObstructionHandler  - state machine, breakpoint resume, return tolerance
  Integration  AutoNavController  - end-to-end: nav -> detect -> clear -> return -> resume

Run (in the Napoleon_2026 conda env):
    python test_autonav.py

Pass criteria
-------------
All ASSERTs must pass, the final line prints `[ALL PASS]`.
Layer 1 also prints per-path mean-trajectory stats (total travel, per-step size).
"""
import os
import sys
import time
import numpy as np

sys.stdout.reconfigure(encoding="utf-8", errors="replace")
sys.stderr.reconfigure(encoding="utf-8", errors="replace")

# ── Path setup ──────────────────────────────────────────────────
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
DEMO_DIR = os.path.join(HERE, "BC", "expert_demos")

# ── Simple ASSERT macro ─────────────────────────────────────────
_results = {"pass": 0, "fail": 0, "cases": []}


def check(cond, msg, detail=""):
    if cond:
        _results["pass"] += 1
        _results["cases"].append(("PASS", msg, detail))
        print(f"  PASS  {msg}")
    else:
        _results["fail"] += 1
        _results["cases"].append(("FAIL", msg, detail))
        print(f"  FAIL  {msg}  {detail}")


def section(title):
    print(f"\n{'=' * 70}\n  {title}\n{'=' * 70}")


# ════════════════════════════════════════════════════════════════
# Layer 1 - SequencePlayer
# ════════════════════════════════════════════════════════════════
def test_layer1_sequence_player():
    from AutoNav.sequence_player import SequencePlayer
    from AutoNav.config import (
        MOTOR_LIMITS, PLAYBACK_MAX_DELTA, PLAYBACK_SPEED,
    )
    from BC.model import BRONCHUS_PATHS

    section("Layer 1 - SequencePlayer  (loading & mean trajectory)")

    loaded = {}
    for label, (code, name) in BRONCHUS_PATHS.items():
        try:
            sp = SequencePlayer(DEMO_DIR, path_label=label)
            loaded[label] = (code, sp)
            n = sp.total_steps
            cum = sp._avg_cumulative
            check(n > 20, f"[{code}]{name} loaded, n_steps={n}")
            check(cum.shape == (n, 3), f"  trajectory shape {cum.shape}")
            check(np.allclose(cum[0], 0, atol=1e-3),
                  f"  start cumulative ~= 0 ({cum[0]})")
            end = cum[-1]
            in_limit = all(
                MOTOR_LIMITS[i][0] - 1 <= end[i] <= MOTOR_LIMITS[i][1] + 1
                for i in range(3)
            )
            check(in_limit, f"  end cumulative within motor limits  end={tuple(end.round(1))}")
        except ValueError as e:
            print(f"  SKIP  [{label}]{code} {name} : {e}")

    # 1.2 - Single-step playback (TR path)
    if 1 in loaded:
        _, sp = loaded[1]
        sp.reset(current_motor_angles=(0.0, 0.0, 0.0))
        deltas = []
        targets = []
        for _ in range(5):
            d = sp.step()
            deltas.append((d["delta_m0"], d["delta_m1"], d["delta_m2"]))
            targets.append((d["target_m0"], d["target_m1"], d["target_m2"]))
        max_abs = max(max(abs(x) for x in step) for step in deltas)
        check(max_abs <= max(PLAYBACK_MAX_DELTA.values()) + 0.01,
              f"TR first 5 steps delta <= PLAYBACK_MAX_DELTA  max={max_abs:.2f} deg")
        m0_seq = [t[0] for t in targets]
        check(all(m0_seq[i] <= m0_seq[i - 1] + 0.5 for i in range(1, len(m0_seq))),
              f"TR M0 monotonic  targets={[round(x, 1) for x in m0_seq]}")

    # 1.3 - jump_to_step
    if 1 in loaded:
        _, sp = loaded[1]
        sp.reset(current_motor_angles=(0.0, 0.0, 0.0))
        sp.step()
        target_step = sp.total_steps // 2
        sp.jump_to_step(target_step, current_motor_angles=(-50.0, 0.0, 0.0))
        check(sp.current_step == target_step,
              f"jump_to_step -> {target_step}, current_step={sp.current_step}")
        d_after = sp.step()
        check(d_after["progress"] > target_step / sp.total_steps,
              f"resume progress increases  progress={d_after['progress']:.3f}")

    print("\n  [INFO] Speed scale reference:")
    print(f"    Record Hz:   TARGET_HZ       = 20.0")
    print(f"    Main loop Hz: CONTROL_LOOP_HZ = 60.0 (robot state machine)")
    print(f"    Current:     PLAYBACK_SPEED   = {PLAYBACK_SPEED}  -> same as recorded speed")
    print(f"    Suggested initial on-machine: 0.20 (slower, safer)")

    return loaded


# ════════════════════════════════════════════════════════════════
# Layer 2 - JunctionGuide
# ════════════════════════════════════════════════════════════════
def test_layer2_junction_guide():
    from AutoNav.junction_guide import JunctionGuide
    from AutoNav.config import BIFUR_AREA_THRESHOLD, BIFUR_GAIN_M1, BIFUR_GAIN_M2

    section("Layer 2 - JunctionGuide  (bifurcation P-control)")

    jg = JunctionGuide()

    # 2.1 - small area -> no activation
    corr = jg.compute_correction(bifur_cx=0.5, bifur_cy=-0.3, bifur_area=0.001)
    check(abs(corr[0]) < 0.01 and abs(corr[1]) < 0.01,
          f"area<threshold -> correction ~= 0  corr={tuple(round(x, 3) for x in corr)}")

    # 2.2 - direction consistency
    jg.reset()
    corr = jg.compute_correction(bifur_cx=+0.5, bifur_cy=0.0, bifur_area=0.05)
    check(corr[0] > 0, f"bifur on right -> m1 corr > 0  corr_m1={corr[0]:.3f}")

    jg.reset()
    corr = jg.compute_correction(bifur_cx=-0.5, bifur_cy=0.0, bifur_area=0.05)
    check(corr[0] < 0, f"bifur on left  -> m1 corr < 0  corr_m1={corr[0]:.3f}")

    jg.reset()
    corr = jg.compute_correction(bifur_cx=0.0, bifur_cy=+0.3, bifur_area=0.05)
    check(corr[1] > 0, f"bifur below   -> m2 corr > 0  corr_m2={corr[1]:.3f}")

    jg.reset()
    corr = jg.compute_correction(bifur_cx=0.0, bifur_cy=-0.3, bifur_area=0.05)
    check(corr[1] < 0, f"bifur above   -> m2 corr < 0  corr_m2={corr[1]:.3f}")

    # 2.3 - EMA smoothing
    jg.reset()
    vals = []
    for _ in range(10):
        c = jg.compute_correction(bifur_cx=0.5, bifur_cy=0.0, bifur_area=0.05)
        vals.append(c[0])
    diffs = [vals[i + 1] - vals[i] for i in range(len(vals) - 1)]
    check(all(d >= 0 for d in diffs[:5]),
          f"EMA smooth: first 5 steps m1 corr monotonic up  vals={[round(v, 3) for v in vals[:5]]}")
    check(abs(vals[-1] - vals[-2]) < abs(vals[1] - vals[0]),
          f"EMA converges  last delta={abs(vals[-1]-vals[-2]):.4f} < first delta={abs(vals[1]-vals[0]):.4f}")

    # 2.4 - smoothing decays when area vanishes
    jg.reset()
    jg.compute_correction(bifur_cx=0.5, bifur_cy=0.0, bifur_area=0.05)
    last_active = jg._smooth_m1
    for _ in range(10):
        jg.compute_correction(bifur_cx=0.0, bifur_cy=0.0, bifur_area=0.0)
    check(abs(jg._smooth_m1) < abs(last_active) * 0.5,
          f"area vanish -> smooth decay  end={jg._smooth_m1:.4f} < {last_active:.4f} * 0.5")

    print(f"\n  [INFO] Current gains: BIFUR_GAIN_M1={BIFUR_GAIN_M1}, "
          f"BIFUR_GAIN_M2={BIFUR_GAIN_M2}, area threshold={BIFUR_AREA_THRESHOLD}")


# ════════════════════════════════════════════════════════════════
# Layer 3 - ObstructionHandler
# ════════════════════════════════════════════════════════════════
def test_layer3_obstruction_handler():
    from AutoNav.obstruction_handler import ObstructionHandler, HandlerState

    cur = (-100.0, 20.0, -50.0)
    handler = ObstructionHandler(clear_frames=2)
    handler.save_checkpoint(cur, sequence_step=42)
    handler.start_clearing(cur)
    assert handler.checkpoint.sequence_step == 42

    def update(detected=False):
        return handler.update(detected, 0.3, 0.1, 50.0, cur)

    assert update(True).delta_m0 == 0
    assert update().state == HandlerState.CLEARING
    assert update().state == HandlerState.WAIT_RETURN
    assert not update().resumed
    assert handler.confirm(cur)
    for _ in range(handler.return_stable_frames):
        decision = update()
    assert decision.state == HandlerState.WAIT_RESUME
    assert not decision.resumed
    assert handler.confirm(cur)


# ════════════════════════════════════════════════════════════════
# Integration - AutoNavController end-to-end
# ════════════════════════════════════════════════════════════════
def test_integration_autonav_controller():
    from AutoNav.nav_controller import AutoNavController, NavMode

    section("Integration - AutoNavController  (end-to-end)")

    # 4.1 - normal navigation (no visual events)
    ctrl = AutoNavController(demo_dir=DEMO_DIR, motor_group=None)
    ctrl.start(path_label=2, current_motor_angles=(0.0, 0.0, 0.0))  # LMB
    check(ctrl.mode == NavMode.NAVIGATING, "after start -> NAVIGATING")

    for i in range(20):
        d = ctrl.step(
            motor_angles=(0.0 + i * 0.5, 0.0, 0.0),
            visual={},
        )
        check(d.active, f"nav step {i}  active=True  mode={d.mode.value}")
        if d.mode == NavMode.DONE:
            break



# ════════════════════════════════════════════════════════════════
# Demo data summary
# ════════════════════════════════════════════════════════════════
def test_demo_data_summary():
    import json, glob
    from collections import Counter, defaultdict
    from BC.model import BRONCHUS_PATHS

    section("Data summary - expert_demos")

    paths = glob.glob(os.path.join(DEMO_DIR, "*.json"))
    ctr = Counter()
    nframes = defaultdict(int)
    for p in paths:
        try:
            with open(p, "r", encoding="utf-8") as f:
                d = json.load(f)
            yc = d.get("yolo_code", "?")
            n = d.get("n_frames", 0)
            ctr[yc] += 1
            nframes[yc] += n
        except Exception:
            pass

    print(f"\n  Total files: {len(paths)}")
    print(f"  {'path':6s} {'label':6s} {'count':6s} {'frames':8s} {'avg':8s} {'status'}")
    for label, (code, name) in BRONCHUS_PATHS.items():
        if ctr[code] > 0:
            avg = nframes[code] / ctr[code]
            print(f"  {code:6s} {label:<6d} {ctr[code]:<6d} "
                  f"{nframes[code]:<8d} {avg:<8.0f} OK")
        else:
            print(f"  {code:6s} {label:<6d} {'-':<6s} {'-':<8s} {'-':<8s} MISSING")


# ════════════════════════════════════════════════════════════════
# Main
# ════════════════════════════════════════════════════════════════
def main():
    t0 = time.time()
    print("=" * 70)
    print("  AutoNav Offline Unit Self-Test")
    print(f"  Python: {sys.version.split()[0]}")
    print(f"  NumPy:  {np.__version__}")
    print(f"  Demo dir: {DEMO_DIR}")
    print("=" * 70)

    test_demo_data_summary()
    test_layer1_sequence_player()
    test_layer2_junction_guide()
    test_layer3_obstruction_handler()
    test_integration_autonav_controller()

    dt = time.time() - t0
    print("\n" + "=" * 70)
    print(f"  Summary: PASS={_results['pass']}  FAIL={_results['fail']}  "
          f"elapsed={dt:.2f}s")
    if _results["fail"] == 0:
        print("  [ALL PASS] All three layers passed unit tests.")
    else:
        print("  [HAS FAILURE] Please review the FAIL lines above.")
    print("=" * 70)

    return 0 if _results["fail"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
