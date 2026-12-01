"""Hardware-free checkpoint tests using a short recorded-action fixture."""

import importlib.util
import json
import queue
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np

from AutoNav.config import (
    CHECKPOINT_VIEW_SIZE, OBSTRUCTION_CLEAR_FRAMES, OBSTRUCTION_TRIGGER_FRAMES, PLAYBACK_MAX_DELTA,
)
from AutoNav.nav_controller import AutoNavController, NavMode


class CheckpointTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        source = Path(temp.name) / "path.json"
        source.write_text(json.dumps({
            "path_label": 4,
            "frames": [
                {"timestamp": i / 60, "m0_angle": -i, "m1_angle": i / 2, "m2_angle": 0}
                for i in range(80)
            ],
        }), encoding="utf-8")
        self.source = source
        self.cur = (-50., 0., 0.)
        self.nav = self.controller()
        yy, xx = np.indices((CHECKPOINT_VIEW_SIZE, CHECKPOINT_VIEW_SIZE))
        self.image = ((2 * xx + yy) % 200).astype(np.uint8).tobytes()
        self.wrong_image = bytes(255 - pixel for pixel in self.image)

    def controller(self, require_view=False, via_origin=False):
        nav = AutoNavController(
            str(self.source.parent), enable_obstruction=True, require_checkpoint_view=require_view,
            recover_via_origin=via_origin,
        )
        nav.start(4, self.cur, demo_file=str(self.source))
        return nav

    def vision(self, detected=False, cx=0.35, image=None):
        timestamp = time.monotonic()
        return {
            "checkpoint_frame": self.image if image is None else image,
            "checkpoint_frame_timestamp": timestamp,
            "obstruction_detected": detected,
            "obstruction_cx": cx,
            "obstruction_area": 0.4 if detected else 0.,
            "visual_timestamp": timestamp,
        }

    def trigger(self):
        for _ in range(OBSTRUCTION_TRIGGER_FRAMES):
            decision = self.nav.step(self.cur, self.vision(True))
            self.cur = (decision.target_m0, decision.target_m1, decision.target_m2)
            time.sleep(0.002)  # distinct camera timestamps on Windows
        self.assertEqual(decision.mode, NavMode.CLEARING)
        return decision

    def test_jump_and_expired_data_stop_tracking(self):
        first = self.trigger()
        self.assertEqual(first.delta_m0, 0)
        self.assertGreater(first.delta_m1, 0)
        jumped = self.nav.step(self.cur, self.vision(True, -0.35))
        self.assertEqual(jumped.target_m1, self.cur[1])
        self.assertIn("jumped", jumped.info)
        stale = self.vision(True)
        stale["visual_timestamp"] -= 2
        stopped = self.nav.step(self.cur, stale)
        self.assertEqual(stopped.mode, NavMode.FAULT)
        self.assertFalse(stopped.active)
        self.assertEqual(stopped.step, first.checkpoint_step)

    def test_loss_counts_unique_frames_and_requires_two_confirmations(self):
        checkpoint = self.trigger()
        vision = self.vision()
        for _ in range(OBSTRUCTION_CLEAR_FRAMES + 1):
            decision = self.nav.step(self.cur, vision)
        self.assertEqual(decision.obstruction_clear_frames, 1)
        for _ in range(OBSTRUCTION_CLEAR_FRAMES - 1):
            time.sleep(0.002)
            decision = self.nav.step(self.cur, self.vision())
        self.assertEqual(decision.mode, NavMode.WAIT_RETURN)
        self.assertFalse(decision.active)
        self.nav.resume()
        self.assertEqual(self.nav.mode, NavMode.WAIT_RETURN)
        self.assertFalse(self.nav.confirm_checkpoint(NavMode.WAIT_RETURN, self.cur, self.vision(True)))
        self.assertFalse(self.nav.confirm_checkpoint(NavMode.WAIT_RETURN, self.cur, {}))
        self.assertTrue(self.nav.confirm_checkpoint(NavMode.WAIT_RETURN, self.cur, self.vision()))
        for _ in range(12):
            decision = self.nav.step(self.cur, self.vision(), motor_feedback_is_new=False)
        self.assertEqual(decision.mode, NavMode.RETURNING)
        for _ in range(12):
            decision = self.nav.step(self.cur, self.vision())
            self.cur = (decision.target_m0, decision.target_m1, decision.target_m2)
            if decision.mode == NavMode.WAIT_RESUME:
                break
        self.assertEqual(decision.mode, NavMode.WAIT_RESUME)
        self.assertFalse(decision.active)
        self.assertEqual(decision.step, checkpoint.checkpoint_step)
        self.assertTrue(self.nav.confirm_checkpoint(NavMode.WAIT_RESUME, self.cur, self.vision()))
        self.assertEqual(self.nav.step(self.cur, self.vision()).step, checkpoint.checkpoint_step + 1)

    def test_manual_handoff_rejects_large_movement(self):
        replay = self.nav.step(self.cur, self.vision())
        self.assertTrue(self.nav.hand_off_checkpoint(self.cur))
        unsafe = (self.cur[0] + 25., *self.cur[1:])
        self.assertFalse(self.nav.confirm_checkpoint(NavMode.WAIT_RETURN, unsafe, self.vision()))
        self.assertEqual(self.nav.mode, NavMode.WAIT_RETURN)
        self.assertEqual(self.nav.get_status()["step"], replay.step)
        self.assertTrue(self.nav.confirm_checkpoint(NavMode.WAIT_RETURN, self.cur, self.vision()))
        self.assertTrue(self.nav.hand_off_checkpoint(self.cur))
        self.assertEqual(self.nav.mode, NavMode.WAIT_RETURN)
        self.nav.stop()
        self.assertFalse(self.nav.get_status()["has_checkpoint"])

    def test_target_reappearing_blocks_return(self):
        self.trigger()
        self.assertTrue(self.nav.hand_off_checkpoint())
        self.assertTrue(self.nav.confirm_checkpoint(NavMode.WAIT_RETURN, self.cur, self.vision()))
        decision = self.nav.step(self.cur, self.vision(True))
        self.assertFalse(decision.active)
        self.assertEqual(decision.mode, NavMode.FAULT)

    def test_tracking_timeout_keeps_checkpoint(self):
        self.trigger()
        with patch("AutoNav.obstruction_handler.OBSTRUCTION_MOTION_TIMEOUT_S", 0):
            self.assertTrue(self.nav.hand_off_checkpoint())
            self.assertTrue(self.nav.confirm_checkpoint(NavMode.WAIT_RETURN, self.cur, self.vision()))
        with patch("AutoNav.obstruction_handler.time.monotonic", return_value=time.monotonic() + 0.01):
            observation = self.vision()
            stopped = self.nav.step(self.cur, observation)
        self.assertEqual(stopped.mode, NavMode.FAULT)
        self.assertIn("timed out", stopped.info)
        self.assertTrue(self.nav.get_status()["has_checkpoint"])

    def test_recorded_return_beyond_local_range_requires_valid_position(self):
        nav = self.controller(require_view=True)
        clock = 100.0

        def observe(image=None):
            nonlocal clock
            clock += 0.05
            return self.vision(image=image)

        with patch("time.monotonic", side_effect=lambda: clock):
            self.assertTrue(nav.hand_off_checkpoint(self.cur, observe()))
            reference = nav._obstruction.checkpoint
            self.assertEqual(reference.reference_view, self.image)
            nav.start_manual_trace(self.cur)
            for offset in (6.0, 12.0, 18.0):
                current = (self.cur[0] + offset, *self.cur[1:])
                nav.record_manual_trace(current)

            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, observe(self.wrong_image)))

            for _ in range(120):
                live = observe()
                decision = nav.step(current, live)
                current = (decision.target_m0, decision.target_m1, decision.target_m2)
                if decision.mode == NavMode.WAIT_RESUME:
                    break
            self.assertEqual(decision.mode, NavMode.WAIT_RESUME)
            self.assertLessEqual(abs(current[0] - self.cur[0]), 1.0)
            self.assertEqual(decision.step, reference.sequence_step)
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RESUME, current, observe(self.wrong_image)))
            self.assertEqual(nav.step(current, observe()).step, reference.sequence_step + 1)

    def test_return_uses_recorded_angles_despite_mismatched_intermediate_images(self):
        nav = self.controller(require_view=True)
        clock = 100.0

        def observe(image=None):
            nonlocal clock
            clock += 0.05
            return self.vision(image=image)

        with patch("time.monotonic", side_effect=lambda: clock):
            self.assertTrue(nav.hand_off_checkpoint(self.cur, observe()))
            nav.start_manual_trace(self.cur)
            for offset in (6.0, 12.0):
                observe()
                current = (self.cur[0] + offset, *self.cur[1:])
                nav.record_manual_trace(current)
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, observe()))
            passed_intermediate = False
            for _ in range(30):
                close = abs(current[0] - self.cur[0]) <= 1
                decision = nav.step(current, observe(self.image if close else self.wrong_image))
                current = (decision.target_m0, decision.target_m1, decision.target_m2)
                if decision.mode == NavMode.RETURNING and current[0] < self.cur[0] + 4:
                    passed_intermediate = True
                if decision.mode == NavMode.WAIT_RESUME:
                    break
            self.assertTrue(passed_intermediate)
            self.assertEqual(decision.mode, NavMode.WAIT_RESUME)

    def test_merge_straight_moves_but_keep_direction_change_and_limits(self):
        from AutoNav.obstruction_handler import ObstructionHandler

        raw = [(0., 0., -angle) for angle in range(8)]
        raw.extend((0., 0., -angle) for angle in range(6, 2, -1))
        merged = ObstructionHandler._combine_return_points([np.asarray(point) for point in raw])
        self.assertLess(len(merged), len(raw))
        self.assertIn((0., 0., -7.), [tuple(point) for point in merged])
        self.assertEqual(tuple(merged[-1]), raw[-1])
        self.assertTrue(np.all(np.abs(np.diff(merged, axis=0)) <= tuple(PLAYBACK_MAX_DELTA.values())))
        self.assertTrue(any(abs(b[2] - a[2]) >= 3. for a, b in zip(merged, merged[1:])))

    def test_different_view_does_not_block_arrival_or_resume(self):
        nav = self.controller(require_view=True)
        original = self.vision()
        self.assertTrue(nav.hand_off_checkpoint(self.cur, original))
        self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, self.cur, self.vision()))
        for _ in range(5):
            decision = nav.step(self.cur, self.vision(image=self.wrong_image), motor_feedback_is_new=False)
            self.assertEqual(decision.mode, NavMode.RETURNING)
        for _ in range(nav._obstruction.return_stable_frames):
            decision = nav.step(self.cur, self.vision(image=self.wrong_image))
        self.assertEqual(decision.mode, NavMode.WAIT_RESUME)
        self.assertFalse(decision.active)
        self.assertEqual(nav._obstruction.checkpoint.reference_view, original["checkpoint_frame"])
        self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RESUME, self.cur, self.vision(image=self.wrong_image)))

    def test_view_match_alone_cannot_authorize_resume(self):
        nav = self.controller(require_view=True)
        self.assertTrue(nav.hand_off_checkpoint(self.cur, self.vision()))
        self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, self.cur, self.vision()))
        for _ in range(6):
            time.sleep(0.002)
            decision = nav.step(self.cur, self.vision())
        self.assertEqual(decision.mode, NavMode.WAIT_RESUME)
        drifted = (self.cur[0], self.cur[1] + 5., self.cur[2])
        self.assertFalse(nav.confirm_checkpoint(NavMode.WAIT_RESUME, drifted, self.vision()))
        self.assertEqual(nav.mode, NavMode.WAIT_RETURN)

    def test_discarded_trace_or_missing_live_camera_fail_closed(self):
        nav = self.controller(require_view=True)
        self.assertTrue(nav.hand_off_checkpoint(self.cur, self.vision()))
        nav.start_manual_trace(self.cur)
        moved = (self.cur[0] + 6., *self.cur[1:])
        nav.record_manual_trace(moved)
        nav.discard_manual_trace()
        self.assertFalse(nav.confirm_checkpoint(NavMode.WAIT_RETURN, moved, self.vision()))
        self.assertEqual(nav.get_status()["checkpoint_status"], "return_path_unavailable")

        nav = self.controller(require_view=True)
        self.assertTrue(nav.hand_off_checkpoint(self.cur))
        missing_camera_frame = self.vision()
        del missing_camera_frame["checkpoint_frame"]
        self.assertFalse(nav.confirm_checkpoint(NavMode.WAIT_RETURN, self.cur, missing_camera_frame))
        self.assertEqual(nav.get_status()["checkpoint_status"], "checkpoint_view_unavailable")
        self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, self.cur, self.vision()))

    def test_origin_recovery_records_retreat_then_checks_checkpoint(self):
        self.cur = (0., 0., 0.)
        nav = self.controller(via_origin=True)
        clock = 100.0

        def observe(image=None):
            nonlocal clock
            clock += 0.05
            return self.vision(image=image)

        def drive(position, expected):
            for _ in range(240):
                decision = nav.step(position, observe())
                position = (decision.target_m0, decision.target_m1, decision.target_m2)
                if decision.mode in (expected, NavMode.FAULT):
                    break
            self.assertEqual(decision.mode, expected, decision.info)
            return position

        with patch("time.monotonic", side_effect=lambda: clock):
            current = self.cur
            for _ in range(20):
                d = nav.step(current, observe())
                current = (d.target_m0, d.target_m1, d.target_m2)
            saved = current
            step = d.step
            self.assertTrue(nav.hand_off_checkpoint(current, observe()))
            self.assertEqual(nav.mode, NavMode.WAIT_RETREAT)
            self.assertFalse(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, observe()))
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETREAT, current, observe()))
            current = drive(current, NavMode.WAIT_RETURN)
            self.assertLessEqual(max(map(abs, current)), 2.)
            self.assertEqual(nav.get_status()["step"], step)

            # The completed route survives idle/takeover operations at zero.
            nav.discard_manual_trace()
            self.assertTrue(nav.hand_off_checkpoint())
            self.assertFalse(nav.confirm_checkpoint(NavMode.WAIT_RETURN, (-10., 0., 0.), observe()))
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, observe(self.wrong_image)))
            current = drive(current, NavMode.WAIT_RESUME)
            self.assertLessEqual(abs(current[0] - saved[0]), 1.)
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RESUME, current, observe(self.wrong_image)))
            self.assertEqual(nav.step(current, observe()).step, step + 1)

    def test_origin_recovery_rejects_nonzero_start_and_unrecorded_movement(self):
        nav = self.controller(via_origin=True)
        nav.step(self.cur, self.vision())
        self.assertTrue(nav.hand_off_checkpoint(self.cur, self.vision()))
        self.assertFalse(nav.confirm_checkpoint(NavMode.WAIT_RETREAT, self.cur, self.vision()))
        self.assertEqual(nav.get_status()["checkpoint_status"], "origin_path_unavailable")

        self.cur = (0., 0., 0.)
        nav = self.controller(via_origin=True)
        nav.step(self.cur, self.vision())
        self.assertTrue(nav.hand_off_checkpoint(self.cur, self.vision()))
        self.assertFalse(nav.confirm_checkpoint(NavMode.WAIT_RETREAT, (-10., 0., 0.), self.vision()))
        self.assertEqual(nav.get_status()["checkpoint_status"], "checkpoint_position_mismatch")

    def test_pause_waits_for_motor_coast_and_captures_fresh_view(self):
        self.cur = (0., 0., 0.)
        nav = self.controller(via_origin=True)
        clock = 100.0
        with patch("time.monotonic", side_effect=lambda: clock):
            current = self.cur
            for _ in range(12):
                decision = nav.step(current, self.vision())
                current = (decision.target_m0, decision.target_m1, decision.target_m2)
                clock += 0.05
            step = decision.step
            self.assertTrue(nav.begin_origin_pause())
            settled = (current[0] - 3.0, current[1], current[2])
            old_view = self.vision()
            for angles in (current, settled, settled, settled, settled, settled, settled):
                clock += 0.05
                decision = nav.step(angles, old_view)
                self.assertFalse(decision.active)
                self.assertEqual(decision.mode, NavMode.CAPTURING)
                self.assertEqual(decision.step, step)
            clock += 0.05
            decision = nav.step(settled, self.vision())
            self.assertEqual(decision.mode, NavMode.WAIT_RETREAT)
            np.testing.assert_allclose(nav._obstruction.checkpoint.motor_angles, settled)
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETREAT, settled, self.vision()))

    def test_origin_seed_matches_startup_tolerance_and_jump_has_diagnostic(self):
        self.cur = (-3.0, 2.0, 3.0)
        nav = self.controller(via_origin=True)
        current = (-7.0, 3.0, 4.0)
        nav.record_navigation_feedback(current)
        self.assertTrue(nav.hand_off_checkpoint(current, self.vision()))
        self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETREAT, current, self.vision()))

        nav = self.controller(via_origin=True)
        jumped = (-30.0, 2.0, 3.0)
        nav.record_navigation_feedback(jumped)
        self.assertTrue(nav.hand_off_checkpoint(jumped, self.vision()))
        self.assertFalse(nav.confirm_checkpoint(NavMode.WAIT_RETREAT, jumped, self.vision()))
        status = nav.get_status()
        self.assertEqual(status["checkpoint_status"], "origin_path_unavailable")
        self.assertIn("27.0", status["checkpoint_detail"])

    def test_retreat_skips_nearby_deeper_sample_without_advancing(self):
        self.cur = (0., 0., 0.)
        nav = self.controller(via_origin=True)
        for position in ((-4., 0., 0.), (-8., 0., 0.)):
            nav.record_navigation_feedback(position)
        settled = (-6., 0., 0.)
        self.assertTrue(nav.hand_off_checkpoint(settled, self.vision()))
        self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETREAT, settled, self.vision(True)))
        decision = nav.step(settled, self.vision(True))
        self.assertEqual(decision.mode, NavMode.RETREATING)
        self.assertGreater(decision.target_m0, settled[0])

    def test_disallowed_retreat_stays_paused_and_can_hand_off_in_place(self):
        self.cur = (0., 0., 0.)
        nav = self.controller(via_origin=True)
        for position in ((-4., 0., 0.), (-10., 0., 0.)):
            nav.record_navigation_feedback(position)
        settled = (-6., 0., 0.)
        resume_step = nav.get_status()["step"]
        clock = 100.0

        def observe(detected=False, image=None):
            nonlocal clock
            clock += 0.05
            return self.vision(detected, image=image)

        with patch("time.monotonic", side_effect=lambda: clock):
            self.assertTrue(nav.hand_off_checkpoint(settled, observe()))
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETREAT, settled, observe(True)))
            stopped = nav.step(settled, observe(True))
            self.assertEqual(stopped.mode, NavMode.WAIT_RETREAT)
            self.assertFalse(stopped.active)
            self.assertEqual(stopped.target_m0, settled[0])
            self.assertEqual(nav.get_status()["checkpoint_status"], "retreat_requires_advance")
            self.assertTrue(nav.select_manual_checkpoint_recovery(settled))
            self.assertTrue(nav.recording_manual_trace)
            self.assertEqual(nav.mode, NavMode.WAIT_RETURN)
            for offset in (5., 10., 15.):
                current = (settled[0], offset, 0.)
                nav.record_manual_trace(current)
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, observe()))
            for _ in range(140):
                dialog = nav.step(current, observe())
                current = (dialog.target_m0, dialog.target_m1, dialog.target_m2)
                if dialog.mode in (NavMode.WAIT_RESUME, NavMode.FAULT):
                    break
            self.assertEqual(dialog.mode, NavMode.WAIT_RESUME, dialog.info)
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RESUME, current, observe(image=self.wrong_image)))
            self.assertEqual(nav.step(current, observe()).step, resume_step + 1)

    def test_m2_pose_recording_and_return_do_not_require_waypoint_images(self):
        nav = self.controller(via_origin=True)
        clock = 100.0

        def observe():
            return self.vision()

        with patch("time.monotonic", side_effect=lambda: clock):
            self.assertTrue(nav.hand_off_checkpoint(self.cur, observe()))
            self.assertTrue(nav.select_manual_checkpoint_recovery(self.cur))
            for sample in range(1, 19):
                clock += 0.05
                current = (self.cur[0], self.cur[1], sample * 4.)
                nav.record_manual_trace(current)
                self.assertTrue(nav.recording_manual_trace, nav.get_status()["trace_failure"])

            clock += 0.05
            nav.record_manual_trace(current)
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, observe()))
            for _ in range(500):
                clock += 0.05
                decision = nav.step(current, observe())
                current = (decision.target_m0, decision.target_m1, decision.target_m2)
                if decision.mode in (NavMode.WAIT_RESUME, NavMode.FAULT):
                    break
            self.assertEqual(decision.mode, NavMode.WAIT_RESUME, decision.info)
            self.assertLessEqual(abs(current[2] - self.cur[2]), 2.)

    def test_recorded_angles_can_start_return_without_captured_waypoint_images(self):
        nav = self.controller(via_origin=True)
        clock = 100.0
        with patch("time.monotonic", side_effect=lambda: clock):
            self.assertTrue(nav.hand_off_checkpoint(self.cur, self.vision()))
            self.assertTrue(nav.select_manual_checkpoint_recovery(self.cur))
            for sample in range(1, 12):
                clock += 0.05
                current = (self.cur[0], self.cur[1], sample * 4.)
                nav.record_manual_trace(current)
            self.assertTrue(nav.recording_manual_trace)
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, self.vision()))
            decision = nav.step(current, self.vision())
            self.assertLess(decision.target_m2, current[2])

    def test_real_manual_feedback_jump_has_specific_rejection(self):
        nav = self.controller(via_origin=True)
        self.assertTrue(nav.hand_off_checkpoint(self.cur, self.vision()))
        self.assertTrue(nav.select_manual_checkpoint_recovery(self.cur))
        current = (self.cur[0], self.cur[1], 35.)
        nav.record_manual_trace(current)
        self.assertFalse(nav.recording_manual_trace)
        self.assertFalse(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, self.vision()))
        self.assertIn("35.0", nav.get_status()["checkpoint_detail"])

    def test_stale_after_authorization_holds_then_continues_recorded_return(self):
        nav = self.controller(via_origin=True)
        clock = 100.0
        with patch("time.monotonic", side_effect=lambda: clock):
            self.assertTrue(nav.hand_off_checkpoint(self.cur, self.vision()))
            self.assertTrue(nav.select_manual_checkpoint_recovery(self.cur))
            for offset in (4., 8., 12.):
                clock += 0.05
                current = (self.cur[0], self.cur[1], offset)
                nav.record_manual_trace(current)
            initial_frame = self.vision()
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, initial_frame))
            clock += 0.3

            held = nav.step(current, initial_frame)
            self.assertEqual(held.mode, NavMode.WAIT_RECOVERY_VIEW)
            self.assertFalse(held.active)
            self.assertEqual((held.target_m0, held.target_m1, held.target_m2), current)
            no_new_feedback = nav.step(current, self.vision(), motor_feedback_is_new=False)
            self.assertEqual(no_new_feedback.mode, NavMode.WAIT_RECOVERY_VIEW)
            clock += 0.05
            recovered = nav.step(current, self.vision())
            self.assertEqual(recovered.mode, NavMode.RETURNING)
            self.assertEqual((recovered.target_m0, recovered.target_m1, recovered.target_m2), current)

            clock += 0.05
            decision = nav.step(current, self.vision())
            self.assertLess(decision.target_m2, current[2])
            self.assertEqual(nav.get_status()["step"], 0)

    def test_camera_wait_timeout_retains_return_for_explicit_retry(self):
        nav = self.controller(via_origin=True)
        clock = 100.0
        with patch("time.monotonic", side_effect=lambda: clock):
            self.assertTrue(nav.hand_off_checkpoint(self.cur, self.vision()))
            self.assertTrue(nav.select_manual_checkpoint_recovery(self.cur))
            for offset in (4., 8., 12.):
                clock += 0.05
                current = (self.cur[0], self.cur[1], offset)
                nav.record_manual_trace(current)
            initial_frame = self.vision()
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, initial_frame))
            clock += 0.3
            self.assertEqual(nav.step(current, initial_frame).mode, NavMode.WAIT_RECOVERY_VIEW)
            clock += 2.1
            stopped = nav.step(current, initial_frame)
            self.assertEqual(stopped.mode, NavMode.WAIT_RETURN)
            self.assertFalse(stopped.active)
            self.assertTrue(nav.get_status()["has_checkpoint"])
            self.assertEqual(nav.get_status()["checkpoint_status"], "recovery_view_unavailable")
            self.assertFalse(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, initial_frame))
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, self.vision()))
            self.assertLess(nav.step(current, self.vision()).target_m2, current[2])

    def test_return_advances_with_integer_degree_motor_feedback(self):
        nav = self.controller(via_origin=True)
        clock = 100.0
        with patch("time.monotonic", side_effect=lambda: clock):
            nav.step(self.cur, self.vision())
            self.assertTrue(nav.hand_off_checkpoint(self.cur, self.vision()))
            self.assertTrue(nav.select_manual_checkpoint_recovery(self.cur))
            current = (self.cur[0] + 2., self.cur[1] + 1., self.cur[2] - 3.)
            nav.record_manual_trace(current)
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, self.vision()))
            for _ in range(25):
                clock += 0.05
                decision = nav.step(current, self.vision())
                target = np.array([decision.target_m0, decision.target_m1, decision.target_m2])
                # Servo/feedback model that cannot report progress for a
                # fractional command of less than one degree.
                current = tuple(current + np.trunc(target - current))
                self.assertEqual(decision.step, 1)
                if decision.mode == NavMode.WAIT_RESUME:
                    break
            self.assertEqual(decision.mode, NavMode.WAIT_RESUME)

    def test_stalled_motor_pauses_without_erasing_route(self):
        nav = self.controller(via_origin=True)
        clock = 100.0
        with patch("time.monotonic", side_effect=lambda: clock):
            self.assertTrue(nav.hand_off_checkpoint(self.cur, self.vision()))
            self.assertTrue(nav.select_manual_checkpoint_recovery(self.cur))
            for offset in (4., 8., 12.):
                clock += 0.05
                current = (self.cur[0], self.cur[1], offset)
                nav.record_manual_trace(current)
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, self.vision()))
            for _ in range(15):
                clock += 0.2
                decision = nav.step(current, self.vision())
                if decision.mode == NavMode.WAIT_RETURN:
                    break
            self.assertEqual(decision.mode, NavMode.WAIT_RETURN)
            self.assertFalse(decision.active)
            self.assertEqual(nav.get_status()["checkpoint_status"], "recovery_motor_stalled")
            self.assertIn("剩余误差", nav.get_status()["checkpoint_detail"])
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, self.vision()))
            self.assertLess(nav.step(current, self.vision()).target_m2, current[2])

    def test_repeated_manual_takeover_and_mid_return_pause_keep_same_checkpoint(self):
        nav = self.controller(via_origin=True)
        current = self.cur
        clock = 100.0

        def observe():
            nonlocal clock
            clock += 0.05
            return self.vision()

        with patch("time.monotonic", side_effect=lambda: clock):
            self.assertTrue(nav.hand_off_checkpoint(current, observe()))
            for degree in (64, 128):
                self.assertTrue(nav.select_manual_checkpoint_recovery(current))
                self.assertTrue(nav.recording_manual_trace)
                # Both moves considerably exceed the direct-rejoin allowance.
                for offset in range(4, degree + 1, 4):
                    observe()
                    current = (self.cur[0], self.cur[1], float(offset))
                    nav.record_manual_trace(current)
                self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, observe()))
                for _ in range(2):
                    decision = nav.step(current, observe())
                    self.assertEqual(decision.mode, NavMode.RETURNING)
                    current = (decision.target_m0, decision.target_m1, decision.target_m2)
                    self.assertTrue(nav.hand_off_checkpoint(current))
                    self.assertEqual(nav.mode, NavMode.WAIT_RETURN)
                    self.assertTrue(nav.hand_off_checkpoint(current))
                    self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, observe()))
                for _ in range(500):
                    decision = nav.step(current, observe())
                    current = (decision.target_m0, decision.target_m1, decision.target_m2)
                    if decision.mode == NavMode.WAIT_RESUME:
                        break
                self.assertEqual(decision.mode, NavMode.WAIT_RESUME, decision.info)
                self.assertTrue(nav.hand_off_checkpoint(current))
                self.assertEqual(nav.mode, NavMode.WAIT_RESUME)
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RESUME, current, observe()))
            self.assertEqual(nav.step(current, observe()).step, 1)

    def test_new_checkpoint_can_still_retract_after_resuming_previous_checkpoint(self):
        self.cur = (0., 0., 0.)
        nav = self.controller(via_origin=True)
        clock = 100.0

        def observe():
            nonlocal clock
            clock += 0.05
            return self.vision()

        with patch("time.monotonic", side_effect=lambda: clock):
            current = self.cur
            for _ in range(18):
                decision = nav.step(current, observe())
                current = (decision.target_m0, decision.target_m1, decision.target_m2)
            self.assertTrue(nav.hand_off_checkpoint(current, observe()))
            self.assertTrue(nav.select_manual_checkpoint_recovery(current))
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETURN, current, observe()))
            for _ in range(30):
                decision = nav.step(current, observe())
                current = (decision.target_m0, decision.target_m1, decision.target_m2)
                if decision.mode == NavMode.WAIT_RESUME:
                    break
            self.assertEqual(nav.mode, NavMode.WAIT_RESUME)
            first_step = nav.get_status()["step"]
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RESUME, current, observe()))
            for _ in range(10):
                decision = nav.step(current, observe())
                current = (decision.target_m0, decision.target_m1, decision.target_m2)
            self.assertGreater(nav.get_status()["step"], first_step)
            self.assertTrue(nav.hand_off_checkpoint(current, observe()))
            self.assertTrue(nav.confirm_checkpoint(NavMode.WAIT_RETREAT, current, observe()))

    def test_animal_entry_idle_and_release_confirmation(self):
        path = Path(__file__).with_name("main2026-Xhandwriting-AC-AutoNav(Animal_test)-Bronchus.py")
        spec = importlib.util.spec_from_file_location("bronchus_main", path)
        entry = importlib.util.module_from_spec(spec)
        try:
            spec.loader.exec_module(entry)
        except ModuleNotFoundError as exc:
            self.skipTest(str(exc))
        robot = entry.VisionRobotStateMachine.__new__(entry.VisionRobotStateMachine)
        self.cur = (0., 0., 0.)
        self.nav = self.controller(via_origin=True)
        robot._autonav = self.nav
        robot.state = "AIAuto"
        robot.voice_window = None
        robot.voice_control = None
        robot.ui_command_queue = queue.Queue()
        robot._log_prompt = Mock()
        robot._update_voice_state = Mock()
        robot._clear_manual_inputs = Mock()
        robot._is_action_playing = Mock(return_value=False)
        robot.on_enter_ManualControl = Mock()
        robot.motors = Mock()
        robot.bc_collector = None
        robot._controller_button_pressed = Mock(return_value=False)
        robot._ai_frame_counter = 0
        robot._AI_CMD_INTERVAL = 1
        robot._AI_MAX_STEPS = 10_000
        robot._AI_MAX_FAIL = 20
        robot._bc_runner = None
        robot.motors.get_angles.return_value = self.cur
        expected_step = self.nav.step(self.cur, self.vision()).step

        with patch.object(entry, "_bc_get_vis", side_effect=self.vision):
            robot._execute_voice_command("idle", "test")
        self.assertEqual(robot.state, "Idle")
        self.assertEqual(robot._autonav.mode, NavMode.WAIT_RETREAT)
        robot.motors.stop.assert_called()
        robot.motors.set_motor_position.assert_not_called()

        with patch.object(entry, "_bc_get_vis", side_effect=self.vision):
            robot._execute_voice_command("nav_checkpoint_wait_retreat", "test")
            self.assertEqual(self.nav.mode, NavMode.RETREATING)
            for _ in range(10):
                time.sleep(0.002)
                robot.loop_ai_auto()
                if self.nav.mode == NavMode.WAIT_RETURN:
                    break
            self.assertEqual(self.nav.mode, NavMode.WAIT_RETURN)
        robot.motors.set_motor_position.reset_mock()
        robot._execute_voice_command("idle", "test")
        self.assertEqual(robot.state, "Idle")
        self.assertIs(robot._autonav, self.nav)
        robot._transition_to_poweroff()
        robot.motors.shutdown_all.assert_called_once()
        self.assertIs(robot._autonav, self.nav)
        with patch.object(entry, "_bc_get_vis", side_effect=self.vision):
            robot._execute_voice_command("nav_checkpoint_continue", "test")
            self.assertEqual(robot.state, "PowerOff")
            robot._transition_to_idle()
            robot._execute_voice_command("nav_checkpoint_continue", "test")
        self.assertEqual(robot.state, "AIAuto")
        self.assertEqual(robot._autonav.mode, NavMode.RETURNING)
        self.assertEqual(robot._autonav.get_status()["step"], expected_step)
        robot.motors.set_motor_position.assert_not_called()

        with patch.object(entry, "_bc_get_vis", side_effect=self.vision):
            robot.loop_ai_auto()
            self.assertEqual([call.args[0] for call in robot.motors.set_motor_position.call_args_list], [0, 1, 2])
            for _ in range(5):
                time.sleep(0.002)
                robot.loop_ai_auto()
            self.assertEqual(self.nav.mode, NavMode.WAIT_RESUME)
            robot._execute_voice_command("nav_pause", "test")
            robot._execute_voice_command("nav_pause", "test")
            self.assertEqual(self.nav.mode, NavMode.WAIT_RESUME)
            command_count = robot.motors.set_motor_position.call_count
            robot.loop_ai_auto()
            self.assertEqual(robot.motors.set_motor_position.call_count, command_count)
            robot._execute_voice_command("nav_checkpoint_continue", "test")
            robot.loop_ai_auto()

        self.assertEqual(self.nav.get_status()["step"], expected_step + 1)
        robot._on_nav_ui_stop()
        robot._process_voice_commands()
        self.assertEqual(robot.state, "Idle")
        self.assertIsNone(robot._autonav)

        # The reported workflow presses the gamepad START after saving a
        # checkpoint. It must enter manual directly without cancelling playback.
        original_nav = self.controller(via_origin=True)
        original_nav.step(self.cur, self.vision())
        self.assertTrue(original_nav.hand_off_checkpoint(self.cur, self.vision()))
        robot._autonav = original_nav
        robot.state = "AIAuto"
        robot.motors.set_motor_position.reset_mock()
        robot._controller_button_pressed.side_effect = lambda button: button == "START"
        with patch.object(entry, "_bc_get_vis", side_effect=self.vision):
            robot.loop_ai_auto()
        self.assertEqual(robot.state, "ManualControl")
        self.assertIs(robot._autonav, original_nav)
        self.assertEqual(original_nav.mode, NavMode.WAIT_RETURN)
        self.assertTrue(original_nav.recording_manual_trace)
        robot.motors.set_motor_position.assert_not_called()

        robot.state = "AIAuto"
        robot._controller_button_pressed.side_effect = lambda button: button in ("B", "START")
        robot.loop_ai_auto()
        self.assertEqual(robot.state, "Idle")
        self.assertIsNone(robot._autonav)


if __name__ == "__main__":
    unittest.main()
