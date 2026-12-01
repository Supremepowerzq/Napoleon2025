# -*- coding: utf-8 -*-
"""Layer 3 的目标跟踪、暂停和断点恢复。"""

from dataclasses import dataclass
from enum import Enum
from typing import Optional, Tuple
import time
import numpy as np

from .config import (
    MOTOR_LIMITS,
    CHECKPOINT_MIN_MOTOR_STEP_DEG,
    CHECKPOINT_MOTOR_STALL_S,
    CHECKPOINT_ORIGIN_MAX_POINTS,
    CHECKPOINT_ORIGIN_TIMEOUT_S,
    CHECKPOINT_TRACE_MAX_GAP_S,
    CHECKPOINT_TRACE_MAX_POINTS,
    CHECKPOINT_TRACE_MAX_STEP,
    CHECKPOINT_TRACE_TIMEOUT_S,
    CHECKPOINT_WAYPOINT_TOLERANCE,
    CHECKPOINT_RECOVERY_VIEW_WAIT_S,
    CHECKPOINT_RETURN_PATH_DEVIATION_DEG,
    PLAYBACK_MAX_DELTA,
    INSPECTION_ORIGIN_TOLERANCE,
    OBSTRUCTION_CLEAR_FRAMES,
    OBSTRUCTION_EXIT_AREA_THRESHOLD,
    OBSTRUCTION_RETURN_STABLE_FRAMES,
    OBSTRUCTION_TRACK_GAIN_M1,
    OBSTRUCTION_TRACK_GAIN_M2,
    OBSTRUCTION_TRACK_GAIN_M0,
    OBSTRUCTION_CENTER_DEADZONE,
    OBSTRUCTION_MAX_TRACK_JUMP,
    OBSTRUCTION_RECOVERY_MAX_ERROR,
    OBSTRUCTION_MOTION_TIMEOUT_S,
    NAV_SETTLE_TOLERANCE,
    RETURN_TOLERANCE_DEG,
    RETURN_MAX_DELTA,
)



class HandlerState(Enum):
    IDLE      = "idle"
    CLEARING  = "clearing"
    WAIT_RETREAT = "wait_retreat"
    RETREATING = "retreating"
    WAIT_RETURN = "wait_return"
    WAIT_RECOVERY_VIEW = "wait_recovery_view"
    RETURNING = "returning"
    WAIT_RESUME = "wait_resume"
    FAULT = "fault"


@dataclass
class CheckPoint:
    """导航断点：清除完阻塞物后返回的位置。"""
    motor_angles:  np.ndarray   # [m0, m1, m2]  °
    sequence_step: int          # SequencePlayer 的步骤索引
    base_target: Optional[np.ndarray] = None
    route_stage: str = ""
    route_stage_kind: str = ""
    reference_view: Optional[bytes] = None
    reference_timestamp: Optional[float] = None


@dataclass
class HandlerDecision:
    """ObstructionHandler 每步的输出。"""
    state:     HandlerState
    delta_m0:  float
    delta_m1:  float
    delta_m2:  float
    target_m0: float
    target_m1: float
    target_m2: float
    resumed:   bool    # 兼容旧读取方，追踪更新不会自动恢复
    info:      str     # 调试文字
    clear_count: int = 0
    return_stable_frames: int = 0
    recovery_remaining: Optional[int] = None
    recovery_error: Optional[Tuple[float, float, float]] = None


class ObstructionHandler:
    """
    阻塞物追踪与清除状态机。

    Parameters
    ----------
    track_gain_m1 : float  左右追踪增益
    track_gain_m2 : float  上下追踪增益
    track_gain_m0 : float  前进追踪增益
    clear_frames  : int    连续 N 帧未检测到阻塞物才认为清除完成
    return_tol    : float  返回断点的到位容差（°）
    """

    def __init__(
        self,
        track_gain_m1: float = OBSTRUCTION_TRACK_GAIN_M1,
        track_gain_m2: float = OBSTRUCTION_TRACK_GAIN_M2,
        track_gain_m0: float = OBSTRUCTION_TRACK_GAIN_M0,
        clear_frames:  int   = OBSTRUCTION_CLEAR_FRAMES,
        return_tol:    float = RETURN_TOLERANCE_DEG,
        exit_area_threshold: float = OBSTRUCTION_EXIT_AREA_THRESHOLD,
        return_stable_frames: int = OBSTRUCTION_RETURN_STABLE_FRAMES,
        require_checkpoint_view: bool = False,
        recover_via_origin: bool = False,
    ):
        self.gain_m1      = track_gain_m1
        self.gain_m2      = track_gain_m2
        self.clear_frames = clear_frames
        self.return_tol   = return_tol
        self.exit_area_threshold = max(float(exit_area_threshold), 0.0)
        self.return_stable_frames = max(int(return_stable_frames), 1)

        self._state: HandlerState = HandlerState.IDLE
        self._checkpoint: Optional[CheckPoint] = None
        self._clear_count: int = 0   # 连续未检测到阻塞物的帧数
        self._return_stable_count: int = 0

        # 最近的追踪目标，用于检查反馈滞后和复用同帧指令。
        self._target: Optional[np.ndarray] = None
        self._last_center: Optional[np.ndarray] = None
        self._deadline = 0.0
        self._fault = ""
        self.require_checkpoint_view = require_checkpoint_view or recover_via_origin
        self.recover_via_origin = recover_via_origin
        self._outbound = []
        self.origin_path_detail = ""
        self.checkpoint_detail = ""
        self._origin_route = []
        self._origin_route_complete = False
        self.manual_recovery = False
        self.checkpoint_status = ""
        self._trace = []
        self._trace_sample_at: Optional[float] = None
        self._trace_feedback_angles: Optional[np.ndarray] = None
        self.trace_failure = ""
        self._return_index = -1
        self._return_hold_angles: Optional[np.ndarray] = None
        self._held_recovery_mode: Optional[HandlerState] = None
        self._recovery_view_after = 0.0
        self._recovery_view_deadline = 0.0
        self._recovery_progress_at = 0.0
        self._recovery_best_error = float("inf")

    # ── 状态查询 ──────────────────────────────────────────────────

    @property
    def state(self) -> HandlerState:
        return self._state

    @property
    def is_active(self) -> bool:
        return self._state != HandlerState.IDLE

    @property
    def checkpoint(self) -> Optional[CheckPoint]:
        return self._checkpoint

    # ── 外部接口 ──────────────────────────────────────────────────

    def save_checkpoint(
        self,
        motor_angles: Tuple[float, float, float],
        sequence_step: int,
        base_target: Optional[Tuple[float, float, float]] = None,
        route_stage: str = "",
        route_stage_kind: str = "",
        reference_view: Optional[bytes] = None,
        reference_timestamp: Optional[float] = None,
    ):
        """导航被中断时，由 NavController 调用保存断点。"""
        self._checkpoint = CheckPoint(
            motor_angles  = np.array(motor_angles, dtype=np.float32),
            sequence_step = sequence_step,
            base_target=(
                np.array(base_target, dtype=np.float32)
                if base_target is not None else None
            ),
            route_stage=str(route_stage),
            route_stage_kind=str(route_stage_kind),
            reference_view=reference_view,
            reference_timestamp=reference_timestamp,
        )
        print(f"[ObstructionHandler] 断点已保存: 步骤={sequence_step}  "
              f"位置=({motor_angles[0]:.1f}, {motor_angles[1]:.1f}, {motor_angles[2]:.1f}) "
              f"阶段={route_stage or '-'}")

    def start_clearing(
        self, current_motor_angles: Tuple[float, float, float],
        center: Optional[Tuple[float, float]] = None,
    ):
        """切换到 CLEARING 模式（由 NavController 在检测到阻塞物时调用）。"""
        self._state = HandlerState.CLEARING
        self._clear_count = 0
        self._return_stable_count = 0
        self._target = np.array(current_motor_angles, dtype=np.float32)
        self._last_center = np.asarray(center) if center is not None else None
        self._deadline = time.monotonic() + OBSTRUCTION_MOTION_TIMEOUT_S
        print("[ObstructionHandler] → CLEARING 追踪阻塞物")

    @staticmethod
    def _angles_text(angles: np.ndarray) -> str:
        return "(" + ", ".join(f"{angle:.1f}" for angle in angles) + ")°"

    def seed_outbound(self, angles: Tuple[float, float, float]) -> None:
        if not self.recover_via_origin:
            return
        cur = np.asarray(angles)
        if self.valid_angles(cur) and np.all(np.abs(cur) <= INSPECTION_ORIGIN_TOLERANCE):
            self._outbound = [cur.copy()]
            self.origin_path_detail = ""
        else:
            self.origin_path_detail = "启动时三轴未处于允许的原点范围，实测 " + self._angles_text(cur)

    def observe_outbound(self, angles: np.ndarray) -> None:
        if not self.recover_via_origin:
            return
        if not self.valid_angles(angles):
            if self._outbound:
                self._outbound.clear()
                self.origin_path_detail = "巡检中电机反馈无效，实测 " + self._angles_text(angles)
            return
        if np.all(np.abs(angles) <= CHECKPOINT_WAYPOINT_TOLERANCE):
            self._outbound = [angles.copy()]
            self.origin_path_detail = ""
            return
        if not self._outbound:
            return
        last = self._outbound[-1]
        distance = np.abs(angles - last)
        if np.all(distance < CHECKPOINT_WAYPOINT_TOLERANCE):
            return
        if len(self._outbound) >= CHECKPOINT_ORIGIN_MAX_POINTS:
            self.origin_path_detail = f"实际路线超过 {CHECKPOINT_ORIGIN_MAX_POINTS} 个记录点"
        elif np.any(distance > CHECKPOINT_TRACE_MAX_STEP):
            self.origin_path_detail = (
                "巡检中相邻实测点跳变，上一点 " + self._angles_text(last)
                + "，新点 " + self._angles_text(angles)
                + "，差值 " + self._angles_text(distance)
            )
        else:
            self._outbound.append(angles.copy())
            return
        self._outbound.clear()

    def _begin_motion(self, state: HandlerState, timeout: float) -> None:
        self._state = state
        self._return_stable_count = 0
        self._reset_motor_progress()
        self._return_hold_angles = None
        self._held_recovery_mode = None
        self._fault = ""
        self._deadline = time.monotonic() + timeout
        self.checkpoint_status = ""

    def _confirm_origin_recovery(self, cur: np.ndarray) -> bool:
        if self._state == HandlerState.WAIT_RETREAT:
            start = self._origin_route[-1] if self._origin_route else self._checkpoint.motor_angles
            if not self._position_matches(cur - start):
                self.checkpoint_status = "checkpoint_position_mismatch"
                self.checkpoint_detail = (
                    "断点 " + self._angles_text(self._checkpoint.motor_angles)
                    + "，当前 " + self._angles_text(cur)
                    + "，允许偏差 " + self._angles_text(np.asarray(CHECKPOINT_WAYPOINT_TOLERANCE))
                )
                return False
            if not self._outbound:
                self.checkpoint_status = "origin_path_unavailable"
                self.checkpoint_detail = self.origin_path_detail or "任务中未记录到三轴原点"
                return False
            if not self._origin_route and np.any(np.abs(cur - self._outbound[-1]) > CHECKPOINT_TRACE_MAX_STEP):
                self.checkpoint_status = "origin_path_unavailable"
                self.checkpoint_detail = (
                    "断点与最后实测路线点间隔过大，末点 " + self._angles_text(self._outbound[-1])
                    + "，当前 " + self._angles_text(cur)
                )
                return False
            if not self._origin_route:
                self._origin_route = [self._checkpoint.motor_angles]
                self._trace = self._outbound.copy()
                self._return_index = len(self._trace) - 1
            elif not self._trace:
                self.checkpoint_status = "origin_path_unavailable"
                return False
            self._origin_route_complete = False
            self._begin_motion(HandlerState.RETREATING, CHECKPOINT_ORIGIN_TIMEOUT_S)
            return True

        if not self._origin_route_complete:
            self.checkpoint_status = "origin_path_unavailable"
            return False
        origin = self._origin_route[-1]
        if not self._position_matches(cur) or not self._position_matches(cur - origin):
            self.checkpoint_status = "origin_position_mismatch"
            return False
        self._trace = self._combine_return_points(self._origin_route)
        self._return_index = len(self._trace) - 2
        if self._return_index == 0:
            self._return_index = -1
        self._begin_motion(HandlerState.RETURNING, CHECKPOINT_ORIGIN_TIMEOUT_S)
        return True

    def select_manual_recovery(self, angles: Tuple[float, float, float]) -> bool:
        if not self.recover_via_origin or self._state not in (
            HandlerState.WAIT_RETREAT, HandlerState.WAIT_RETURN, HandlerState.WAIT_RESUME,
        ):
            return False
        cur = np.asarray(angles)
        if self._checkpoint is None or not self.valid_angles(cur):
            return False
        if self.recording_trace:
            self.record_trace(angles)
            return self.recording_trace

        checkpoint = self._checkpoint.motor_angles
        limit = OBSTRUCTION_RECOVERY_MAX_ERROR
        if self._return_hold_angles is not None:
            if not self._position_matches(cur - self._return_hold_angles):
                return False
            if self._held_recovery_mode == HandlerState.RETREATING:
                prefix = self._origin_route or [checkpoint]
            elif self._return_index >= 0:
                prefix = self._trace[:self._return_index + 1]
            else:
                prefix = [checkpoint]
            limit = np.maximum(limit, CHECKPOINT_TRACE_MAX_STEP)
        elif self._state == HandlerState.WAIT_RESUME:
            prefix = [checkpoint]
        else:
            prefix = self._origin_route or [checkpoint]

        if np.any(np.abs(cur - prefix[-1]) > limit):
            return False
        self.discard_trace()
        self._trace = [*prefix, cur.copy()]
        self._trace_sample_at = time.monotonic()
        self._trace_feedback_angles = cur.copy()
        self.trace_failure = ""
        self.manual_recovery = True
        self._state = HandlerState.WAIT_RETURN
        self.checkpoint_status = ""
        return True

    @property
    def recording_trace(self) -> bool:
        return self._trace_sample_at is not None

    def begin_trace(self, angles: Tuple[float, float, float]) -> None:
        if self._trace_sample_at is not None:
            return
        self.discard_trace()
        if self._checkpoint is None:
            return
        cur = np.asarray(angles)
        if not self.valid_angles(cur) or np.any(
            np.abs(cur - self._checkpoint.motor_angles) > OBSTRUCTION_RECOVERY_MAX_ERROR
        ):
            return
        self._trace = [self._checkpoint.motor_angles, cur.copy()]
        self._trace_sample_at = time.monotonic()
        self._trace_feedback_angles = cur.copy()
        self.trace_failure = ""

    def discard_trace(self) -> None:
        self._trace.clear()
        self._trace_sample_at = None
        self._trace_feedback_angles = None
        self._return_hold_angles = None
        self._held_recovery_mode = None
        self._return_index = -1

    def record_trace(self, angles: Tuple[float, float, float]) -> None:
        if self._trace_sample_at is None:
            return
        now = time.monotonic()
        cur = np.asarray(angles)
        previous = self._trace_feedback_angles
        elapsed = now - self._trace_sample_at
        distance = np.abs(cur - previous) if self.valid_angles(cur) else None
        if distance is None:
            self.trace_failure = "手动记录收到无效三轴反馈：" + self._angles_text(cur)
        elif elapsed > CHECKPOINT_TRACE_MAX_GAP_S and np.any(distance > CHECKPOINT_WAYPOINT_TOLERANCE):
            self.trace_failure = f"三轴实测反馈间隔过长：{elapsed:.2f} s"
        elif np.any(distance > CHECKPOINT_TRACE_MAX_STEP):
            self.trace_failure = (
                "连续电机反馈跳变，上一点 " + self._angles_text(previous)
                + "，当前 " + self._angles_text(cur)
                + "，差值 " + self._angles_text(distance)
            )
        else:
            self._trace_feedback_angles = cur.copy()
            self._trace_sample_at = now
            if np.all(np.abs(cur - self._trace[-1]) < CHECKPOINT_WAYPOINT_TOLERANCE):
                return
            if len(self._trace) < CHECKPOINT_TRACE_MAX_POINTS:
                self._trace.append(cur.copy())
                return
            self.trace_failure = f"达到手动路线记录上限（{CHECKPOINT_TRACE_MAX_POINTS} 点）"
        self.discard_trace()

    @staticmethod
    def _combine_return_points(points: list) -> list:
        """Coalesce small collinear moves within the playback delta limits."""
        if len(points) < 3:
            return points.copy()
        limit = np.array(tuple(PLAYBACK_MAX_DELTA.values()))
        combined = [points[0]]
        previous_index = 0
        for index in range(2, len(points)):
            start, end = points[previous_index], points[index]
            span = end - start
            section = np.asarray(points[previous_index:index + 1])
            squared_length = float(span @ span)
            if squared_length == 0.0:
                can_combine = bool(np.all(section == start))
            elif np.any(np.abs(span) > limit) or np.any(np.diff(section, axis=0) * np.sign(span) < 0):
                can_combine = False
            else:
                offsets = section[1:-1] - start
                fractions = offsets @ span / squared_length
                errors = offsets - fractions[:, None] * span
                can_combine = bool(np.all(np.abs(errors) <= CHECKPOINT_RETURN_PATH_DEVIATION_DEG))
            if not can_combine:
                previous_index = index - 1
                combined.append(points[previous_index])
        combined.append(points[-1])
        return combined

    @staticmethod
    def valid_angles(angles: np.ndarray) -> bool:
        return angles.shape == (3,) and all(
            low <= angles[axis] <= high for axis, (low, high) in MOTOR_LIMITS.items()
        )

    def confirm(
        self, current_motor_angles: Tuple[float, float, float],
        view: Optional[bytes] = None,
    ) -> bool:
        """Authorize bounded return or accept the rechecked endpoint."""
        self.checkpoint_detail = ""
        cur = np.asarray(current_motor_angles)
        if self._checkpoint is None or not self.valid_angles(cur):
            self.checkpoint_status = "invalid_motor_feedback"
            return False
        error = np.abs(cur - self._checkpoint.motor_angles)
        if self.require_checkpoint_view and view is None:
            self.checkpoint_status = "checkpoint_view_unavailable"
            return False
        if (self._state in (HandlerState.WAIT_RETURN, HandlerState.WAIT_RETREAT)
                and self._return_hold_angles is not None):
            if not self._position_matches(cur - self._return_hold_angles):
                self.checkpoint_status = "return_hold_position_mismatch"
                self.checkpoint_detail = (
                    "暂停位置 " + self._angles_text(self._return_hold_angles)
                    + "，当前 " + self._angles_text(cur)
                )
                return False
            motion = self._held_recovery_mode or HandlerState.RETURNING
            timeout = CHECKPOINT_ORIGIN_TIMEOUT_S if motion == HandlerState.RETREATING else CHECKPOINT_TRACE_TIMEOUT_S
            self._begin_motion(motion, timeout)
            return True
        if (self.recover_via_origin and not self.manual_recovery
                and self._state in (HandlerState.WAIT_RETREAT, HandlerState.WAIT_RETURN)):
            return self._confirm_origin_recovery(cur)
        if self._state == HandlerState.WAIT_RETURN:
            outside_local_range = np.any(error > OBSTRUCTION_RECOVERY_MAX_ERROR)
            has_trace = self.recording_trace
            if has_trace:
                last_angles = self._trace[-1]
                if np.any(np.abs(cur - last_angles) > CHECKPOINT_WAYPOINT_TOLERANCE):
                    self.checkpoint_status = "return_start_mismatch"
                    self.checkpoint_detail = (
                        "轨迹末点 " + self._angles_text(last_angles)
                        + "，当前 " + self._angles_text(cur)
                    )
                    return False
                self._trace = self._combine_return_points(self._trace)
                self._return_index = len(self._trace) - 2
                if self._return_index == 0:
                    self._return_index = -1
            elif outside_local_range:
                self.checkpoint_status = "return_path_unavailable"
                self.checkpoint_detail = self.trace_failure or "当前位置缺少连续三轴回程记录"
                return False
            else:
                self.discard_trace()
            self._trace_sample_at = None
            timeout = CHECKPOINT_TRACE_TIMEOUT_S if has_trace else OBSTRUCTION_MOTION_TIMEOUT_S
            self._begin_motion(HandlerState.RETURNING, timeout)
            return True
        if self._state == HandlerState.WAIT_RESUME:
            if not self._position_matches(error):
                self._state = HandlerState.WAIT_RETURN
                self.checkpoint_status = "checkpoint_position_mismatch"
                return False
            self.checkpoint_status = ""
            return True
        return False

    def _position_matches(self, error: np.ndarray) -> bool:
        return (
            np.all(np.abs(error) <= CHECKPOINT_WAYPOINT_TOLERANCE)
            if self.require_checkpoint_view else
            abs(error[0]) <= NAV_SETTLE_TOLERANCE[0] and np.all(np.abs(error[1:]) <= self.return_tol)
        )

    def wait_for_return(self, motor_angles: Optional[Tuple[float, float, float]] = None) -> bool:
        if self._checkpoint is None:
            return False
        if self._state == HandlerState.WAIT_RECOVERY_VIEW:
            self._park_recovery_view()
            return True
        if self._state in (HandlerState.RETURNING, HandlerState.RETREATING):
            if motor_angles is None:
                return False
            cur = np.asarray(motor_angles)
            if not self.valid_angles(cur):
                return False
            self._held_recovery_mode = self._state
            self._return_hold_angles = cur.copy()
            self._state = (HandlerState.WAIT_RETREAT if self._state == HandlerState.RETREATING
                           else HandlerState.WAIT_RETURN)
            self.checkpoint_status = "recovery_paused_by_operator"
            self.checkpoint_detail = "保留回程点，暂停时三轴实测 " + self._angles_text(cur)
            return True
        if self._state not in (HandlerState.WAIT_RETREAT, HandlerState.WAIT_RETURN, HandlerState.WAIT_RESUME):
            self._state = (HandlerState.WAIT_RETREAT if self.recover_via_origin and not self.manual_recovery
                           and not self._origin_route_complete else HandlerState.WAIT_RETURN)
        return True

    def fail(self, reason: str) -> None:
        self._state = HandlerState.FAULT
        self.discard_trace()
        self._fault = reason

    def _hold(self, cur: np.ndarray, info: str) -> HandlerDecision:
        self._target = cur.copy()
        return HandlerDecision(
            self._state, 0.0, 0.0, 0.0, *cur, False, info,
            clear_count=self._clear_count,
            return_stable_frames=self._return_stable_count,
        )

    def reset(self, *, preserve_outbound: bool = False):
        """完全重置（切换新路径或退出自主模式时调用）。"""
        self._state = HandlerState.IDLE
        self._fault = ""
        self._checkpoint = None
        if not preserve_outbound:
            self._outbound.clear()
            self.origin_path_detail = ""
        self.checkpoint_detail = ""
        self._origin_route.clear()
        self._origin_route_complete = False
        self.manual_recovery = False
        self._clear_count = 0
        self._return_stable_count = 0
        self._target = None
        self.discard_trace()
        self.trace_failure = ""
        self.checkpoint_status = ""

    # ── 核心更新 ──────────────────────────────────────────────────

    def _wait_for_recovery_view(self, cur: np.ndarray, reason: str) -> HandlerDecision:
        self._held_recovery_mode = self._state
        self._return_hold_angles = cur.copy()
        self._recovery_view_after = time.monotonic()
        self._recovery_view_deadline = min(
            self._deadline, self._recovery_view_after + CHECKPOINT_RECOVERY_VIEW_WAIT_S,
        )
        self._state = HandlerState.WAIT_RECOVERY_VIEW
        self.checkpoint_status = reason
        return self._hold(cur, "暂停移动，等待新内镜画面")

    def _park_recovery_view(self) -> None:
        self._state = (HandlerState.WAIT_RETREAT if self._held_recovery_mode == HandlerState.RETREATING
                       else HandlerState.WAIT_RETURN)
        self.checkpoint_status = "recovery_view_unavailable"

    def _step_waiting_for_recovery_view(
        self, cur: np.ndarray, visual_fresh: bool, view: Optional[bytes], view_timestamp: float,
        feedback_is_new: bool, blocked: bool,
    ) -> HandlerDecision:
        now = time.monotonic()
        if now >= self._recovery_view_deadline:
            self._park_recovery_view()
            return self._hold(cur, "新画面未及时恢复，路线和进度已保留")
        if (not feedback_is_new or not visual_fresh or blocked
                or (self.require_checkpoint_view and (view is None or view_timestamp <= self._recovery_view_after))):
            return self._hold(cur, "等待新内镜画面")
        if not self._position_matches(cur - self._return_hold_angles):
            self._park_recovery_view()
            self.checkpoint_status = "return_hold_position_mismatch"
            return self._hold(cur, "等待期间三轴位置发生变化，自动动作保持暂停")

        deadline = self._deadline
        self._begin_motion(self._held_recovery_mode, deadline - now)
        self._deadline = deadline
        return self._hold(cur, "新画面已恢复，继续原路线")

    def update(
        self,
        obstruction_detected: bool,
        obstruction_cx:       float,
        obstruction_cy:       float,
        depth_mean_mm:        float,
        current_motor_angles: Tuple[float, float, float],
        obstruction_area:     Optional[float] = None,
        visual_fresh:         bool = True,
        visual_is_new:        bool = True,
        motor_feedback_is_new: bool = True,
        view: Optional[bytes] = None,
        view_timestamp: float = 0.0,
    ) -> HandlerDecision:
        """
        每帧调用，根据当前状态输出电机指令。

        Parameters
        ----------
        obstruction_detected : 本帧是否检测到阻塞物
        obstruction_cx/cy    : 阻塞物质心（归一化 [-1,1]）
        depth_mean_mm        : 当前腔道平均深度（mm）
        current_motor_angles : 当前电机实际角度 (m0, m1, m2)

        Returns
        -------
        HandlerDecision
        """
        cur = np.array(current_motor_angles, dtype=np.float32)

        significant_obstruction = obstruction_detected and (
            obstruction_area is None or not np.isfinite(obstruction_area)
            or obstruction_area > self.exit_area_threshold
        )
        if self._state == HandlerState.WAIT_RECOVERY_VIEW:
            if self._checkpoint is None or not self.valid_angles(cur):
                self.fail("invalid motor feedback")
                return self._hold(cur, self._fault)
            return self._step_waiting_for_recovery_view(
                cur, visual_fresh, view, view_timestamp, motor_feedback_is_new,
                significant_obstruction and self._held_recovery_mode == HandlerState.RETURNING,
            )

        if self._state in (HandlerState.CLEARING, HandlerState.RETURNING, HandlerState.RETREATING):
            if time.monotonic() >= self._deadline:
                self.fail("Layer 3 motion timed out")
            elif self._checkpoint is None or not self.valid_angles(cur):
                self.fail("invalid motor feedback")
            elif self._state in (HandlerState.RETURNING, HandlerState.RETREATING) and (
                not visual_fresh or (self.require_checkpoint_view and view is None)
            ):
                reason = "visual data stale" if not visual_fresh else "camera frame unavailable"
                return self._wait_for_recovery_view(cur, reason)
            elif not visual_fresh:
                self.fail("visual data stale")
            elif self._state == HandlerState.CLEARING and np.any(
                np.abs(cur - self._checkpoint.motor_angles) > OBSTRUCTION_RECOVERY_MAX_ERROR
            ):
                self.fail("motor feedback outside checkpoint range")

        if self._state == HandlerState.CLEARING:
            return self._step_tracking(
                obstruction_detected, obstruction_cx, obstruction_cy,
                cur, obstruction_area, visual_is_new,
            )
        if self._state == HandlerState.RETREATING:
            return self._step_returning(cur, motor_feedback_is_new, significant_obstruction)
        if self._state == HandlerState.RETURNING:
            if significant_obstruction:
                self.fail("obstruction reappeared during return")
            else:
                return self._step_returning(cur, motor_feedback_is_new)
        info = self._fault if self._state == HandlerState.FAULT else self._state.value
        return self._hold(cur, info)

    def _step_tracking(
        self, detected: bool, cx: float, cy: float, cur: np.ndarray,
        area: Optional[float], visual_is_new: bool,
    ) -> HandlerDecision:
        if not visual_is_new:
            # 控制循环快于视觉时复用上一帧有界目标。
            return HandlerDecision(
                self._state, 0.0, 0.0, 0.0, *self._target, False,
                "waiting for new visual frame", clear_count=self._clear_count,
            )

        center = np.array([cx, cy])
        if detected and (not np.isfinite(center).all() or np.any(np.abs(center) > 1)
                         or (area is not None and not 0 <= area <= 1)):
            self.fail("invalid obstruction observation")
            return self._hold(cur, self._fault)
        if not detected or (area is not None and area <= self.exit_area_threshold):
            self._clear_count += 1
            if self._clear_count >= self.clear_frames:
                self._state = HandlerState.WAIT_RETURN
            return self._hold(cur, "target not visible; verify obstruction before returning")

        self._clear_count = 0
        if self._last_center is not None and (
            np.linalg.norm(center - self._last_center) > OBSTRUCTION_MAX_TRACK_JUMP
        ):
            return self._hold(cur, "obstruction center jumped")
        self._last_center = center
        error = np.sign(center) * np.maximum(np.abs(center) - OBSTRUCTION_CENTER_DEADZONE, 0)
        correction = error * (self.gain_m1, self.gain_m2)
        if np.any(np.abs(self._target[1:] - cur[1:]) > [NAV_SETTLE_TOLERANCE[i] for i in (1, 2)]):
            return self._hold(cur, "steering feedback lag")

        target = cur.copy()
        for i, offset in enumerate(OBSTRUCTION_RECOVERY_MAX_ERROR[1:], 1):
            reference = self._checkpoint.motor_angles[i]
            lo, hi = MOTOR_LIMITS[i]
            delta = np.clip(correction[i - 1], -RETURN_MAX_DELTA[i], RETURN_MAX_DELTA[i])
            target[i] = np.clip(cur[i] + delta, max(lo, reference - offset), min(hi, reference + offset))
        self._target = target
        return HandlerDecision(
            self._state, *(target - cur), *target, False, "tracking obstruction",
        )

    def _reset_motor_progress(self) -> None:
        self._recovery_progress_at = time.monotonic()
        self._recovery_best_error = float("inf")

    def _observe_recovery_progress(self, cur: np.ndarray, goal: np.ndarray) -> bool:
        error = float(np.sum(np.abs(goal - cur)))
        if error <= self._recovery_best_error - CHECKPOINT_MIN_MOTOR_STEP_DEG:
            self._recovery_best_error = error
            self._recovery_progress_at = time.monotonic()
        if time.monotonic() - self._recovery_progress_at < CHECKPOINT_MOTOR_STALL_S:
            return True
        self._held_recovery_mode = self._state
        self._return_hold_angles = cur.copy()
        self._state = (HandlerState.WAIT_RETREAT if self._state == HandlerState.RETREATING
                       else HandlerState.WAIT_RETURN)
        self.checkpoint_status = "recovery_motor_stalled"
        self.checkpoint_detail = (
            "实测 " + self._angles_text(cur) + "，当前回程点 " + self._angles_text(goal)
            + "，剩余误差 " + self._angles_text(goal - cur)
        )
        return False

    def _step_returning(
        self, cur: np.ndarray, feedback_is_new: bool, obstructed: bool = False,
    ) -> HandlerDecision:
        retreat = self._state == HandlerState.RETREATING
        final = self._return_index < 0
        if final:
            goal = np.zeros(3) if retreat else self._checkpoint.motor_angles
        else:
            goal = self._trace[self._return_index]
        error = goal - cur
        if retreat and obstructed:
            # The last sampled pose can be slightly deeper than the settled
            # checkpoint. Skip only nearby points that would reinsert the tip.
            skipped = False
            while self._return_index >= 0 and error[0] < -CHECKPOINT_WAYPOINT_TOLERANCE[0]:
                if np.any(np.abs(error) > OBSTRUCTION_RECOVERY_MAX_ERROR):
                    self._state = HandlerState.WAIT_RETREAT
                    self.checkpoint_status = "retreat_requires_advance"
                    self.checkpoint_detail = (
                        "当前 " + self._angles_text(cur) + "，预定点 " + self._angles_text(goal)
                    )
                    return self._hold(cur, "撤回路线需要向前推进，已停止并保留断点")
                self._return_index -= 1
                skipped = True
                final = self._return_index < 0
                goal = np.zeros(3) if final else self._trace[self._return_index]
                error = goal - cur
            if skipped:
                self._reset_motor_progress()
                self._return_stable_count = 0
        reach = CHECKPOINT_TRACE_MAX_STEP if self._trace else OBSTRUCTION_RECOVERY_MAX_ERROR
        if self.recover_via_origin and self._trace:
            reach = np.add(reach, np.multiply(2, CHECKPOINT_WAYPOINT_TOLERANCE))
        if np.any(np.abs(error) > np.add(reach, CHECKPOINT_WAYPOINT_TOLERANCE)):
            self.fail("motor feedback outside active recovery waypoint")
            return self._hold(cur, self._fault)

        if not self._position_matches(error):
            if feedback_is_new and not self._observe_recovery_progress(cur, goal):
                return self._hold(cur, "电机位置未继续接近当前回程点，路线已保留")
            self._return_stable_count = 0
        elif feedback_is_new:
            self._return_stable_count += 1

        required = self.return_stable_frames if final else 1
        if self._return_stable_count >= required:
            if retreat:
                previous = self._origin_route[-1]
                recorded_limit = np.add(CHECKPOINT_TRACE_MAX_STEP, np.multiply(2, CHECKPOINT_WAYPOINT_TOLERANCE))
                if np.any(np.abs(cur - previous) > recorded_limit):
                    self.fail("recorded retreat position was discontinuous")
                    return self._hold(cur, self._fault)
                self._origin_route.append(cur.copy())
                if final:
                    self._origin_route_complete = True
                    self._state = HandlerState.WAIT_RETURN
                    self.discard_trace()
                    return self._hold(cur, "origin reached; retreat route saved")
            if final:
                self._state = HandlerState.WAIT_RESUME
                self.discard_trace()
                self.checkpoint_status = ""
                return self._hold(cur, "三轴位置已到位，等待确认继续巡检")
            self._return_index -= 1
            self._reset_motor_progress()
            if not retreat and self._return_index == 0:
                self._return_index = -1
            self._return_stable_count = 0
            self.checkpoint_status = ""
            return self._hold(cur, "已核对当前回程点，等待下一点")

        target = cur.copy()
        for i in range(3):
            delta = np.clip(error[i], -PLAYBACK_MAX_DELTA[i], PLAYBACK_MAX_DELTA[i])
            target[i] = np.clip(cur[i] + delta, *MOTOR_LIMITS[i])
        if retreat and obstructed:
            target[0] = max(target[0], cur[0])
        return HandlerDecision(
            self._state, *(target - cur), *target, False,
            self.checkpoint_status or "returning motors to checkpoint",
            return_stable_frames=self._return_stable_count,
            recovery_remaining=max(1, self._return_index + (2 if retreat else 1)),
            recovery_error=tuple(float(value) for value in error),
        )
