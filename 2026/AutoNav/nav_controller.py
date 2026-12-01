# -*- coding: utf-8 -*-
"""
AutoNavController — 自主导航总控制器
=====================================
集成三层架构：SequencePlayer + JunctionGuide + ObstructionHandler

状态机
------
IDLE        未启动
NAVIGATING  序列导航 + 岔口修正（正常导航）
CLEARING    阻塞物转向追踪
WAIT_RETURN 等待确认返回断点
WAIT_RETREAT 等待确认撤回原点
RETREATING  沿巡检实测位姿撤回并记录路线
RETURNING   沿已记录的撤回路线返回断点
WAIT_RESUME 到位后等待确认续航
FAULT       Layer 3 停止并等待人工处理
DONE        当前路径序列播放完毕（已到达目标部位）

主程序集成方式（在主循环中）
----------------------------
    from AutoNav import AutoNavController
    ctrl = AutoNavController(demo_dir="BC/expert_demos", motor_group=mg)
    ctrl.start(path_label=2, current_motor_angles=mg.get_cached_angles())

    # 每帧：
    vis = get_visual_features()   # 从视觉线程读取
    dec = ctrl.step(
        motor_angles = mg.get_cached_angles(),
        visual       = vis,
    )
    if dec.active:
        mg.set_motor_position(0, dec.target_m0, max_speed=25)
        mg.set_motor_position(1, dec.target_m1, max_speed=15)
        mg.set_motor_position(2, dec.target_m2, max_speed=15)
"""

from dataclasses import dataclass, field
from enum import Enum
from typing import Optional, Tuple, Dict, Any, Sequence
import time
import numpy as np

from .config import (
    BIFUR_AREA_THRESHOLD,
    CHECKPOINT_WAYPOINT_TOLERANCE,
    CHECKPOINT_PAUSE_MIN_STABLE_S,
    CHECKPOINT_PAUSE_TIMEOUT_S,
    BIFUR_MAX_TRACK_JUMP,
    BIFUR_STABLE_FRAMES,
    BIFUR_VISUAL_MAX_AGE_S,
    CONTROL_LOOP_HZ,
    MOTOR_LIMITS,
    NAV_SETTLE_TIMEOUT_S,
    NAV_SETTLE_TOLERANCE,
    OBSTRUCTION_ENTER_AREA_THRESHOLD,
    OBSTRUCTION_EXIT_AREA_THRESHOLD,
    OBSTRUCTION_MAX_TRACK_JUMP,
    OBSTRUCTION_TRIGGER_FRAMES,
    OBSTRUCTION_VISUAL_MAX_AGE_S,
    PLAYBACK_MAX_DELTA,
)
from .sequence_player import SequencePlayer
from .inspection_player import DEFAULT_INSPECTION_ROUTE, InspectionSequencePlayer
from .junction_guide import (
    JunctionGuide,
    junction_distance_weight,
    junction_progress_weight,
)
from .obstruction_handler import ObstructionHandler, HandlerState
from .checkpoint_view import usable_view


class NavMode(Enum):
    IDLE       = "idle"
    PAUSED     = "paused"
    NAVIGATING = "navigating"
    SETTLING   = "settling"
    CLEARING   = "clearing"
    CAPTURING   = "capturing_checkpoint"
    WAIT_RETREAT = "wait_retreat"
    RETREATING  = "retreating"
    WAIT_RETURN = "wait_return"
    WAIT_RECOVERY_VIEW = "wait_recovery_view"
    RETURNING   = "returning"
    WAIT_RESUME = "wait_resume"
    FAULT       = "fault"
    DONE       = "done"


@dataclass
class NavDecision:
    """AutoNavController 每帧的决策输出。"""
    mode:      NavMode

    # 电机目标绝对角度（°）
    target_m0: float = 0.0
    target_m1: float = 0.0
    target_m2: float = 0.0

    # 本帧增量（调试用）
    delta_m0:  float = 0.0
    delta_m1:  float = 0.0
    delta_m2:  float = 0.0

    # 导航进度
    progress:  float = 0.0    # 0.0 ~ 1.0
    step:      int   = 0
    total_steps: int = 0

    # 岔口修正量（调试）
    junction_corr_m1: float = 0.0
    junction_corr_m2: float = 0.0
    junction_active: bool = False
    junction_center_distance: float = 0.0
    junction_strength: float = 0.0
    junction_gate_reason: str = ""
    junction_stable_frames: int = 0
    visual_age_s: float = 0.0

    # 阻塞物状态
    obstruction_detected: bool = False
    obstruction_area: float = 0.0
    obstruction_gate_reason: str = ""
    obstruction_stable_frames: int = 0
    obstruction_clear_frames: int = 0
    checkpoint_step: int = -1

    # 是否有有效指令（IDLE/DONE 时为 False）
    active: bool = True

    info: str = ""
    route_stage: str = ""
    route_stage_kind: str = ""
    route_stage_progress: float = 0.0
    recovery_remaining: Optional[int] = None
    recovery_error: Optional[Tuple[float, float, float]] = None


class AutoNavController:
    """
    支气管自主巡检总控制器。

    Parameters
    ----------
    demo_dir    : str   BC 专家演示目录（包含 *.json 文件）
    motor_group : 可选，MotorGroup2025 实例（用于内部限位，若为 None 则不限位）
    """

    def __init__(
        self,
        demo_dir: str,
        motor_group=None,
        enable_junction: bool = False,
        enable_obstruction: bool = False,
        require_checkpoint_view: bool = False,
        recover_via_origin: bool = False,
    ):
        self.demo_dir    = demo_dir
        self.motor_group = motor_group
        # 分层验证默认仅启用 Layer 1；Layer 2/3 必须由 UI 明确开启。
        self.enable_junction = enable_junction
        self.enable_obstruction = enable_obstruction

        self._mode:   NavMode = NavMode.IDLE
        self._player: Optional[SequencePlayer] = None
        self._junction = JunctionGuide()
        self.recover_via_origin = recover_via_origin
        self._obstruction = ObstructionHandler(
            require_checkpoint_view=require_checkpoint_view, recover_via_origin=recover_via_origin,
        )
        self._last_clear_view = {}
        self._last_clear_angles: Optional[np.ndarray] = None
        self._pause_deadline = 0.0
        self._pause_stationary_since = 0.0
        self._pause_stationary_count = 0
        self._pause_stationary_angles: Optional[np.ndarray] = None

        # Layer 1 基础目标与最终控制目标分离。Layer 2 只能在基础目标上
        # 施加有限偏置，不能逐帧累积并覆盖原始采集路径。
        self._base_target: Optional[np.ndarray] = None
        self._target: Optional[np.ndarray] = None

        self._step_count: int = 0
        self._settle_count: int = 0
        self._limit_resume_delta = False
        self._junction_valid_frames: int = 0
        self._last_bifur_center: Optional[Tuple[float, float]] = None
        self._last_route_stage: Optional[Tuple[str, str]] = None
        self._obstruction_candidate_frames: int = 0
        self._last_obstruction_visual_timestamp: Optional[float] = None
        self._last_obstruction_stage: Optional[Tuple[str, str]] = None
        self._last_obstruction_center: Optional[Tuple[float, float]] = None

    # ── 生命周期 ──────────────────────────────────────────────────

    def start(
        self,
        path_label: int,
        current_motor_angles: Tuple[float, float, float],
        demo_file: Optional[str] = None,
    ):
        """
        开始自主导航。

        Parameters
        ----------
        path_label            : 目标支气管标签（见 BC/model.py BRONCHUS_PATHS）
        current_motor_angles  : 当前电机角度 (m0, m1, m2)，作为序列起点
        """
        try:
            self._player = SequencePlayer(
                self.demo_dir, path_label, demo_file=demo_file
            )
        except ValueError as e:
            print(f"[AutoNav] 无法加载序列: {e}")
            return

        self._player.reset(current_motor_angles)
        self._junction.reset()
        self._reset_junction_gate()
        self._obstruction.reset()
        self._obstruction.seed_outbound(current_motor_angles)
        self._last_clear_view = {}
        self._last_clear_angles = None
        self._reset_obstruction_gate()

        self._base_target = np.array(current_motor_angles, dtype=np.float32)
        self._target = self._base_target.copy()
        self._mode = NavMode.NAVIGATING
        self._step_count = 0
        self._settle_count = 0
        self._limit_resume_delta = False

        print(f"[AutoNav] 启动 path_label={path_label}  "
              f"总步数={self._player.total_steps}")

    def start_inspection(
        self,
        current_motor_angles: Tuple[float, float, float],
        source_files: Optional[Dict[str, str]] = None,
        route: Optional[Sequence[Tuple[str, int, str]]] = None,
    ):
        """按给定动作顺序启动全流程；未指定时使用原有五叶段顺序。"""
        self._player = InspectionSequencePlayer(
            self.demo_dir,
            route=route if route is not None else DEFAULT_INSPECTION_ROUTE,
            source_files=source_files,
        )
        self._player.reset(current_motor_angles)
        self._junction.reset()
        self._reset_junction_gate()
        self._obstruction.reset()
        self._obstruction.seed_outbound(current_motor_angles)
        self._last_clear_view = {}
        self._last_clear_angles = None
        self._reset_obstruction_gate()

        # Layer 2/3 均由 UI 显式选择；此处不覆盖调用方的设置。
        self._base_target = np.array(current_motor_angles, dtype=np.float32)
        self._target = self._base_target.copy()
        self._mode = NavMode.NAVIGATING
        self._step_count = 0
        self._settle_count = 0
        self._limit_resume_delta = False
        print(f"[AutoNav] 启动全流程自主巡检，总步数={self._player.total_steps}")

    def stop(self):
        """停止自主导航，切回 IDLE。"""
        self._mode = NavMode.IDLE
        self._player = None
        self._obstruction.reset()
        self._last_clear_view = {}
        self._last_clear_angles = None
        self._junction.reset()
        self._reset_junction_gate()
        self._reset_obstruction_gate()
        print("[AutoNav] 已停止")

    def _reset_junction_gate(self):
        self._junction_valid_frames = 0
        self._last_bifur_center = None
        self._last_route_stage = None

    def _reset_obstruction_gate(self):
        self._obstruction_candidate_frames = 0
        self._last_obstruction_visual_timestamp = None
        self._last_obstruction_stage = None
        self._last_obstruction_center = None

    def pause(self):
        """暂停自主导航（保持当前位置）"""
        if self._mode == NavMode.NAVIGATING:
            self._mode = NavMode.PAUSED
            print("[AutoNav] 已暂停")

    def resume(self):
        """从暂停恢复"""
        if self._mode == NavMode.PAUSED:
            self._mode = NavMode.NAVIGATING
            print("[AutoNav] 已恢复")

    def begin_origin_pause(self) -> bool:
        if (not self.recover_via_origin or self._player is None
                or self._mode not in (NavMode.NAVIGATING, NavMode.SETTLING)):
            return False
        self._mode = NavMode.CAPTURING
        self._pause_deadline = time.monotonic() + CHECKPOINT_PAUSE_TIMEOUT_S
        self._pause_stationary_angles = None
        self._pause_stationary_count = 0
        return True

    def record_navigation_feedback(self, motor_angles: Tuple[float, float, float]) -> None:
        if self.recover_via_origin and self._mode in (NavMode.NAVIGATING, NavMode.SETTLING):
            self._obstruction.observe_outbound(np.asarray(motor_angles))

    def _capture_paused_checkpoint(self, cur: np.ndarray, visual: dict, fresh_feedback: bool) -> NavDecision:
        now = time.monotonic()
        info = "waiting for settled motor feedback and a new camera frame"
        if now >= self._pause_deadline:
            self.fail_layer3("checkpoint capture timed out")
            info = "暂停后未收到稳定的三轴反馈和新画面，未保存断点"
        elif fresh_feedback:
            self._obstruction.observe_outbound(cur)
            if not self._obstruction.valid_angles(cur):
                self._pause_stationary_angles = None
                self._pause_stationary_count = 0
                return NavDecision(mode=self._mode, active=False, info="invalid motor feedback")
            if self._pause_stationary_angles is None or np.any(
                np.abs(cur - self._pause_stationary_angles) > CHECKPOINT_WAYPOINT_TOLERANCE
            ):
                self._pause_stationary_angles = cur.copy()
                self._pause_stationary_since = now
                self._pause_stationary_count = 1
            else:
                self._pause_stationary_count += 1
            if (self._pause_stationary_count >= 3
                    and now - self._pause_stationary_since >= CHECKPOINT_PAUSE_MIN_STABLE_S
                    and usable_view(visual) is not None
                    and visual["checkpoint_frame_timestamp"] >= self._pause_stationary_since
                    and self.hand_off_checkpoint(tuple(cur), visual)):
                info = "已按停稳后的三轴反馈和新画面保存断点"
        status = self.get_status()
        return NavDecision(
            mode=self._mode, target_m0=cur[0], target_m1=cur[1], target_m2=cur[2],
            active=False, info=info, step=status["step"], total_steps=status["total_steps"],
            progress=status["progress"], checkpoint_step=status["step"] if status["has_checkpoint"] else -1,
        )

    def confirm_checkpoint(
        self, expected_mode: NavMode, motor_angles: Tuple[float, float, float],
        visual: Dict[str, Any],
    ) -> bool:
        if self._mode != expected_mode or expected_mode not in (NavMode.WAIT_RETREAT, NavMode.WAIT_RETURN, NavMode.WAIT_RESUME):
            return False
        self._obstruction.checkpoint_detail = ""
        age = time.monotonic() - float(visual.get("visual_timestamp", 0.0))
        if not 0 <= age <= OBSTRUCTION_VISUAL_MAX_AGE_S:
            self._obstruction.checkpoint_status = "live_view_stale"
            return False
        detected = visual.get("obstruction_detected")
        area = visual.get("obstruction_area")
        small_candidate = (detected is True and isinstance(area, (float, int))
                           and 0 <= area <= OBSTRUCTION_EXIT_AREA_THRESHOLD)
        if expected_mode != NavMode.WAIT_RETREAT and detected is not False and not small_candidate:
            self._obstruction.checkpoint_status = "live_view_obstructed"
            return False
        if not self._obstruction.confirm(
            motor_angles, usable_view(visual),
        ):
            self._mode = NavMode(self._obstruction.state.value)
            return False
        if expected_mode != NavMode.WAIT_RESUME:
            self._mode = NavMode(self._obstruction.state.value)
        else:
            # SequencePlayer was never stepped while Layer 3 owned control.
            # Keep its original cursor, origin and rate-limited target.
            self._target = np.asarray(motor_angles, dtype=np.float32)
            self._limit_resume_delta = True
            self._obstruction.reset(preserve_outbound=self.recover_via_origin)
            self._junction.reset()
            self._reset_junction_gate()
            self._reset_obstruction_gate()
            self._last_obstruction_visual_timestamp = float(visual["visual_timestamp"])
            self._mode = NavMode.NAVIGATING
        return True

    def hand_off_checkpoint(
        self, motor_angles: Optional[Tuple[float, float, float]] = None,
        visual: Optional[Dict[str, Any]] = None,
    ) -> bool:
        if (self._obstruction.checkpoint is None
                and self._mode in (NavMode.NAVIGATING, NavMode.PAUSED, NavMode.SETTLING, NavMode.CAPTURING)
                and self._player is not None
                and motor_angles is not None and np.isfinite(motor_angles).all()):
            path = self._player.get_path_info()
            self._obstruction.save_checkpoint(
                motor_angles, self._player.current_step,
                route_stage=str(path.get("stage_name", "")),
                route_stage_kind=str(path.get("stage_kind", "")),
                reference_view=usable_view(visual or {}),
                reference_timestamp=(visual or {}).get("checkpoint_frame_timestamp"),
            )
        if not self._obstruction.wait_for_return(motor_angles):
            return False
        self._mode = NavMode(self._obstruction.state.value)
        return True

    def select_manual_checkpoint_recovery(self, motor_angles: Tuple[float, float, float]) -> bool:
        if not self._obstruction.select_manual_recovery(motor_angles):
            return False
        self._mode = NavMode(self._obstruction.state.value)
        return True

    @property
    def recording_manual_trace(self) -> bool:
        return self._obstruction.recording_trace

    @property
    def manual_checkpoint_control(self) -> bool:
        return self._obstruction.manual_recovery

    def start_manual_trace(self, motor_angles: Tuple[float, float, float]) -> None:
        self._obstruction.begin_trace(motor_angles)

    def record_manual_trace(self, motor_angles: Tuple[float, float, float]) -> None:
        self._obstruction.record_trace(motor_angles)

    def discard_manual_trace(self) -> None:
        self._obstruction.discard_trace()

    def fail_layer3(self, reason: str) -> None:
        self._obstruction.fail(reason)
        self._mode = NavMode.FAULT

    # ── 核心更新（每帧调用）──────────────────────────────────────

    def step(
        self,
        motor_angles: Tuple[float, float, float],
        visual: Dict[str, Any],
        motor_feedback_is_new: bool = True,
    ) -> NavDecision:
        """
        根据当前电机位置和视觉特征，输出本帧的控制决策。

        Parameters
        ----------
        motor_angles : 当前电机角度 (m0, m1, m2)
        visual       : get_visual_features() 返回的字典
                       需包含: obstruction_detected, obstruction_cx, obstruction_cy,
                               bifur_cx, bifur_cy, bifur_area, depth_mean_mm
        """
        if self._mode == NavMode.CAPTURING:
            return self._capture_paused_checkpoint(
                np.asarray(motor_angles), visual if isinstance(visual, dict) else {}, motor_feedback_is_new,
            )

        if self._mode in (NavMode.IDLE, NavMode.DONE, NavMode.PAUSED) or self._player is None:
            cur = np.array(motor_angles, dtype=np.float32)
            return NavDecision(
                mode=self._mode,
                target_m0=cur[0], target_m1=cur[1], target_m2=cur[2],
                active=False,
                info=self._mode.value,
            )

        # Layer 1 可以在无视觉线程的情况下独立运行。外部读取异常或尚未
        # 产生首帧时，将视觉输入按空字典处理，Layer 2/3 自然不触发。
        if not isinstance(visual, dict):
            visual = {}

        obs_detected = bool(visual.get("obstruction_detected", False))
        obs_cx       = float(visual.get("obstruction_cx", 0.0))
        obs_cy       = float(visual.get("obstruction_cy", 0.0))
        obs_area     = float(visual.get("obstruction_area", 0.0))
        depth_mm     = float(
            visual.get(
                "obstruction_depth_mm",
                visual.get("depth_mean_mm", 50.0),
            )
        )
        bif_cx       = float(visual.get("bifur_cx", 0.0))
        bif_cy       = float(visual.get("bifur_cy", 0.0))
        bif_area     = float(visual.get("bifur_area", 0.0))
        bif_detected = bool(
            visual.get("bifur_detected", bif_area >= BIFUR_AREA_THRESHOLD)
        )
        if "visual_timestamp" in visual:
            visual_timestamp = float(visual.get("visual_timestamp", 0.0))
            visual_age_s = (
                time.monotonic() - visual_timestamp
                if visual_timestamp > 0.0 else float("inf")
            )
            visual_fresh = 0 <= visual_age_s <= BIFUR_VISUAL_MAX_AGE_S
        else:
            # 兼容离线测试和旧调用方；正式视觉共享字典始终包含时间戳。
            visual_age_s = 0.0
            visual_fresh = True

        obstruction_visual_fresh = (
            0 <= visual_age_s <= OBSTRUCTION_VISUAL_MAX_AGE_S
        )
        if "visual_timestamp" in visual:
            obstruction_visual_is_new = (
                visual_timestamp > 0.0
                and (
                    self._last_obstruction_visual_timestamp is None
                    or visual_timestamp
                    > self._last_obstruction_visual_timestamp + 1e-9
                )
            )
            if obstruction_visual_is_new:
                self._last_obstruction_visual_timestamp = visual_timestamp
        else:
            # 仅用于兼容旧的离线调用；正式视觉线程始终提供时间戳。
            obstruction_visual_is_new = True

        cur = np.array(motor_angles, dtype=np.float32)
        if self._target is None:
            self._target = cur.copy()
        if self._base_target is None:
            self._base_target = cur.copy()

        path_info = (
            self._player.get_path_info()
            if hasattr(self._player, "get_path_info") else {}
        )
        route_stage = str(path_info.get("stage_name", ""))
        route_stage_kind = str(path_info.get("stage_kind", "forward"))
        layer3_stage_allowed = bool(path_info.get("layer3_allowed", True))
        if (self._obstruction.require_checkpoint_view and motor_feedback_is_new
                and self._mode == NavMode.NAVIGATING and not obs_detected
                and usable_view(visual) is not None):
            self._last_clear_view = {
                "checkpoint_frame": visual["checkpoint_frame"],
                "checkpoint_frame_timestamp": visual["checkpoint_frame_timestamp"],
            }
            self._last_clear_angles = cur.copy()

        if (self.recover_via_origin and motor_feedback_is_new
                and self._mode in (NavMode.NAVIGATING, NavMode.SETTLING)):
            self.record_navigation_feedback(tuple(cur))

        obstruction_stage = (route_stage, route_stage_kind)
        if obstruction_stage != self._last_obstruction_stage:
            self._obstruction_candidate_frames = 0
            self._last_obstruction_stage = obstruction_stage
            self._last_obstruction_center = None

        obstruction_values_finite = all(
            np.isfinite(value) for value in (obs_cx, obs_cy, obs_area)
        )
        obstruction_values_finite = (
            obstruction_values_finite and abs(obs_cx) <= 1 and abs(obs_cy) <= 1
            and 0 <= obs_area <= 1
        )
        obstruction_candidate = (
            self.enable_obstruction
            and self._mode == NavMode.NAVIGATING
            and layer3_stage_allowed
            and obstruction_visual_fresh
            and obs_detected
            and obstruction_values_finite
            and obs_area >= OBSTRUCTION_ENTER_AREA_THRESHOLD
        )

        if self._mode != NavMode.NAVIGATING:
            obstruction_gate_reason = self._mode.value
            self._obstruction_candidate_frames = 0
        elif not self.enable_obstruction:
            obstruction_gate_reason = "disabled"
            self._obstruction_candidate_frames = 0
        elif not layer3_stage_allowed:
            obstruction_gate_reason = f"stage:{route_stage_kind or 'unknown'}"
            self._obstruction_candidate_frames = 0
        elif not obstruction_visual_fresh:
            obstruction_gate_reason = "visual_stale"
            self._obstruction_candidate_frames = 0
        elif not obs_detected or not obstruction_values_finite:
            obstruction_gate_reason = "not_detected"
            if obstruction_visual_is_new:
                self._obstruction_candidate_frames = 0
        elif obs_area < OBSTRUCTION_ENTER_AREA_THRESHOLD:
            obstruction_gate_reason = (
                f"area_below:{obs_area:.3f}"
                f"<{OBSTRUCTION_ENTER_AREA_THRESHOLD:.3f}"
            )
            if obstruction_visual_is_new:
                self._obstruction_candidate_frames = 0
        elif not obstruction_visual_is_new:
            obstruction_gate_reason = "waiting_new_frame"
        else:
            center = (obs_cx, obs_cy)
            if self._last_obstruction_center is not None and (
                np.linalg.norm(np.subtract(center, self._last_obstruction_center))
                > OBSTRUCTION_MAX_TRACK_JUMP
            ):
                self._obstruction_candidate_frames = 0
            self._last_obstruction_center = center
            self._obstruction_candidate_frames += 1
            obstruction_gate_reason = (
                f"stabilizing:{self._obstruction_candidate_frames}/"
                f"{OBSTRUCTION_TRIGGER_FRAMES}"
            )

        # 仅在前进段、连续若干个新视觉帧均超过面积阈值时抢占 Layer 1。
        if (
            obstruction_candidate
            and motor_feedback_is_new
            and self._obstruction_candidate_frames >= OBSTRUCTION_TRIGGER_FRAMES
        ):
            reference = {}
            if self._last_clear_angles is not None and np.all(
                np.abs(cur - self._last_clear_angles) <= CHECKPOINT_WAYPOINT_TOLERANCE
            ):
                reference = self._last_clear_view
            if usable_view(reference) is None:
                reference = visual  # Preserve the actual interruption frame if no nearby clear frame.
            self._obstruction.save_checkpoint(
                motor_angles=tuple(cur),
                sequence_step=self._player.current_step,
                base_target=tuple(self._base_target),
                route_stage=route_stage,
                route_stage_kind=route_stage_kind,
                reference_view=usable_view(reference),
                reference_timestamp=reference.get("checkpoint_frame_timestamp"),
            )
            if self.recover_via_origin:
                self.hand_off_checkpoint()
            else:
                self._obstruction.start_clearing(tuple(cur), center=(obs_cx, obs_cy))
                self._mode = NavMode.CLEARING
            self._junction.reset()
            self._reset_junction_gate()
            obstruction_gate_reason = "triggered"
            obstruction_stable_frames = self._obstruction_candidate_frames
            self._obstruction_candidate_frames = 0
        else:
            obstruction_stable_frames = self._obstruction_candidate_frames

        # ── 按当前模式计算指令 ─────────────────────────────────
        if self._mode == NavMode.NAVIGATING:
            return self._step_navigating(
                cur,
                bif_cx,
                bif_cy,
                bif_area,
                obs_detected,
                bifur_detected=bif_detected,
                visual_fresh=visual_fresh,
                visual_age_s=visual_age_s,
                obs_area=obs_area,
                obstruction_gate_reason=obstruction_gate_reason,
                obstruction_stable_frames=obstruction_stable_frames,
            )

        elif self._mode == NavMode.SETTLING:
            return self._step_settling(cur)

        elif self._mode in (
            NavMode.CLEARING, NavMode.WAIT_RETREAT, NavMode.RETREATING, NavMode.WAIT_RECOVERY_VIEW,
            NavMode.WAIT_RETURN, NavMode.RETURNING,
            NavMode.WAIT_RESUME, NavMode.FAULT,
        ):
            return self._step_obstruction(
                cur,
                obs_detected,
                obs_cx,
                obs_cy,
                obs_area,
                depth_mm,
                obstruction_visual_fresh,
                obstruction_visual_is_new,
                obstruction_gate_reason,
                motor_feedback_is_new,
                visual,
            )

        # 不应到达这里
        return NavDecision(mode=self._mode, active=False, info="unknown state")

    # ── 子状态处理 ────────────────────────────────────────────────

    def _step_navigating(
        self,
        cur: np.ndarray,
        bif_cx: float, bif_cy: float, bif_area: float,
        obs_detected: bool,
        bifur_detected: Optional[bool] = None,
        visual_fresh: bool = True,
        visual_age_s: float = 0.0,
        obs_area: float = 0.0,
        obstruction_gate_reason: str = "",
        obstruction_stable_frames: int = 0,
    ) -> NavDecision:
        """导航模式：序列播放 + 岔口修正。"""
        # 先读取即将执行点所属的阶段；SequencePlayer.step() 会将 current_step
        # 前移一位，若之后再读取，会在前进/回退交界处提前一帧切换门控。
        path_info = (
            self._player.get_path_info()
            if hasattr(self._player, "get_path_info") else {}
        )
        seq = self._player.step()

        if seq["done"]:
            self._mode = NavMode.SETTLING
            self._settle_count = 0
            print("[AutoNav] 路径指令完成，等待真实电机到达最终角度")
            return self._step_settling(cur)

        # 序列基础增量
        dm0 = seq["delta_m0"]
        dm1 = seq["delta_m1"]
        dm2 = seq["delta_m2"]

        # 先仅按采集序列推进 Layer 1 基础目标。
        self._base_target[0] = float(np.clip(self._base_target[0] + dm0, *MOTOR_LIMITS[0]))
        self._base_target[1] = float(np.clip(self._base_target[1] + dm1, *MOTOR_LIMITS[1]))
        self._base_target[2] = float(np.clip(self._base_target[2] + dm2, *MOTOR_LIMITS[2]))

        progress = float(seq["progress"])
        route_stage = str(path_info.get("stage_name", ""))
        stage_kind = str(path_info.get("stage_kind", "forward"))
        stage_progress = float(path_info.get("stage_progress", progress))
        layer2_stage_allowed = bool(path_info.get("layer2_allowed", True))

        # 进入新阶段时清除上一阶段的 EMA 和连续帧状态，防止叶段之间串扰。
        stage_identity = (route_stage, stage_kind)
        if stage_identity != self._last_route_stage:
            self._junction.reset()
            self._junction_valid_frames = 0
            self._last_bifur_center = None
            self._last_route_stage = stage_identity

        # Layer 2 仅使用当前前进段的局部进度。远离画面中心时完全关闭；
        # 视觉停更、检测丢失或候选跳变时先等待连续稳定帧。
        center_distance = float(np.hypot(bif_cx, bif_cy))
        progress_weight = junction_progress_weight(stage_progress)
        distance_weight = junction_distance_weight(center_distance)
        values_finite = all(
            np.isfinite(value) for value in (bif_cx, bif_cy, bif_area)
        )
        detected = (
            bool(bifur_detected)
            if bifur_detected is not None else
            bif_area >= BIFUR_AREA_THRESHOLD
        )
        candidate_valid = (
            self.enable_junction
            and layer2_stage_allowed
            and visual_fresh
            and detected
            and values_finite
            and bif_area >= BIFUR_AREA_THRESHOLD
            and distance_weight > 0.0
        )

        candidate_jump = 0.0
        if candidate_valid:
            if self._last_bifur_center is not None:
                candidate_jump = float(np.hypot(
                    bif_cx - self._last_bifur_center[0],
                    bif_cy - self._last_bifur_center[1],
                ))
            if (
                self._last_bifur_center is None
                or candidate_jump <= BIFUR_MAX_TRACK_JUMP
            ):
                self._junction_valid_frames += 1
            else:
                self._junction.reset()
                self._junction_valid_frames = 1
            self._last_bifur_center = (bif_cx, bif_cy)
        else:
            self._junction_valid_frames = 0
            self._last_bifur_center = None

        stable = self._junction_valid_frames >= BIFUR_STABLE_FRAMES
        junction_strength = 0.0
        junction_active = False
        gate_reason = ""

        if not self.enable_junction:
            self._junction.reset()
            corr_m1, corr_m2 = 0.0, 0.0
            gate_reason = "disabled"
        elif not layer2_stage_allowed:
            # 回退、公共点对齐和返原点必须严格沿 Layer 1。
            self._junction.reset()
            corr_m1, corr_m2 = 0.0, 0.0
            gate_reason = f"stage:{stage_kind or 'unknown'}"
        elif distance_weight <= 0.0:
            # 用户验证表明远距离追踪不可靠，因此不保留旧偏置。
            self._junction.reset()
            corr_m1, corr_m2 = 0.0, 0.0
            gate_reason = "far_from_center"
        elif not visual_fresh:
            self._junction.reset()
            corr_m1, corr_m2 = 0.0, 0.0
            gate_reason = "visual_stale"
        elif not detected or bif_area < BIFUR_AREA_THRESHOLD or not values_finite:
            self._junction.reset()
            corr_m1, corr_m2 = 0.0, 0.0
            gate_reason = "not_detected"
        elif not stable:
            corr_m1, corr_m2 = self._junction.compute_correction(0.0, 0.0, 0.0)
            gate_reason = (
                f"stabilizing:{self._junction_valid_frames}/{BIFUR_STABLE_FRAMES}"
            )
        else:
            raw_m1, raw_m2 = self._junction.compute_correction(
                bif_cx, bif_cy, bif_area
            )
            junction_strength = progress_weight * distance_weight
            corr_m1 = raw_m1 * junction_strength
            corr_m2 = raw_m2 * junction_strength
            junction_active = self._junction.get_debug_info(
                bif_cx, bif_cy, bif_area
            )["active"]
            gate_reason = "active" if junction_active else "center_deadzone"

        previous_target = self._target.copy()
        self._target[0] = self._base_target[0]
        self._target[1] = float(np.clip(self._base_target[1] + corr_m1, *MOTOR_LIMITS[1]))
        self._target[2] = float(np.clip(self._base_target[2] + corr_m2, *MOTOR_LIMITS[2]))
        if self._limit_resume_delta:
            limit = np.array([PLAYBACK_MAX_DELTA[i] for i in range(3)])
            delta = self._target - previous_target
            self._limit_resume_delta = bool(np.any(np.abs(delta) > limit))
            self._target = previous_target + np.clip(delta, -limit, limit)
        command_delta = self._target - previous_target

        self._step_count += 1

        return NavDecision(
            mode      = NavMode.NAVIGATING,
            target_m0 = self._target[0],
            target_m1 = self._target[1],
            target_m2 = self._target[2],
            delta_m0  = float(command_delta[0]),
            delta_m1  = float(command_delta[1]),
            delta_m2  = float(command_delta[2]),
            progress  = progress,
            step      = self._player.current_step,
            total_steps = self._player.total_steps,
            junction_corr_m1 = corr_m1,
            junction_corr_m2 = corr_m2,
            junction_active = junction_active,
            junction_center_distance = center_distance,
            junction_strength = junction_strength,
            junction_gate_reason = gate_reason,
            junction_stable_frames = self._junction_valid_frames,
            visual_age_s = visual_age_s,
            obstruction_detected = (obs_detected if self.enable_obstruction else False),
            obstruction_area = obs_area,
            obstruction_gate_reason = obstruction_gate_reason,
            obstruction_stable_frames = obstruction_stable_frames,
            active = True,
            info   = (route_stage or
                      f"nav step={self._player.current_step}/{self._player.total_steps}"),
            route_stage = route_stage,
            route_stage_kind = stage_kind,
            route_stage_progress = stage_progress,
        )

    def _step_settling(self, cur: np.ndarray) -> NavDecision:
        """保持最终目标，直到三轴真实角度到位或等待超时。"""
        self._settle_count += 1
        route_stage = ""
        if self._player is not None and hasattr(self._player, "get_path_info"):
            route_stage = str(
                self._player.get_path_info().get("stage_name", "")
            )
        error = np.abs(self._target - cur)
        reached = all(
            error[index] <= NAV_SETTLE_TOLERANCE[index]
            for index in range(3)
        )
        timed_out = self._settle_count >= int(NAV_SETTLE_TIMEOUT_S * CONTROL_LOOP_HZ)
        if reached or timed_out:
            self._mode = NavMode.DONE
            reason = "已到位" if reached else f"到位等待超时，误差={error.round(1).tolist()}"
            print(f"[AutoNav] 导航完成：{reason}")
            return NavDecision(
                mode=NavMode.DONE,
                target_m0=self._target[0], target_m1=self._target[1], target_m2=self._target[2],
                progress=1.0, step=self._player.current_step,
                total_steps=self._player.total_steps, active=False, info=reason,
                route_stage=route_stage,
            )
        return NavDecision(
            mode=NavMode.SETTLING,
            target_m0=self._target[0], target_m1=self._target[1], target_m2=self._target[2],
            progress=1.0, step=self._player.current_step,
            total_steps=self._player.total_steps, active=True,
            info=f"等待到位，误差={error.round(1).tolist()}",
            route_stage=route_stage,
        )

    def _step_obstruction(
        self,
        cur: np.ndarray,
        obs_detected: bool,
        obs_cx: float, obs_cy: float,
        obs_area: float,
        depth_mm: float,
        visual_fresh: bool,
        visual_is_new: bool,
        obstruction_gate_reason: str,
        motor_feedback_is_new: bool,
        visual: Dict[str, Any],
    ) -> NavDecision:
        """阻塞物追踪/返回模式。"""
        hdec = self._obstruction.update(
            obstruction_detected = obs_detected,
            obstruction_cx       = obs_cx,
            obstruction_cy       = obs_cy,
            depth_mean_mm        = depth_mm,
            current_motor_angles = tuple(cur),
            obstruction_area     = obs_area,
            visual_fresh         = visual_fresh,
            visual_is_new        = visual_is_new,
            motor_feedback_is_new = motor_feedback_is_new,
            view=usable_view(visual) if self._mode in (
                NavMode.RETREATING, NavMode.RETURNING, NavMode.WAIT_RECOVERY_VIEW,
            ) else None,
            view_timestamp=visual.get("checkpoint_frame_timestamp", 0.0),
        )

        chk = self._obstruction.checkpoint
        self._mode = NavMode(hdec.state.value)
        # 更新内部目标
        self._target = np.array(
            [hdec.target_m0, hdec.target_m1, hdec.target_m2], dtype=np.float32
        )

        return NavDecision(
            mode      = self._mode,
            target_m0 = hdec.target_m0,
            target_m1 = hdec.target_m1,
            target_m2 = hdec.target_m2,
            delta_m0  = hdec.delta_m0,
            delta_m1  = hdec.delta_m1,
            delta_m2  = hdec.delta_m2,
            progress  = (self._player.current_step / max(self._player.total_steps, 1)
                         if self._player else 0.0),
            step      = (self._player.current_step if self._player else 0),
            total_steps = (self._player.total_steps if self._player else 0),
            obstruction_detected = obs_detected,
            obstruction_area = obs_area,
            obstruction_gate_reason = obstruction_gate_reason,
            obstruction_clear_frames = hdec.clear_count,
            checkpoint_step = (chk.sequence_step if chk is not None else -1),
            active    = hdec.state in (HandlerState.CLEARING, HandlerState.RETREATING, HandlerState.RETURNING),
            recovery_remaining=hdec.recovery_remaining,
            recovery_error=hdec.recovery_error,
            info      = hdec.info,
            route_stage = (chk.route_stage if chk is not None else ""),
            route_stage_kind = (
                chk.route_stage_kind if chk is not None else ""
            ),
        )

    # ── 状态查询 ──────────────────────────────────────────────────

    @property
    def mode(self) -> NavMode:
        return self._mode

    @property
    def progress(self) -> float:
        if self._player is None:
            return 0.0
        return self._player.current_step / max(self._player.total_steps, 1)

    def get_status(self) -> Dict:
        return {
            "mode":         self._mode.value,
            "progress":     self.progress,
            "step":         (self._player.current_step if self._player else 0),
            "total_steps":  (self._player.total_steps if self._player else 0),
            "handler_state": self._obstruction.state.value,
            "has_checkpoint": self._obstruction.checkpoint is not None,
            "checkpoint_status": self._obstruction.checkpoint_status,
            "checkpoint_detail": self._obstruction.checkpoint_detail,
            "manual_recovery": self._obstruction.manual_recovery,
            "trace_failure": self._obstruction.trace_failure,
            "route_stage": (
                str(self._player.get_path_info().get("stage_name", ""))
                if self._player and hasattr(self._player, "get_path_info") else ""
            ),
        }
