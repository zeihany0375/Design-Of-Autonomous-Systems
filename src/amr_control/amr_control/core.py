"""ControllerCore: one 10 ms step of controller C1, with the safety logic (no ROS imports).

Python twin of MATLAB ``controllerStep.m``. Each step runs:
buffers -> latency compensator -> nearest path point -> reference (v, a at index + 2)
-> law U = U_ff - K(v_r) e (with the e_y fade) -> protection -> stop logic.

Inputs (fed by the ROS node or the offline simulator, all times in seconds):
``add_encoder(t, v, omega)`` [m/s, rad/s], ``add_camera(t_capture, y_rel, psi_rel, lookahead)``
[m, rad, m], ``set_path(segments)``, ``set_task_state("IDLE" | "RUN" | "STOP", t)``.
Output of ``step(t)``: ``StepResult`` with U = [V_R, V_L] [V], the saturation flag, the mode, the
predicted state, errors, reference and readable event messages.

Modes: WAIT (not ready or not RUN), TRACK, DEAD_RECKON (camera older than cam_timeout_dr),
STOPPING (controlled stop at a_max/2), DONE (stopped at the path end), STOPPED (STOP command),
FAULT (encoder/IMU stream stale: zero voltage at once).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .gains import lqr_law
from .params import RobotParams
from .path import Path, build_path, global_nearest, path_reference
from .predictor import TimedBuffer, predict_state
from .profile import profile_gen
from .protection import protect


@dataclass
class CoreConfig:
    """Timing and safety settings (from controller.yaml)."""

    actuation_delay: float = 0.01  # command -> motor delay T_act [s]
    cam_timeout_dr: float = 0.3  # camera age above which only dead-reckoning is used [s]
    cam_timeout_stop: float = 0.6  # camera age above which a controlled stop starts [s]
    sensor_timeout: float = 0.1  # encoder/IMU age above which the output is zeroed [s]
    overrun_limit: int = 5  # consecutive step overruns that trigger a controlled stop [-]
    path_ds: float = 0.005  # path sample spacing [m]
    lane_centres: tuple[float, ...] = (0.0,)  # lane centres in the track frame [m]


@dataclass
class StepResult:
    """Everything one step produces (the node publishes it, the simulator logs it)."""

    U: np.ndarray
    saturated: bool = False
    mode: str = "WAIT"
    X_pred: np.ndarray = field(default_factory=lambda: np.full(5, np.nan))
    e: np.ndarray = field(default_factory=lambda: np.full(4, np.nan))
    ref: np.ndarray = field(default_factory=lambda: np.full(4, np.nan))
    kappa: float = float("nan")
    index: int = 0
    camera_age: float = float("nan")
    events: list[str] = field(default_factory=list)


class ControllerCore:
    """State and logic of controller C1; call ``step(t)`` every Ts."""

    def __init__(self, P: RobotParams, v_grid: np.ndarray, K_sched: np.ndarray, cfg: CoreConfig) -> None:
        self.P, self.v_grid, self.K_sched, self.cfg = P, np.asarray(v_grid), np.asarray(K_sched), cfg
        self.lanes = np.array(cfg.lane_centres, dtype=float)
        self.encoder = TimedBuffer(3, 1.0)  # [t, v, Omega]
        self.commands = TimedBuffer(3, 0.5)  # [t_issue, V_R, V_L]
        self.history = TimedBuffer(4, 1.0)  # dead-reckoned pose [t, x, y, psi]
        self.camera: np.ndarray | None = None  # [t_capture, y_rel, psi_rel, lookahead]
        self.path: Path | None = None
        self.v = self.dvds = np.zeros(0)
        self.pending_segments: np.ndarray | None = None
        self.index = 0
        self.running = self.done = self.stopping = self.stopped = False
        self.stop_v0 = self.stop_t0 = self.v_r_last = 0.0
        self.X_pred_last: np.ndarray | None = None
        self.overruns = 0
        self.last_mode = ""

    # ------------------------------------------------------------------ inputs
    def add_encoder(self, t: float, v: float, omega: float) -> None:
        """Encoder speed v [m/s] and IMU yaw rate omega [rad/s] measured at time t [s]."""
        self.encoder.append([t, v, omega])

    def add_camera(self, t_capture: float, y_rel: float, psi_rel: float, lookahead: float = 0.0) -> None:
        """Lane measurement: offset y_rel [m] (left +) and heading psi_rel [rad] to the seen lane."""
        self.camera = np.array([t_capture, y_rel, psi_rel, lookahead])

    def set_path(self, segments: np.ndarray) -> None:
        """New path segments from the planner; applied at the start of the next step."""
        self.pending_segments = np.asarray(segments, dtype=float)

    def set_task_state(self, state: str, t: float) -> list[str]:
        """IDLE / RUN / STOP from the state machine. RUN resets x to 0 (start line)."""
        if state == "RUN" and not self.running:
            self.running, self.done, self.stopping, self.stopped = True, False, False, False
            self.history = TimedBuffer(4, 1.0)
            self.X_pred_last, self.index, self.v_r_last = None, 0, 0.0
            if self.path is not None and self.pending_segments is None:
                self.v, self.dvds = profile_gen(self.path, self.P, 0, 0.0)
            return [f"RUN received at t = {t:.2f} s: tracking starts."]
        if state == "STOP" and not self.stopped:
            self.stopped, self.running = True, False
            return ["STOP received: motors off."]
        if state == "IDLE":
            self.running = False
        return []

    def report_compute_time(self, compute_time: float) -> None:
        """Count consecutive steps that took longer than Ts (watchdog)."""
        self.overruns = self.overruns + 1 if compute_time > self.P.Ts else 0

    # ------------------------------------------------------------------ one step
    def step(self, t: float) -> StepResult:
        """Run one control step at time t [s] and return the command and diagnostics."""
        result = StepResult(U=np.zeros(2), index=self.index)
        if self.pending_segments is not None:
            self._apply_path(self.pending_segments)
            self.pending_segments = None
            result.events.append("New path received: speed profile replanned.")
        self.encoder.prune(t)
        result.mode = self._blocking_mode(t)
        if result.mode:
            return self._finish(t, result)

        # 1) latency compensator
        result.camera_age = t - self.camera[0]
        if result.camera_age <= self.cfg.cam_timeout_dr:
            x_c, y_pred = self._history_at(self.camera[0])
            y_rel = self.camera[1] - self.camera[3] * np.sin(self.camera[2])  # look-ahead -> axle
            lane = self.lanes[int(np.argmin(np.abs(self.lanes + y_rel - y_pred)))]
            anchor = np.array([self.camera[0], x_c, lane + y_rel, self.camera[2]])
            result.mode = "TRACK"
        else:
            anchor = self.history.rows[-1].copy()
            result.mode = "DEAD_RECKON"
        X_pred, pose = predict_state(anchor, self.encoder.rows, self.commands.rows, self.P, t, self.cfg.actuation_delay)
        if len(self.history) == 0 or pose[0] > self.history.rows[-1, 0] + 1e-9:
            self.history.append(pose)
        else:
            self.history.rows[-1] = pose
        self.history.prune(t)
        if (result.camera_age > self.cfg.cam_timeout_stop or self.overruns >= self.cfg.overrun_limit) and not self.stopping:
            self.stopping, self.stop_v0, self.stop_t0 = True, self.v_r_last, t
            result.events.append(f"Camera age {result.camera_age:.2f} s or overruns: controlled stop.")

        # 2) reference at the nearest path point
        self.index, ref, e = path_reference(self.path, self.v, self.dvds, self.index, X_pred)
        kappa = self.path.kappa[self.index]
        if self.stopping:
            a_stop = self.P.a_max / 2
            v_r = max(0.0, self.stop_v0 - a_stop * (t - self.stop_t0))
            a_r = -a_stop if v_r > 0 else 0.0
            ref = np.array([v_r, a_r, v_r * kappa, a_r * kappa + v_r**2 * self.path.dkds[self.index]])
            e[2], e[3] = X_pred[3] - ref[0], X_pred[4] - ref[2]
            result.mode = "STOPPING"

        # 3) law, protection, stop at the path end
        U = lqr_law(self.P, self.v_grid, self.K_sched, ref, e)
        w = np.array([X_pred[3] + self.P.b * X_pred[4] / 2, X_pred[3] - self.P.b * X_pred[4] / 2]) / self.P.r
        U, saturated = protect(U, w, self.P)
        at_end = self.index >= len(self.path.x) - 4 or (self.stopping and ref[0] == 0)
        if at_end and abs(X_pred[3]) < 0.01:
            self.done, U, saturated, result.mode = True, np.zeros(2), False, "DONE"
            result.events.append(f"Stopped at x = {X_pred[0]:.2f} m: run complete.")
        self.v_r_last, self.X_pred_last = float(ref[0]), X_pred
        result.U, result.saturated, result.X_pred, result.e, result.ref = U, saturated, X_pred, e, ref
        result.kappa, result.index = float(kappa), self.index
        return self._finish(t, result)

    # ------------------------------------------------------------------ helpers
    def _blocking_mode(self, t: float) -> str:
        """Mode name when the controller must output zero, else ''."""
        if self.stopped:
            return "STOPPED"
        if self.done:
            return "DONE"
        if not self.running or len(self.encoder) == 0 or self.camera is None or self.path is None:
            return "WAIT"
        if t - self.encoder.rows[-1, 0] > self.cfg.sensor_timeout:
            return "FAULT"
        return ""

    def _finish(self, t: float, result: StepResult) -> StepResult:
        """Remember the command (the predictor needs it) and report mode changes once."""
        self.commands.append([t, result.U[0], result.U[1]])
        self.commands.prune(t)
        if result.mode != self.last_mode:
            age = "" if np.isnan(result.camera_age) else f" (camera age {result.camera_age:.2f} s)"
            result.events.append(f"Mode {self.last_mode or 'START'} -> {result.mode}{age}.")
            self.last_mode = result.mode
        return result

    def _apply_path(self, segments: np.ndarray) -> None:
        """Rebuild the path, locate the robot on it and replan the speed from there."""
        self.path = build_path(segments, self.cfg.path_ds)
        if self.X_pred_last is None:
            self.index, v0 = 0, 0.0
        else:
            self.index, v0 = global_nearest(self.path, self.X_pred_last[0], self.X_pred_last[1]), self.v_r_last
        self.v, self.dvds = profile_gen(self.path, self.P, self.index, v0)

    def _history_at(self, t_query: float) -> tuple[float, float]:
        """Estimated (x, y) at t_query [s] by linear interpolation; path start before any history."""
        h = self.history.rows
        if len(h) == 0:
            return float(self.path.x[0]), float(self.path.y[0])
        if t_query <= h[0, 0]:
            return float(h[0, 1]), float(h[0, 2])
        if t_query >= h[-1, 0]:
            return float(h[-1, 1]), float(h[-1, 2])
        k = int(np.nonzero(h[:, 0] <= t_query)[0][-1])
        f = (t_query - h[k, 0]) / (h[k + 1, 0] - h[k, 0])
        return float(h[k, 1] + f * (h[k + 1, 1] - h[k, 1])), float(h[k, 2] + f * (h[k + 1, 2] - h[k, 2]))
