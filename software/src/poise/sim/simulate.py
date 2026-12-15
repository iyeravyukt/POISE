"""Run one ultrasound-style sweep: approach, press, slide, hold.

The scenario:
1. Start above the phantom with the probe pointing straight down and move
   down slowly until the load cell reads more than `contact_threshold`.
2. Ramp the force target from the reading at contact to `force_target`.
3. Hold, then slide along +x at `scan_speed` while holding the force.
4. Hold at the end of the sweep.

Force tracking error is reported over the slide (the part of an ultrasound
scan that produces the image).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from poise.sim.controllers import Measurement, Reference
from poise.sim.params import SimParams
from poise.sim.plant import Plant, quantize


@dataclass(frozen=True)
class Scenario:
    x_start: float = 0.40
    x_end: float = 0.55
    scan_speed: float = 0.02  # m/s
    pitch: float = -math.pi / 2
    approach_height: float = 0.008  # m above the surface at the start
    approach_speed: float = 0.01  # m/s
    contact_threshold: float = 0.5  # N
    force_target: float = 8.0  # N
    ramp_time: float = 0.5  # s
    hold_time: float = 1.0  # s
    end_hold: float = 0.5  # s
    timeout: float = 4.0  # s allowed to find the surface
    force_limit: float = 40.0  # N, abort (the firmware would e-stop here)

    def slide_time(self) -> float:
        return (self.x_end - self.x_start) / self.scan_speed


@dataclass
class SimResult:
    controller: str
    t: np.ndarray
    force_true: np.ndarray  # load-cell axis force, noise free
    force_meas: np.ndarray  # what the controller saw (sampled, noisy, filtered)
    force_ref: np.ndarray
    normal_force: np.ndarray
    x: np.ndarray
    z: np.ndarray
    surface_z: np.ndarray
    phase: np.ndarray  # 0 approach, 1 ramp, 2 hold, 3 slide, 4 end hold
    motor_torque: np.ndarray
    aborted: str = ""
    metrics: dict = field(default_factory=dict)


def _lowpass_alpha(cutoff_hz: float, dt: float) -> float:
    return 1.0 - math.exp(-2 * math.pi * cutoff_hz * dt)


def run(
    params: SimParams,
    controller,
    scenario: Scenario | None = None,
    seed: int = 0,
) -> SimResult:
    sc = scenario or Scenario()
    rng = np.random.default_rng(seed)
    sens = params.sensors
    dt = params.dt
    ctrl_dt = 1.0 / sens.control_rate
    steps_per_ctrl = max(1, round(ctrl_dt / dt))
    lc_period = 1.0 / sens.load_cell_rate

    from poise.sim.contact import GelPhantom
    from poise.sim.dynamics import PlanarArm

    phantom = GelPhantom(params.contact)
    z_surf0, _ = phantom.surface(sc.x_start)
    z_start = z_surf0 + sc.approach_height
    q0 = PlanarArm(params.arm).inverse(sc.x_start, z_start, sc.pitch)
    plant = Plant(params, q0)
    controller.reset()

    lc_alpha = _lowpass_alpha(sens.load_cell_filter_hz, ctrl_dt)
    vel_alpha = _lowpass_alpha(80.0, ctrl_dt)

    q_prev = quantize(plant.q, sens.encoder_counts)
    qd_est = np.zeros(3)
    lc_sample = 0.0
    next_lc = 0.0
    f_filt = 0.0

    phase = 0
    phase_t0 = 0.0
    contact_z = math.nan
    f_at_contact = 0.0
    z_ref = z_start
    log: dict[str, list] = {
        k: [] for k in ("t", "ft", "fm", "fr", "fn", "x", "z", "zs", "ph", "tau")
    }
    aborted = ""
    slide_t = sc.slide_time()
    t_total_cap = sc.timeout + sc.ramp_time + sc.hold_time + slide_t + sc.end_hold
    cmd = None

    k = 0
    while True:
        t = plant.t
        if k % steps_per_ctrl == 0:
            # ---------------- sensors
            if t >= next_lc - 1e-12:
                lc_sample = plant.load_cell_true() + rng.normal(0.0, sens.load_cell_noise)
                next_lc += lc_period
            f_filt += lc_alpha * (lc_sample - f_filt)
            q_meas = quantize(plant.q, sens.encoder_counts)
            qd_est += vel_alpha * ((q_meas - q_prev) / ctrl_dt - qd_est)
            q_prev = q_meas
            meas = Measurement(
                q_meas, qd_est.copy(), plant.alpha.copy(), plant.alphad.copy(), f_filt
            )

            # ---------------- scenario state machine
            tip_meas = controller.model.tip(q_meas)
            if phase == 0:
                z_ref = z_start - sc.approach_speed * t
                if f_filt > sc.contact_threshold:
                    phase, phase_t0 = 1, t
                    contact_z = float(tip_meas[1])
                    f_at_contact = f_filt
                    z_ref = contact_z
                elif t > sc.timeout:
                    aborted = "no contact"
            tp = t - phase_t0
            if phase == 1 and tp >= sc.ramp_time:
                phase, phase_t0, tp = 2, t, 0.0
            if phase == 2 and tp >= sc.hold_time:
                phase, phase_t0, tp = 3, t, 0.0
            if phase == 3 and tp >= slide_t:
                phase, phase_t0, tp = 4, t, 0.0
            if phase == 4 and tp >= sc.end_hold:
                break

            if phase == 1:
                f_ref = f_at_contact + (sc.force_target - f_at_contact) * min(
                    tp / sc.ramp_time, 1.0
                )
            elif phase >= 2:
                f_ref = sc.force_target
            else:
                f_ref = 0.0
            x_ref, xd_ref = sc.x_start, 0.0
            if phase == 3:
                x_ref, xd_ref = sc.x_start + sc.scan_speed * tp, sc.scan_speed
            elif phase == 4:
                x_ref = sc.x_end
            ref = Reference(
                x=x_ref,
                xd=xd_ref,
                pitch=sc.pitch,
                z=z_ref,
                zd=-sc.approach_speed if phase == 0 else 0.0,
                force=f_ref,
                in_contact_phase=phase >= 1,
                contact_z=contact_z,
            )
            cmd = controller.update(t, meas, ref)

            tip = plant.arm.tip(plant.q)
            log["t"].append(t)
            log["ft"].append(plant.load_cell_true())
            log["fm"].append(f_filt)
            log["fr"].append(f_ref)
            log["fn"].append(plant.normal_force)
            log["x"].append(tip[0])
            log["z"].append(tip[1])
            log["zs"].append(plant.phantom.surface(tip[0])[0])
            log["ph"].append(phase)
            log["tau"].append(plant.tau_motor.copy())

            if not np.all(np.isfinite(plant.q)) or abs(plant.normal_force) > sc.force_limit:
                aborted = aborted or "force limit / unstable"
            if aborted or t > t_total_cap:
                aborted = aborted or "timeout"
                break

        plant.step(cmd, dt)
        k += 1

    res = SimResult(
        controller=getattr(controller, "name", type(controller).__name__),
        t=np.array(log["t"]),
        force_true=np.array(log["ft"]),
        force_meas=np.array(log["fm"]),
        force_ref=np.array(log["fr"]),
        normal_force=np.array(log["fn"]),
        x=np.array(log["x"]),
        z=np.array(log["z"]),
        surface_z=np.array(log["zs"]),
        phase=np.array(log["ph"]),
        motor_torque=np.array(log["tau"]),
        aborted=aborted,
    )
    res.metrics = metrics(res, sc)
    return res


def metrics(res: SimResult, sc: Scenario) -> dict:
    """Force tracking statistics over the slide, using the true (noise-free) force."""
    out = {"aborted": res.aborted}
    slide = res.phase == 3
    if res.aborted or not slide.any():
        out.update(
            rms_error_n=math.inf,
            max_abs_error_n=math.inf,
            mean_error_n=math.inf,
            contact_loss_s=math.inf,
            peak_force_n=float(np.max(res.force_true)) if len(res.force_true) else math.nan,
        )
        return out
    err = res.force_true[slide] - res.force_ref[slide]
    dt = float(np.median(np.diff(res.t)))
    out.update(
        rms_error_n=float(np.sqrt(np.mean(err**2))),
        max_abs_error_n=float(np.max(np.abs(err))),
        mean_error_n=float(np.mean(err)),
        contact_loss_s=float(np.sum(res.normal_force[slide] <= 0.0) * dt),
        peak_force_n=float(np.max(res.force_true)),
        overshoot_n=float(np.max(res.force_true[res.phase >= 1]) - sc.force_target),
    )
    return out
