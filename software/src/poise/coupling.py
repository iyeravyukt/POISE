"""Belt coupling between actuator angles and true joint angles.

The J2 (elbow) actuator sits at the shoulder, on the J1 axis, with its body
fixed to the turret. Its gearbox output turns a pulley that spins on bearings
around the J1 shaft, and a timing belt along link 1 drives a pulley fixed to
link 2. Because the belt is carried by link 1, moving J1 alone rotates the
elbow too:

    elbow = k2 * (alpha2 - shoulder)          k2 = r_drive2 / r_driven2

The J3 (wrist) drive works the same way one joint out. With its actuator body
fixed to link 1 at the elbow:

    wrist = k3 * (alpha3 - elbow)             k3 = r_drive3 / r_driven3

If the J3 actuator body is instead fixed to link 2, there is no coupling:
wrist = k3 * alpha3. Set `wrist_drive_on_link1=False` for that layout.

Here alpha are gearbox OUTPUT angles relative to each actuator's mounting body,
measured from the position where the joint reads zero. Rail, turret and
shoulder are direct drives: actuator angle = joint angle.

Pulley radii (pitch radii, or tooth counts, since only the ratio matters) come
from the CAD. Belt stretch is not modelled; the output encoders on J2 and J3
measure the true angle, and comparing them to this model is how belt stretch
shows up in the test data.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from poise.kinematics import JointState


@dataclass(frozen=True)
class BeltCoupling:
    k2: float  # elbow belt ratio, drive pulley / driven pulley
    k3: float  # wrist belt ratio, drive pulley / driven pulley
    wrist_drive_on_link1: bool = True

    def __post_init__(self) -> None:
        for name in ("k2", "k3"):
            if not getattr(self, name) > 0:
                raise ValueError(f"{name} must be positive")

    @classmethod
    def from_teeth(
        cls, drive2: int, driven2: int, drive3: int, driven3: int, wrist_drive_on_link1=True
    ) -> BeltCoupling:
        return cls(drive2 / driven2, drive3 / driven3, wrist_drive_on_link1)

    def matrix(self) -> np.ndarray:
        """M such that joint_angles = M @ actuator_angles (5x5, lower triangular)."""
        m = np.eye(5)
        m[3, 2] = -self.k2
        m[3, 3] = self.k2
        if self.wrist_drive_on_link1:
            # wrist = k3 * alpha3 - k3 * elbow, and elbow = k2*alpha2 - k2*alpha1
            m[4, :] = -self.k3 * m[3, :]
        m[4, 4] = self.k3
        return m

    def actuator_to_joint(self, actuator) -> JointState:
        return JointState.from_array(self.matrix() @ np.asarray(actuator, dtype=float))

    def joint_to_actuator(self, q: JointState) -> np.ndarray:
        return np.linalg.solve(self.matrix(), q.as_array())

    def joint_torque_to_actuator(self, joint_torque) -> np.ndarray:
        """Actuator (gearbox output) torques that produce the given joint torques.

        By virtual work, tau_actuator = M^T tau_joint. This is what the belts and
        gearboxes must be sized for. Note the J1 actuator also reacts the J2
        drive torque through the belt.
        """
        return self.matrix().T @ np.asarray(joint_torque, dtype=float)
