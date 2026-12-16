"""Planar force-control simulation of the POISE arm (J1-J3, rail and turret fixed).

SIMULATION ONLY. Every parameter is an assumption (see poise.sim.params);
nothing produced here is a measurement of the real arm.
"""

from poise.sim.contact import GelPhantom
from poise.sim.controllers import (
    AdmittanceController,
    CartesianGains,
    ForcePIController,
    ImpedanceController,
)
from poise.sim.dynamics import PlanarArm
from poise.sim.params import SimParams, assumed_parameters
from poise.sim.plant import Plant, coupling_matrix
from poise.sim.simulate import Scenario, SimResult, run

__all__ = [
    "AdmittanceController",
    "CartesianGains",
    "ForcePIController",
    "GelPhantom",
    "ImpedanceController",
    "PlanarArm",
    "Plant",
    "Scenario",
    "SimParams",
    "SimResult",
    "assumed_parameters",
    "coupling_matrix",
    "run",
]
