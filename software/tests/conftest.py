import math

import pytest

from poise import ArmGeometry, JointLimits

# Test-only dimensions. These are NOT POISE design values; they just give the
# solver a non-degenerate arm to check against.


@pytest.fixture
def geom():
    return ArmGeometry(
        link1=0.35,
        link2=0.30,
        tool=0.12,
        shoulder_height=0.10,
        shoulder_offset=0.03,
        turret_offset_y=0.08,
        turret_offset_z=0.05,
    )


@pytest.fixture
def limited_geom(geom):
    lim = {
        "shoulder": JointLimits(math.radians(-30), math.radians(120)),
        "elbow": JointLimits(math.radians(-150), math.radians(0)),
        "wrist": JointLimits(math.radians(-120), math.radians(120)),
    }
    return ArmGeometry(**{**geom.__dict__, "limits": lim})
