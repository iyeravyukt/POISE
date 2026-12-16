"""POISE cycloidal disc design tool.

Generates cycloidal disc profiles, exports them for CAD (DXF for SolidWorks, CSV for
Fusion), and runs first-pass geometry and load checks. See docs/cycloidal-design.md.
"""

from .params import MATERIALS, DesignParams, from_dict, load_toml

__all__ = ["MATERIALS", "DesignParams", "from_dict", "load_toml"]
__version__ = "0.1.0"
