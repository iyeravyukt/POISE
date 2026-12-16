"""J1 test stand: stack-up drawing and hand checks.

Reads parameters.csv (the same table you load into Fusion as user parameters),
then writes
  - stackup.svg : a to-scale schematic half-section of the J1 actuator on the stand
  - calcs.md    : every hand check quoted in docs/test-stand-design.md

Everything here is a CALCULATED ESTIMATE from catalogue ratings, the cycloid tool's
idealised loads and simple beam theory. Nothing is measured.

Run from the repo root:
    python cad/j1-test-stand/stand_calcs.py
Needs only the Python standard library.
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent

# ---------------------------------------------------------------- inputs from elsewhere
# Read from the cycloid tool's generated Rev B design (idealised model), so the stand
# follows the gearbox: tools/cycloid/designs/j1_shoulder_15to1_revb/summary.json.
# Its torque is the J1 peak from docs/torque-sizing.md (estimated masses).
_REVB = json.loads(
    (HERE.parents[1] / "tools/cycloid/designs/j1_shoulder_15to1_revb/summary.json").read_text()
)
T_PEAK = _REVB["inputs"]["output_torque_nm"]  # N*m, J1 peak output torque
RATIO = _REVB["inputs"]["ratio"]
EFF = _REVB["inputs"]["efficiency"]  # assumed, to be measured
F_ECC_PEAK = round(_REVB["loads"]["eccentric_bearing_force_max_n"], 1)  # N, per disc, peak
F_RING_PIN = round(_REVB["loads"]["ring_pin_force_max_n"], 1)  # N, peak ring pin force
F_OUT_PIN = round(_REVB["loads"]["output_pin_force_max_n"], 1)  # N, peak output pin force
INPUT_RPM = _REVB["inputs"]["input_rpm"]  # 1.5 rad/s output x 15
KT = 0.083  # N*m/A, M8325s torque constant (ODrive docs, phase amplitude)

PROOF = 1.5  # fixture designed for 1.5 x peak torque; tests stop at peak

# Catalogue ratings, Schaeffler medias pages, read 2026-12-15
BEARINGS = {
    "61903 (eccentric, x2)": {"d": 17, "D": 30, "B": 7, "C": 4900, "C0": 2550},
    "61808 (output, x2)": {"d": 40, "D": 52, "B": 7, "C": 5400, "C0": 4400},
    "61801 (input shaft support, x1)": {"d": 12, "D": 21, "B": 5, "C": 2040, "C0": 1040},
}

E_STEEL = 210e3  # N/mm^2
E_AL = 68.9e3  # 6061-T6
LOAD_CELL_CAP_N = 30 * 9.80665  # Phidgets FRC4162_0, 30 kg S-type


# ---------------------------------------------------------------- parameter table
def load_params(path: Path) -> dict[str, float]:
    """Evaluate the Fusion-style parameter table (expressions may use earlier names)."""
    values: dict[str, float] = {}
    with path.open(newline="") as f:
        for row in csv.DictReader(f):
            expr = row["expression"]
            values[row["name"]] = float(eval(expr, {"__builtins__": {}}, dict(values)))
    return values


# ---------------------------------------------------------------- tiny beam solver
def beam(length, ei, loads, supports, n=80):
    """Euler-Bernoulli beam, Hermite elements.

    loads: list of (x, P) transverse point loads.
    supports: list of (x, kind) with kind 'fixed' or 'pin'.
    Returns (max |deflection| in mm, max |moment| in N*mm).
    """
    nodes = sorted({i * length / n for i in range(n + 1)} | {x for x, _ in loads} | {x for x, _ in supports})
    m = len(nodes)
    ndof = 2 * m
    K = [[0.0] * ndof for _ in range(ndof)]
    F = [0.0] * ndof
    for e in range(m - 1):
        L = nodes[e + 1] - nodes[e]
        k = ei / L**3
        ke = [
            [12, 6 * L, -12, 6 * L],
            [6 * L, 4 * L * L, -6 * L, 2 * L * L],
            [-12, -6 * L, 12, -6 * L],
            [6 * L, 2 * L * L, -6 * L, 4 * L * L],
        ]
        dofs = [2 * e, 2 * e + 1, 2 * e + 2, 2 * e + 3]
        for i in range(4):
            for j in range(4):
                K[dofs[i]][dofs[j]] += k * ke[i][j]
    for x, p in loads:
        F[2 * nodes.index(x)] += p
    fixed = set()
    for x, kind in supports:
        i = nodes.index(x)
        fixed.add(2 * i)
        if kind == "fixed":
            fixed.add(2 * i + 1)
    free = [i for i in range(ndof) if i not in fixed]
    A = [[K[i][j] for j in free] + [F[i]] for i in free]
    # Gaussian elimination
    nf = len(free)
    for c in range(nf):
        piv = max(range(c, nf), key=lambda r: abs(A[r][c]))
        A[c], A[piv] = A[piv], A[c]
        for r in range(c + 1, nf):
            f = A[r][c] / A[c][c]
            for k2 in range(c, nf + 1):
                A[r][k2] -= f * A[c][k2]
    sol = [0.0] * nf
    for r in range(nf - 1, -1, -1):
        sol[r] = (A[r][nf] - sum(A[r][k2] * sol[k2] for k2 in range(r + 1, nf))) / A[r][r]
    u = [0.0] * ndof
    for i, dof in enumerate(free):
        u[dof] = sol[i]
    wmax = max(abs(u[2 * i]) for i in range(m))
    mmax = 0.0
    for e in range(m - 1):
        L = nodes[e + 1] - nodes[e]
        w1, t1, w2, t2 = u[2 * e : 2 * e + 4]
        for xi in (0.0, 1.0):  # curvature at element ends
            d2 = (-6 + 12 * xi) / L**2 * w1 + (-4 + 6 * xi) / L * t1 + (6 - 12 * xi) / L**2 * w2 + (-2 + 6 * xi) / L * t2
            mmax = max(mmax, abs(ei * d2))
    return wmax, mmax


def circ_i(d):
    return math.pi * d**4 / 64


def l10_hours(c, p, rpm, exp=3.0):
    return (c / p) ** exp * 1e6 / (60 * rpm)


# ---------------------------------------------------------------- stack-up
def stackup(p):
    """Axial positions (mm) from the motor's stator mounting plane, + towards the output."""
    z = {}
    z["plate"] = (-p["mot_plate_t"], 0.0)
    z["motor"] = (0.0, p["mot_h"])
    z["lock"] = (p["mot_h"], p["mot_h"] + p["lock_t"])
    a = z["lock"][1] + p["gap_lock"]
    z["bulkhead"] = (a, a + p["bulk_t"])
    a = z["bulkhead"][1] + p["gap_run"]
    z["support_ring"] = (a, a + p["sup_t"])
    a = z["support_ring"][1] + p["gap_run"]
    z["disc_A"] = (a, a + p["disc_t"])
    a = z["disc_A"][1] + p["disc_gap"]
    z["disc_B"] = (a, a + p["disc_t"])
    a = z["disc_B"][1] + p["gap_run"]
    z["carrier"] = (a, a + p["car_t"])
    z["endcap_pinwall"] = z["carrier"]
    a = z["carrier"][1] + p["gap_run"]
    z["out_brg_1"] = (a, a + p["obrg_w"])
    a = z["out_brg_1"][1] + p["obrg_space"]
    z["out_brg_2"] = (a, a + p["obrg_w"])
    a = z["out_brg_2"][1] + p["ring_groove"]
    z["hub_face"] = (a, a)
    z["ind_arm"] = (a, a + p["ind_arm_t"])
    z["lever"] = (z["ind_arm"][1], z["ind_arm"][1] + p["lever_t"])
    # support bearing sits in the carrier, flush with its disc-side face
    c0 = z["carrier"][0]
    z["sup_brg"] = (c0, c0 + p["sbrg_w"])
    z["ring_pins"] = (z["bulkhead"][0], z["carrier"][1])
    z["out_pins"] = (z["support_ring"][0], z["carrier"][1])
    return z


def mid(span):
    return 0.5 * (span[0] + span[1])


# ---------------------------------------------------------------- checks
def run_checks(p, z):
    rows = []

    def add(group, item, value, note):
        rows.append((group, item, value, note))

    t_proof = PROOF * T_PEAK
    r_lever = p["lever_r"] / 1000

    # --- bearings
    rel_rpm = INPUT_RPM * (RATIO + 1) / RATIO
    b = BEARINGS["61903 (eccentric, x2)"]
    add(
        "Bearings",
        "61903 eccentric: L10 at peak load",
        f"{l10_hours(b['C'], F_ECC_PEAK, rel_rpm):,.0f} h",
        f"P = {F_ECC_PEAK} N held constant, {rel_rpm:.0f} rpm relative. Matches the cycloid tool (Rev B) with C = 4900 N.",
    )
    add(
        "Bearings",
        "61903 eccentric: static safety C0/P",
        f"{b['C0'] / F_ECC_PEAK:.2f}",
        "ISO 76 suggests >= 1 for quiet running, >= 2 for shock",
    )

    spacing = p["disc_t"] + p["disc_gap"]
    couple = F_ECC_PEAK * spacing  # N*mm
    span = mid(z["sup_brg"]) - z["motor"][1]
    f_sup = couple / span
    b = BEARINGS["61801 (input shaft support, x1)"]
    add(
        "Bearings",
        "Disc couple on the input shaft",
        f"{couple / 1000:.1f} N*m",
        f"{F_ECC_PEAK} N per disc x {spacing:.0f} mm disc spacing (forces cancel, moment does not)",
    )
    add(
        "Bearings",
        "61801 support bearing radial load",
        f"{f_sup:.0f} N",
        f"couple / {span:.1f} mm span, taking the motor bearing reaction at the rotor top face (short-span, pessimistic). "
        "The same force acts on the motor's own bearings: confirm with ODrive.",
    )
    add(
        "Bearings",
        "61801: L10 and C0/P",
        f"{l10_hours(b['C'], f_sup, rel_rpm):,.0f} h, {b['C0'] / f_sup:.2f}",
        f"{rel_rpm:.0f} rpm relative to the carrier",
    )

    f_link = t_proof / r_lever
    a_load = mid(z["lever"])
    c1, c2 = mid(z["out_brg_1"]), mid(z["out_brg_2"])
    r2 = f_link * (a_load - c1) / (c2 - c1)
    r1 = r2 - f_link
    b = BEARINGS["61808 (output, x2)"]
    add(
        "Bearings",
        "61808 pair: reactions at 1.5 x peak on the lever",
        f"{abs(r1):.0f} N inner, {abs(r2):.0f} N outer",
        f"link force {f_link:.0f} N at {a_load - c2:.1f} mm past the outer bearing; bearing centres {c2 - c1:.0f} mm apart",
    )
    add(
        "Bearings",
        "61808: static safety C0/P (outer)",
        f"{b['C0'] / abs(r2):.1f}",
        "test stand only; the arm adds link moment, recheck in CAD",
    )

    # --- pins
    ei_out = E_STEEL * circ_i(p["out_pin_d"])
    x_a = mid(z["disc_A"]) - z["out_pins"][0]  # measure from the support-ring end
    x_b = mid(z["disc_B"]) - z["out_pins"][0]
    x_car = z["carrier"][0] - z["out_pins"][0]  # pin enters the carrier here (fixed)
    x_ring = mid(z["support_ring"]) - z["out_pins"][0]
    # Beam runs from the support-ring end (x=0) to the carrier face (x=x_car, fixed).
    for label, supports in (
        ("cantilever (no support ring)", [(x_car, "fixed")]),
        ("with support ring", [(x_car, "fixed"), (x_ring, "pin")]),
    ):
        worst_w = worst_m = 0.0
        for x in (x_a, x_b):
            w, mom = beam(x_car, ei_out, [(x, F_OUT_PIN)], supports)
            worst_w, worst_m = max(worst_w, w), max(worst_m, mom)
        sigma = 32 * worst_m / (math.pi * p["out_pin_d"] ** 3)
        add(
            "Pins",
            f"Output pin, {label}",
            f"{worst_w * 1000:.0f} um, {sigma:.0f} MPa",
            f"{F_OUT_PIN} N at a disc mid-plane (each pin is loaded by one disc at a time)",
        )

    ei_ring = E_STEEL * circ_i(p["ring_pin_d"])
    L = z["ring_pins"][1] - z["ring_pins"][0]
    s0 = z["bulkhead"][1] - z["ring_pins"][0]
    s1 = z["carrier"][0] - z["ring_pins"][0]
    worst_w = worst_m = 0.0
    for d in ("disc_A", "disc_B"):
        w, mom = beam(
            L, ei_ring, [(mid(z[d]) - z["ring_pins"][0], F_RING_PIN)], [(s0, "pin"), (s1, "pin"), (0.0, "pin"), (L, "pin")]
        )
        worst_w, worst_m = max(worst_w, w), max(worst_m, mom)
    add(
        "Pins",
        "Ring pin, seated both ends",
        f"{worst_w * 1000:.1f} um, {32 * worst_m / (math.pi * p['ring_pin_d'] ** 3):.0f} MPa",
        f"{F_RING_PIN} N at a disc mid-plane, free span {s1 - s0:.1f} mm",
    )

    # --- fixture
    i_lever = p["lever_t"] * p["lever_h"] ** 3 / 12
    x_hub = p["hub_d"] / 2
    lev_len = p["lever_r"] - x_hub
    # cantilever from the hub edge, end load: w(x) = P x^2 (3L - x) / (6 EI), read at the indicator radius
    xr = p["ind_r"] - x_hub
    w_ind = f_link * xr**2 * (3 * lev_len - xr) / (6 * E_AL * i_lever)
    ang = w_ind / p["ind_r"]
    add(
        "Fixture",
        "Lever bending at the indicator radius",
        f"{w_ind * 1000:.0f} um = {math.degrees(ang) * 60:.1f} arcmin",
        f"{p['lever_t']:.0f} x {p['lever_h']:.0f} mm 6061 lever at {f_link:.0f} N. This would read as joint twist, "
        "so the indicators sit on a separate unloaded arm.",
    )
    add(
        "Fixture",
        "Load link force at peak / 1.5 x peak",
        f"{T_PEAK / r_lever:.0f} N / {f_link:.0f} N",
        f"{100 * f_link / LOAD_CELL_CAP_N:.0f} % of a 30 kg S-beam at 1.5 x peak",
    )
    f_dowel = t_proof * 1000 / (p["hub_bc"] / 2) / 2
    add(
        "Fixture",
        "Hub dowels (2 x 4 mm) at 1.5 x peak",
        f"{f_dowel:.0f} N each: {f_dowel / (math.pi * 4**2 / 4):.0f} MPa shear, {f_dowel / (4 * 8):.0f} MPa bearing",
        "bearing stress on 8 mm of 6061 (yield about 275 MPa). Bolt friction alone is not counted.",
    )
    t_in = t_proof / RATIO
    add(
        "Fixture",
        "Input lock pin force at 1.5 x peak",
        f"{t_in * 1000 / (p['lock_d'] / 2):.0f} N",
        f"output torque / {RATIO} (ignores gearbox friction, so pessimistic) at r = {p['lock_d'] / 2:.0f} mm",
    )
    out_play_arcmin = math.degrees(0.02 / (p["lock_d"] / 2) / RATIO) * 60
    add(
        "Fixture",
        "Lock play seen at the output",
        f"{out_play_arcmin:.2f} arcmin per 0.02 mm",
        "pin-in-hole clearance at the lock ring divided by the ratio",
    )

    # --- motor current for test points
    for t in (5, 10, 20, T_PEAK):
        i = t / (KT * RATIO * EFF)
        add(
            "Drive",
            f"Motor current for {t:g} N*m at the output",
            f"{i:.1f} A",
            f"Kt {KT} N*m/A x {RATIO} x {EFF} assumed efficiency",
        )

    return rows


# ---------------------------------------------------------------- drawing
def svg(p, z):
    s = 4.0  # px per mm
    ox, oy = 60, 50  # origin offset
    zmin, zmax = z["plate"][0] - 30, z["lever"][1] + 20
    rmax = p["can_od"] / 2 + 15
    w = max((zmax - zmin) * s + 2 * ox, 1000)
    h = (2 * rmax) * s + 2 * oy + 70
    axis_y = oy + rmax * s

    def X(zz):
        return ox + (zz - zmin) * s

    def Y(r):
        return axis_y - r * s

    out = [
        (
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{w:.0f}" height="{h:.0f}" viewBox="0 0 {w:.0f} {h:.0f}" '
            'font-family="Helvetica, Arial, sans-serif" font-size="11">'
        ),
        f'<rect width="{w:.0f}" height="{h:.0f}" fill="white"/>',
    ]

    def rect(z0, z1, r0, r1, fill, label=None, both=True, stroke="#333"):
        for sign in (1, -1) if both else (1,):
            y0, y1 = sorted((Y(sign * r0), Y(sign * r1)))
            out.append(
                f'<rect x="{X(z0):.1f}" y="{y0:.1f}" width="{(z1 - z0) * s:.1f}" height="{y1 - y0:.1f}" '
                f'fill="{fill}" stroke="{stroke}" stroke-width="0.8"/>'
            )
        if label:
            out.append(f'<text x="{X(z0):.1f}" y="{Y(r1) - 4:.1f}">{label}</text>')

    R = lambda d: d / 2
    gray, alu, steel, brg, pcb = "#e6e6e6", "#c9d7e8", "#9aa3ad", "#f2c14e", "#8fc98f"
    rect(*z["plate"], 0, 70, alu)
    rect(z["motor"][0], z["motor"][1], 8, R(p["mot_od"]), gray)
    out.append(f'<text x="{X(10):.1f}" y="{axis_y + 4:.1f}">M8325s</text>')
    rect(z["plate"][1], z["carrier"][1], R(p["can_id"]), R(p["can_od"]), alu)
    rect(*z["lock"], R(p["shaft_d"]), R(p["lock_d"]), steel)
    rect(*z["bulkhead"], R(p["shaft_d"]) + 4, R(p["can_id"]), alu)
    rect(*z["support_ring"], 12, R(p["sup_od"]), steel)
    for d in ("disc_A", "disc_B"):
        sgn = 1 if d == "disc_A" else -1
        for side in (1, -1):
            r_in = R(p["disc_bore"]) + side * sgn * p["ecc"]
            r_out = R(p["disc_od"]) + side * sgn * p["ecc"]
            y0, y1 = sorted((Y(side * r_in), Y(side * r_out)))
            out.append(
                f'<rect x="{X(z[d][0]):.1f}" y="{y0:.1f}" width="{p["disc_t"] * s:.1f}" height="{y1 - y0:.1f}" '
                f'fill="#d9c6ef" stroke="#333" stroke-width="0.8"/>'
            )
            rc = R(p["cam_d"]) + side * sgn * p["ecc"]
            y0, y1 = sorted((Y(side * R(p["shaft_d"])), Y(side * rc)))
            out.append(
                f'<rect x="{X(z[d][0]):.1f}" y="{y0:.1f}" width="{p["disc_t"] * s:.1f}" height="{y1 - y0:.1f}" '
                f'fill="#7d8792" stroke="#333" stroke-width="0.6"/>'
            )
            y0, y1 = sorted((Y(side * rc), Y(side * (r_in))))
            out.append(
                f'<rect x="{X(z[d][0] + 0.5):.1f}" y="{y0:.1f}" width="{7 * s:.1f}" height="{y1 - y0:.1f}" '
                f'fill="{brg}" stroke="#333" stroke-width="0.6"/>'
            )
    rect(z["lock"][0], z["sup_brg"][1], 0, R(p["shaft_d"]), steel)
    rect(*z["carrier"], R(p["sbrg_od"]), R(p["car_od"]), steel)
    rect(*z["sup_brg"], R(p["shaft_d"]), R(p["sbrg_od"]), brg)
    rect(z["carrier"][1], z["hub_face"][1], 0, R(p["hub_d"]), steel)
    rect(*z["endcap_pinwall"], R(p["car_od"]) + 2, R(p["can_od"]), alu)
    rect(z["out_brg_1"][0], z["out_brg_2"][1], R(p["obrg_od"]), R(p["can_od"]) - 6, alu)
    rect(*z["out_brg_1"], R(p["hub_d"]), R(p["obrg_od"]), brg)
    rect(*z["out_brg_2"], R(p["hub_d"]), R(p["obrg_od"]), brg)
    rect(*z["ring_pins"], R(p["ring_pcd"]) - R(p["ring_pin_d"]), R(p["ring_pcd"]) + R(p["ring_pin_d"]), "#555")
    rect(*z["out_pins"], R(p["out_pcd"]) - R(p["out_pin_d"]), R(p["out_pcd"]) + R(p["out_pin_d"]), "#555")
    rect(*z["ind_arm"], 5, 60, "#f7f7f7")
    rect(*z["lever"], 5, 70, "#cfe3cf")
    rect(z["plate"][0] - 12, z["plate"][0] - 2, 0, 23, pcb)  # moteus-n1 behind the plate

    # centre line and labels
    out.append(
        f'<line x1="{X(zmin):.1f}" y1="{axis_y:.1f}" x2="{X(zmax):.1f}" y2="{axis_y:.1f}" stroke="#c00" stroke-dasharray="8 3 2 3"/>'
    )
    labels = [
        ("plate", "motor plate / upright"),
        ("lock", "lock ring + input hub"),
        ("bulkhead", "bulkhead"),
        ("support_ring", "pin support ring"),
        ("disc_A", "disc A"),
        ("disc_B", "disc B"),
        ("carrier", "carrier + 61801"),
        ("out_brg_1", "61808 x2"),
        ("ind_arm", "indicator arm"),
        ("lever", "lever"),
    ]
    yb = h - 44
    for i, (k, text) in enumerate(labels):
        xm = X(mid(z[k]))
        yy = yb + (i % 3) * 14
        out.append(
            f'<line x1="{xm:.1f}" y1="{Y(-p["can_od"] / 2):.1f}" x2="{xm:.1f}" y2="{yy - 10:.1f}" stroke="#999" stroke-width="0.6"/>'
        )
        out.append(f'<text x="{xm:.1f}" y="{yy:.1f}" text-anchor="middle">{text}</text>')
    total = z["hub_face"][1] - z["plate"][0]
    out.append(
        f'<text x="{ox}" y="16" font-size="13">J1 actuator on the test stand: schematic half-sections, to scale ({s:.0f} px/mm). '
        f"Plate back to output face {total:.1f} mm, OD {p['can_od']:.0f} mm.</text>"
    )
    out.append(
        f'<text x="{ox}" y="32" fill="#555">Discs and cams drawn at their eccentric offsets. Pins drawn on their pitch circles '
        "(in a real section a disc lobe sits between two pins). Yellow = rolling bearings, dark = pins.</text>"
    )
    out.append("</svg>")
    return "\n".join(out)


def main():
    p = load_params(HERE / "parameters.csv")
    z = stackup(p)
    (HERE / "stackup.svg").write_text(svg(p, z))

    lines = [
        "# J1 test stand: hand checks (generated)",
        "",
        "Generated by `stand_calcs.py` from `parameters.csv`. **Calculated estimates only**: catalogue ratings, the cycloid",
        f"tool's idealised peak loads ({T_PEAK} N*m, from estimated masses) and simple beam theory. Nothing here is measured.",
        "",
        "## Axial stack-up (mm from the motor's stator mounting plane, + toward the output)",
        "",
        "| Part | From | To | Length |",
        "|---|---:|---:|---:|",
    ]
    for k, (a, b) in z.items():
        lines.append(f"| {k} | {a:.1f} | {b:.1f} | {b - a:.1f} |")
    lines += [
        "",
        f"Plate back face to output face: **{z['hub_face'][1] - z['plate'][0]:.1f} mm**. Actuator OD: **{p['can_od']:.0f} mm**.",
        "",
        "## Checks",
        "",
        "| Group | Item | Value | Basis |",
        "|---|---|---|---|",
    ]
    for g, item, value, note in run_checks(p, z):
        lines.append(f"| {g} | {item} | {value} | {note} |")
    (HERE / "calcs.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
