# model/

The POISE arm as a robot description: one parameter file, a URDF generated from it, and a browser viewer.

> **Placeholder model.** Geometry is boxes and cylinders. Every dimension and mass in `poise_arm.toml` is tagged `[estimate]` (torque-sizing estimates), `[calculated]` (from catalogue parts, e.g. link lengths from the stock belts), `[sourced]` or `[assumed]` (picked for this model, no source). None of it is CAD, and none of it should be quoted as a spec. Replace values from the SolidWorks CAD as the design firms up.

| File | What it is |
|---|---|
| `poise_arm.toml` | **The single source.** Link lengths, offsets, joint limits, belt tooth counts, mass elements, and visual-only sizes. Loaded by `software/src/poise/params.py`, so the kinematics, statics, URDF, force-control sim, torque sizing, belt drive and rail scripts all use the same numbers (list in [`docs/design-summary.md`](../docs/design-summary.md)). |
| `urdf/poise.urdf` | Generated. Do not edit by hand. |
| `viewer/` | Static three.js + [urdf-loader](https://github.com/gkjohnson/urdf-loaders) page with a slider per joint, presets and a live tool-tip readout. |

## Regenerate and check

```bash
pip install -e 'software[dev,sim]'
python -m poise.urdf generate      # writes model/urdf/poise.urdf
python -m poise.urdf check         # up to date? FK and gravity torques match software/?
```

`check` (also run in CI and by `software/tests/test_urdf.py`) does three things:

1. The committed URDF is byte-identical to what the parameter file generates.
2. **Forward kinematics.** A small URDF reader in `poise.urdf` that knows nothing about `poise.geometry` chains the joint origins and axes for 2,000 random joint configurations within limits. The turret, shoulder, elbow, wrist and tip positions, the pitch-joint axes and the tool direction must match `poise.kinematics.frames` to 1e-9.
3. **Masses.** Gravity torques at J1 to J3 computed from the URDF `<inertial>` blocks must match `poise.statics.joint_torques` with the same masses, to 1e-4 N m (the URDF stores 6 significant figures).

The torque sizing (`analysis/sizing/poise_sizing.py`) and the force-control sim (`poise.sim.assumed_parameters`) read this file directly; the tests check they still do, and the belt and rail tests check that `link1`/`link2` match the stock belt centre distances and the rail limit matches the calculated travel.

## Kinematic tree

```
base_link (rail on the wall)
  rail      prismatic, +x         -> carriage
  turret    revolute,  +z         -> turret_link
  shoulder  revolute,  +x (lift)  -> link1
  elbow     revolute,  +x         -> link2
  wrist     revolute,  +x         -> tool_link
  tool_tip  fixed                 -> tool_tip
```

Frames match `software/src/poise/geometry.py`: x along the rail, y out of the wall, z up, origin at the centre of the four rail blocks, on their top face, at rail home (the same frame as `analysis/rail/poise_rail.py`). Every link points along +y at zero angles. **Joint values are true joint angles** (what the output encoders read). The elbow and wrist belt coupling (moving the shoulder turns the elbow by the pulley ratio) lives in `poise.coupling`, not in the URDF.

Inertials: link structures are boxes with the link's visual cross-section, the elbow-mounted J3 drive is a cylinder, and point masses get the inertia of a 20 mm sphere so every tensor is valid. Effort and velocity limits are required by the URDF format; the values are sizing estimates and the viewer ignores them.

## Viewer

Serve the repo root over HTTP (the page fetches the URDF, so `file://` won't work) and open the viewer:

```bash
python -m http.server 8000
# http://localhost:8000/model/viewer/
```

three.js r170 and urdf-loader 0.13.1 come from jsDelivr through an import map, pinned to exact versions.

Controls: drag to orbit, scroll to zoom, right-drag to pan. **Zero** puts every joint at 0, **Probe down** is a reaching pose with the tool vertical, **Sweep** animates rail, turret, shoulder and elbow while the wrist keeps the tool pointing down.

### Using it on avyuktiyer.com

The viewer is plain static files with no build step:

1. Copy `model/viewer/` and `model/urdf/` into the site, side by side (for example `assets/poise/viewer/` and `assets/poise/urdf/`).
2. On the project page, include the import map from `index.html`, `viewer.css`, and `viewer.js` as a module, and add the `#poise-viewer` block. Give the block a height (it fills its container).
3. Set `data-urdf` on that block to the URDF's URL relative to the page, or pass `?urdf=` in the page URL.

Once the CAD exists, the plan in the project context is a GLB pipeline for the site's rotatable models. The URDF can then point its `<visual>` meshes at exported parts and the same viewer keeps working.

## Workspace

`software/studies/workspace_reach.py` reads the same parameter file and plots the reachable workspace (side view in the arm plane, and the probe-down footprint from above). Results and SVGs are in `software/studies/output/workspace_results.md`. They are calculated from the placeholder values above, and do not check self-collision or collisions with the wall.
