import json

import pytest

from poise import sizing

TEMPLATE = "../analysis/sizing/arm_params.template.json"


def test_template_refuses_to_run_with_blanks(capsys):
    assert sizing.main([TEMPLATE]) == 2
    err = capsys.readouterr().err
    assert "geometry.link1" in err


def test_sweep_runs_on_filled_params(tmp_path, capsys):
    with open(TEMPLATE) as fh:
        params = json.load(fh)
    # Test-only values, not design numbers.
    params["geometry"] = {
        "link1": 0.3,
        "link2": 0.3,
        "tool": 0.1,
        "shoulder_height": 0.1,
        "shoulder_offset": 0.0,
        "turret_offset_y": 0.1,
        "turret_offset_z": 0.0,
    }
    params["belt"] = {"k2": 1.0, "k3": 1.0, "wrist_drive_on_link1": True}
    params["limits_deg"] = {"shoulder": [-30, 120], "elbow": [-150, 0], "wrist": [-90, 90]}
    params["masses"] = [{"name": "tool", "body": "tool", "distance": 0.1, "mass": 1.0}]
    params["design_tip_force_n"] = 10.0
    params["sweep_steps"] = 5
    path = tmp_path / "p.json"
    path.write_text(json.dumps(params))
    assert sizing.main([str(path)]) == 0
    out = capsys.readouterr().out
    assert "shoulder" in out


@pytest.fixture(autouse=True)
def _cwd(monkeypatch, request):
    monkeypatch.chdir(request.config.rootpath)
