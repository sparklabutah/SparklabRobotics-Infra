"""No CAN or SSH needed for the startup gates."""

import pytest

from sparklab_yam.remote_arms import next_arm


def test_start_order(tmp_path):
    assert next_arm(tmp_path, {}, 0) == "left"
    assert next_arm(tmp_path, {"left"}, 20) is None
    (tmp_path / "left.ready").touch()
    assert next_arm(tmp_path, {"left"}, 20) == "right"
    both = {"left", "right"}
    assert next_arm(tmp_path, both, 1) is None
    (tmp_path / "right.ready").touch()
    assert next_arm(tmp_path, both, 100) is None
    (tmp_path / "left.failed").touch()
    with pytest.raises(RuntimeError, match="left arm reported"):
        next_arm(tmp_path, both, 100)


def test_fault_or_timeout_blocks_second_arm(tmp_path):
    with pytest.raises(RuntimeError, match="timed out"):
        next_arm(tmp_path, {"left"}, 61)
    (tmp_path / "left.failed").touch()
    with pytest.raises(RuntimeError, match="left arm reported"):
        next_arm(tmp_path, {"left"}, 1)


@pytest.mark.parametrize("mode", ["mobile", "hardware", "sim"])
def test_base_forward_is_mobile_only(monkeypatch, tmp_path, mode):
    from sparklab_yam import remote_arms

    class Captured(Exception):
        pass

    def capture(cmd, **kwargs):
        assert cmd[-2] == "linearbot"
        assert ("127.0.0.1:11323:127.0.0.1:11323" in cmd) == (mode == "mobile")
        assert ("flow_base_controller.py" in cmd[-1]) == (mode == "mobile")
        assert cmd[-1].endswith(" sim" if mode == "sim" else " hardware")
        raise Captured

    monkeypatch.setattr(remote_arms.subprocess, "Popen", capture)
    params = tmp_path / "params"
    params.write_text("{}")
    with pytest.raises(Captured):
        remote_arms.session("linearbot", params, mode, None)
