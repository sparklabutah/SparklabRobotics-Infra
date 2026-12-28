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
