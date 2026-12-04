import numpy as np
import pytest

import stream_server


@pytest.fixture
def frame():
    # 2 rows x 3 columns, each pixel tagged with a unique value.
    return np.arange(6, dtype=np.uint8).reshape(2, 3, 1).repeat(3, axis=2)


def test_ccw_rotates_the_right_edge_to_the_top(frame):
    out = stream_server.orient_frame(frame, "ccw")
    assert out.shape[:2] == (3, 2)
    np.testing.assert_array_equal(out[..., 0], np.rot90(frame[..., 0], 1))


def test_cw_rotates_the_left_edge_to_the_top(frame):
    out = stream_server.orient_frame(frame, "cw")
    np.testing.assert_array_equal(out[..., 0], np.rot90(frame[..., 0], -1))


def test_180_turns_the_frame_upside_down(frame):
    out = stream_server.orient_frame(frame, "180")
    np.testing.assert_array_equal(out[..., 0], np.rot90(frame[..., 0], 2))


def test_none_returns_the_frame_unchanged(frame):
    assert stream_server.orient_frame(frame, "none") is frame


def test_prepare_frame_rotates_before_resizing():
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    args = stream_server.parse_args(["--source", "test", "--rotate", "ccw", "--stream-width", "320"])
    out = stream_server.prepare_frame(frame, args)
    assert out.shape[:2] == (427, 320)


def test_rotate_defaults_to_ccw_for_the_mounted_camera():
    assert stream_server.parse_args(["--source", "test"]).rotate == "ccw"


def test_rotate_rejects_unknown_values():
    with pytest.raises(SystemExit):
        stream_server.parse_args(["--source", "test", "--rotate", "45"])
