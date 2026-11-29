import logging

import cv2
import numpy as np
import pytest

from filters import DEFAULT_PARAMS, MODEL_MODES, MODES, apply_filter, parse_filter_command, resolve_mode

EDGE_MODES = [mode for mode in MODES if mode not in MODEL_MODES]

EDGE_COLOR = np.array(DEFAULT_PARAMS["edge_color"], np.uint8)
H, W = 240, 320
LINE_Y = 120


def edge_pixels(output):
    """Máscara booleana de los píxeles pintados con el color de la superposición."""
    return np.all(output == EDGE_COLOR, axis=2)


@pytest.fixture
def line_image():
    """Fondo gris uniforme con una línea horizontal oscura y delgada, como una grieta."""
    image = np.full((H, W, 3), 150, np.uint8)
    cv2.line(image, (20, LINE_Y), (W - 20, LINE_Y), (40, 40, 40), 2)
    return image


@pytest.fixture
def noisy_flat_image():
    """Textura agresiva por píxel (uniforme 90..140), peor que un cuadro JPEG de cámara."""
    rng = np.random.default_rng(0)
    gray = rng.integers(90, 140, (H, W), dtype=np.uint8)
    return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)


def test_only_none_canny_and_yolo_remain():
    assert MODES == ("none", "canny", "yolo")


@pytest.mark.parametrize("mode", EDGE_MODES)
def test_every_mode_returns_uint8_bgr_of_same_shape(mode, line_image):
    output = apply_filter(line_image, mode)
    assert output.dtype == np.uint8
    assert output.shape == line_image.shape
    assert output is not line_image


@pytest.mark.parametrize("mode", EDGE_MODES)
def test_grayscale_input_is_returned_as_bgr(mode, line_image):
    gray = cv2.cvtColor(line_image, cv2.COLOR_BGR2GRAY)
    assert apply_filter(gray, mode).shape == (H, W, 3)


def test_none_returns_an_unmodified_copy(line_image):
    output = apply_filter(line_image, "none")
    assert np.array_equal(output, line_image)


def test_thin_dark_line_is_detected_along_the_line_only(line_image):
    painted = edge_pixels(apply_filter(line_image, "canny"))
    near_line = np.zeros_like(painted)
    near_line[LINE_Y - 6:LINE_Y + 7, :] = True

    columns_hit = painted[near_line.nonzero()].reshape(13, W).any(axis=0)
    # La línea abarca x = 20..300; la mayoría de esas columnas debe quedar marcada.
    assert columns_hit[30:290].mean() > 0.9
    assert painted[~near_line].sum() < 0.01 * (~near_line).sum()


def test_contour_cleanup_keeps_noisy_flat_image_mostly_clean(noisy_flat_image):
    painted = edge_pixels(apply_filter(noisy_flat_image, "canny"))
    assert painted.mean() < 0.02


def test_cleanup_is_what_removes_the_noise(noisy_flat_image):
    loose = {"min_length": 0, "min_aspect": 0}
    raw_noise = edge_pixels(apply_filter(noisy_flat_image, "canny", loose)).mean()
    cleaned = edge_pixels(apply_filter(noisy_flat_image, "canny")).mean()
    assert cleaned < raw_noise


def test_yolo_is_not_processed_by_apply_filter(line_image):
    with pytest.raises(ValueError, match="crack_model"):
        apply_filter(line_image, "yolo")


@pytest.mark.parametrize("removed", ["blackhat", "sobel", "laplacian"])
def test_removed_modes_fall_back_to_none(removed, line_image):
    assert resolve_mode(removed) == "none"
    assert np.array_equal(apply_filter(line_image, removed), line_image)


def test_unknown_mode_falls_back_to_none_with_warning(line_image, caplog):
    with caplog.at_level(logging.WARNING, logger="filters"):
        output = apply_filter(line_image, "thermal")
    assert np.array_equal(output, line_image)
    assert "thermal" in caplog.text


def test_resolve_mode_accepts_aliases():
    assert resolve_mode(" Canny ") == "canny"
    assert resolve_mode("YOLO") == "yolo"
    assert resolve_mode("modelo") == "yolo"
    assert resolve_mode("original") == "none"


@pytest.mark.parametrize("payload, expected", [
    (b"canny", ("canny", {})),
    ('"yolo"', ("yolo", {})),
    ('{"filter": "canny", "params": {"canny_sigma": 0.2}}', ("canny", {"canny_sigma": 0.2})),
    ("unknown", ("none", {})),
])
def test_parse_filter_command(payload, expected):
    assert parse_filter_command(payload) == expected


@pytest.mark.parametrize("payload", ["", "{not json", '{"params": {}}', '{"filter": "canny", "params": 3}'])
def test_parse_filter_command_rejects_malformed(payload):
    with pytest.raises(ValueError):
        parse_filter_command(payload)


def test_params_are_tunable(line_image):
    default = apply_filter(line_image, "canny")
    red = apply_filter(line_image, "canny", {"edge_color": (0, 0, 255), "dim": 0.0})
    assert not np.array_equal(default, red)
    assert red[..., 1].max() == 0  # dim 0 y rojo puro: nada de verde en ningún lado
