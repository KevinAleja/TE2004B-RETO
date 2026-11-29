"""Pruebas del modo yolo con un modelo falso: no necesitan PyTorch ni los pesos reales."""
import time
from types import SimpleNamespace

import numpy as np
import pytest

import stream_server
from crack_model import CrackDetector, DetectionThrottle, resolve_device, summarize

H, W = 240, 320


class FakeTensor:
    def __init__(self, values):
        self._values = values

    def tolist(self):
        return list(self._values)

    def int(self):
        return FakeTensor([[int(v) for v in row] for row in self._values])


def fake_result(confidences):
    """Imita el resultado de ultralytics: una caja y un polígono de máscara por detección."""
    boxes = [[40 + 60 * i, 100, 90 + 60 * i, 140] for i in range(len(confidences))]
    polygons = [np.array([[x1, y1], [x2, y1], [x2, y2], [x1, y2]], np.float32) for x1, y1, x2, y2 in boxes]
    return SimpleNamespace(
        boxes=SimpleNamespace(conf=FakeTensor(confidences), xyxy=FakeTensor(boxes)),
        masks=SimpleNamespace(xy=polygons) if confidences else None,
    )


class FakeModel:
    def __init__(self, confidences):
        self.confidences = confidences
        self.calls = []

    def predict(self, frame, **kwargs):
        self.calls.append((frame.shape, kwargs))
        return [fake_result(self.confidences)]


@pytest.fixture
def weights(tmp_path):
    path = tmp_path / "fake.pt"
    path.write_bytes(b"pesos falsos")
    return path


def loaded_detector(weights, model, device="auto", resolver=lambda requested: "cpu"):
    detector = CrackDetector(weights, imgsz=320, conf=0.4, device=device, loader=lambda _: model,
                             device_resolver=resolver)
    detector.start_loading()
    deadline = time.monotonic() + 5
    while detector.state == "loading" and time.monotonic() < deadline:
        time.sleep(0.01)
    return detector


def frame():
    return np.full((H, W, 3), 128, np.uint8)


def test_summarize_reports_count_and_best_confidence():
    assert summarize(fake_result([0.41, 0.876]), 44.44) == {
        "detected": True, "count": 2, "confidence": 0.876, "inferenceMs": 44.4,
    }


def test_summarize_without_detections():
    assert summarize(fake_result([]), 10) == {"detected": False, "count": 0, "confidence": None, "inferenceMs": 10}


def test_detector_warms_up_and_passes_its_settings(weights):
    model = FakeModel([0.9])
    detector = loaded_detector(weights, model)
    assert detector.state == "ready"
    annotated, summary = detector.detect(frame())
    assert summary["detected"] is True and summary["count"] == 1
    assert annotated.shape == (H, W, 3) and not np.array_equal(annotated, frame())
    warmup, real = model.calls
    assert real[1] == {"imgsz": 320, "conf": 0.4, "device": "cpu", "verbose": False}
    assert "conf" not in warmup[1]  # El calentamiento no depende del umbral.


def test_auto_device_uses_the_gpu_when_the_resolver_finds_one(weights):
    model = FakeModel([0.9])
    asked = []
    detector = loaded_detector(weights, model, resolver=lambda requested: asked.append(requested) or "cuda:0")
    detector.detect(frame())
    assert asked == ["auto"]
    assert detector.device == "cuda:0"
    assert all(kwargs["device"] == "cuda:0" for _, kwargs in model.calls)  # calentamiento e inferencia


def test_explicit_device_is_passed_through_without_importing_torch():
    assert resolve_device("cpu") == "cpu"
    assert resolve_device("cuda:0") == "cuda:0"


def test_device_is_unknown_until_the_model_loads(weights):
    assert CrackDetector(weights, loader=lambda _: FakeModel([])).device is None


def test_detect_before_the_model_is_ready_returns_no_summary(weights):
    detector = CrackDetector(weights, loader=lambda _: FakeModel([]))
    assert detector.state == "idle"
    annotated, summary = detector.detect(frame())
    assert summary is None
    assert annotated.shape == (H, W, 3)


def test_missing_weights_leave_the_detector_in_error(tmp_path):
    detector = loaded_detector(tmp_path / "no-existe.pt", FakeModel([]))
    assert detector.state == "error"
    _, summary = detector.detect(frame())
    assert summary is None


def test_throttle_publishes_only_changes_and_respects_the_gap():
    throttle = DetectionThrottle(min_gap_s=0.5)
    assert throttle.should_publish(False, 0.0) is True    # primer valor
    assert throttle.should_publish(False, 0.1) is False   # sin cambio
    assert throttle.should_publish(True, 0.2) is False    # cambio demasiado pronto
    assert throttle.should_publish(True, 0.6) is True     # el cambio pendiente sale al cumplirse el intervalo
    assert throttle.should_publish(True, 5.0) is False
    throttle.reset()
    assert throttle.should_publish(True, 5.1) is True


def test_process_frame_routes_yolo_to_the_detector_and_stores_the_detection(weights):
    detector = loaded_detector(weights, FakeModel([0.7]))
    state = stream_server.FilterState("yolo")
    seen = []
    state.detection_listeners.append(seen.append)
    output = stream_server.process_frame(frame(), state, detector)
    assert output.shape == (H, W, 3)
    assert state.detection()["count"] == 1
    assert seen and seen[0]["detected"] is True
    assert state.filter_ms() is not None


def test_process_frame_without_a_detector_marks_the_model_disabled():
    state = stream_server.FilterState("yolo")
    output = stream_server.process_frame(frame(), state, None)
    assert output.shape == (H, W, 3) and not np.array_equal(output, frame())
    assert state.detection() is None


def test_changing_mode_clears_the_detection(weights):
    detector = loaded_detector(weights, FakeModel([0.7]))
    state = stream_server.FilterState("yolo")
    stream_server.process_frame(frame(), state, detector)
    state.set("canny")
    assert state.detection() is None


def test_canny_mode_still_works_without_a_detector():
    state = stream_server.FilterState("canny")
    output = stream_server.process_frame(frame(), state, None)
    assert output.shape == (H, W, 3)
    assert state.detection() is None
