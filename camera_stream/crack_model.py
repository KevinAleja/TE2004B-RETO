"""Modo 'yolo': segmentación de grietas con YOLOv8-seg sobre los cuadros de la cámara.

Usa los pesos de la prueba de concepto (vision_poc/weights/yolov8n-crack.pt, ignorados por
git). El modelo se carga en un hilo en segundo plano al iniciar, porque importar PyTorch y
la primera inferencia tardan varios segundos; mientras tanto el modo 'yolo' muestra el
cuadro con el aviso "CARGANDO MODELO".

Con device='auto' (por defecto) usa la GPU NVIDIA si PyTorch la detecta y, si no, la CPU.

El texto que se dibuja sobre el video es ASCII porque las fuentes de OpenCV no tienen acentos.
"""
import threading
import time
from pathlib import Path

import cv2
import numpy as np

DEFAULT_WEIGHTS = Path(__file__).resolve().parent.parent / "vision_poc" / "weights" / "yolov8n-crack.pt"

MASK_COLOR = (0, 0, 255)     # BGR, rojo
BOX_COLOR = (0, 165, 255)    # BGR, naranja
MASK_ALPHA = 0.35


def _load_yolo(weights):
    from ultralytics import YOLO  # Importación diferida: PyTorch tarda en cargar.

    return YOLO(weights)


def resolve_device(requested):
    """Traduce 'auto' a la GPU NVIDIA ('cuda:0') si PyTorch la ve; si no, a 'cpu'.

    Cualquier otro valor ('cpu', 'cuda:0', ...) se respeta tal cual.
    """
    if requested != "auto":
        return requested
    import torch  # Importación diferida, igual que ultralytics.

    return "cuda:0" if torch.cuda.is_available() else "cpu"


def summarize(result, elapsed_ms):
    """Resume un resultado de ultralytics en el JSON que se publica por MQTT."""
    confidences = result.boxes.conf.tolist() if result.boxes is not None else []
    return {
        "detected": len(confidences) > 0,
        "count": len(confidences),
        "confidence": round(max(confidences), 3) if confidences else None,
        "inferenceMs": round(elapsed_ms, 1),
    }


def draw_detections(frame, result, summary):
    """Devuelve una copia del cuadro con las máscaras, las cajas y un letrero de estado."""
    canvas = frame.copy()
    polygons = []
    if result.masks is not None:
        polygons = [p.astype(np.int32) for p in result.masks.xy if len(p)]
    if polygons:
        fill = canvas.copy()
        cv2.fillPoly(fill, polygons, MASK_COLOR)
        canvas = cv2.addWeighted(fill, MASK_ALPHA, canvas, 1 - MASK_ALPHA, 0)
        cv2.polylines(canvas, polygons, True, MASK_COLOR, 2)
    if result.boxes is not None:
        for x1, y1, x2, y2 in result.boxes.xyxy.int().tolist():
            cv2.rectangle(canvas, (x1, y1), (x2, y2), BOX_COLOR, 1)
    if summary["detected"]:
        label = f"GRIETA x{summary['count']} ({summary['confidence']:.2f})"
        color = MASK_COLOR
    else:
        label = "sin grieta"
        color = (0, 200, 0)
    draw_label(canvas, label, color)
    return canvas


def draw_label(canvas, text, color):
    cv2.rectangle(canvas, (0, 0), (canvas.shape[1], 26), (0, 0, 0), -1)
    cv2.putText(canvas, text, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)


class CrackDetector:
    """Carga el modelo en segundo plano y ejecuta una inferencia a la vez (predict no es seguro entre hilos)."""

    def __init__(self, weights=DEFAULT_WEIGHTS, imgsz=320, conf=0.35, device="auto", loader=_load_yolo,
                 device_resolver=resolve_device):
        self.weights = Path(weights)
        self.imgsz = imgsz
        self.conf = conf
        self.requested_device = device
        self.device = None          # dispositivo real ('cuda:0' o 'cpu'), se conoce al cargar
        self._resolve_device = device_resolver
        self._loader = loader
        self._model = None
        self._error = None
        self._loading = False
        self._predict_lock = threading.Lock()

    @property
    def state(self):
        """'idle' (sin cargar), 'loading', 'ready' o 'error'."""
        if self._model is not None:
            return "ready"
        if self._error is not None:
            return "error"
        return "loading" if self._loading else "idle"

    def start_loading(self):
        """Inicia la carga en un hilo daemon; llamarla de nuevo no hace nada."""
        if self._loading or self._model is not None:
            return
        self._loading = True
        threading.Thread(target=self._load, daemon=True).start()

    def _load(self):
        try:
            if not self.weights.is_file():
                raise FileNotFoundError(f"no se encontraron los pesos {self.weights}")
            started = time.perf_counter()
            self.device = self._resolve_device(self.requested_device)
            print(f"Cargando modelo {self.weights.name} en {self.device} (imgsz={self.imgsz}, conf={self.conf})...")
            model = self._loader(str(self.weights))
            # La primera llamada a predict es mucho más lenta; se hace aquí y no con la cámara.
            model.predict(np.zeros((240, 320, 3), np.uint8), imgsz=self.imgsz, device=self.device, verbose=False)
            self._model = model
            print(f"Modelo listo en {time.perf_counter() - started:.1f} s")
        except Exception as error:  # noqa: BLE001 - cualquier fallo deja el modo 'yolo' sin modelo, no el servidor.
            self._error = str(error)
            print(f"No se pudo cargar el modelo: {error}")
        finally:
            self._loading = False

    def detect(self, frame):
        """Devuelve (cuadro anotado, resumen). El resumen es None si el modelo no está listo."""
        if self._model is None:
            canvas = frame.copy()
            text = "MODELO NO DISPONIBLE" if self._error is not None else "CARGANDO MODELO"
            draw_label(canvas, text, (0, 200, 255))
            return canvas, None
        with self._predict_lock:
            started = time.perf_counter()
            result = self._model.predict(frame, imgsz=self.imgsz, conf=self.conf, device=self.device, verbose=False)[0]
            elapsed_ms = (time.perf_counter() - started) * 1000
        summary = summarize(result, elapsed_ms)
        return draw_detections(frame, result, summary), summary


class DetectionThrottle:
    """Decide cuándo publicar: solo cuando cambia `detected`, y como máximo una vez cada `min_gap_s`.

    Si el resultado parpadea entre cuadros, el último cambio se publica en cuanto pasa el
    intervalo mínimo, así nunca se queda publicado un valor viejo.
    """

    def __init__(self, min_gap_s=0.5):
        self.min_gap_s = min_gap_s
        self._published = None   # último valor de `detected` publicado
        self._last_at = None

    def should_publish(self, detected, now):
        if detected == self._published:
            return False
        if self._last_at is not None and now - self._last_at < self.min_gap_s:
            return False
        self._published = detected
        self._last_at = now
        return True

    def reset(self):
        self._published = None
        self._last_at = None
