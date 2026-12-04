"""Retransmite la cámara del robot (MJPEG del ESP32-CAM) a cualquier número de navegadores, cruda y filtrada.

El ESP32-CAM normalmente acepta un solo cliente de stream, así que este proceso en la
laptop es su único consumidor. Decodifica cada cuadro una sola vez, lo vuelve a codificar
y lo sirve a todos los espectadores (incluido el HUD del teléfono). Una segunda etapa,
independiente, aplica el modo activo:
    none   sin procesamiento
    canny  bordes con Canny (ver filters.py); solo corre mientras alguien ve /filtered.mjpg
    yolo   segmentación de grietas con YOLOv8 (ver crack_model.py); corre aunque nadie vea
           el video, para que la detección siempre llegue por MQTT

Fuentes:
    http://<esp32-ip>:81/stream   MJPEG del CameraWebServer del ESP32-CAM (o cualquier URL de OpenCV)
    0, 1, ...                     índice de webcam local, para probar sin el robot
    test                          patrón de prueba sintético en movimiento, sin hardware

Endpoints:
    /raw.mjpg                         video en vivo, sin pasar por la etapa de filtro
    /filtered.mjpg                    video en vivo con el filtro activo
    /snapshot.jpg?view=raw|filtered   último cuadro (raw por defecto)
    /health                           JSON: source, connected, fps, filter, filterMs, model, modelDevice, detection

MQTT:
    equipo1/robot/vision/filter (suscrito, retenido)  "canny" o {"filter": "canny", "params": {...}}
    equipo1/robot/vision/status (retenido)            {"state": "online", "fps", "connected", "filter", "filterMs",
                                                       "model", "modelDevice", "detection", ...}
                                              LWT {"state": "offline"}
    Con el modo yolo, "detection" es {"detected", "count", "confidence", "inferenceMs"} y el
    estado se publica también cuando cambia "detected" (como máximo una vez cada 0.5 s).
"""
import argparse
import json
import logging
import os
import socket
import sys
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

import cv2
import numpy as np
import paho.mqtt.client as mqtt

from crack_model import DEFAULT_WEIGHTS, CrackDetector, DetectionThrottle, draw_label
from filters import MODEL_MODES, MODES, apply_filter, merge_params, parse_filter_command, resolve_mode

BOUNDARY = b"frame"
STALE_FRAME_S = 2.0


class Latest:
    """Guarda el valor más reciente y permite a los lectores bloquearse hasta que llegue uno nuevo."""

    def __init__(self):
        self._condition = threading.Condition()
        self._value = None
        self._seq = 0

    def put(self, value):
        with self._condition:
            self._value = value
            self._seq += 1
            self._condition.notify_all()

    def get(self):
        with self._condition:
            return self._seq, self._value

    def wait_newer(self, seq, timeout):
        """Devuelve (seq, value); si se agota el tiempo, el seq devuelto es igual al recibido."""
        with self._condition:
            self._condition.wait_for(lambda: self._seq != seq, timeout)
            return self._seq, self._value


class RateMeter:
    """Promedio móvil exponencial de eventos por segundo."""

    def __init__(self, smoothing=0.9):
        self.smoothing = smoothing
        self.rate = 0.0
        self.last = None

    def tick(self):
        now = time.monotonic()
        if self.last is not None:
            instant = 1.0 / max(now - self.last, 1e-6)
            self.rate = instant if self.rate == 0 else self.smoothing * self.rate + (1 - self.smoothing) * instant
        self.last = now

    def reset(self):
        self.rate = 0.0
        self.last = None


class FilterState:
    """Filtro activo seguro entre hilos: sus parámetros, estadísticas de costo y número de espectadores."""

    def __init__(self, mode="none"):
        self._lock = threading.Lock()
        self._mode = resolve_mode(mode)
        self._params = {}
        self._merged = merge_params()
        self._ms = None
        self._ms_at = 0.0
        self._detection = None
        self.viewers = 0
        self.listeners = []
        self.detection_listeners = []

    def get(self):
        """Devuelve (modo, parámetros del usuario, parámetros combinados)."""
        with self._lock:
            return self._mode, dict(self._params), self._merged

    def set(self, mode, params=None):
        merged = merge_params(params)  # Lanza una excepción antes de cambiar si los parámetros no sirven.
        mode = resolve_mode(mode)
        with self._lock:
            self._mode, self._params, self._merged = mode, dict(params or {}), merged
            self._ms = None
            self._detection = None
        print(f"Filtro cambiado a {mode} {json.dumps(params or {})}")
        for listener in self.listeners:
            listener()

    def record(self, elapsed_ms):
        with self._lock:
            self._ms = elapsed_ms if self._ms is None else 0.9 * self._ms + 0.1 * elapsed_ms
            self._ms_at = time.monotonic()

    def filter_ms(self):
        """Costo promedio del filtro por cuadro, o None si el filtro no se ha ejecutado recientemente."""
        with self._lock:
            if self._ms is None or time.monotonic() - self._ms_at > STALE_FRAME_S:
                return None
            return round(self._ms, 1)

    def set_detection(self, summary):
        """Guarda el último resumen del modelo y avisa a los interesados (por ejemplo, MQTT)."""
        with self._lock:
            self._detection = summary
        for listener in self.detection_listeners:
            listener(summary)

    def detection(self):
        with self._lock:
            return dict(self._detection) if self._detection else None

    def add_viewer(self, delta):
        with self._lock:
            self.viewers += delta


# --------------------------------------------------------------------------- fuentes


class TestPatternSource:
    """Cuadros sintéticos: una barra que se desplaza, una polilínea que imita una grieta y un contador de cuadros."""

    def __init__(self, width=640, height=480, fps=15.0):
        self.width, self.height, self.interval = width, height, 1.0 / fps
        self._next = time.monotonic()
        self._frame = 0
        rng = np.random.default_rng(7)
        self._noise = rng.integers(90, 140, (height, width), dtype=np.uint8)
        steps = np.cumsum(rng.integers(-6, 7, 40))
        xs = np.linspace(60, width - 60, 40)
        self._crack = np.stack([xs, height // 2 + steps], axis=1).astype(np.int32)

    def read(self):
        delay = self._next - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        self._next = max(self._next + self.interval, time.monotonic())
        self._frame += 1
        frame = cv2.cvtColor(self._noise, cv2.COLOR_GRAY2BGR)
        offset = (self._frame * 4) % self.width
        cv2.line(frame, (offset, 0), (offset, self.height), (230, 230, 230), 3)
        cv2.polylines(frame, [self._crack], False, (30, 30, 30), 3)
        cv2.rectangle(frame, (40, 40), (200, 140), (40, 160, 220), -1)
        cv2.putText(frame, f"PRUEBA {self._frame}", (10, self.height - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        return True, frame

    def release(self):
        pass


def open_source(source, timeout_ms):
    """Abre una fuente; devuelve un objeto con read()/release(), o None si falla."""
    if source == "test":
        return TestPatternSource()
    if source.isdigit():
        backend = cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_ANY
        capture = cv2.VideoCapture(int(source), backend)
    else:
        # Los timeouts evitan que un ESP32-CAM caído bloquee read() para siempre.
        capture = cv2.VideoCapture(
            source, cv2.CAP_FFMPEG,
            [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, timeout_ms, cv2.CAP_PROP_READ_TIMEOUT_MSEC, timeout_ms],
        )
    if not capture.isOpened():
        capture.release()
        return None
    return capture


def capture_loop(args, frames, meter, stop):
    """Lee cuadros indefinidamente y reabre la fuente con backoff exponencial cuando se cae."""
    backoff = args.min_backoff
    while not stop.is_set():
        capture = open_source(args.source, args.timeout_ms)
        if capture is None:
            print(f"No se pudo abrir {args.source!r}; reintentando en {backoff:.0f} s")
            stop.wait(backoff)
            backoff = min(backoff * 2, args.max_backoff)
            continue
        print(f"Fuente {args.source!r} conectada")
        failures = 0
        try:
            while not stop.is_set():
                ok, frame = capture.read()
                if not ok or frame is None:
                    failures += 1
                    if failures >= args.max_failures:
                        print("La fuente dejó de entregar cuadros; reconectando")
                        break
                    stop.wait(0.05)
                    continue
                failures = 0
                backoff = args.min_backoff  # Ya está sana, así que la próxima caída reintenta rápido.
                meter.tick()
                frames.put(frame)
        finally:
            capture.release()  # Libera el único espacio de cliente del ESP32-CAM.
        meter.reset()
        stop.wait(backoff)


ROTATIONS = {
    "none": None,
    "cw": cv2.ROTATE_90_CLOCKWISE,
    "ccw": cv2.ROTATE_90_COUNTERCLOCKWISE,
    "180": cv2.ROTATE_180,
}


def orient_frame(frame, rotate):
    """Corrige la orientación con la que está montada la cámara."""
    code = ROTATIONS[rotate]
    return frame if code is None else cv2.rotate(frame, code)


def prepare_frame(frame, args):
    """Orienta y luego redimensiona, para que --stream-width aplique al ancho ya corregido."""
    return resize_to_width(orient_frame(frame, args.rotate), args.stream_width)


def resize_to_width(frame, width):
    if width and frame.shape[1] > width:
        height = round(frame.shape[0] * width / frame.shape[1])
        return cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)
    return frame


# --------------------------------------------------------------------------- pipeline


def process_frame(frame, filter_state, detector=None):
    """Punto de procesamiento por cuadro: aplica el modo activo y registra su costo."""
    mode, _, merged = filter_state.get()
    if mode == "none":
        return frame
    started = time.perf_counter()
    if mode in MODEL_MODES:
        if detector is None:
            output = frame.copy()
            draw_label(output, "MODELO DESACTIVADO (--no-model)", (0, 200, 255))
            return output
        output, summary = detector.detect(frame)
        if summary is None:
            return output  # El modelo aún se está cargando o falló; no se registra costo.
        filter_state.set_detection(summary)
    else:
        output = apply_filter(frame, mode, merged)
    filter_state.record((time.perf_counter() - started) * 1000)
    return output


def compose_loop(frames, scaled, raw_jpegs, meter, args, stop):
    """Redimensiona y codifica cada cuadro una sola vez para la vista raw; el filtro nunca se ejecuta aquí."""
    encode = [cv2.IMWRITE_JPEG_QUALITY, args.jpeg_quality]
    seq = 0
    while not stop.is_set():
        new_seq, frame = frames.wait_newer(seq, timeout=1.0)
        if new_seq == seq:
            continue
        seq = new_seq
        frame = prepare_frame(frame, args)
        scaled.put(frame)
        ok, jpeg = cv2.imencode(".jpg", frame, encode)
        if ok:
            raw_jpegs.put(jpeg.tobytes())
            meter.tick()


def encode_filtered(frame, filter_state, raw_jpeg, quality, detector=None):
    """Devuelve los bytes JPEG filtrados; con el modo 'none' se reutiliza el JPEG raw tal cual."""
    if filter_state.get()[0] == "none" and raw_jpeg is not None:
        return raw_jpeg
    output = process_frame(frame, filter_state, detector)
    ok, jpeg = cv2.imencode(".jpg", output, [cv2.IMWRITE_JPEG_QUALITY, quality])
    return jpeg.tobytes() if ok else None


def filter_loop(scaled, raw_jpegs, filtered_jpegs, filter_state, detector, args, stop):
    """Procesa el cuadro más reciente; los modos lentos se saltan cuadros.

    Los filtros de bordes solo corren mientras /filtered.mjpg tiene espectadores. El modo yolo
    corre siempre, limitado a --max-infer-fps, para que la detección llegue por MQTT aunque
    nadie esté viendo el video.
    """
    min_interval = 1.0 / args.max_infer_fps if args.max_infer_fps > 0 else 0.0
    last_model_run = 0.0
    seq = 0
    while not stop.is_set():
        new_seq, frame = scaled.wait_newer(seq, timeout=1.0)
        model_mode = filter_state.get()[0] in MODEL_MODES
        if new_seq == seq or (filter_state.viewers <= 0 and not model_mode):
            seq = new_seq
            continue
        if model_mode:
            wait = last_model_run + min_interval - time.monotonic()
            if wait > 0:
                stop.wait(wait)  # Al volver toma el cuadro más nuevo que haya llegado mientras tanto.
                continue
            last_model_run = time.monotonic()
        seq = new_seq
        try:
            jpeg = encode_filtered(frame, filter_state, raw_jpegs.get()[1], args.jpeg_quality, detector)
        except Exception as error:  # noqa: BLE001 - un error del modelo no debe congelar /filtered.mjpg.
            print(f"El procesamiento falló ({type(error).__name__}: {error}); cambiando a none")
            filter_state.set("none")
            continue
        if jpeg:
            filtered_jpegs.put(jpeg)


# --------------------------------------------------------------------------- MQTT


class VisionMqtt:
    """Recibe comandos de filtro y publica un estado online/offline retenido (con la detección del modelo)."""

    def __init__(self, args, filter_state, health):
        self.filter_topic = f"{args.topic}/filter"
        self.status_topic = f"{args.topic}/status"
        self.filter_state = filter_state
        self.health = health
        self._broker = f"{args.broker}:{args.mqtt_port}"
        client_id = f"camera-stream-{socket.gethostname()}-{uuid.uuid4().hex[:6]}"
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
        self.client.will_set(self.status_topic, json.dumps({"state": "offline"}), qos=1, retain=True)
        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.on_message = self._on_message
        self._throttle = DetectionThrottle()
        filter_state.listeners.append(self._on_filter_changed)
        filter_state.detection_listeners.append(self._on_detection)
        self.client.connect_async(args.broker, args.mqtt_port, keepalive=30)
        self.client.loop_start()

    def _on_connect(self, client, userdata, flags, reason_code, properties):
        if reason_code.is_failure:
            print(f"Conexión MQTT rechazada: {reason_code}")
            return
        print(f"MQTT conectado a {self._broker}; filtro en {self.filter_topic}, estado en {self.status_topic}")
        client.subscribe(self.filter_topic, qos=1)  # El filtro retenido, si existe, llega de inmediato.
        self.publish_status()

    def _on_disconnect(self, client, userdata, flags, reason_code, properties):
        print(f"MQTT desconectado: {reason_code}")

    def _on_message(self, client, userdata, message):
        if not message.payload:
            return  # Mensaje retenido vacío = topic borrado.
        try:
            mode, params = parse_filter_command(message.payload)
            self.filter_state.set(mode, params)
        except (ValueError, TypeError) as error:
            print(f"Comando de filtro ignorado {message.payload[:80]!r}: {error}")

    def _on_filter_changed(self):
        self._throttle.reset()
        self.publish_status()

    def _on_detection(self, summary):
        """Publica el estado solo cuando cambia "detected", para no saturar el broker."""
        if self._throttle.should_publish(summary["detected"], time.monotonic()):
            self.publish_status()

    def publish_status(self):
        if not self.client.is_connected():
            return
        info = self.health()
        status = {
            "state": "online",
            "fps": info["fps"],
            "connected": info["connected"],
            "source": info["source"],
            "filter": info["filter"],
            "filterMs": info["filterMs"],
            "model": info["model"],
            "modelDevice": info["modelDevice"],
            "detection": info["detection"],
            "host": socket.gethostname(),
            "ts": int(time.time() * 1000),
        }
        self.client.publish(self.status_topic, json.dumps(status), qos=1, retain=True)

    def close(self):
        if self.client.is_connected():
            self.client.publish(self.status_topic, json.dumps({"state": "offline"}), qos=1, retain=True).wait_for_publish(2)
        self.client.disconnect()
        self.client.loop_stop()


def status_loop(publisher, interval, stop):
    while not stop.wait(interval):
        publisher.publish_status()


# --------------------------------------------------------------------------- HTTP


def make_handler(streams, filtered_snapshot, filter_state, health, stop):
    class StreamHandler(BaseHTTPRequestHandler):
        def do_OPTIONS(self):
            self.send_response(204)
            self._common_headers()
            self.send_header("Access-Control-Allow-Methods", "GET, OPTIONS")
            self.end_headers()

        def do_GET(self):
            url = urlsplit(self.path)
            if url.path == "/raw.mjpg":
                self._stream(streams["raw"])
            elif url.path == "/filtered.mjpg":
                filter_state.add_viewer(1)
                try:
                    self._stream(streams["filtered"])
                finally:
                    filter_state.add_viewer(-1)
            elif url.path == "/snapshot.jpg":
                view = parse_qs(url.query).get("view", ["raw"])[0]
                if view == "raw":
                    self._jpeg(streams["raw"].get()[1])
                elif view == "filtered":
                    self._jpeg(filtered_snapshot())
                else:
                    self._send(400, "text/plain", b"view debe ser raw o filtered")
            elif url.path == "/health":
                self._send(200, "application/json", json.dumps(health()).encode())
            else:
                self._send(404, "text/plain", b"No encontrado")

        def _common_headers(self):
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
            self.send_header("Pragma", "no-cache")
            self.send_header("Expires", "0")

        def _send(self, status, content_type, body):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self._common_headers()
            self.end_headers()
            self.wfile.write(body)

        def _jpeg(self, jpeg):
            if jpeg is None:
                self._send(503, "text/plain", "Todavía no hay cuadro".encode())
            else:
                self._send(200, "image/jpeg", jpeg)

        def _stream(self, jpegs):
            self.send_response(200)
            self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY.decode()}")
            self._common_headers()
            self.send_header("Connection", "close")
            self.end_headers()
            seq = 0
            try:
                while not stop.is_set():
                    new_seq, jpeg = jpegs.wait_newer(seq, timeout=1.0)
                    if new_seq == seq:
                        continue
                    seq = new_seq
                    header = b"--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % (BOUNDARY, len(jpeg))
                    self.wfile.write(header + jpeg + b"\r\n")
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass  # El espectador cerró la página.

        def log_message(self, format, *args):
            pass  # Deja la consola para los eventos de conexión y de filtro.

    return StreamHandler


def lan_address():
    """IP de la LAN, en la medida de lo posible, para el mensaje de inicio (el connect UDP no envía paquetes)."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        try:
            probe.connect(("8.8.8.8", 80))
            return probe.getsockname()[0]
        except OSError:
            return "localhost"


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--source", default=os.environ.get("CAMERA_URL"),
                        help="URL del stream del ESP32-CAM, índice de webcam o 'test' (por defecto: $CAMERA_URL)")
    parser.add_argument("--filter", default="none", choices=MODES,
                        help="Filtro usado hasta que un mensaje retenido en equipo1/robot/vision/filter indique otro")
    parser.add_argument("--http-host", default="0.0.0.0")
    parser.add_argument("--http-port", type=int, default=8000)
    parser.add_argument("--stream-width", type=int, default=640, help="Reduce los cuadros más anchos que esto (0 = conservar)")
    parser.add_argument("--rotate", default="ccw", choices=list(ROTATIONS),
                        help="Rotación aplicada a cada cuadro; ccw corrige la cámara montada de lado "
                             "(arriba de la imagen hacia la derecha). Usa none para una webcam o 'test'")
    parser.add_argument("--jpeg-quality", type=int, default=75)
    parser.add_argument("--timeout-ms", type=int, default=5000, help="Timeout de apertura/lectura para fuentes URL")
    parser.add_argument("--min-backoff", type=float, default=1.0, help="Primer retardo de reconexión en segundos")
    parser.add_argument("--max-backoff", type=float, default=15.0, help="Retardo de reconexión máximo en segundos")
    parser.add_argument("--max-failures", type=int, default=20, help="Lecturas fallidas consecutivas antes de reconectar")
    parser.add_argument("--broker", default="broker.hivemq.com")
    parser.add_argument("--mqtt-port", type=int, default=1883)
    parser.add_argument("--topic", default="equipo1/robot/vision", help="Prefijo para los topics /filter y /status")
    parser.add_argument("--status-interval", type=float, default=5.0, help="Segundos entre actualizaciones de estado")
    parser.add_argument("--no-mqtt", action="store_true", help="Solo sirve HTTP; el filtro se toma de --filter")
    parser.add_argument("--weights", default=str(DEFAULT_WEIGHTS), help="Pesos YOLOv8-seg del modo yolo")
    parser.add_argument("--model-imgsz", type=int, default=320, help="Tamaño de entrada del modelo en px")
    parser.add_argument("--model-conf", type=float, default=0.35,
                        help="Confianza mínima de una detección (0..1); 0.35 evitó los falsos positivos medidos a 320 px")
    parser.add_argument("--max-infer-fps", type=float, default=10.0,
                        help="Inferencias por segundo como máximo en el modo yolo (0 = sin límite)")
    parser.add_argument("--device", default="auto",
                        help="Dispositivo del modelo: auto (GPU NVIDIA si existe, si no CPU), cpu o cuda:0")
    parser.add_argument("--no-model", action="store_true", help="No carga el modelo (el modo yolo queda desactivado)")
    args = parser.parse_args(argv)
    if not args.source:
        parser.error("indica --source o la variable de entorno CAMERA_URL")
    args.source = args.source.strip()
    return args


def main():
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    args = parse_args()
    stop = threading.Event()
    frames, scaled = Latest(), Latest()
    streams = {"raw": Latest(), "filtered": Latest()}
    meters = {"camera": RateMeter(), "output": RateMeter()}
    filter_state = FilterState(args.filter)
    detector = None
    if not args.no_model:
        detector = CrackDetector(args.weights, imgsz=args.model_imgsz, conf=args.model_conf, device=args.device)
        detector.start_loading()

    def health():
        mode, params, _ = filter_state.get()
        last = meters["camera"].last
        connected = last is not None and time.monotonic() - last < STALE_FRAME_S
        return {
            "source": args.source,
            "connected": connected,
            "fps": round(meters["camera"].rate, 1) if connected else 0.0,
            "outputFps": round(meters["output"].rate, 1) if connected else 0.0,
            "hasFrame": streams["raw"].get()[1] is not None,
            "filter": mode,
            "params": params,
            "filterMs": filter_state.filter_ms(),
            "filteredViewers": filter_state.viewers,
            "model": detector.state if detector else "disabled",
            "modelDevice": detector.device if detector else None,
            "detection": filter_state.detection() if mode in MODEL_MODES else None,
        }

    def filtered_snapshot():
        """Filtra el último cuadro bajo demanda, para que las capturas funcionen sin espectadores del stream."""
        _, frame = scaled.get()
        if frame is None:
            return None
        return encode_filtered(frame, filter_state, streams["raw"].get()[1], args.jpeg_quality, detector)

    publisher = None if args.no_mqtt else VisionMqtt(args, filter_state, health)

    handler = make_handler(streams, filtered_snapshot, filter_state, health, stop)
    server = ThreadingHTTPServer((args.http_host, args.http_port), handler)
    server.daemon_threads = True
    workers = [
        threading.Thread(target=capture_loop, args=(args, frames, meters["camera"], stop), daemon=True),
        threading.Thread(target=compose_loop, args=(frames, scaled, streams["raw"], meters["output"], args, stop), daemon=True),
        threading.Thread(target=filter_loop, args=(scaled, streams["raw"], streams["filtered"], filter_state, detector, args, stop), daemon=True),
        threading.Thread(target=server.serve_forever, daemon=True),
    ]
    if publisher:
        workers.append(threading.Thread(target=status_loop, args=(publisher, args.status_interval, stop), daemon=True))
    for worker in workers:
        worker.start()

    base = f"http://{lan_address()}:{args.http_port}"
    print(f"Crudo:    {base}/raw.mjpg")
    print(f"Filtrado: {base}/filtered.mjpg  (filtro: {args.filter}, MQTT {args.topic}/filter)")
    print(f"Estado:   {base}/health")
    print("Presiona Ctrl+C para detener")

    try:
        while not stop.wait(0.5):
            pass
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        server.shutdown()
        server.server_close()
        workers[0].join(timeout=args.timeout_ms / 1000 + 1)  # Deja que la captura salga de read() antes de terminar.
        if publisher:
            publisher.close()


if __name__ == "__main__":
    main()
