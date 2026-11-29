"""Filtros para resaltar grietas/líneas. Funciones puras: sin E/S ni estado global.

Cada modo de bordes recibe un cuadro BGR uint8 y devuelve un cuadro BGR uint8 nuevo del
mismo tamaño: los bordes detectados pintados en un color brillante sobre el original atenuado.

Modos:
    none   cuadro original
    canny  Canny con umbrales automáticos basados en la mediana
    yolo   segmentación de grietas con YOLOv8; no se procesa aquí, sino en crack_model.py

Preprocesamiento de canny: escala de grises -> CLAHE -> filtro bilateral. La máscara se
limpia descartando los contornos cortos o poco alargados, lo que elimina la textura y el
ruido del sensor pero conserva las grietas con forma de línea; después se aplica un cierre
morfológico para unir los segmentos que sobreviven. La limpieza va antes del cierre a
propósito: cerrar primero permite que el ruido de textura se una en una mancha grande que
se traga la grieta.
"""
import json
import logging

import cv2
import numpy as np

log = logging.getLogger(__name__)

# Modos que procesa un modelo (crack_model.py) en lugar de apply_filter().
MODEL_MODES = ("yolo",)
MODES = ("none", "canny") + MODEL_MODES

# Nombres alternativos aceptados desde el dashboard o la línea de comandos.
ALIASES = {
    "original": "none",
    "raw": "none",
    "off": "none",
    "modelo": "yolo",
    "model": "yolo",
}

DEFAULT_PARAMS = {
    # Preprocesamiento
    "clahe_clip": 2.0,            # 0 desactiva CLAHE
    "clahe_tile": 8,
    "bilateral_diameter": 9,      # 0 desactiva el filtro bilateral
    "bilateral_sigma_color": 75.0,
    "bilateral_sigma_space": 75.0,
    # Canny
    "canny_sigma": 0.33,          # umbrales = (1 -/+ sigma) * intensidad mediana
    # Limpieza de contornos
    "close_kernel": 3,            # cierre morfológico tras la limpieza, une segmentos rotos; 0 lo desactiva
    "min_length": 40,             # px, lado largo de la caja rotada que envuelve el contorno
    "min_aspect": 3.0,            # lado largo / lado corto de esa caja
    # Superposición
    "edge_color": (0, 255, 255),  # BGR, amarillo
    "dim": 0.4,                   # brillo que se conserva del original bajo la superposición
}


def resolve_mode(name):
    """Devuelve el nombre canónico del modo; los nombres desconocidos regresan a 'none' con una advertencia."""
    key = str(name).strip().lower()
    key = ALIASES.get(key, key)
    if key not in MODES:
        log.warning("Modo de filtro desconocido %r; se usa 'none'", name)
        return "none"
    return key


def _odd(value, minimum=1, maximum=99):
    value = max(minimum, min(maximum, int(round(float(value)))))
    return value if value % 2 else value + 1


def merge_params(params=None):
    """Combina los parámetros del usuario con los valores por defecto, convirtiendo tipos y acotando rangos.

    Las claves desconocidas se ignoran para que un dashboard más nuevo no rompa un servidor más viejo.
    Lanza ValueError/TypeError cuando una clave conocida tiene un valor inutilizable.
    """
    p = dict(DEFAULT_PARAMS)
    for key, value in (params or {}).items():
        if key in p and value is not None:
            p[key] = value
    p["clahe_clip"] = max(0.0, float(p["clahe_clip"]))
    p["clahe_tile"] = max(1, int(p["clahe_tile"]))
    p["bilateral_diameter"] = max(0, int(p["bilateral_diameter"]))
    p["bilateral_sigma_color"] = float(p["bilateral_sigma_color"])
    p["bilateral_sigma_space"] = float(p["bilateral_sigma_space"])
    p["canny_sigma"] = max(0.0, min(1.0, float(p["canny_sigma"])))
    p["close_kernel"] = max(0, int(p["close_kernel"]))
    p["min_length"] = max(0.0, float(p["min_length"]))
    p["min_aspect"] = max(0.0, float(p["min_aspect"]))
    p["edge_color"] = tuple(int(max(0, min(255, c))) for c in p["edge_color"])[:3]
    p["dim"] = max(0.0, min(1.0, float(p["dim"])))
    return p


def parse_filter_command(payload):
    """Convierte un payload MQTT en (modo, parámetros).

    Acepta un nombre simple ("canny"), una cadena JSON ("\\"canny\\"") o un objeto JSON
    ({"filter": "canny", "params": {...}}). Los nombres desconocidos se resuelven como 'none'.
    Lanza ValueError con payloads vacíos u objetos JSON mal formados.
    """
    if isinstance(payload, (bytes, bytearray)):
        payload = payload.decode("utf-8", errors="replace")
    text = str(payload).strip()
    if not text:
        raise ValueError("comando de filtro vacío")
    params = {}
    if text[0] in "{\"":
        try:
            data = json.loads(text)
        except json.JSONDecodeError as error:
            raise ValueError(f"JSON de filtro inválido: {error}") from error
        if isinstance(data, str):
            name = data
        elif isinstance(data, dict) and "filter" in data:
            name = data["filter"]
            params = data.get("params") or {}
            if not isinstance(params, dict):
                raise ValueError("'params' debe ser un objeto")
        else:
            raise ValueError("el JSON de filtro debe contener un campo 'filter'")
    else:
        name = text
    return resolve_mode(name), params


# --------------------------------------------------------------------------- etapas


def preprocess(frame, p):
    """Escala de grises -> CLAHE -> filtro bilateral; devuelve gris uint8."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    if p["clahe_clip"] > 0:
        clahe = cv2.createCLAHE(clipLimit=p["clahe_clip"], tileGridSize=(p["clahe_tile"], p["clahe_tile"]))
        gray = clahe.apply(gray)
    if p["bilateral_diameter"] > 0:
        gray = cv2.bilateralFilter(gray, p["bilateral_diameter"], p["bilateral_sigma_color"], p["bilateral_sigma_space"])
    return gray


def auto_canny(gray, sigma):
    median = float(np.median(gray))
    low = int(max(0, (1.0 - sigma) * median))
    high = int(min(255, (1.0 + sigma) * median))
    return cv2.Canny(gray, low, max(high, low + 1))


def close(mask, size):
    if size <= 0:
        return mask
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)


def keep_elongated(mask, min_length, min_aspect):
    """Descarta los contornos cuya caja rotada es más corta que min_length o menos alargada que min_aspect."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    keep = np.zeros_like(mask)
    for contour in contours:
        (_, _), (w, h), _ = cv2.minAreaRect(contour)
        long_side, short_side = max(w, h), max(min(w, h), 1.0)
        if long_side >= min_length and long_side / short_side >= min_aspect:
            cv2.drawContours(keep, [contour], -1, 255, thickness=cv2.FILLED)
    return cv2.bitwise_and(mask, keep)


def edge_map(gray, mode, p):
    """Devuelve un mapa uint8 de intensidad de bordes (0..255) para un modo de bordes."""
    if mode == "canny":
        mask = auto_canny(gray, p["canny_sigma"])
        return close(keep_elongated(mask, p["min_length"], p["min_aspect"]), p["close_kernel"])
    raise ValueError(f"{mode!r} no es un modo de bordes")


def overlay_edges(frame, edges, color, dim):
    """Mezcla `color` sobre un `frame` atenuado, ponderado por la intensidad de borde (0..255)."""
    # Operaciones nativas de OpenCV: varias veces más rápidas que el cálculo equivalente en float con NumPy.
    base = cv2.convertScaleAbs(frame, alpha=dim)
    paint = np.empty_like(frame)
    paint[:] = color
    weight = cv2.multiply(edges, 1.0 / 255.0, dtype=cv2.CV_32F)
    return cv2.blendLinear(paint, base, weight, 1.0 - weight)


def apply_filter(frame, mode="none", params=None):
    """Aplica un modo de filtro; siempre devuelve un cuadro BGR uint8 nuevo del tamaño de la entrada.

    Se acepta entrada en escala de grises y se convierte a BGR. Los modos desconocidos regresan a 'none'.
    Los modos de modelo (MODEL_MODES) lanzan ValueError: los procesa crack_model.py.
    """
    frame = np.ascontiguousarray(frame, dtype=np.uint8)
    if frame.ndim == 2:
        frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    mode = resolve_mode(mode)
    if mode == "none":
        return frame.copy()
    if mode in MODEL_MODES:
        raise ValueError(f"el modo {mode!r} lo procesa crack_model.py, no apply_filter()")
    p = merge_params(params)
    edges = edge_map(preprocess(frame, p), mode, p)
    return overlay_edges(frame, edges, p["edge_color"], p["dim"])
