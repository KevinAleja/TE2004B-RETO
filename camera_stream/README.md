# camera_stream

Re-streamer del lado de la laptop para la cámara del robot. Lee el stream MJPEG
de la ESP32-CAM una sola vez y lo sirve a cualquier número de navegadores, como el HUD
del teléfono (dashboard de Node-RED) y una pestaña en la laptop. Sirve el video original y un segundo
stream procesado: bordes con Canny, o detección de grietas con un modelo YOLOv8 que corre en la laptop.

## Por qué lo hace la laptop

- **La ESP32-CAM atiende a un solo cliente a la vez.** El CameraWebServer de fábrica
  normalmente acepta un único cliente en `/stream`. Si el teléfono se conectara directamente,
  nadie más podría verlo. Aquí la laptop es el único cliente y distribuye el
  video.
- **Cómputo.** Decodificar, filtrar y volver a codificar es económico en una laptop (alrededor de
  20-35 ms por cuadro de 640x480 con Canny; YOLO a 320 px tarda ~12 ms en la GPU RTX 4050 o ~19 ms en CPU)
  y demasiado pesado para el ESP32.

## Ejecución

```sh
cd camera_stream
uv sync   # la primera vez: crea .venv a partir de pyproject.toml + uv.lock (incluye PyTorch con CUDA, ~3 GB)

# ESP32-CAM (CameraWebServer transmite en el puerto 81)
uv run stream_server.py --source http://192.168.1.60:81/stream
# o con una variable de entorno (PowerShell: $env:CAMERA_URL = "...")
CAMERA_URL=http://192.168.1.60:81/stream uv run stream_server.py

# Webcam de la laptop (índice 0), o un patrón de prueba sintético sin hardware.
# --rotate none: por defecto se rota 90° a la izquierda (ccw) para corregir la cámara
# del robot, montada de lado. Otros valores: cw, 180.
uv run stream_server.py --source 0 --rotate none
uv run stream_server.py --source test --rotate none

# Iniciar con un filtro (un mensaje retenido en equipo1/robot/vision/filter lo sobrescribe)
uv run stream_server.py --source test --filter yolo

# Pruebas
uv run pytest
```

Si la fuente se cae, el servidor sigue en ejecución y se reconecta con backoff
exponencial (de 1 s hasta 15 s, ver `--min-backoff` y `--max-backoff`). Las fuentes URL
usan un timeout de apertura/lectura de 5 s (`--timeout-ms`). Ejecute `--help` para ver todas las opciones.

## Endpoints HTTP (por defecto `0.0.0.0:8000`)

| Ruta | Contenido |
|---|---|
| `/raw.mjpg` | Video en vivo, MJPEG `multipart/x-mixed-replace`. El filtro nunca lo modifica |
| `/filtered.mjpg` | Video en vivo con el filtro activo |
| `/snapshot.jpg?view=raw\|filtered` | Último cuadro (por defecto `raw`; 503 hasta que llegue el primer cuadro) |
| `/health` | JSON: `source`, `connected`, `fps`, `outputFps`, `hasFrame`, `filter`, `params`, `filterMs`, `filteredViewers`, `model`, `modelDevice`, `detection` |

Cada respuesta envía `Access-Control-Allow-Origin: *` y encabezados sin caché, de modo que
el dashboard en el teléfono pueda incrustar el stream desde la laptop. En el teléfono,
use la IP de la laptop en la red local (el servidor la imprime al iniciar), no `localhost`.
En el flujo de Node-RED, configúrela en el nodo inject "URL del servidor de cámara".
Windows puede solicitar permitir Python a través del firewall para el puerto 8000.

## MQTT

| Tópico | Dirección | Payload |
|---|---|---|
| `equipo1/robot/vision/filter` | suscrito (envíelo retenido) | `canny`, o `{"filter":"canny","params":{"canny_sigma":0.5}}` |
| `equipo1/robot/vision/status` | publicado, retenido, cada 5 s, en cada cambio de filtro y, con `yolo`, cuando cambia `detected` (máximo cada 0.5 s) | `{"state":"online","fps":15.0,"connected":true,"source":"...","filter":"yolo","filterMs":38.2,"model":"ready","modelDevice":"cuda:0","detection":{"detected":true,"count":2,"confidence":0.81,"inferenceMs":36.0},"host":"...","ts":...}` |
| `equipo1/robot/vision/status` | Last Will (retenido) | `{"state":"offline"}` |

El broker por defecto es `broker.hivemq.com:1883`, el mismo que usan el robot y Node-RED.
Use `--no-mqtt` para servir solo HTTP.

Ambas interfaces de Node-RED publican el filtro por usted. `/ui` tiene un menú desplegable "Filtro" y
un interruptor "Filtrada". `/robot` tiene un selector de filtro y un botón Original/Filtrada.
Este último solo cambia qué stream muestra el navegador.

## Modos

| Modo | Uso | Pipeline |
|---|---|---|
| `none` | Original | Cuadro sin cambios |
| `canny` | Bordes (`filters.py`) | Escala de grises, CLAHE y filtro bilateral; Canny con umbrales automáticos `(1 ± canny_sigma) × median`, limpieza de contornos, cierre. Pinta los bordes en amarillo sobre el original atenuado |
| `yolo` | Detección de grietas (`crack_model.py`) | Segmentación YOLOv8 (`yolov8n-crack.pt`) a 320 px; dibuja las máscaras en rojo y un letrero "GRIETA xN (confianza)" o "sin grieta" |

### Modo `yolo`

- **Pesos.** Usa `vision_poc/weights/yolov8n-crack.pt` (git lo ignora; cópielo ahí o indique otro con
  `--weights`). Si no existe, el modo muestra "MODELO NO DISPONIBLE" y el resto del servidor sigue funcionando.
- **GPU.** Con `--device auto` (por defecto) usa la GPU NVIDIA si PyTorch la detecta y, si no, la CPU; el
  dispositivo elegido aparece como `modelDevice` en `/health` y en el estado MQTT. `--device cpu` fuerza la CPU.
  PyTorch se instala desde el índice CUDA 13.2 (requiere un driver NVIDIA reciente); sin GPU NVIDIA esa misma
  instalación corre en CPU.
- **Carga.** El modelo se carga en segundo plano al iniciar (de 10 a 25 s, por PyTorch).
  Mientras tanto el video muestra "CARGANDO MODELO". `--no-model` omite la carga.
- **Umbral.** `--model-conf` (por defecto 0.35). Con 0.25, una foto sin grietas del piso del robot dio un
  falso positivo con 0.31; con 0.35 se detectaron 35 de 40 grietas del conjunto de prueba sin falsos
  positivos en las 4 fotos sin grietas. Son pocas fotos: valide el umbral con cuadros reales de la ESP32-CAM.
- **Costo.** A diferencia de Canny, corre aunque nadie vea `/filtered.mjpg`, para que la detección siempre
  llegue por MQTT. Está limitado a `--max-infer-fps` (por defecto 10) para no saturar la laptop.

**Limpieza de contornos.** Este paso descarta los contornos cuyo rectángulo delimitador rotado es
más corto que `min_length` px o menos alargado que `min_aspect`. Elimina el
ruido de textura y conserva las grietas con forma de línea.

**Parámetros.** Todos los parámetros y sus valores por defecto están en `DEFAULT_PARAMS`.

**Modos desconocidos.** Se reemplazan por `none` y registran una advertencia.

**Costo.** El procesamiento se ejecuta en su propio hilo. Canny solo corre mientras `/filtered.mjpg`
tiene espectadores; un snapshot filtrado se calcula bajo demanda. Ni el stream sin filtrar ni
su tasa de cuadros se ven afectados.
