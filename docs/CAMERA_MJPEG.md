# Cámara remota — Cube #001

La primera etapa de video de R//LINK usa MJPEG. Es apropiada para una demo:
es directa, compatible con el navegador y está desacoplada por completo del
proceso que controla el SO-100. No sustituye WebRTC de baja latencia.

El servidor entrega el tipo HTTP correcto para un stream de imágenes:
`multipart/x-mixed-replace`. No es un archivo de video descargable; queda
abierto y se actualiza dentro de la pestaña o del panel del Lab.

En este host se detectó una Logitech C920 en `/dev/video2`. El script publica
la cámara únicamente en loopback:

```bash
cd /home/mbrq/NONHUMAN/HUMANOID_FULLSTACK/R_LINK/r-link-node
./scripts/start_c920_mjpeg_stream.sh
```

Comprueba el estado **localmente** antes de exponerla:

```bash
curl http://127.0.0.1:8081/health
```

El proceso de cámara no abre `/dev/ttyACM0`; puede detenerse con `Ctrl+C` sin
alterar el nodo del robot.

## Cloudflare Tunnel y Access

Añade una segunda regla al archivo privado de configuración del túnel. No
abras el puerto 8081 en el router.

```yaml
ingress:
  - hostname: cube.r-link.site
    service: http://127.0.0.1:8000
  - hostname: camera.r-link.site
    service: http://127.0.0.1:8081
  - service: http_status:404
```

Después crea el DNS para el mismo túnel y reinicia solamente `cloudflared`:

```bash
cloudflared tunnel route dns YOUR_TUNNEL_NAME camera.r-link.site
```

En Cloudflare Zero Trust crea una aplicación **Self-hosted** para
`camera.r-link.site` con la misma política *Allow* que `cube.r-link.site`.
Como la fuente está protegida, el operador debe visitar primero
`https://camera.r-link.site/stream.mjpg` y completar Access en el mismo
navegador que usará el Lab.

## Conectar el video a Pages y Cube

En el build de Cloudflare Pages define:

```text
PUBLIC_CAMERA_URL=https://camera.r-link.site/stream.mjpg
```

Y al iniciar el nodo añade:

```bash
CAMERA_ENABLED=true \
CAMERA_URL="https://camera.r-link.site/stream.mjpg" \
```

El frontend ya muestra esa URL en el panel de observación. `CAMERA_URL` es
estado de producto para el nodo: el backend no proxifica ni procesa video.

## Siguiente etapa: WebRTC / LiveKit

Un endpoint de señalización como `wss://…livekit.cloud` normalmente pertenece
a una sala LiveKit/WebRTC, separada del API de control. La arquitectura para
una versión de baja latencia sería:

```text
C920 -> FFmpeg/GStreamer -> WHIP o RTMP ingress -> LiveKit room -> navegador
SO-100 -> Cube API / WSS -> SafetyGateway
```

El Cube debe generar un token de sala de vida corta por sesión; las claves
LiveKit nunca se colocan en Pages. LiveKit Ingress admite fuentes RTMP/WHIP y
puede transcodificarlas para clientes WebRTC. Para una demo inmediata, MJPEG
evita añadir esa infraestructura y permite validar primero el encuadre,
autenticación y UX de la cámara.
