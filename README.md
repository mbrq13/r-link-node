# R//LINK Node

**Control remoto supervisado para robots físicos.** R//LINK conecta una interfaz web con un nodo instalado junto al robot. El primer nodo, **Cube #001**, controla un SO-ARM y publica estado, teleoperación cartesiana y ejecución restringida de programas. El mismo código puede funcionar con MuJoCo, un backend simulado para pruebas o el brazo físico mediante LeRobot/Feetech.

La interfaz pública y el panel de operación están en [r-link-web](https://github.com/mbrq13/r-link-web). Este repositorio contiene el runtime del nodo, la API, los límites de movimiento y las instrucciones para preparar el hardware.

![Flujo de control de R//LINK Node](docs/assets/control-plane.svg)

## En funcionamiento

[![Sesión de teleoperación de Cube #001](https://raw.githubusercontent.com/mbrq13/r-link-web/main/docs/assets/live-cockpit.jpg)](https://github.com/mbrq13/r-link-web/blob/main/docs/media/r-link-demo.mp4)

[Ver el video de la operación remota](https://github.com/mbrq13/r-link-web/blob/main/docs/media/r-link-demo.mp4) · [Abrir la web](https://github.com/mbrq13/r-link-web)

El video muestra una sesión real desde un teléfono: cámara del espacio de trabajo, controles XYZ y gripper, estado del nodo y botón de parada. Es una demostración de Cube #001, no una promesa de acceso público a otros robots.

## Cómo funciona

```mermaid
flowchart LR
    A[Operador en R//LINK Web] -->|HTTPS: estado y sesión| B[API del nodo]
    A -->|WebSocket: heartbeat y comandos| B
    C[Cámara MJPEG] -->|Video de observación| A
    B --> D[Sesión única y watchdog]
    D --> E[SafetyGateway]
    E --> F[IK y límites de movimiento]
    F --> G[MuJoCo / mock / SO-ARM físico]
    G -->|Estado medido| B
    B -->|Programa restringido| H[Validación y preflight en MuJoCo]
    H -->|Ejecución autorizada| E
```

- **Control:** el navegador solicita pasos cartesianos finitos; el nodo calcula IK, comprueba límites y envía los objetivos articulares. El navegador no escribe en el bus de servos.
- **Sesión:** solo un operador controla el nodo a la vez. La pérdida del WebSocket o de los heartbeats, STOP y el cierre de sesión detienen el movimiento mediante `SafetyGateway`.
- **Código:** se acepta un conjunto pequeño de llamadas `robot.*` y `sleep()`. Antes de ejecutarlo en el brazo físico se valida, se prueba en MuJoCo y se exige confirmación explícita.
- **Video:** la cámara se publica por separado; su disponibilidad se muestra en la web y no otorga autoridad de movimiento.

Consulta el [modelo operativo y de seguridad](docs/CUBE_001.md) y el [contrato de la API](docs/API_CONTRACT.md) para los detalles.

## Inicio rápido: nodo y web en simulación

Requisitos: Python 3.10 o superior, [`uv`](https://docs.astral.sh/uv/) y un navegador. Para la interfaz también se necesita el repositorio web hermano.

```bash
git clone https://github.com/mbrq13/r-link-node.git
git clone https://github.com/mbrq13/r-link-web.git
cd r-link-node
uv sync --extra web --extra dev
cp .env.example .env
scripts/start-cube.sh
```

En otra terminal, desde el directorio que contiene ambos repositorios:

```bash
cd r-link-web
PUBLIC_API_URL=http://127.0.0.1:8000 \
PUBLIC_WS_URL=ws://127.0.0.1:8000 \
scripts/prepare-frontend-config.sh
scripts/start-frontend-dev.sh
```

Abre `http://127.0.0.1:3000`; comprueba el nodo en `http://127.0.0.1:8000/health`. `ROBOT_BACKEND=sim` es el valor inicial. Para ver la misma simulación que recibe los comandos web, activa `SIM_VIEWER_ENABLED=true` en `.env` antes de arrancar el nodo. El comando de teclado que sigue usa **otro proceso** de MuJoCo.

## Teleoperación local con teclado

```bash
uv run r-link-teleop
```

| Teclas | Acción |
| --- | --- |
| `W/S`, `A/D`, `R/F` | Desplazar el TCP en X, Y y Z |
| `U/M`, `I/K`, `J/L` | Ajustar roll, pitch y yaw |
| `O/P` | Abrir y cerrar el gripper |
| `T` | Modo de precisión |
| `Space`, `Esc`, `N` | Hold, parada lógica y rearme |
| `H`, `Q` | Volver a home y salir |

El controlador limita el workspace, las articulaciones, la velocidad y la aceleración. La IK da prioridad a la posición XYZ porque el SO-100 dispone de cinco grados de libertad. Para observar estados en Viser o registrar un episodio CSV:

```bash
uv run --extra viser r-link-teleop --viser --viser-port 8080
uv run r-link-teleop --record outputs/episode_001.csv
```

## Brazo físico y despliegue remoto

El backend `soarm` requiere configuración del puerto serie y un paro físico accesible. El movimiento articular directo y el código sobre el robot exigen un perfil de rangos medidos; la teleoperación cartesiana puede habilitarse por separado con los límites del modelo y el horizonte físico por comando. El nodo se ejecuta localmente; para acceso remoto se usa Cloudflare Tunnel y una política de Access. Sigue estas guías en orden:

1. [IDs y preparación de servos](docs/SERVO_IDS_SO100.md) y [configuración del SO-100 real](docs/REAL_SO100.md).
2. [Teleoperación web física](docs/REMOTE_WEB_DEMO.md) y [cámara MJPEG](docs/CAMERA_MJPEG.md).
3. [Ejecución en LattePanda](docs/LATTEPANDA_RUNBOOK.md) y [túnel](cloudflare/README.md).

`ROBOT_BACKEND=soarm` no usa límites inventados si falta la calibración. El modo cartesiano físico requiere `CARTESIAN_TELEOP_ENABLED=true` después de proteger el acceso al nodo.

## Desarrollo y documentación

```bash
bash scripts/check.sh
```

Ese comando ejecuta lint, pruebas, validación de activos y una sesión headless reproducible. Los modelos y meshes necesarios están incluidos en `assets/vendor/so101/` con su [procedencia y licencia](assets/README.md).

- [Arquitectura del controlador local](docs/ARCHITECTURE.md)
- [Modelo operativo de Cube #001](docs/CUBE_001.md)
- [Contrato REST y WebSocket](docs/API_CONTRACT.md)
- [Investigación y referencias técnicas](docs/STATE_OF_ART.md)
