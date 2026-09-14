# R_LINK — teleoperación cartesiana SO-100/SO-101

![R//LINK Cube #001 control plane](docs/assets/control-plane.svg)

## R//LINK Blueprint Demo Setup

`r-link-cube` (or `scripts/start-cube.sh`) adds a browser control plane without
replacing the local teleop tool: one-session control, watchdog/STOP handling,
safe calibrated joint jogging, AST-restricted code, simulation preflight, and
a static frontend. Read [the Cube operating guide](docs/CUBE_001.md) before
exposing a node or connecting real hardware. Tunnel setup is in
[cloudflare/README.md](cloudflare/README.md).

The separately deployed product UI now lives in the `r-link-web` repository;
this node exposes only its authenticated API and operational documentation.

Última actualización: 2026-08-25

Implementación funcional para mover el TCP de un SO-100/101 con teclado,
resolver IK DLS de posición y orientación y ejecutar el movimiento en MuJoCo.
Incluye gripper, rechazo cinemático de targets inalcanzables, límites de
workspace/joints, velocidad y aceleración, E-stop lógico, grabación CSV, visor
web Viser opcional y un backend LeRobot bloqueado por seguridad.

```text
teclado -> target cartesiano limitado -> IK DLS con warm-start
        -> q limitado -> actuadores MuJoCo / SO-100 LeRobot
        -> FK, error y episodio timestamped
```

## Instalación

```bash
cd /home/mbrq/NONHUMAN/HUMANOID_FULLSTACK/R_LINK
uv sync --extra dev --extra viser
uv run r-link-validate-assets
```

El proyecto incorpora el MJCF, URDF y meshes oficiales en una revisión fijada;
no necesita descargar activos durante la ejecución.

## Ejecutar la simulación

```bash
uv run r-link-teleop
```

Se abre el viewer de MuJoCo. Las teclas de movimiento se pueden mantener
presionadas: se integran a 30 Hz hasta soltarlas. La esfera roja y sus ejes RGB
son la pose target; el site del gripper es el TCP alcanzado. Una esfera naranja
breve marca un intento rechazado por límites cinemáticos o articulares.

| Tecla | Acción |
|---|---|
| `W` / `S` | +X / -X en el frame de la base |
| `A` / `D` | +Y / -Y |
| `R` / `F` | subir / bajar Z |
| `U` / `M` | roll + / - alrededor de X base |
| `I` / `K` | pitch + / - alrededor de Y base |
| `J` / `L` | yaw + / - alrededor de Z base |
| `O` / `P` | abrir / cerrar gripper |
| `T` | alternar modo precisión |
| `Space` | alternar armado / hold |
| `Esc` | E-stop lógico enclavado |
| `N` | rearmar y reanclar al TCP medido |
| `H` | regresar suavemente al TCP home |
| `Q` | salir |

Cada ciclo sostenido solicita 4 mm o 3°; precisión solicita 1 mm o 1°. Un ciclo
no admite más de 4 mm ni 3°. La IK corre a 30 Hz, MuJoCo a 500 Hz y los comandos
articulares quedan limitados a 0.35 rad/s y 2 rad/s² con el perfil incluido.

El SO-100 tiene cinco GDL, pero una pose cartesiana completa tiene seis. Por eso
XYZ tiene prioridad y la orientación usa los dos grados restantes. No toda
combinación roll/pitch/yaw es alcanzable: la rotación que no se pueda cumplir se
rechaza y los ejes del target dejan de avanzar.

Además, antes de aceptar otro incremento se aplica una correa de seguimiento de
20 mm y 12° respecto al TCP medido. Si el robot se retrasa por sus límites de
velocidad, el target espera en lugar de seguir alejándose. El estado muestra
`TRACK-POS` o `TRACK-ORI`; `POS` y `ORI` indican en cambio un rechazo cinemático.

### Estados de seguridad

- `ARMED`: las teclas actualizan el target y el brazo lo sigue.
- `HOLD`: `Space` congela el comando en el estado medido; las teclas de
  movimiento se ignoran. Otro `Space` vuelve a `ARMED`.
- `E-STOP`: `Esc` enclava una parada lógica. `Space` no la desactiva.
- `REARM`: `N` limpia el E-stop, reancla la pose target al TCP medido y arma de
  nuevo, evitando un salto hacia un target antiguo.

## Viser y registro

Viser replica el robot, target, TCP, error y modo de seguridad en navegador:

```bash
uv run r-link-teleop --viser --viser-port 8080
```

Durante la teleoperación física úsalo desde el mismo proceso para depurar la
cadena completa. Abre `http://127.0.0.1:8081` en el navegador:

```bash
uv run --extra real --extra viser r-link-teleop \
  --backend real --headless --viser --viser-port 8081 \
  --config configs/teleop_so100_real.yaml \
  --real-config configs/so100_real.yaml --enable-real
```

La esfera naranja es el TCP solicitado por teclado; la azul es el TCP que el
IK puede alcanzar con sus límites; la verde es el TCP inferido desde los
encoders del brazo real. El panel distingue el error de IK del error de
seguimiento físico: si azul y naranja coinciden pero verde no, el problema no
es la simulación ni el solver, sino el accionamiento físico.

Para grabar cada frame en CSV:

```bash
uv run r-link-teleop --record outputs/episode_001.csv
```

El CSV conserva pose target/TCP, error IK lineal/angular, rechazos, joints,
velocidades, gripper, teclas y estado de seguridad. Es un formato de diagnóstico;
la exportación LeRobot será la capa de dataset posterior.

## Ejecución headless reproducible

```bash
uv run r-link-teleop \
  --headless --steps 120 --no-realtime \
  --script w,w,w,r,r,a,o,o,p \
  --record outputs/demo.csv
```

Sirve para CI, medir IK y reproducir fallos sin una pantalla. Para ejecutar
todos los checks en un entorno donde ROS haya definido `PYTHONPATH`:

```bash
bash scripts/check.sh
```

## Brazo físico

El adaptador está en `src/r_link/backends/lerobot_so100.py`, pero mover hardware
requiere deliberadamente dos desbloqueos, una configuración local y la
calibración previa de LeRobot. Consulta [Paso al SO-100 real](docs/REAL_SO100.md).
Nunca pruebes el backend real sin E-stop físico y workspace despejado.
Antes de ensamblar la cadena de servos, consulta [Asignación segura de IDs
SO-100](docs/SERVO_IDS_SO100.md): los STS3215 nuevos comparten habitualmente el
ID de fábrica y deben configurarse uno a uno.

## Documentación

- [Arquitectura implementada](docs/ARCHITECTURE.md)
- [Estado del arte](docs/STATE_OF_ART.md)
- [Activos y procedencia](assets/README.md)
- [Paso al SO-100 real](docs/REAL_SO100.md)
- [Runbook de despliegue LattePanda](docs/LATTEPANDA_RUNBOOK.md)
