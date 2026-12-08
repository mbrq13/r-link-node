# Arquitectura implementada

Última actualización: 2026-12-08

## Flujo

```text
HeldKeyboardListener / KeyboardQueue
  -> CartesianController (target, workspace, gripper, hold/E-stop)
  -> MujocoDlsIK (Jacobiano del site gripperframe, damping y warm-start)
  -> JointCommand (límites de posición, velocidad y aceleración)
  -> MujocoBackend o LerobotSO100Backend
  -> RobotState medido -> FK, error, CSV y Viser
```

El contrato entre capas está en `contracts.py`. Ninguna entrada conoce MuJoCo
o LeRobot; ninguna visualización decide movimiento. Esto permite reemplazar el
teclado por HandUMI/XR sin tocar IK, seguridad o hardware.

## Archivos

```text
R_LINK/
  pyproject.toml / uv.lock
  configs/
    teleop_so100.yaml             parámetros activos
    so100_real.example.yaml       plantilla local para LeRobot
  assets/
    scenes/teleop_scene.xml       suelo, cubo y target mocap
    vendor/so101/                 MJCF, URDF, meshes, licencia y hashes
  src/r_link/
    cli.py                        bucle y comandos instalables
    config.py                     carga/validación YAML
    contracts.py                  tipos comunes
    input/keyboard.py             key-down/up mantenido -> cola thread-safe
    control/cartesian.py          integración y estado de seguridad
    ik/dls_mujoco.py              FK/Jacobiano/IK incremental
    safety/limits.py              invariantes del JointCommand
    backends/mujoco.py            física y actuadores
    backends/viser.py             espejo web opcional
    backends/lerobot_so100.py     follower real con doble guard
    recording/episode.py          CSV por frame
  tests/                          configuración, control, IK, sim, CLI y real guard
```

## Decisiones numéricas

- La IK jerárquica da prioridad estricta a XYZ y proyecta orientación en el
  espacio nulo restante del brazo de 5 GDL.
- El target usa el frame base, una caja conservadora configurable y una prueba
  IK sin rate-limit antes de aceptar cada incremento. Un intento inalcanzable
  no desplaza el target válido.
- DLS aumenta damping cuando el Jacobiano se acerca a una singularidad.
- Cada solución se recorta primero a joint limits, luego a 35 % de los límites
  de velocidad conservadores y finalmente a 2 rad/s².
- El gripper es independiente de IK y se expresa internamente en `[0, 1]`.
- E-stop y hold mandan la posición articular medida; rearmar reancla el target
  en el TCP actual y reinicia el historial de velocidad.

## Estado de las fases

| Fase | Estado | Evidencia |
|---|---|---|
| Activos y cinemática | completada | validador carga 5 joints, gripper y TCP |
| MuJoCo + teclado | completada | viewer y modo scripted/headless |
| IK y límites | completada para MVP | tests de error, joint limits y rate limit |
| Viser/observabilidad | completada | espejo web y CSV |
| LeRobot dataset | pendiente | el CSV actual es diagnóstico, no formato canónico |
| SO-100 real | demostrado en Cube #001 | [video de teleoperación remota](https://github.com/mbrq13/r-link-web/blob/main/docs/media/r-link-demo.mp4); cada brazo necesita su propia calibración |

Para otro brazo físico, comprueba los signos, offsets y rangos de cada joint y
del gripper mediante lectura antes de permitir comandos.
