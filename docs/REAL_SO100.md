# Paso controlado al SO-100 real

Última actualización: 2026-08-25

El backend existe, pero no ha sido validado en este workspace contra un brazo
físico. No debe habilitarse hasta verificar la calibración y la convención de
joint de ese SO-100 concreto.

## Preparación

1. Instala el extra real con `uv sync --extra real --extra dev`.
2. Asigna los IDs y baudrate de los servos aislados, con la utilidad local que
   invoca el configurador oficial: [Asignación de IDs SO-100](SERVO_IDS_SO100.md).
3. Crea el perfil local: `cp configs/so100_real.example.yaml configs/so100_real.yaml`.
4. Con los seis IDs verificados, calibra el follower con LeRobot. Para Cube
   #001 el resultado queda ligado al perfil del brazo, no al cache global:

```bash
uv run --extra real lerobot-calibrate \
  --robot.type=so100_follower \
  --robot.port=/dev/ttyACM0 \
  --robot.id=soarm-001 \
  --robot.calibration_dir=configs/robots/soarm-001/lerobot
```

   El asistente desactiva torque y pide dos posturas manuales. No fuerces un
   eje contra sus topes y no muevas el brazo mientras escribe el resultado.
   El archivo generado será `configs/robots/soarm-001/lerobot/soarm-001.json`.
   Revísalo y confírmalo en Git sólo si identifica este brazo.
5. Confirma puerto, ID, signos y offsets. Con el robot sin torque, compara cada
   lectura con la postura mostrada por MuJoCo.
6. Coloca E-stop físico, despeja el workspace y empieza sin objeto.

## Perfil de hardware versionado

`configs/robots/soarm-001/` es la identidad operacional del Cube #001. La
calibración de LeRobot que se genere bajo `lerobot/` pertenece a ese serial
logical; los límites seguros de teleoperación siguen viviendo por separado en
`configs/cube/so100_calibration.yaml`, pues requieren validar topes y
colisiones en la geometría ya ensamblada. Nunca sustituyas uno por el otro.

## Inspección sin movimiento

Antes de habilitar el backend real, verifica la lectura contra el brazo físico:

```bash
uv run --extra real python scripts/inspect_so100_state.py
```

Esta utilidad abre el bus, hace ping y lee `Present_Position` usando la
calibración del perfil. No llama a `SO100Follower.connect()`, no cambia torque,
no escribe registros y no envía targets. Muestra los ángulos que R//LINK
interpretará con `joint_signs` y `joint_offsets_deg`, además del TCP inferido.

Para compararlo visualmente sin mandar movimiento al brazo, añade `--viewer`.
La ventana de MuJoCo refleja las lecturas físicas en tiempo real; cierra la
ventana para soltar el puerto serie:

```bash
uv run --extra real python scripts/inspect_so100_state.py --viewer
```

## Alinear el cero mecánico con el modelo

La calibración de LeRobot guarda encoder, rangos y homing; no puede conocer la
orientación con la que se montó cada hornilla. Para crear una referencia
explícita, mantén el SO-ARM inmóvil y captura una observación sin escritura:

```bash
uv run --extra real python scripts/inspect_so100_state.py \
  --write-snapshot outputs/soarm-001-observation.json
```

Luego abre el alineador visual:

```bash
uv run --extra viser python scripts/align_so100_model.py
```

En `http://127.0.0.1:8081`, mueve los sliders del **modelo** hasta que coincida
con el brazo real y pulsa **Save mapping candidate**. Se crea un YAML bajo
`outputs/`; no modifica el robot ni `configs/so100_real.yaml`. Revisa el
candidate y verifícalo otra vez con la herramienta read-only antes de aplicar
los offsets al perfil local.

## Desbloqueo deliberado

En una copia revisada de `teleop_so100.yaml`, cambia:

```yaml
safety:
  real_backend_enabled: true
```

Después ejecuta con el segundo desbloqueo:

```bash
uv run r-link-teleop \
  --backend real \
  --real-config configs/so100_real.yaml \
  --config configs/teleop_so100_real.yaml \
  --enable-real \
  --headless
```

El backend real arranca desarmado. Pulsa `N` sólo cuando el estado leído y el
TCP calculado sean coherentes. `Esc` enclava el hold lógico, pero no reemplaza
el E-stop físico.

El perfil `teleop_so100_real.yaml` es el perfil de demostración: genera un
primer objetivo de joint efectivo para los STS3215, cuya zona muerta puede
ignorar microórdenes. El driver conserva un horizonte medido de 5° por servo,
límites del URDF, workspace, verificación de encoder y el sembrado de goal
actual antes de activar torque. No uses el archivo generado bajo `outputs/`
para una demostración; corresponde sólo a commissioning por joint.

## Primer movimiento real: commissioning por joint

Antes de disponer de límites físicos completos, sólo se permite un primer test
de dirección mediante una envolvente temporal de ±0.25° alrededor de una
lectura actual. Captura una snapshot inmediatamente antes de prepararla:

```bash
uv run --extra real python scripts/inspect_so100_state.py \
  --write-snapshot outputs/soarm-001-observation.json
uv run python scripts/prepare_so100_commissioning.py
```

El segundo comando no abre el puerto ni mueve el brazo. Genera bajo `outputs/`
un perfil y config temporal, e imprime el único comando de inicio permitido.
Con un corte físico de potencia/E-stop accesible, usa exactamente una pulsación
`+` o `-` sobre un joint y luego **STOP**. No ejecutes `home`, gripper, código o
teleoperación cartesiana en este modo. Regenera la snapshot y el perfil antes
de probar el siguiente joint.

## Criterio de aceptación

- joint leído y mostrado coinciden en signo y cero;
- gripper `0`/`1` coincide con cerrado/abierto sin esfuerzo excesivo;
- una pulsación en precisión produce aproximadamente 1 mm en el TCP;
- pérdida del terminal no deja una velocidad persistente;
- ninguna orden supera joint limits, 0.35 rad/s ni 2 rad/s²;
- se registra un CSV completo de la prueba.
