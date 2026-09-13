# Paso controlado al SO-100 real

Última actualización: 2026-08-25

El backend existe, pero no ha sido validado en este workspace contra un brazo
físico. No debe habilitarse hasta verificar la calibración y la convención de
joint de ese SO-100 concreto.

## Preparación

1. Instala el extra real con `uv sync --extra real --extra dev`.
2. Asigna los IDs y baudrate de los servos aislados, con la utilidad local que
   invoca el configurador oficial: [Asignación de IDs SO-100](SERVO_IDS_SO100.md).
3. Configura y calibra el follower con las herramientas oficiales de LeRobot.
4. Copia `configs/so100_real.example.yaml` a `configs/so100_real.yaml`.
5. Confirma puerto, ID, signos y offsets. Con el robot sin torque, compara cada
   lectura con la postura mostrada por MuJoCo.
6. Coloca E-stop físico, despeja el workspace y empieza sin objeto.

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

## Criterio de aceptación

- joint leído y mostrado coinciden en signo y cero;
- gripper `0`/`1` coincide con cerrado/abierto sin esfuerzo excesivo;
- una pulsación en precisión produce aproximadamente 1 mm en el TCP;
- pérdida del terminal no deja una velocidad persistente;
- ninguna orden supera joint limits, 0.35 rad/s ni 2 rad/s²;
- se registra un CSV completo de la prueba.
