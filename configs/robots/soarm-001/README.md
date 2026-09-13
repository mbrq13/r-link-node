# Perfil físico — Cube #001 (`soarm-001`)

Este directorio identifica **un único SO-ARM**. Sus motores usan la cadena
Feetech a 1,000,000 baud con IDs `1, 2, 3, 4, 5, 6`, según la verificación de
ensamblaje del 2026-09-13.

## Contenido esperado

Después de una calibración satisfactoria con LeRobot se generará:

```text
lerobot/soarm-001.json
```

Ese archivo contiene los offsets/homing y parámetros por motor de este brazo.
Se puede guardar en este repositorio privado **sólo** después de comprobar que
fue producido con esta cadena, este ID lógico y el puerto correcto. No se debe
copiar a otro SO-100/101.

La envolvente segura de R//LINK no se infiere automáticamente de ese JSON:
debe medirse y revisarse aparte en `configs/cube/so100_calibration.yaml` antes
de habilitar movimiento real.

`mujoco_mapping.yaml` contiene la conversión de ángulos calibrados de este
brazo al cero mecánico del modelo MJCF. Es una alineación visual verificada por
lectura; no equivale a límites físicos seguros ni autoriza movimiento real.
