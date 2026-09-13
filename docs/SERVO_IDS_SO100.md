# Asignación segura de IDs — SO-100

Los seis Feetech STS3215 nuevos suelen llegar con ID `1`. Nunca conectes dos
servos nuevos al mismo bus durante esta etapa: responderían al mismo ID y una
escritura EEPROM podría afectar a ambos.

La asignación oficial para el follower SO-100 es:

| ID | Motor |
|---:|---|
| 1 | `shoulder_pan` |
| 2 | `shoulder_lift` |
| 3 | `elbow_flex` |
| 4 | `wrist_flex` |
| 5 | `wrist_roll` |
| 6 | `gripper` |

El wrapper local llama a la herramienta oficial de LeRobot, que configura ID y
baudrate de cada servo de manera interactiva. No implementa un protocolo propio
ni adivina la configuración del bus.

## Antes de escribir

1. El brazo debe estar sin ensamblar o con los motores aislados.
2. Conecta el adaptador USB Feetech y fuente de 12 V. Identifica su puerto:

   ```bash
   uv run --extra real lerobot-find-port
   ```

3. Conecta **solo un** STS3215 al adaptador, sin cadena entre servos.
4. Apaga la fuente cada vez que cambies el cable de un servo.

## Ejecución

Primero revisa el plan; este comando no toca hardware:

```bash
cd /home/mbrq/NONHUMAN/HUMANOID_FULLSTACK/R_LINK
uv run --extra real python scripts/setup_so100_motor_ids.py --port /dev/ttyACM0
```

Cuando el puerto y el montaje sean correctos, ejecuta:

```bash
uv run --extra real python scripts/setup_so100_motor_ids.py \
  --port /dev/ttyACM0 \
  --execute \
  --i-understand-one-servo-only
```

LeRobot pedirá los motores en este orden: `gripper` (ID 6), `wrist_roll` (5),
`wrist_flex` (4), `elbow_flex` (3), `shoulder_lift` (2) y `shoulder_pan` (1).
Deja conectado únicamente el motor solicitado, restaura alimentación y recién
entonces pulsa Enter. Al acabar, arma la cadena desde `shoulder_pan` hacia el
gripper y conecta `shoulder_pan` al adaptador.

## Verificación de lectura

Con la cadena ensamblada y alimentada, este lector hace pings y no escribe la
EEPROM. Debe informar IDs `1, 2, 3, 4, 5, 6` a `1,000,000` baud:

```bash
uv run --extra real python scripts/scan_so100_motor_ids.py \
  --port /dev/ttyACM0 \
  --expect-so100
```

Para verificar qué ID tiene un servo aislado, conecta solo ese servo y ejecuta
el mismo comando sin `--expect-so100`. El bus puede decir qué IDs responden,
pero no puede saber qué pieza física es cada una: esa correspondencia se fija
al asignarlo y etiquetarlo antes del ensamblaje.

Después, configura los ceros y rangos con la calibración oficial de LeRobot
antes de activar el backend real de R_LINK. Consulta también la guía oficial de
[configuración SO-100](https://huggingface.co/docs/lerobot/so100).
