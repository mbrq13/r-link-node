# Estado del arte relevante para R_LINK

Última actualización: 2026-08-25

## Conclusión

La arquitectura madura de teleoperación no manda directamente ángulos desde el
dispositivo. Convierte la intención humana en un objetivo del efector final,
impone seguridad y continuidad, y sólo entonces resuelve IK y manda joints.
Para el SO-100, que tiene cinco grados de libertad de brazo más el gripper, la
posición del TCP es el objetivo primario; la orientación debe empezar fija en
la pose de home o con un peso muy bajo. Pretender seis grados de libertad de
pose rígida en cada frame produciría discontinuidades o targets inalcanzables.

## Referentes y qué tomar de cada uno

| Referente | Idea comprobada | Aplicación concreta en R_LINK |
|---|---|---|
| [UMI](https://arxiv.org/abs/2402.10329) | Separar una trayectoria relativa del EE de la realización articular y compensar latencias. | El teclado produce deltas de TCP; futuras entradas XR/HandUMI y políticas reutilizan el mismo contrato. Se registran timestamps desde el día uno. |
| [OpenTeach](https://arxiv.org/abs/2403.07870) | Teleoperación inmersiva de baja latencia, visual feedback y una interfaz portable para muchos robots. | El teclado es el MVP deliberadamente simple; Viser y cámaras serán la capa de feedback antes de introducir XR. |
| [LeRobot SO-100/101](https://huggingface.co/docs/lerobot/en/so100) | El ecosistema oficial ya resuelve calibración, bus Feetech y operación del follower. El ejemplo XR trata orientación como un objetivo suave y limita los saltos de TCP. | Se preservan los nombres/calibración LeRobot y se adopta la misma filosofía: límites cartesianos, límite por frame y warm-start. |
| [RoboCasa](https://robocasa.ai/docs/build/html/introduction/basic_usage.html) | La teleoperación por teclado en MuJoCo es una interfaz útil y estable para probar tareas. | Se valida el esquema de teclas y control antes de añadir cámara, Internet o hardware. |
| [MuJoCo Python](https://mujoco.readthedocs.io/en/stable/python.html) | El viewer pasivo permite que el proceso controle la física y ofrece callback de teclado. | MuJoCo será la fuente de estado, física, contactos y actuadores. |
| [Viser](https://viser.studio/main/) | Escena 3D, GUI e interacción en un cliente web, incluso por SSH. | Se usa para la inspección web de URDF, target/EE/error/trazas; no sustituye MuJoCo. |

## PrismaX: qué se replica y qué no

El sitio de [PrismaX](https://www.prismax.ai/) presenta una capa de operación
humana para datos de robótica. El whitepaper enlazado está renderizado de forma
que no expone contenido textual verificable en el crawler, así que no se le
atribuyen detalles técnicos no confirmados.

Sí es una buena dirección de producto: operación humana observable, datos de
alta calidad y trazabilidad. El equivalente mínimo local de R_LINK será:

```text
operador -> teleop segura -> simulación/robot -> episodio timestamped
         -> métricas de seguridad y error -> exportador LeRobot
```

No se intenta construir aún una plataforma multioperador, marketplace ni
orquestación remota; primero hay que tener un control cartesiano reproducible
en un único brazo.

## HandUMI-SW: activos que debemos reutilizar conceptualmente

`handumi-sw` ya implementa varias decisiones correctas que evitan reinventar
un stack riesgoso:

- `src/handumi/teleop/core.py`: `TeleopController` mantiene anclaje, estado
  articular anterior y targets cartesianos. R_LINK debe conservar esa separación
  entre entrada, IK y backend, aunque el SO-100 sea un solo brazo.
- `src/handumi/teleop/dls.py`: DLS incremental con amortiguamiento ante
  singularidad, límites articulares, peso bajo de orientación y límite de
  velocidad por joint. Es la referencia lógica del solver de R_LINK.
- `src/handumi/teleop/motion.py` y `trajectory.py`: productor de IK a 30 Hz,
  interpolación de salida a frecuencia fija y retención segura cuando llegan
  muestras tarde. En simulación se implementa una versión mínima; en el brazo
  real se reutiliza el patrón completo.
- `src/handumi/teleop/physical.py` y los backends `real/`: deben inspirar el
  adaptador de hardware, pero no se deben importar de forma acoplada: SO-100
  usa el bus Feetech y LeRobot, no CAN/PiPER/OpenArm.

`handumi-IK` confirma además la representación recomendada para una política:
registrar poses absolutas del TCP y derivar acciones relativas; al ejecutar,
reconstruir el target absoluto y resolver IK con el estado actual como
warm-start.

