# Demo web remota — Cube #001

La página pública no abre USB ni expone un puerto serie. El camino es:

```text
https://lab.r-link.site (Cloudflare Pages)
  -> HTTPS / WSS
https://cube.r-link.site (Cloudflare Tunnel + Access)
  -> http://127.0.0.1:8000 (este computador)
  -> SafetyGateway -> SO-100
```

## Arranque local del nodo físico

Hazlo con el espacio despejado, fuente/E-stop accesibles y **sin** ejecutar a
la vez `r-link-teleop`, `inspect_so100_state.py`, MuJoCo u otro proceso que
abra `/dev/ttyACM0`. Este perfil usa la calibración propia del brazo y los
límites de `teleop_so100_real.yaml`; no uses el perfil de depuración ni el
perfil temporal de commissioning para una demo remota.

Si ya existe un perfil operativo de rangos medidos para este brazo, usa
`ROBOT_PROFILE_PATH`. Si aún no existe, el nodo puede arrancar **sólo** con
`CARTESIAN_TELEOP_ENABLED=true`: en ese modo quedan bloqueados el código y los
movimientos articulares directos. La teleoperación de flechas valida la
factibilidad contra el modelo MuJoCo/URDF y el horizonte físico por comando;
no reutiliza una ventana de commissioning de ±grados como si fuese un rango
operativo.

```bash
cd r-link-node  # desde el directorio que contiene ambos repositorios

ROBOT_BACKEND=soarm \
SOARM_CONFIG_PATH="$PWD/configs/so100_real.yaml" \
TELEOP_CONFIG_PATH="$PWD/configs/teleop_so100_real.yaml" \
CARTESIAN_TELEOP_ENABLED=true \
CARTESIAN_STEP_M=0.004 \
MAX_COMMAND_DELTA=5.0 \
ALLOWED_ORIGINS="https://lab.r-link.site,https://r-link.site" \
uv run --extra real --extra web r-link-cube --host 127.0.0.1 --port 8000
```

Cuando tengas el perfil medido, añádelo al mismo comando:

```bash
ROBOT_PROFILE_PATH="/RUTA/PRIVADA/soarm-001-operating-profile.yaml"
```

`CARTESIAN_STEP_M=0.004` significa 4 mm por pulsación. No subas
`MAX_COMMAND_DELTA` por Internet: es la barrera independiente entre la IK y el
driver de cada servo. El nodo debe mostrar `CARTESIAN WEB TELEOP ENABLED` y
`NODE READY`; comprueba localmente `curl http://127.0.0.1:8000/health` antes de
abrir el túnel.

Para reproducir el perfil físico de depuración que fue validado localmente,
pero conservar sólo el suelo de Z como borde de workspace, sustituye en el
comando anterior:

```bash
TELEOP_CONFIG_PATH="$PWD/configs/teleop_so100_web_physical_demo.yaml"
```

Es un perfil de demostración consciente: no quita los límites URDF ni el
horizonte físico por servo. No lo uses con el brazo sin supervisión física.

## Cloudflare Tunnel y Access

1. En Cloudflare Zero Trust, crea una aplicación **Self-hosted** para
   `cube.r-link.site` y una política *Allow* que incluya solamente tu correo y
   los operadores autorizados. Haz esto **antes** de iniciar el túnel.
2. Crea un túnel en el host y usa `cloudflare/config.example.yml` como base:

   ```yaml
   ingress:
     - hostname: cube.r-link.site
       service: http://127.0.0.1:8000
     - service: http_status:404
   ```

3. Ejecuta `cloudflared tunnel --config /ruta/config.yml run`. No abras el
   puerto 8000 en el router ni enlaces el proceso a `0.0.0.0`.
4. Desde un teléfono con sesión de Access, visita
   `https://cube.r-link.site/health`. Debe redirigir primero al login de
   Cloudflare Access y luego devolver JSON. No compartas una URL que pase esa
   comprobación con alguien no autorizado.

Cloudflare Access protege el borde; el token temporal de sesión del Cube sigue
en memoria del navegador y el watchdog para el brazo al perder heartbeats.
