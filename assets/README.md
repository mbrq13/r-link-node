# Activos SO-100/SO-101

Última actualización: 2026-08-25

`vendor/so101/` contiene el modelo oficial de
[TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100), commit
`7629d2ad9853d10fb903093a33ef6114099d97e5`:

- `so101_new_calib.xml`: modelo MuJoCo con actuadores STS3215;
- `so101_new_calib.urdf`: modelo cinemático equivalente;
- `assets/`: meshes originales;
- `LICENSE`, `REVISION.md` y `SHA256SUMS`: licencia y trazabilidad.

LeRobot usa el modelo SO-101 también en su ejemplo actual para followers
SO-100/SO-101. Se eligió la calibración nueva, cuyo cero virtual está en el
centro del rango articular. El hardware real debe confirmar la misma convención
o declarar signos/offsets en `configs/so100_real.yaml`.

`scenes/teleop_scene.xml` no modifica el vendor: incluye el modelo, agrega
suelo, cubo de práctica y un cuerpo mocap rojo para visualizar el target.

Verificación manual de integridad:

```bash
cd assets/vendor/so101
sha256sum --check SHA256SUMS
```

