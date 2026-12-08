# SO-100 / SO-101 assets

Updated: 2026-12-08

`vendor/so101/` contains the official [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) model at commit `7629d2ad9853d10fb903093a33ef6114099d97e5`:

- `so101_new_calib.xml`: MuJoCo model with STS3215 actuators.
- `so101_new_calib.urdf`: equivalent kinematic model.
- `assets/`: original meshes.
- `LICENSE`, `REVISION.md`, and `SHA256SUMS`: license and provenance.

LeRobot also uses the SO-101 model in its SO-100/SO-101 follower examples. This project uses the newer calibration, whose virtual zero is at the center of the joint range. The physical arm must confirm the same convention or declare signs and offsets in `configs/so100_real.yaml`.

`scenes/teleop_scene.xml` does not modify the vendor assets. It includes the model and adds a floor, a practice cube, and a red mocap body to visualize the target.

Check vendored file integrity manually:

```bash
cd assets/vendor/so101
sha256sum --check SHA256SUMS
```
