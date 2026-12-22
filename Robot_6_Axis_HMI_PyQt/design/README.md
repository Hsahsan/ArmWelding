# Design reference and verification

Source: [Six-Axis Robot Control — Figma](https://www.figma.com/design/2nZAa8pfePQh2STqLObQnG/Six-Axis-Robot-Control-%E2%80%94-UI-UX-Concept?node-id=6-98).

- `figma_control_reference.png`: exported reference frame `6:98`, 1440×900.
- `figma_original_robot.png`: robot image embedded in that frame, retained for comparison.
- `verified_*.png`: real Qt renders from the opt-in GUI test. Their data comes from local test state; they are not evidence of a hardware connection.
- `model_checksums.json`: original URDF / mesh SHA-256 values captured before the audit.

The application does not load the reference PNGs. Its viewport draws the original DAE files and URDF transforms. Fonts in `../assets/fonts/` are bundled with their SIL Open Font License texts.

Generate fresh snapshots from the project root:

```bash
HMI_GUI_TEST=1 \
HMI_TEST_SNAPSHOT_DIR=Robot_6_Axis_HMI_PyQt/design \
QT_QPA_PLATFORM=xcb PYOPENGL_PLATFORM=glx \
PYTHONPATH=Robot_6_Axis_HMI_PyQt \
python3 -m unittest discover -s Robot_6_Axis_HMI_PyQt/tests -v
```
