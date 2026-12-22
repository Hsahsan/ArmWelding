"""Interactive digital twin drawn from all seven original URDF visual meshes."""
import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets
import pyqtgraph.opengl as gl
from pyqtgraph.opengl import shaders
from kinematics import cad_visual_transforms, forward_kinematics_transforms, finite_vector
from robot_model import load_model, load_visual_mesh


def cad_shader():
    """Camera-relative key and fill lights keep both sides of CAD parts legible."""
    name = 'arm6x_cad_silver'
    if name not in shaders.ShaderProgram.names:
        shaders.ShaderProgram(name, [shaders.VertexShader('''
            uniform mat4 u_mvp;
            uniform mat3 u_normal;
            attribute vec4 a_position;
            attribute vec3 a_normal;
            attribute vec4 a_color;
            varying vec3 normal;
            varying vec4 color;
            void main() {
                normal = normalize(u_normal * a_normal);
                color = a_color;
                gl_Position = u_mvp * a_position;
            }
        '''), shaders.FragmentShader('''
            #ifdef GL_ES
            precision mediump float;
            #endif
            varying vec3 normal;
            varying vec4 color;
            void main() {
                vec3 n = normalize(normal);
                // Some CAD shells have reversed triangle winding. Orient the
                // supplied shading normal toward the camera, independently.
                if (n.z < 0.0) n = -n;
                float key = max(dot(n, normalize(vec3(-0.4, 0.6, 1.0))), 0.0);
                float fill = max(dot(n, normalize(vec3(0.8, -0.2, 0.5))), 0.0);
                float highlight = pow(max(dot(n, normalize(vec3(-0.2, 0.3, 1.0))), 0.0), 28.0);
                vec3 rgb = color.rgb * (0.36 + 0.47 * key + 0.17 * fill) + 0.20 * highlight;
                gl_FragColor = vec4(rgb, color.a);
            }
        ''')])
    return name


class VisualMeshData(gl.MeshData):
    """Keep the CAD export's corner normals, including its hard edges."""
    def __init__(self, vertices, normals):
        super().__init__(vertexes=vertices)
        self.exported_normals = normals

    def vertexNormals(self, indexed=None):
        if indexed == 'faces':
            return self.exported_normals
        return super().vertexNormals(indexed=indexed)


class RobotView(gl.GLViewWidget):
    def mouseMoveEvent(self, event):
        if event.buttons() == QtCore.Qt.RightButton:
            position = event.position() if hasattr(event, 'position') else event.localPos()
            difference = position - getattr(self, 'mousePos', position)
            self.mousePos = position
            self.pan(difference.x(), difference.y(), 0, relative='view-upright')
            event.accept()
        else:
            super().mouseMoveEvent(event)


class Robot3DWidget(QtWidgets.QFrame):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName('robotViewport')
        self.setMinimumSize(300, 250)
        self.mesh_items = []
        self.mesh_errors = []
        self._last_angles = None
        self.source = 'SIMULATION'
        self._camera_auto_fit = True
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        self.view = RobotView()
        self.view.setBackgroundColor('#1a282f')
        layout.addWidget(self.view)
        overlay_style = 'background:transparent;color:#e9f2f5;font-size:10px;border:0;'
        self.scene_label = QtWidgets.QLabel('3D DIGITAL TWIN  ·  NEXWELD 6X', self.view)
        self.scene_label.setStyleSheet(overlay_style)
        self.source_label = QtWidgets.QLabel(self.source, self.view)
        self.source_label.setStyleSheet(overlay_style)
        self.lbl_tcp = QtWidgets.QLabel(self.view)
        self.lbl_tcp.setStyleSheet(overlay_style + 'font-family:"DejaVu Sans Mono";font-size:10px;')
        self.model_label = QtWidgets.QLabel('', self.view)
        self.model_label.setStyleSheet(overlay_style)
        self.camera_bar = QtWidgets.QWidget(self.view)
        self.camera_bar.setStyleSheet('background:transparent;')
        camera_layout = QtWidgets.QHBoxLayout(self.camera_bar)
        camera_layout.setContentsMargins(0, 0, 0, 0)
        camera_layout.setSpacing(4)
        for name, callback in [('Reset', self.reset_camera), ('Front', self.front_camera),
                               ('Top', self.top_camera), ('Side', self.side_camera)]:
            button = QtWidgets.QPushButton(name)
            button.setFixedHeight(25)
            button.setStyleSheet('QPushButton {background:#243740;color:#dbe7ec;border:1px solid #40545e;'
                                'border-radius:4px;font-size:10px;padding:2px 7px;}'
                                'QPushButton:hover {background:#314b57;}')
            button.clicked.connect(callback)
            camera_layout.addWidget(button)
        self.view.installEventFilter(self)
        grid = gl.GLGridItem(color=(76, 104, 116, 110))
        grid.setSize(2.4, 2.4)
        grid.setSpacing(0.2, 0.2)
        grid.translate(0, 0, -0.32)
        self.view.addItem(grid)
        self.tcp_axes = gl.GLAxisItem(size=QtGui.QVector3D(0.08, 0.08, 0.08))
        self.view.addItem(self.tcp_axes)
        self._trail_points = []
        self.trail_item = gl.GLLinePlotItem(pos=np.empty((0, 3), dtype=np.float32),
                                             color=(0.12, 0.65, 0.95, 0.9), width=2.5,
                                             antialias=True, mode='line_strip')
        self.view.addItem(self.trail_item)
        self._load_meshes()
        self.reset_camera()
        self.update_joints([0.0] * 6)
        self.render_timer = QtCore.QTimer(self)
        self.render_timer.setTimerType(QtCore.Qt.PreciseTimer)
        self.render_timer.timeout.connect(self._render)
        self.render_timer.start(16)

    def _load_meshes(self):
        for spec in load_model()[1]:
            try:
                vertices, normals = load_visual_mesh(spec.path)
                vertices = (vertices * spec.scale) @ spec.origin[:3, :3].T + spec.origin[:3, 3]
                normals = (normals / spec.scale) @ spec.origin[:3, :3].T
                normals /= np.maximum(np.linalg.norm(normals, axis=2, keepdims=True), 1e-12)
                meshdata = VisualMeshData(vertices.astype(np.float32), normals.astype(np.float32))
                item = gl.GLMeshItem(meshdata=meshdata, smooth=True, color=(0.73, 0.77, 0.80, 1),
                                     shader=cad_shader(), glOptions='opaque')
                self.view.addItem(item)
                self.mesh_items.append(item)
            except (OSError, ValueError, KeyError, AttributeError) as exc:
                self.mesh_items.append(None)  # Retain link indices; never shift later links.
                self.mesh_errors.append(f'{spec.link}: {exc}')
        if self.mesh_errors:
            self.scene_label.setText('MODEL ERROR · ' + '; '.join(self.mesh_errors))
            self.scene_label.setToolTip('\n'.join(self.mesh_errors))
            self.scene_label.setStyleSheet('color:#fca5a5;background:#4c2026;font-size:11px;')

    def eventFilter(self, watched, event):
        if watched is self.view and event.type() == QtCore.QEvent.Resize:
            self._position_overlays()
            path = QtGui.QPainterPath()
            path.addRoundedRect(QtCore.QRectF(self.view.rect()), 12, 12)
            self.view.setMask(QtGui.QRegion(path.toFillPolygon().toPolygon()))
            if self._camera_auto_fit:
                self._fit_distance()
        elif watched is self.view and event.type() in (QtCore.QEvent.Wheel, QtCore.QEvent.MouseButtonPress):
            self._camera_auto_fit = False
        return super().eventFilter(watched, event)

    def _position_overlays(self):
        width, height = self.view.width(), self.view.height()
        self.scene_label.setGeometry(20, 17, max(250, width - 220), 18)
        self.source_label.setGeometry(max(20, width - 205), 17, 185, 18)
        self.source_label.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
        self.lbl_tcp.setGeometry(20, max(40, height - 66), width - 40, 30)
        self.lbl_tcp.setWordWrap(True)
        self.model_label.setGeometry(20, height - 30, max(0, width - 260), 18)
        self.camera_bar.setGeometry(width - 238, height - 32, 218, 26)
        for widget in (self.scene_label, self.source_label, self.lbl_tcp, self.model_label, self.camera_bar):
            widget.raise_()

    def set_source(self, source):
        self.source = source
        self.source_label.setText(source)

    def reset_camera(self):
        self._camera_auto_fit = True
        self.view.opts['center'] = QtGui.QVector3D(0.23, 0, 0.52)
        self.view.opts['fov'] = 38
        self.view.setCameraPosition(elevation=12, azimuth=-65)
        self._fit_distance()

    def _fit_distance(self):
        # GLViewWidget's FOV is horizontal; preserve the visible vertical span
        # when the wide workspace shrinks on a 1280×800 operator display.
        aspect = max(1, self.view.width()) / max(1, self.view.height())
        distance = max(2.5, 1.72 * aspect / (2 * np.tan(np.radians(19))))
        self.view.setCameraPosition(distance=distance)

    def front_camera(self):
        self.reset_camera()
        self.view.setCameraPosition(elevation=5, azimuth=90)

    def top_camera(self):
        self.reset_camera()
        self.view.setCameraPosition(elevation=90, azimuth=90)

    def side_camera(self):
        self.reset_camera()
        self.view.setCameraPosition(elevation=5, azimuth=0)

    def clear_trail(self):
        self._trail_points = []
        self.trail_item.setData(pos=np.empty((0, 3), dtype=np.float32))

    def update_joints(self, angles_deg, record_trail=False, force=False):
        angles = finite_vector(angles_deg, 6, 'Joint angles')
        transforms, position, rpy = forward_kinematics_transforms(angles)
        if record_trail:
            tcp_m = np.asarray(transforms[-1], dtype=np.float32)[:3, 3]
            if not self._trail_points or np.linalg.norm(tcp_m - self._trail_points[-1]) > 0.002:
                self._trail_points.append(tcp_m)
                if len(self._trail_points) > 2000:
                    self._trail_points.pop(0)
                self.trail_item.setData(pos=np.asarray(self._trail_points, dtype=np.float32))
        if not force and self._last_angles is not None and np.array_equal(angles, self._last_angles):
            return
        self._last_angles = angles.copy()
        visual_transforms = cad_visual_transforms(angles)
        for item, transform in zip(self.mesh_items, visual_transforms):
            if item is not None:
                item.setTransform(QtGui.QMatrix4x4(*np.asarray(transform).ravel().tolist()))
        self.tcp_axes.setTransform(QtGui.QMatrix4x4(*np.asarray(transforms[-1]).ravel().tolist()))
        self.lbl_tcp.setText('TCP  ' + '   '.join(f'{name} {value:+.1f}' for name, value in zip(('X', 'Y', 'Z'), position))
                             + ' mm\n' + '       '.join(f'{name} {value:+.1f}°' for name, value in zip(('R', 'P', 'Y'), rpy)))

    def _render(self):
        if self.isVisible():
            self.view.update()
