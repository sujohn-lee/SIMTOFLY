
import shlex
import subprocess

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (
    QWidget,
    QLabel,
    QPushButton,
    QSlider,
    QDoubleSpinBox,
    QVBoxLayout,
    QHBoxLayout,
    QGroupBox,
    QScrollArea,
    QSizePolicy,
)


from ..core.config import (
    GZ_SETUP,
    CAMERA_ZOOM_TOPIC,
    CAMERA_ZOOM_MAX,
)


class GimbalSystemModule(QWidget):
    """Three-axis gimbal control with integrated Gazebo camera zoom."""

    
    def __init__(self, node, parent=None):
        super().__init__(parent)

        self.node = node
        self.controls = {}

        self.zoom = 1.0
        self.direction = 0
        self._publishing = False

        self.zoom_timer = QTimer(self)
        self.zoom_timer.setInterval(100)
        self.zoom_timer.timeout.connect(self._hold_zoom_step)

        # Main layout
        outer_layout = QVBoxLayout(self)
        outer_layout.setContentsMargins(0, 0, 0, 0)

        # Scroll area
        self.scroll_area = QScrollArea()
        self.scroll_area.setWidgetResizable(True)
        self.scroll_area.setVerticalScrollBarPolicy(
            Qt.ScrollBarAsNeeded
        )
        self.scroll_area.setHorizontalScrollBarPolicy(
            Qt.ScrollBarAsNeeded
        )

        # Scrollable content
        content = QWidget()
        content.setMinimumWidth(0)

        v = QVBoxLayout(content)
        v.setContentsMargins(10, 10, 10, 10)
        v.setSpacing(10)

        title = QLabel("THREE AXIS GIMBAL CONTROL")
        title.setAlignment(Qt.AlignCenter)
        v.addWidget(title)

        # Existing gimbal controls
        for axis in ("roll", "pitch", "yaw"):
            self._axis(v, axis)

        reset = QPushButton("RESET ALL GIMBAL AXES")
        reset.clicked.connect(self.reset)
        v.addWidget(reset)

        v.addWidget(QLabel(
            "/gimbal/cmd_roll | "
            "/gimbal/cmd_pitch | "
            "/gimbal/cmd_yaw"
        ))

        # Camera zoom
        v.addWidget(self._create_camera_zoom())

        v.addStretch()

        # Attach content to scroll area
        self.scroll_area.setWidget(content)

        outer_layout.addWidget(self.scroll_area)


    # =====================================================
    # THREE AXIS GIMBAL CONTROL
    # =====================================================

    def _axis(self, layout, axis):

        box = QGroupBox(axis.upper())
        row = QVBoxLayout(box)

        label = QLabel("0.0°")
        label.setAlignment(Qt.AlignCenter)

        slider = QSlider(Qt.Horizontal)
        slider.setRange(-1800, 1800)

        spin = QDoubleSpinBox()
        spin.setRange(-180, 180)
        spin.setDecimals(1)
        spin.setSuffix(" °")

        center = QPushButton("CENTER")

        slider.valueChanged.connect(
            lambda n, a=axis: self._slider(a, n)
        )

        spin.valueChanged.connect(
            lambda n, a=axis: self._spin(a, n)
        )

        center.clicked.connect(
            lambda checked=False, a=axis: self.set_axis(a, 0)
        )

        controls = QHBoxLayout()
        controls.addWidget(spin)
        controls.addWidget(center)

        row.addWidget(label)
        row.addWidget(slider)
        row.addLayout(controls)

        layout.addWidget(box)

        self.controls[axis] = (label, slider, spin)

    def set_axis(self, a, d):

        label, slider, spin = self.controls[a]

        slider.blockSignals(True)
        spin.blockSignals(True)

        slider.setValue(round(d * 10))
        spin.setValue(d)

        slider.blockSignals(False)
        spin.blockSignals(False)

        self._publish(a, d)

    def _slider(self, a, n):

        d = n / 10

        self.controls[a][2].blockSignals(True)
        self.controls[a][2].setValue(d)
        self.controls[a][2].blockSignals(False)

        self._publish(a, d)

    def _spin(self, a, d):

        self.controls[a][1].blockSignals(True)
        self.controls[a][1].setValue(round(d * 10))
        self.controls[a][1].blockSignals(False)

        self._publish(a, d)

    def _publish(self, a, d):

        self.controls[a][0].setText(f"{d:.1f}°")
        # if a == "pitch":
        #     d = -d
        self.node.gimbal(a, d)

    def reset(self):

        for a in self.controls:
            self.set_axis(a, 0)

    # =====================================================
    # CAMERA ZOOM INTERFACE
    # =====================================================

    def _create_camera_zoom(self):

        group = QGroupBox("GAZEBO CAMERA ZOOM")
        layout = QVBoxLayout(group)

        # Zoom display
        self.zoom_label = QLabel("1.0×")
        self.zoom_label.setAlignment(Qt.AlignCenter)

        self.zoom_label.setStyleSheet(
            "font-size:28px;"
            "font-weight:bold;"
            "padding:8px;"
        )

        layout.addWidget(self.zoom_label)

        # Zoom slider
        self.zoom_slider = QSlider(Qt.Horizontal)

        self.zoom_slider.setRange(
            10,
            int(CAMERA_ZOOM_MAX * 10)
        )

        self.zoom_slider.setValue(10)

        self.zoom_slider.valueChanged.connect(
            self._zoom_slider_changed
        )

        layout.addWidget(self.zoom_slider)

        # Numeric zoom value
        value_row = QHBoxLayout()

        value_row.addWidget(QLabel("Zoom level:"))

        self.zoom_value = QDoubleSpinBox()

        self.zoom_value.setRange(
            1.0,
            CAMERA_ZOOM_MAX
        )

        self.zoom_value.setDecimals(1)
        self.zoom_value.setSingleStep(0.1)
        self.zoom_value.setSuffix(" ×")
        self.zoom_value.setValue(1.0)

        self.zoom_value.valueChanged.connect(
            self._zoom_spin_changed
        )

        value_row.addWidget(self.zoom_value)
        layout.addLayout(value_row)

        # Zoom buttons
        button_row = QHBoxLayout()

        self.zoom_out_button = QPushButton("− ZOOM OUT")
        self.zoom_in_button = QPushButton("+ ZOOM IN")
        # Zoom reset button
        self.zoom_reset_button = QPushButton("RESET ZOOM")
        
        self.zoom_out_button.setMinimumHeight(42)
        self.zoom_in_button.setMinimumHeight(42)

        self.zoom_reset_button.setMinimumHeight(38)

        self.zoom_out_button.pressed.connect(
            lambda: self._start_zoom_hold(-1)
        )

        self.zoom_out_button.released.connect(
            self._stop_zoom_hold
        )

        self.zoom_in_button.pressed.connect(
            lambda: self._start_zoom_hold(1)
        )

        self.zoom_in_button.released.connect(
            self._stop_zoom_hold
        )

        self.zoom_reset_button.clicked.connect(
            lambda: self._set_zoom(1.0)
        )   

        button_row.addWidget(self.zoom_out_button)
        button_row.addWidget(self.zoom_in_button)
        

        layout.addLayout(button_row)
        layout.addWidget(self.zoom_reset_button)
        # Zoom speed
        speed_row = QHBoxLayout()

        speed_row.addWidget(QLabel("Zoom speed:"))

        self.zoom_speed = QDoubleSpinBox()
        self.zoom_speed.setRange(0.5, 5.0)
        self.zoom_speed.setSingleStep(0.5)
        self.zoom_speed.setDecimals(1)
        self.zoom_speed.setSuffix(" ×/sec")
        self.zoom_speed.setValue(2.0)

        speed_row.addWidget(self.zoom_speed)

        layout.addLayout(speed_row)

        # Status
        self.zoom_status = QLabel("Gazebo zoom ready")
        self.zoom_status.setAlignment(Qt.AlignCenter)

        layout.addWidget(self.zoom_status)

        return group

    # =====================================================
    # CAMERA ZOOM CONTROL
    # =====================================================

    def _zoom_slider_changed(self, value):

        self._set_zoom(value / 10.0, update_slider=False)

    def _zoom_spin_changed(self, value):

        self._set_zoom(value)

    def _set_zoom(self, value, update_slider=True):

        value = max(
            1.0,
            min(CAMERA_ZOOM_MAX, float(value))
        )

        value = round(value, 1)

        self.zoom = value

        self.zoom_label.setText(f"{value:.1f}×")

        self.zoom_slider.blockSignals(True)
        self.zoom_value.blockSignals(True)

        if update_slider:
            self.zoom_slider.setValue(round(value * 10))

        self.zoom_value.setValue(value)

        self.zoom_slider.blockSignals(False)
        self.zoom_value.blockSignals(False)

        self._publish_zoom()

    def _publish_zoom(self):

        if self._publishing:
            return

        self._publishing = True

        payload = f"data: {self.zoom:.1f}"

        command = (
            f"source {shlex.quote(str(GZ_SETUP))} "
            ">/dev/null 2>&1 && "
            f"gz topic -t {shlex.quote(CAMERA_ZOOM_TOPIC)} "
            f"-m gz.msgs.Double "
            f"-p {shlex.quote(payload)}"
        )

        try:

            result = subprocess.run(
                ["bash", "-lc", command],
                capture_output=True,
                text=True,
                timeout=3
            )

            if result.returncode == 0:

                self.zoom_status.setText(
                    f"Zoom command sent: {self.zoom:.1f}×"
                )

            else:

                error = (
                    result.stderr.strip()
                    or "Gazebo command failed"
                )

                self.zoom_status.setText(error[-180:])

        except subprocess.TimeoutExpired:

            self.zoom_status.setText(
                "Gazebo zoom command timed out"
            )

        except Exception as exc:

            self.zoom_status.setText(
                f"Zoom error: {exc}"
            )

        finally:

            self._publishing = False

    # =====================================================
    # CONTINUOUS ZOOM
    # =====================================================

    def _start_zoom_hold(self, direction):

        self.direction = direction

        self._hold_zoom_step()

        if self.direction:
            self.zoom_timer.start()

    def _hold_zoom_step(self):

        if not self.direction:
            return

        increment = (
            self.zoom_speed.value()
            * (self.zoom_timer.interval() / 1000.0)
        )

        self._set_zoom(
            self.zoom + self.direction * increment
        )

        if (
            (
                self.direction > 0
                and self.zoom >= CAMERA_ZOOM_MAX
            )
            or
            (
                self.direction < 0
                and self.zoom <= 1.0
            )
        ):

            self._stop_zoom_hold()

    def _stop_zoom_hold(self):

        self.direction = 0
        self.zoom_timer.stop()

    # =====================================================
    # CLEANUP
    # =====================================================

    def closeEvent(self, event):

        self._stop_zoom_hold()

        super().closeEvent(event)
