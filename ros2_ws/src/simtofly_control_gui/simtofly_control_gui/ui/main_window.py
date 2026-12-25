from PyQt5.QtCore import Qt,QTimer
from PyQt5.QtWidgets import QWidget,QLabel,QVBoxLayout,QTabWidget,QHBoxLayout,QPushButton,QMessageBox
import rclpy
from ..core.config import APP_VERSION
from ..core.process_manager import ProcessManager
from ..modules.communication import CommunicationModule
from ..modules.flight_controller import FlightControllerModule
from ..modules.gimbal_system import GimbalSystemModule
from ..modules.simulation import SimulationModule
from ..modules.vision import VisionModule
from ..modules.system_monitor import SystemMonitorModule
class MainWindow(QWidget):
    """Composition root: assembles independent feature modules into tabs."""
    def __init__(self,node):
        super().__init__(); 
        self.node=node; 
        self.setWindowTitle(f"SIMTOFLY V{APP_VERSION} — Modular Control Station"); self.setMinimumSize(1120,820)
        self.monitor=SystemMonitorModule(); 
        self.manager=ProcessManager(self.monitor.append); 
        self.communication=CommunicationModule(); 
        self.flight=FlightControllerModule(node); 
        self.gimbal=GimbalSystemModule(node); 
        self.simulation=SimulationModule(self.manager,self.communication); 
        self.vision=VisionModule(self.manager)
        
        integration=QWidget(); iv=QVBoxLayout(integration); iv.addWidget(self.communication); iv.addWidget(self.simulation); iv.addWidget(self.vision); iv.addStretch()
        root=QVBoxLayout(self)
        header=QHBoxLayout()
        title=QLabel("SIMTOFLY V6.0 — MODULAR INTEGRATED CONTROL STATION")
        title.setAlignment(Qt.AlignCenter)
        title.setStyleSheet("font-size:22px;font-weight:bold;padding:10px;")
        header.addWidget(title,1)
        self.stop_all_button=QPushButton("STOP ALL SERVICES")
        self.stop_all_button.setToolTip("Stop process groups launched and tracked by this GUI. Unmanaged ROS/Gazebo processes are left untouched.")
        self.stop_all_button.setMinimumHeight(38)
        self.stop_all_button.setStyleSheet("QPushButton{background:#b3261e;color:white;font-weight:bold;padding:8px 14px;border-radius:5px;} QPushButton:hover{background:#8f1d18;}")
        self.stop_all_button.clicked.connect(self._confirm_stop_all)
        header.addWidget(self.stop_all_button)
        root.addLayout(header)
        self.status=QLabel("ROS 2 active | simulation services stopped"); self.status.setAlignment(Qt.AlignCenter); self.status.setStyleSheet("padding:8px;background:#e8f2ff;color:#17436b;"); root.addWidget(self.status)
        tabs=QTabWidget(); tabs.addTab(self.flight,"FLIGHT CONTROLLER"); tabs.addTab(self.gimbal,"GIMBAL SYSTEM"); tabs.addTab(integration,"INTEGRATION SERVICES"); tabs.addTab(self.monitor,"SYSTEM MONITOR"); root.addWidget(tabs)
        self.timer=QTimer(self); self.timer.timeout.connect(self._tick); self.timer.start(50); self.process_timer=QTimer(self); self.process_timer.timeout.connect(self._refresh); self.process_timer.start(500)
    def _confirm_stop_all(self):
        answer=QMessageBox.question(self,"Stop all services",
            "This will stop only SIMTOFLY process groups started by this GUI (including its Gazebo, SITL, MAVROS and bridge children). Unmanaged ROS/Gazebo processes will not be touched. Continue?",
            QMessageBox.Yes|QMessageBox.No,QMessageBox.No)
        
        if answer == QMessageBox.Yes:
            self.stop_all_button.setEnabled(False)
            try:
                self.simulation.stream(False)
                self.manager.stop_all()
            finally:
                # Reset simulation status
                self.simulation.sitl_started = False
                self.simulation.refresh()

                self.stop_all_button.setEnabled(True)

            self._refresh()

    def _tick(self):rclpy.spin_once(self.node,timeout_sec=0.0); self.flight.publish_tick()
    def _refresh(self):
        self.manager.refresh(); self.vision.refresh(); self.simulation.refresh(); active=[k for k in self.manager.processes if self.manager.running(k)]; self.status.setText("Active services: "+(", ".join(active) if active else "none started by this GUI"))
    def closeEvent(self,event):self.timer.stop(); self.process_timer.stop(); self.flight.shutdown(); self.manager.stop_all(); event.accept()
