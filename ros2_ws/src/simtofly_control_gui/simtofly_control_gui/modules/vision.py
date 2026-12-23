from PyQt5.QtWidgets import QWidget,QLabel,QPushButton,QHBoxLayout,QVBoxLayout,QGroupBox
class VisionModule(QWidget):
    """Tower detector start/stop controls."""
    KEY="tower_detector"; COMMAND="ros2 launch simtofly_yolo_tower tower_detector.launch.py publish_all_classes:=true"
    def __init__(self,manager,parent=None):
        super().__init__(parent); self.manager=manager; box=QGroupBox("TOWER DETECTION"); row=QHBoxLayout(box); info=QLabel("simtofly_yolo_tower/tower_detector.launch.py — publish_all_classes:=true"); info.setWordWrap(True); row.addWidget(info,1)
        self.start_button=QPushButton("START TOWER DETECTOR"); self.start_button.clicked.connect(self.start); row.addWidget(self.start_button); self.stop_button=QPushButton("STOP TOWER DETECTOR"); self.stop_button.clicked.connect(self.stop); row.addWidget(self.stop_button); self.status=QLabel(); row.addWidget(self.status); layout=QVBoxLayout(self); layout.addWidget(box); self.refresh()
    def start(self):
        try:self.manager.start(self.KEY,self.COMMAND)
        except Exception as e:self.manager.log(f"[tower_detector] {e}")
        self.refresh()
    def stop(self):self.manager.stop(self.KEY); self.refresh()
    def refresh(self):
        running=self.manager.running(self.KEY); self.status.setText("RUNNING" if running else "STOPPED"); self.start_button.setEnabled(not running); self.stop_button.setEnabled(running)
