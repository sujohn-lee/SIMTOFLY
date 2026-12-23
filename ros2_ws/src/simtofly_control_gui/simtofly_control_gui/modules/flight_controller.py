import math
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QWidget,QLabel,QPushButton,QDoubleSpinBox,QVBoxLayout,QHBoxLayout,QGridLayout,QGroupBox
class FlightControllerModule(QWidget):
    """Hold-to-move velocity controller; idle publishes no periodic setpoints."""
    def __init__(self,node,parent=None):
        super().__init__(parent); self.node=node; self.direction=None; v=QVBoxLayout(self)
        warning=QLabel("Use the appropriate ArduPilot mode (normally GUIDED for MAVROS velocity control). This module does not arm, take off or land."); warning.setWordWrap(True); warning.setStyleSheet("background:#fff0cf;padding:8px;"); v.addWidget(warning)
        box=QGroupBox("VELOCITY SETTINGS"); g=QGridLayout(box); g.addWidget(QLabel("Translation speed"),0,0); self.speed=QDoubleSpinBox(); self.speed.setRange(.1,3); self.speed.setSingleStep(.1); self.speed.setValue(.5); self.speed.setSuffix(" m/s"); g.addWidget(self.speed,0,1); g.addWidget(QLabel("Yaw rate"),1,0); self.yaw=QDoubleSpinBox(); self.yaw.setRange(5,90); self.yaw.setSingleStep(5); self.yaw.setValue(20); self.yaw.setSuffix(" deg/s"); g.addWidget(self.yaw,1,1); v.addWidget(box)
        move=QGroupBox("HOLD A BUTTON TO MOVE — RELEASE TO STOP"); grid=QGridLayout(move)
        for text,r,c,d in [("FORWARD",0,1,(1,0,0,0)),("LEFT",1,0,(0,1,0,0)),("RIGHT",1,2,(0,-1,0,0)),("BACKWARD",2,1,(-1,0,0,0)),("UP",0,3,(0,0,1,0)),("DOWN",2,3,(0,0,-1,0))]: self._button(grid,text,r,c,d)
        stop=QPushButton("STOP"); stop.clicked.connect(self.stop); grid.addWidget(stop,1,1); v.addWidget(move)
        yawbox=QGroupBox("YAW ROTATION"); row=QHBoxLayout(yawbox); self._button(row,"YAW LEFT",None,None,(0,0,0,1)); self._button(row,"YAW RIGHT",None,None,(0,0,0,-1)); v.addWidget(yawbox)
        self.status=QLabel("IDLE — no velocity messages"); self.status.setAlignment(Qt.AlignCenter); v.addWidget(self.status); v.addStretch()
    def _button(self,layout,text,r,c,d):
        b=QPushButton(text); b.setMinimumSize(112,48); b.setFocusPolicy(Qt.NoFocus); b.setAutoRepeat(False); b.pressed.connect(lambda direction=d:self.start(direction)); b.released.connect(self.stop); layout.addWidget(b,r,c) if isinstance(layout,QGridLayout) else layout.addWidget(b)
    def start(self,d): self.direction=d; self.status.setText("MOVING — 20 Hz")
    def stop(self):
        was=self.direction is not None; self.direction=None
        if was: self.node.velocity(0,0,0,0)
        self.status.setText("STOPPED — velocity topic silent")
    def publish_tick(self):
        if self.direction is None:return
        f,r,u,y=self.direction; s=self.speed.value(); self.node.velocity(f*s,r*s,u*s,y*math.radians(self.yaw.value()))
    def shutdown(self): self.stop()
