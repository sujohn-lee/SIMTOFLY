import ipaddress
from PyQt5.QtWidgets import QWidget,QGroupBox,QGridLayout,QLabel,QLineEdit,QMessageBox
from ..core.config import DEFAULT_PC2_IP,DEFAULT_PC2_PORT
class CommunicationModule(QWidget):
    """PC2/QGC destination settings and validation."""
    def __init__(self,parent=None):
        super().__init__(parent); box=QGroupBox("PC2 / QGC MAVLINK OUTPUT"); g=QGridLayout(box)
        g.addWidget(QLabel("PC2 IP address"),0,0); 
        self.ip=QLineEdit(DEFAULT_PC2_IP); 
        g.addWidget(self.ip,0,1)
        g.addWidget(QLabel("UDP port"),1,0); 
        self.port=QLineEdit(DEFAULT_PC2_PORT); 
        self.port.setMaximumWidth(180); 
        g.addWidget(self.port,1,1)
        self.preview=QLabel(); self.preview.setWordWrap(True); g.addWidget(self.preview,2,0,1,2); self.ip.textChanged.connect(self.update_preview); self.port.textChanged.connect(self.update_preview)
        outer=QGridLayout(self); outer.addWidget(box,0,0); self.update_preview()
    def update_preview(self): self.preview.setText(f"SITL output: --out=udp:{self.ip.text().strip() or '<PC2_IP>'}:{self.port.text().strip() or '<PORT>'}")
    def output(self):
        try: ipaddress.IPv4Address(self.ip.text().strip())
        except ValueError: QMessageBox.warning(self,"Invalid PC2 IP","Enter a valid IPv4 address."); return None
        try:
            port=int(self.port.text().strip())
            if not 1<=port<=65535: raise ValueError
        except ValueError: QMessageBox.warning(self,"Invalid UDP port","Enter a UDP port from 1 to 65535."); return None
        return f"--out=udp:{self.ip.text().strip()}:{port}"
