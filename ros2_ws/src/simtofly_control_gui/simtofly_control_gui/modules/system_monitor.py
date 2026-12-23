from PyQt5.QtWidgets import QWidget,QVBoxLayout,QPlainTextEdit,QPushButton
class SystemMonitorModule(QWidget):
    """Central log console for independent modules."""
    def __init__(self,parent=None):
        super().__init__(parent); v=QVBoxLayout(self); self.view=QPlainTextEdit(); self.view.setReadOnly(True); self.view.setMaximumBlockCount(3000); v.addWidget(self.view); clear=QPushButton("CLEAR DISPLAY"); clear.clicked.connect(self.view.clear); v.addWidget(clear)
    def append(self,message):self.view.appendPlainText(message)
