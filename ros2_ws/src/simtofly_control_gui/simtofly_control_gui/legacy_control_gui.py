"""Legacy PyQt5 control station fallback."""
import sys,rclpy
from PyQt5.QtWidgets import QApplication
from .core.ros_node import ControlNode
from .ui.main_window import MainWindow
def main(args=None):
    rclpy.init(args=args); node=ControlNode(); app=QApplication(sys.argv); window=MainWindow(node); window.show()
    try: return app.exec_()
    finally:
        try: window.flight.shutdown(); window.manager.stop_all()
        except Exception: pass
        node.destroy_node(); rclpy.shutdown()
if __name__=="__main__": sys.exit(main())
