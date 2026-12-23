import math
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64
from .config import VELOCITY_TOPIC
class ControlNode(Node):
    def __init__(self):
        super().__init__("simtofly_control_gui")
        self.velocity_pub=self.create_publisher(Twist,VELOCITY_TOPIC,10)
        self.gimbal_pubs={a:self.create_publisher(Float64,f"/gimbal/cmd_{a}",10) for a in ("roll","pitch","yaw")}
    def velocity(self,f,r,u,y):
        m=Twist(); m.linear.x=float(f); m.linear.y=float(r); m.linear.z=float(u); m.angular.z=float(y); self.velocity_pub.publish(m)
    def gimbal(self,axis,degrees):
        m=Float64(); m.data=math.radians(float(degrees)); self.gimbal_pubs[axis].publish(m)
