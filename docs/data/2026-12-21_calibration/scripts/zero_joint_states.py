import sys, xml.etree.ElementTree as ET, rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
names=[j.get('name') for j in ET.parse(sys.argv[1]).getroot().findall('joint') if j.get('type') not in ('fixed',None)]
class P(Node):
    def __init__(s):
        super().__init__('zero_joint_states'); s.pub=s.create_publisher(JointState,'joint_states',10); s.create_timer(0.1,s.tick)
    def tick(s):
        m=JointState(); m.header.stamp=s.get_clock().now().to_msg(); m.name=names; m.position=[0.0]*len(names); s.pub.publish(m)
rclpy.init(); print("publishing zeros for",names,flush=True); rclpy.spin(P())
