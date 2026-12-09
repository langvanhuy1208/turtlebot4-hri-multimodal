#!/usr/bin/env python3
"""Show changes in the safety state in the operator's terminal."""
import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class SafetyTerminal(Node):
    def __init__(self):
        super().__init__('safety_terminal');self.last=None
        self.create_subscription(String,'/hri/safety',self.status,10)

    def status(self,msg):
        try:
            data=json.loads(msg.data);state=data['state']
            if state==self.last:return
            self.last=state
            if state=='person_stop':
                distance=data.get('nearest_person_m')
                value=f'{distance:.2f} m' if isinstance(distance,(int,float)) else 'không rõ'
                print(f'CẢNH BÁO: Có người cách {value}; robot dừng.',flush=True)
            elif state=='obstacle_stop':print('CẢNH BÁO: Vật cản quá gần; robot dừng.',flush=True)
            elif state=='sensor_stale':print('CẢNH BÁO: Thiếu dữ liệu cảm biến; robot dừng.',flush=True)
        except (ValueError,KeyError,TypeError):pass


def main():
    rclpy.init();node=SafetyTerminal()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
