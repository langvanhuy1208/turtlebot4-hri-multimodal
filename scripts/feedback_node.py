#!/usr/bin/env python3
"""Report HRI and safety events in the terminal."""
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Feedback(Node):
    def __init__(self):
        super().__init__('hri_feedback')
        self.last = {}
        self.last_safety = None
        self.camera_person = False
        self.create_subscription(String, '/hri/status', self.status, 20)
        self.create_subscription(String, '/hri/safety', self.safety, 20)
        self.create_subscription(String, '/perception/people', self.people, 20)
        self.get_logger().info('Phản hồi TurtleBot 4 hiển thị tại terminal.')

    def report(self, text, *, warning=False):
        now = time.monotonic()
        if not text or now - self.last.get(text, -1e9) < 10:
            return
        self.last[text] = now
        if len(self.last) > 100:
            self.last = {text: now}
        logger = self.get_logger()
        (logger.warning if warning else logger.info)(text)

    def status(self, msg):
        try:
            event = json.loads(msg.data)
            state = event['state']
        except (ValueError, KeyError, TypeError):
            return
        if state in ('arrived', 'clarify', 'conflict', 'saved', 'awaiting_save_confirmation',
                     'save_expired', 'waiting_safety', 'paused_safety', 'resuming'):
            self.report(event.get('prompt') or event.get('reason'))
        elif state == 'accepted':
            self.report('Đã nhận lệnh: ' + event.get('text', 'điều hướng'))
        elif state == 'navigating':
            self.report('Đang đi đến ' + event.get('destination', event.get('region', '')))
        elif state == 'cancelled':
            self.report(event.get('prompt') or 'Đã hủy hành trình.')
        elif state in ('save_failed', 'failed', 'rejected', 'decision_rejected'):
            self.report(event.get('reason') or event.get('prompt'), warning=True)

    def safety(self, msg):
        try:
            event = json.loads(msg.data)
            state = event['state']
        except (ValueError, KeyError, TypeError):
            return
        message = {
            'person_warning': 'Có người ở gần. Robot giảm tốc.',
            'person_stop': 'Người ở quá gần. Robot dừng.',
            'obstacle_stop': 'Có vật cản quá gần. Robot dừng.',
            'sensor_stale': 'Chưa đủ dữ liệu cảm biến. Robot chờ.',
        }.get(state)
        if state != self.last_safety and message:
            field = 'nearest_person_m' if state.startswith('person_') else 'nearest_obstacle_m'
            distance = event.get(field)
            detail = f' Khoảng cách: {distance:.2f} m.' if isinstance(distance, (int, float)) else ''
            self.get_logger().warning(message + detail)
        self.last_safety = state

    def people(self, msg):
        try:
            event = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(event, dict) or event.get('source') != 'rgb_yolo_lidar':
            return
        detected = event.get('person_detected') is True
        if detected and not self.camera_person:
            self.get_logger().warning('Camera phát hiện người.')
        self.camera_person = detected


def main():
    rclpy.init()
    node = Feedback()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
