#!/usr/bin/env python3
import rclpy
import time
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String
from arduinobot_msgs.action import ArduinobotTask


class CommandInterpreter(Node):
    def __init__(self):
        super().__init__('command_interpreter')

        self.latest_positions = {}
        self.last_color = None

        self.create_subscription(
            PointStamped, '/detected_objects/red', self.make_position_callback('red'), 10)
        self.create_subscription(
            PointStamped, '/detected_objects/blue', self.make_position_callback('blue'), 10)
        self.create_subscription(
            PointStamped, '/detected_objects/green', self.make_position_callback('green'), 10)
        self.create_subscription(
            PointStamped, '/detected_objects/yellow', self.make_position_callback('yellow'), 10)
        self.create_subscription(String, '/voice_command', self.command_callback, 10)

        self.action_client = ActionClient(self, ArduinobotTask, 'task_server')
        self.action_client.wait_for_server()

    def make_position_callback(self, color):
        def callback(msg):
            new_point = (msg.point.x, msg.point.y, msg.point.z)
            now = time.time()
            candidates = self.latest_positions.setdefault(color, [])
            merge_threshold = 0.03
            stale_timeout = 0.5

            candidates[:] = [(p, t) for p, t in candidates if now - t < stale_timeout]

            for i, (existing, _) in enumerate(candidates):
                dx = new_point[0] - existing[0]
                dy = new_point[1] - existing[1]
                dz = new_point[2] - existing[2]
                if (dx * dx + dy * dy + dz * dz) ** 0.5 < merge_threshold:
                    candidates[i] = (new_point, now)
                    return

            candidates.append((new_point, now))
        return callback

    def extract_target_color(self, text):
        text = text.lower()

        color_keywords = {
            'red': ['red', 'crimson'],
            'blue': ['blue', 'navy', 'azure'],
            'green': ['green', 'emerald'],
            'yellow': ['yellow', 'gold']
        }

        for color, keywords in color_keywords.items():
            for keyword in keywords:
                if keyword in text:
                    return color

        if 'it' in text.split() or 'that one' in text:
            return self.last_color

        return None

    def command_callback(self, msg):
        target_color = self.extract_target_color(msg.data)

        if target_color is None:
            self.get_logger().info('No known color found in command')
            return

        self.last_color = target_color

        if target_color not in self.latest_positions:
            self.get_logger().info(f'No detection yet for {target_color}')
            return

        candidates = self.latest_positions[target_color]
        candidates[:] = [(p, t) for p, t in candidates if time.time() - t < 0.5]

        if not candidates:
            self.get_logger().info(f'No recent detection for {target_color}')
            return

        goal = ArduinobotTask.Goal()
        goal.task_number = 3
        goal.target_x = [p[0] for p, t in candidates]
        goal.target_y = [p[1] for p, t in candidates]
        goal.target_z = [p[2] for p, t in candidates]
        goal.target_color = target_color

        self.action_client.send_goal_async(goal)
        self.get_logger().info(f'Sent pick goal for {target_color} with {len(candidates)} candidate(s)')

def main(args=None):
    rclpy.init(args=args)
    node = CommandInterpreter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
