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
        text = msg.data.lower()

        if any(keyword in text for keyword in ['sort', 'sort out', 'clean up']):
            color = self.extract_target_color(text)
            self.start_sort(color)
            return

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
        goal.target_color = [target_color] * len(candidates)

        self.action_client.send_goal_async(goal)
        self.get_logger().info(f'Sent pick goal for {target_color} with {len(candidates)} candidate(s)')

    def gather_all_candidates(self):
        now = time.time()
        xs, ys, zs, colors = [], [], [], []
        for color, candidates in self.latest_positions.items():
            candidates[:] = [(p, t) for p, t in candidates if now - t < 0.5]
            for point, _ in candidates:
                xs.append(point[0])
                ys.append(point[1])
                zs.append(point[2])
                colors.append(color)
        return xs, ys, zs, colors

    def gather_color_candidates(self, color):
        now = time.time()
        candidates = self.latest_positions.get(color, [])
        candidates[:] = [(p, t) for p, t in candidates if now - t < 0.5]
        xs = [p[0] for p, t in candidates]
        ys = [p[1] for p, t in candidates]
        zs = [p[2] for p, t in candidates]
        colors = [color] * len(candidates)
        return xs, ys, zs, colors

    def start_sort(self, color=None):
        if color:
            xs, ys, zs, colors = self.gather_color_candidates(color)
        else:
            xs, ys, zs, colors = self.gather_all_candidates()

        if not xs:
            self.get_logger().info('Sort complete - no blocks detected')
            return

        goal = ArduinobotTask.Goal()
        goal.task_number = 3
        goal.target_x = xs
        goal.target_y = ys
        goal.target_z = zs
        goal.target_color = colors

        send_future = self.action_client.send_goal_async(goal)
        send_future.add_done_callback(lambda future: self.on_sort_goal_sent(future, color))

    def on_sort_goal_sent(self, future, color=None):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Sort step rejected')
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda future: self.on_sort_step_done(future, color))

    def on_sort_step_done(self, future, color=None):
        result = future.result().result
        if not result.success:
            self.get_logger().info('Sort step failed, stopping')
            return
        self.start_sort(color)


def main(args=None):
    rclpy.init(args=args)
    node = CommandInterpreter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
