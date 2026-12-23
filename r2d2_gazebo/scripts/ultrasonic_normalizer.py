#!/usr/bin/env python3
"""Adapt simulated ultrasonic Range messages to Nav2's variable range model."""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range


def normalize_range(msg, frame_id):
    """Preserve distance/angle and convert simulated no-hit values to max_range."""
    if not (
        math.isfinite(msg.min_range)
        and math.isfinite(msg.max_range)
        and 0.0 < msg.min_range < msg.max_range
        and math.isfinite(msg.field_of_view)
        and 0.0 < msg.field_of_view < math.pi
    ):
        return None
    if math.isnan(msg.range):
        return None
    # Jazzy ros_gz_bridge initializes a LaserScan-to-Range result to max+1.
    # Nav2 discards readings greater than max, so clamp those to max to clear.
    # A simulated too-close (-inf) return is conservatively marked at min.
    msg.range = min(msg.max_range, max(msg.min_range, msg.range))
    msg.radiation_type = Range.ULTRASOUND
    msg.header.frame_id = frame_id
    return msg


class UltrasonicNormalizer(Node):
    def __init__(self):
        super().__init__('ultrasonic_normalizer')
        self.publishers_by_side = {}
        self.range_subscriptions = []
        for side in ('left', 'right'):
            topic = f'/{side}_ultrasonic'
            self.publishers_by_side[side] = self.create_publisher(Range, topic, 10)
            self.range_subscriptions.append(self.create_subscription(
                Range, f'{topic}/raw',
                lambda msg, side=side: self.republish(msg, side),
                qos_profile_sensor_data,
            ))

    def republish(self, msg, side):
        normalized = normalize_range(msg, f'{side}_ultrasonic_link')
        if normalized is not None:
            self.publishers_by_side[side].publish(normalized)


def main():
    rclpy.init()
    node = UltrasonicNormalizer()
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
