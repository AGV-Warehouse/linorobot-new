#!/usr/bin/env python3
# TEST STUB, NOT A SAFETY DEVICE. The fleet bridge refuses to go ONLINE or
# accept orders without battery_state and fleet/safety_state. This robot has
# no battery monitor and no e-stop, so this node publishes FIXED values:
# battery 80 %, eStop NONE, no field violation. Replace with real inputs
# before real commissioning. At boot it only runs when /etc/agv/fleet.env sets
# AGV_FLEET_TEST_INPUTS=1 (agv-start.sh fleet). By hand: python3 <this file>.
import json

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String


class TestInputs(Node):
    def __init__(self):
        super().__init__('fleet_test_inputs')
        self.batt = self.create_publisher(BatteryState, 'battery_state', 10)
        self.safety = self.create_publisher(String, 'fleet/safety_state', 10)
        self.create_timer(0.2, self.tick)  # bridge drops inputs older than 2 s
        self.get_logger().warn('Publishing FAKE battery (80 %) and safety (no e-stop) for fleet testing')

    def tick(self):
        b = BatteryState()
        b.header.stamp = self.get_clock().now().to_msg()
        b.present = True
        b.percentage = 0.8
        b.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        self.batt.publish(b)
        self.safety.publish(String(data=json.dumps({'eStop': 'NONE', 'fieldViolation': False})))


rclpy.init()
rclpy.spin(TestInputs())
