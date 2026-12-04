"""Explicit opt-in wheels-up bench-test publisher for fleet_bridge inputs.

[UNSAFE_BENCH_ONLY] Strictly for isolated wheels-up communication tests when a
chassis lacks a real BMS or hardware e-stop relay node. NEVER auto-started and
NEVER valid for floor operation or production safety.
"""

import argparse
import json
import sys


VALID_ESTOPS = ('NONE', 'AUTOACK', 'MANUAL', 'REMOTE')


def build_parser():
    parser = argparse.ArgumentParser(
        description=(
            'Wheels-up bench-test publisher for battery_state and fleet/safety_state. '
            'Requires --i-confirm-wheels-up-bench-test.'
        )
    )
    parser.add_argument(
        '--i-confirm-wheels-up-bench-test',
        action='store_true',
        dest='confirmed',
        help='Mandatory acknowledgement that robot wheels are off the ground or physically blocked.',
    )
    parser.add_argument('--namespace', default='', help='Optional ROS namespace prefix (e.g. agv01).')
    parser.add_argument('--rate', type=float, default=2.0, help='Publish rate in Hz (default: 2.0).')
    parser.add_argument(
        '--battery-percent',
        type=float,
        default=80.0,
        help='Battery percentage 0..100 (default: 80.0).',
    )
    parser.add_argument('--charging', action='store_true', help='Report POWER_SUPPLY_STATUS_CHARGING.')
    parser.add_argument(
        '--estop',
        choices=VALID_ESTOPS,
        default='NONE',
        help='Reported eStop enum (default: NONE).',
    )
    parser.add_argument(
        '--field-violation',
        action='store_true',
        help='Report safety fieldViolation=true.',
    )
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_known_args(argv)[0]
    if not args.confirmed:
        sys.stderr.write(
            'REFUSED [UNSAFE_BENCH_ONLY]: Pass --i-confirm-wheels-up-bench-test to run '
            'bench_inputs_publisher.\n'
            'This tool supplies bench-test battery_state and fleet/safety_state ONLY for '
            'wheels-up bench communication checks — NEVER for floor or production safety.\n'
        )
        sys.exit(2)

    if not (0.0 <= args.battery_percent <= 100.0):
        sys.stderr.write('ERROR: --battery-percent must be between 0 and 100.\n')
        sys.exit(2)
    if args.rate <= 0.0:
        sys.stderr.write('ERROR: --rate must be > 0.\n')
        sys.exit(2)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import BatteryState
    from std_msgs.msg import Bool, String

    rclpy.init(args=argv)
    ns = args.namespace.strip('/')
    prefix = f'/{ns}/' if ns else '/'
    node = Node('bench_inputs_publisher', namespace=ns or None)

    sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
    flag_qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )

    battery_pub = node.create_publisher(BatteryState, f'{prefix}battery_state', sensor_qos)
    safety_pub = node.create_publisher(String, f'{prefix}fleet/safety_state', sensor_qos)
    active_pub = node.create_publisher(Bool, '/agv/bench_inputs_active', flag_qos)

    node.get_logger().warn(
        '[BENCH TEST ONLY — NOT FOR FLOOR OR PRODUCTION SAFETY] '
        f'Publishing bench battery_state ({args.battery_percent:.1f}%%) & '
        f'fleet/safety_state (eStop={args.estop}, fieldViolation={bool(args.field_violation)}) '
        f'under {prefix} at {args.rate:.2f} Hz.'
    )

    def tick():
        now = node.get_clock().now().to_msg()
        bat = BatteryState()
        bat.header.stamp = now
        bat.present = True
        bat.percentage = float(args.battery_percent) / 100.0
        bat.power_supply_status = (
            BatteryState.POWER_SUPPLY_STATUS_CHARGING
            if args.charging
            else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        )
        battery_pub.publish(bat)

        safety = String()
        safety.data = json.dumps(
            {
                'eStop': args.estop,
                'fieldViolation': bool(args.field_violation),
                'source': 'UNSAFE_BENCH_ONLY',
            },
            ensure_ascii=True,
        )
        safety_pub.publish(safety)

        flag = Bool()
        flag.data = True
        active_pub.publish(flag)

    timer = node.create_timer(1.0 / float(args.rate), tick)
    tick()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_timer(timer)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
