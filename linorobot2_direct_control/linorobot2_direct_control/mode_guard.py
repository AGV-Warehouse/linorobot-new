"""Control-mode guard for UNSAFE_DIRECT rosbridge teleoperation.

Publishes the standard mode contract on `/agv/control_mode` and refuses to run
while `fleet_bridge` is active in the ROS graph so two control owners never
compete over `/cmd_vel`.
"""

import argparse
import json
import sys


MODE_CONTRACT = {
    'mode': 'direct_rosbridge',
    'safetyClass': 'UNSAFE_DIRECT',
    'owner': 'linorobot2_direct_control',
    'cmdVelTopic': '/cmd_vel',
    'mutuallyExclusiveWith': ['fleet_bridge', 'linorobot2_fleet_bridge'],
}


def find_conflicting_fleet_nodes(node_names):
    """Return any active ROS node names that belong to SAFE_FLEET bridge ownership."""
    conflicts = []
    for name in node_names:
        leaf = str(name).rsplit('/', 1)[-1]
        if leaf in ('fleet_bridge', 'linorobot2_fleet_bridge'):
            conflicts.append(str(name))
    return conflicts


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description='UNSAFE_DIRECT rosbridge mode guard (mutually exclusive with fleet_bridge).'
    )
    parser.add_argument(
        '--force',
        action='store_true',
        help='Override active fleet_bridge detection (NOT recommended unless bridge is verified dead).',
    )
    parser.add_argument(
        '--check-interval',
        type=float,
        default=2.0,
        help='Seconds between ROS graph mutual-exclusion checks (default: 2.0).',
    )
    return parser.parse_known_args(argv)[0]


def main(argv=None):
    args = parse_args(argv)
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init(args=argv)
    node = Node('direct_control_mode_guard')
    qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )
    pub = node.create_publisher(String, '/agv/control_mode', qos)

    def publish_contract():
        msg = String()
        msg.data = json.dumps(MODE_CONTRACT, ensure_ascii=True)
        pub.publish(msg)

    def check_graph():
        names = [
            f'{ns.rstrip("/")}/{name}' if ns != '/' else f'/{name}'
            for name, ns in node.get_node_names_and_namespaces()
        ]
        conflicts = find_conflicting_fleet_nodes(names)
        if conflicts and not args.force:
            node.get_logger().fatal(
                'MUTUAL EXCLUSION VIOLATION: fleet_bridge is active (%s). '
                'Stop linorobot2_fleet_bridge before running UNSAFE_DIRECT rosbridge control.'
                % ', '.join(conflicts)
            )
            return False
        publish_contract()
        return True

    node.get_logger().warn(
        '[UNSAFE_DIRECT] Direct rosbridge control mode active; '
        'operator browser publishes /cmd_vel directly and bypasses openTCS traffic locks.'
    )

    exit_code = 0
    try:
        if not check_graph():
            exit_code = 2
        else:
            def _timer_cb():
                if not check_graph():
                    raise SystemExit(2)

            node.create_timer(max(0.5, float(args.check_interval)), _timer_cb)
            rclpy.spin(node)
    except SystemExit as exc:
        exit_code = int(exc.code) if isinstance(exc.code, int) else 2
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
