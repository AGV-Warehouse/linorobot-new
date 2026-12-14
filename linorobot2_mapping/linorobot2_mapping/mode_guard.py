"""Control-mode and TF ownership guard for linorobot2_mapping.

Publishes the standard mode contract on `/agv/control_mode` and refuses to run
while `fleet_bridge`, `amcl`, or `map_server` is active so two owners never
collide on `map -> odom` TF or `/cmd_vel`.
"""

import argparse
import json
import sys


MODE_CONTRACT = {
    'mode': 'mapping_slam',
    'safetyClass': 'UNSAFE_DIRECT',
    'owner': 'linorobot2_mapping',
    'cmdVelTopic': '/cmd_vel',
    'mapTopic': '/map',
    'mutuallyExclusiveWith': [
        'fleet_bridge',
        'linorobot2_fleet_bridge',
        'amcl',
        'map_server',
    ],
}


def find_conflicting_mapping_nodes(node_names):
    """Return active ROS node names that own SAFE_FLEET or localization TF."""
    conflicting_leaves = {
        'fleet_bridge',
        'linorobot2_fleet_bridge',
        'amcl',
        'map_server',
    }
    conflicts = []
    for name in node_names:
        leaf = str(name).rsplit('/', 1)[-1]
        if leaf in conflicting_leaves:
            conflicts.append(str(name))
    return conflicts


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description='Mutual-exclusion guard for linorobot2_mapping (SLAM + auto-explore).'
    )
    parser.add_argument(
        '--force',
        action='store_true',
        help='Override active bridge/AMCL conflict detection (not recommended).',
    )
    parser.add_argument(
        '--no-contract',
        action='store_true',
        help='Do not publish /agv/control_mode (the robot\'s agv_mode_manager owns it).',
    )
    parser.add_argument(
        '--check-interval',
        type=float,
        default=2.0,
        help='Seconds between ROS graph conflict checks (default: 2.0).',
    )
    return parser.parse_known_args(argv)[0]


def main(argv=None):
    args = parse_args(argv)
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init(args=argv)
    node = Node('mapping_mode_guard')
    qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )
    # One publisher on the latched topic: a second one re-sent every 2 s would
    # overwrite agv_mode_manager's "switching" status mid-switch.
    pub = None if args.no_contract else node.create_publisher(String, '/agv/control_mode', qos)

    def check_graph():
        names = [
            f'{ns.rstrip("/")}/{name}' if ns != '/' else f'/{name}'
            for name, ns in node.get_node_names_and_namespaces()
        ]
        conflicts = find_conflicting_mapping_nodes(names)
        if conflicts and not args.force:
            node.get_logger().fatal(
                'MUTUAL EXCLUSION VIOLATION: %s active. '
                'Stop agv-navigation / fleet_bridge / AMCL before launching linorobot2_mapping.'
                % ', '.join(conflicts)
            )
            return False
        if pub is not None:
            msg = String()
            msg.data = json.dumps(MODE_CONTRACT, ensure_ascii=True)
            pub.publish(msg)
        return True

    node.get_logger().warn(
        '[UNSAFE_DIRECT] Mapping + autonomous frontier exploration mode active.'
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
