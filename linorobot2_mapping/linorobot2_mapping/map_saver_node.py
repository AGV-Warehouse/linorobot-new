"""On-robot SLAM map saver node for browser & CLI triggers."""

import json
import os
from pathlib import Path
import re
import subprocess


MAP_NAME_RE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$')


def sanitize_map_name(raw):
    """Validate and normalize a map basename without path traversal."""
    name = str(raw or '').strip()
    if not name or '..' in name or '/' in name or '\\' in name or not MAP_NAME_RE.fullmatch(name):
        raise ValueError(
            'Invalid map name: must match ^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$ without ".."'
        )
    return name


def main(argv=None):
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    class MapSaverNode(Node):
        def __init__(self):
            super().__init__('agv_map_saver')
            default_dir = os.path.expanduser('~/linorobot2_ws/src/linorobot-new/linorobot2_navigation/maps')
            self.declare_parameter('maps_dir', default_dir)
            self.declare_parameter('default_name', 'site_map_v1')
            self._result_pub = self.create_publisher(String, '/agv/save_map/result', 10)
            self.create_subscription(String, '/agv/save_map/request', self._on_request, 10)
            self.create_service(Trigger, '/agv/save_map', self._on_trigger)

        def _save(self, raw_name):
            try:
                name = sanitize_map_name(raw_name)
                maps_dir = Path(str(self.get_parameter('maps_dir').value)).expanduser().resolve()
                maps_dir.mkdir(parents=True, exist_ok=True)
                prefix = maps_dir / name
                proc = subprocess.run(
                    [
                        'ros2',
                        'run',
                        'nav2_map_server',
                        'map_saver_cli',
                        '-f',
                        str(prefix),
                        '--ros-args',
                        '-p',
                        'save_map_timeout:=10000.0',
                    ],
                    text=True,
                    capture_output=True,
                    timeout=20,
                )
                if proc.returncode != 0:
                    raise RuntimeError((proc.stderr or proc.stdout or 'map_saver_cli failed').strip())
                payload = {
                    'ok': True,
                    'mapName': name,
                    'yamlPath': str(prefix) + '.yaml',
                    'pgmPath': str(prefix) + '.pgm',
                    'error': None,
                }
            except Exception as exc:
                payload = {
                    'ok': False,
                    'mapName': str(raw_name or ''),
                    'yamlPath': None,
                    'pgmPath': None,
                    'error': str(exc),
                }
            msg = String()
            msg.data = json.dumps(payload, ensure_ascii=True)
            self._result_pub.publish(msg)
            return payload

        def _on_request(self, msg):
            self._save(msg.data)

        def _on_trigger(self, _req, resp):
            result = self._save(self.get_parameter('default_name').value)
            resp.success = bool(result['ok'])
            resp.message = result['yamlPath'] if result['ok'] else str(result['error'])
            return resp

    rclpy.init(args=argv)
    node = MapSaverNode()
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
