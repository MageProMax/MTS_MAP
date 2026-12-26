"""Keep manual static regions; replace ALL simulator entities with visual ones."""
import json
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from .core import compose_scene


class VisualSceneBridge(Node):
    def __init__(self):
        super().__init__('visual_scene_bridge')
        self.map_id = self.declare_parameter('map_id', 'custom_room_v1').value
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.output = self.create_publisher(String, '/semantic_scene/current', qos)
        self.status = self.create_publisher(String, '/semantic_scene/status', qos)
        self.truth, self.vision = None, None
        self.last_now = self.get_clock().now().nanoseconds/1e9
        self.create_subscription(String, '/semantic_sim/ground_truth', self.on_truth, qos)
        self.create_subscription(String, '/semantic_vision/observations', self.on_vision, qos)
        self.create_timer(.2, self.tick)

    def receive(self, msg, field):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict) or len(msg.data) > 2000000:
                raise ValueError('invalid snapshot')
            setattr(self, field, data)
        except (ValueError, TypeError):
            setattr(self, field, None)

    def on_truth(self, msg):
        self.receive(msg, 'truth')

    def on_vision(self, msg):
        self.receive(msg, 'vision')

    def tick(self):
        now = self.get_clock().now().nanoseconds/1e9
        if now < self.last_now:
            self.truth, self.vision = None, None
        self.last_now = now
        try:
            if self.truth is None:
                raise ValueError('waiting for aligned manual region source')
            scene = compose_scene(self.truth, self.vision, self.map_id, now)
            self.output.publish(String(data=json.dumps(scene, ensure_ascii=False, allow_nan=False)))
            status = dict(state='ok', vision_status=scene['vision_status'],
                          regions=len(scene['regions']), entities=len(scene['entities']))
        except (ValueError, KeyError, TypeError) as exc:
            status = dict(state='unavailable', reason=str(exc))
        self.status.publish(String(data=json.dumps(status, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = VisualSceneBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
