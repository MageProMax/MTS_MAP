import json
import os

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException
from .store import SemanticStore
from .qa import Clarification, validate_question, question_time, parse_question, answer_from_evidence


class MemoryNode(Node):
    def __init__(self):
        super().__init__('semantic_memory')
        path = self.declare_parameter('db_path', os.path.expanduser('~/.ros/rm_semantic_memory/semantic.sqlite3')).value
        max_age = self.declare_parameter('max_age_s', 2.0).value
        self.store = SemanticStore(path, max_age)
        self.last_now = None
        self.last_error = None
        self.received = 0
        self.truth = self.create_subscription(
            String, self.declare_parameter('scene_topic', '/semantic_sim/ground_truth').value, self.ingest,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.query_sub = self.create_subscription(String, '/semantic_memory/query', self.query, 10)
        self.ask_sub = self.create_subscription(String, '/semantic_memory/ask', self.ask, 10)
        self.answer_pub = self.create_publisher(String, '/semantic_memory/answer', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.result = self.create_publisher(String, '/semantic_memory/result', 10)
        self.status = self.create_publisher(String, '/semantic_memory/status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.timer = self.create_timer(1.0, self.publish_status)
        self.get_logger().info(f'Semantic memory ready: {path}, session={self.store.session}')

    def now(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if self.last_now is not None and now < self.last_now:
            self.store.new_session()
            self.received = 0
            self.get_logger().info(f'Simulation time reset; new session={self.store.session}')
        self.last_now = now
        return now

    def observer_position(self, now):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            stamp = tf.header.stamp.sec + tf.header.stamp.nanosec / 1e9
            if 0 <= now - stamp <= 1.0:
                return {'x': tf.transform.translation.x, 'y': tf.transform.translation.y}
        except TransformException:
            pass
        return None

    def ask(self, msg):
        request = {}
        try:
            request = json.loads(msg.data)
            if not isinstance(request, dict):
                raise Clarification('请求必须是 JSON 对象。')
            question = request.get('question')
            validate_question(question)
            if not isinstance(request.get('request_id', ''), str):
                raise Clarification('request_id 必须是字符串。')
            now = self.now()
            base = {k: request[k] for k in ('map_id', 'session_id', 'request_id', 'at_time') if k in request}
            if 'at_time' not in base:
                at = question_time(question, now)
                if at is not None:
                    base['at_time'] = at
            catalog = self.store.query({**base, 'limit': 50}, now)
            if catalog['status'] != 'ok':
                response = answer_from_evidence(catalog, question)
            else:
                position = request.get('observer_position')
                if position is None and 'at_time' not in base:
                    position = self.observer_position(now)
                query, assumptions = parse_question(question, [e['fact'] for e in catalog['results']], position)
                retrieval = self.store.query({**base, **query}, now)
                response = answer_from_evidence(retrieval, question, assumptions)
                response['parsed_query'] = {**base, **query}
        except (ValueError, TypeError, KeyError, AttributeError, OverflowError) as e:
            rid = request.get('request_id', '') if isinstance(request, dict) else ''
            response = {'request_id': rid if isinstance(rid, str) else '', 'ok': False,
                        'status': 'needs_clarification', 'backend': 'deterministic_template',
                        'answer': str(e), 'citations': [], 'evidence': []}
        self.answer_pub.publish(String(data=json.dumps(response, ensure_ascii=False, allow_nan=False)))

    def ingest(self, msg):
        try:
            scene = json.loads(msg.data)
            self.store.ingest(scene, self.now())
            self.received += 1
            self.last_error = None
        except (ValueError, TypeError, KeyError, AttributeError) as e:
            self.last_error = str(e)
            self.get_logger().warning(f'Rejected semantic snapshot: {e}', throttle_duration_sec=5.)

    def query(self, msg):
        request = {}
        try:
            request = json.loads(msg.data)
            if not isinstance(request, dict):
                raise ValueError('query must be a JSON object')
            response = self.store.query(request, self.now())
        except (ValueError, TypeError, KeyError, AttributeError, OverflowError) as e:
            response = {'ok': False, 'request_id': request.get('request_id', '') if isinstance(request, dict) else '',
                        'error': str(e), 'results': []}
        self.result.publish(String(data=json.dumps(response, ensure_ascii=False, allow_nan=False)))

    def publish_status(self):
        now = self.now()
        self.status.publish(String(data=json.dumps({
            'session_id': self.store.session, 'now': now,
            'accepted_messages': self.received, 'last_snapshot_by_map': self.store.last_stamp,
            'alignment_block_by_map': self.store.alignment_blocks,
            'last_error': self.last_error}, ensure_ascii=False)))


def main():
    rclpy.init()
    node = MemoryNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        node.store.close()
        node.destroy_node()
        rclpy.try_shutdown()
