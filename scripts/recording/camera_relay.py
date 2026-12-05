#!/usr/bin/env python3
"""
Subscribe to camera images and republish them as rate-limited JPEG in the stack's domain.

Other topics that exist only in the sensor domain (--sensor-topic) are passed through unchanged as /recording<topic>.

Part of the trip recorder (record_trip.py). Cameras of the sensor domain (the nominal system, 0) are only
subscribed there: no publisher, service, parameter service or rosout is created in that domain, and the
subscriptions are BEST_EFFORT, so a slow relay never makes the camera driver wait or resend.
"""

import argparse
import signal
import threading
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

SUB_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                     reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
PUB_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5,
                     reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
RAW_GRACE_S = 5.0  # wait this long for a compressed topic before taking the raw one


class _NoPublisher:
    def publish(self, msg):
        pass


class ListenOnlyNode(Node):
    """Node without any publisher or service of its own (rclpy always creates /parameter_events)."""

    def __init__(self, name, context):
        super().__init__(
            name, context=context, use_global_arguments=False, enable_rosout=False,
            start_parameter_services=False,
            parameter_overrides=[Parameter('start_type_description_service', value=False)])

    def create_publisher(self, msg_type, topic, *args, **kwargs):
        if topic == '/parameter_events':
            return _NoPublisher()
        raise RuntimeError(f'listen-only node must not publish ({topic})')


class Camera:
    def __init__(self, name, domain, image, info):
        self.name, self.domain, self.image, self.info = name, domain, image, info
        self.sub = None
        self.pending = None  # (message type, serialized bytes), only the latest frame is kept
        self.next_t = 0.0
        self.count = 0


class Relay:
    def __init__(self, args):
        self.args = args
        self.bridge = CvBridge()
        self.cond = threading.Condition()
        self.stop = threading.Event()
        self.start_t = time.monotonic()
        self.cameras = []
        for spec in args.camera:
            cam = Camera(*spec)
            if cam.domain == 'sensor' and args.sensor_cameras == 'off':
                continue
            self.cameras.append(cam)

        self.stack_ctx = Context()
        rclpy.init(context=self.stack_ctx, signal_handler_options=SignalHandlerOptions.NO)
        self.stack = Node('trip_camera_relay', context=self.stack_ctx, use_global_arguments=False,
                          start_parameter_services=False)
        self.nodes = {'stack': self.stack}
        self.contexts = [self.stack_ctx]
        self.passthrough = [] if args.sensor_cameras == 'off' else list(args.sensor_topic)
        if self.passthrough or any(c.domain == 'sensor' for c in self.cameras):
            ctx = Context()
            rclpy.init(context=ctx, domain_id=args.sensor_domain,
                       signal_handler_options=SignalHandlerOptions.NO)
            self.nodes['sensor'] = ListenOnlyNode('trip_camera_listener', ctx)
            self.contexts.append(ctx)

        self.pubs = {}
        for cam in self.cameras:
            base = f'/recording/{cam.name}'
            img_pub = self.stack.create_publisher(CompressedImage, base + '/image/compressed', PUB_QOS)
            info_pub = self.stack.create_publisher(CameraInfo, base + '/camera_info', PUB_QOS)
            self.pubs[cam.name] = img_pub
            self.nodes[cam.domain].create_subscription(
                CameraInfo, cam.info, info_pub.publish, SUB_QOS)

        for domain, node in self.nodes.items():
            cams = [c for c in self.cameras if c.domain == domain]
            node.create_timer(1.0, lambda n=node, cs=cams: self.discover(n, cs))
        self.stack.create_timer(30.0, self.report)
        if self.passthrough:
            self.nodes['sensor'].create_timer(1.0, self.discover_topics)

    def discover_topics(self):
        node = self.nodes['sensor']
        for topic in list(self.passthrough):
            publishers = node.get_publishers_info_by_topic(topic)
            if not publishers:
                continue
            kind = get_message(publishers[0].topic_type)
            # latched topics (/ouster/metadata) need a reliable, transient local reader to get the stored message
            latched = publishers[0].qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
            durability = DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE
            sub_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST, depth=1 if latched else 50, durability=durability,
                reliability=ReliabilityPolicy.RELIABLE if latched else ReliabilityPolicy.BEST_EFFORT)
            pub = self.stack.create_publisher(kind, '/recording' + topic, QoSProfile(
                history=HistoryPolicy.KEEP_LAST, depth=1 if latched else 50, durability=durability,
                reliability=ReliabilityPolicy.RELIABLE))
            node.create_subscription(kind, topic, pub.publish, sub_qos, raw=True)
            self.passthrough.remove(topic)
            print(f'[cameras] subscribed {topic} (sensor domain)\n', end='', flush=True)

    def discover(self, node, cams):
        for cam in cams:
            if cam.sub is not None:
                continue
            if node.count_publishers(cam.image + '/compressed'):
                topic, kind = cam.image + '/compressed', CompressedImage
            elif ((cam.domain == 'stack' or self.args.sensor_cameras == 'all')
                    and time.monotonic() - self.start_t > RAW_GRACE_S
                    and node.count_publishers(cam.image)):
                topic, kind = cam.image, Image
            else:
                continue
            cam.sub = node.create_subscription(
                kind, topic, lambda data, c=cam, k=kind: self.on_image(c, k, data), SUB_QOS, raw=True)
            print(f'[cameras] {cam.name}: subscribed {topic} ({cam.domain} domain)\n', end='', flush=True)

    def on_image(self, cam, kind, data):
        now = time.monotonic()
        if now < cam.next_t:
            return
        period = 1.0 / self.args.rate
        cam.next_t = max(cam.next_t + period, now + 0.5 * period)
        with self.cond:
            cam.pending = (kind, data)
            self.cond.notify()

    def encode_loop(self):
        while not self.stop.is_set():
            with self.cond:
                cam = next((c for c in self.cameras if c.pending), None)
                if cam is None:
                    self.cond.wait(0.2)
                    continue
                (kind, data), cam.pending = cam.pending, None
                # served cameras go to the back, so an overloaded relay thins all of them equally
                self.cameras.remove(cam)
                self.cameras.append(cam)
            try:
                msg = deserialize_message(data, kind)
                if kind is Image:
                    img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
                    ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.args.quality])
                    if not ok:
                        raise RuntimeError('JPEG encoding failed')
                    out = CompressedImage(header=msg.header, format='bgr8; jpeg compressed bgr8')
                    out.data.frombytes(jpg.tobytes())
                    msg = out
                self.pubs[cam.name].publish(msg)
                cam.count += 1
            except Exception as e:  # one broken camera must not stop the others
                if not self.stop.is_set():
                    print(f'[cameras] {cam.name}: {e}\n', end='', flush=True)
                    time.sleep(1.0)

    def report(self):
        if self.passthrough:
            print(f'[cameras] NOT RECORDED (not published): {" ".join(self.passthrough)}\n', end='', flush=True)
        missing = [c.name for c in self.cameras if c.sub is None]
        if missing:
            hint = '' if self.args.sensor_cameras == 'all' else \
                f' (sensor domain mode "{self.args.sensor_cameras}": raw-only cameras are skipped)'
            print(f'[cameras] NOT RECORDED: {", ".join(sorted(missing))}{hint}\n', end='', flush=True)

    def run(self):
        executors, threads = [], []
        for node in self.nodes.values():
            ex = SingleThreadedExecutor(context=node.context)
            ex.add_node(node)
            executors.append(ex)
            threads.append(threading.Thread(target=self.spin, args=(ex,), daemon=True))
        threads += [threading.Thread(target=self.encode_loop, daemon=True) for _ in range(3)]
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, lambda *_: self.stop.set())
        for t in threads:
            t.start()
        while not self.stop.wait(0.5):
            pass
        for t in threads:
            t.join(2.0)
        print('[cameras] frames: ' + ', '.join(f'{c.name}={c.count}' for c in self.cameras), flush=True)
        for ctx in self.contexts:
            ctx.try_shutdown()

    def spin(self, executor):
        while not self.stop.is_set():
            executor.spin_once(timeout_sec=0.2)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--camera', nargs=4, action='append', default=[],
                   metavar=('NAME', 'DOMAIN', 'IMAGE', 'CAMERA_INFO'), help='DOMAIN: stack or sensor')
    p.add_argument('--sensor-domain', type=int, default=0)
    p.add_argument('--sensor-topic', action='append', default=[], help='pass through from the sensor domain')
    p.add_argument('--sensor-cameras', choices=['compressed', 'all', 'off'], default='compressed')
    p.add_argument('--rate', type=float, default=10.0, help='max frames per second and camera')
    p.add_argument('--quality', type=int, default=90, help='JPEG quality for raw images')
    Relay(p.parse_args()).run()


if __name__ == '__main__':
    main()
