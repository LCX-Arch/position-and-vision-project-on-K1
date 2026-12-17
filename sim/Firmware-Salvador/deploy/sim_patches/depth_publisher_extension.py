"""
DepthPublisherExtension — ExtensionProcess 类型扩展

只负责发布 depth/image_raw + depth/camera_info，不涉及 RGB。

XML 配置（xxx.extensions.xml）：
    <extension name="depth_publisher_extension"
               process="extension_process"
               enabled="true"/>
"""

import threading
import traceback
import time
import numpy as np
import queue
from dataclasses import dataclass
from typing import Any, Optional, Dict

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from builtin_interfaces.msg import Time as BuiltinTime

from core.extension_context import ExtensionContext
from core.camera_transport import (
    CameraTransportClient, CameraFrameData, CameraMetadata
)
from core.physics_transport import SimulationStateData
from tools.robot_name import (
    split_robot_scoped_name,
)
from tools.robot_topology import RobotScope, RobotTopology, SimulatorRobotRosNames



@dataclass
class _CameraMetadataBuffer:
    metadata: CameraMetadata = None
    lock: threading.Lock = None

    def __post_init__(self):
        if self.lock is None:
            self.lock = threading.Lock()


class _DepthRosPublisher(Node):
    """ROS2 节点：只发布 depth/image_raw + depth/camera_info。"""

    def __init__(
        self,
        camera_client: CameraTransportClient,
        node_name: str = 'booster_depth_publisher',
    ):
        super().__init__(node_name)

        self._camera_client = camera_client

        self._camera_metadata: Dict[int, _CameraMetadataBuffer] = {}
        self._per_camera_queues: Dict[int, queue.Queue] = {}
        self._per_camera_threads: Dict[int, threading.Thread] = {}
        self._topology = RobotTopology()
        self._publisher_lock = threading.RLock()

        self._depth_raw_publishers: Dict[str, any] = {}   # topic → publisher
        self._depth_info_publishers: Dict[str, any] = {}  # topic → publisher

        self._stats = {
            'frame_count': 0,
            'receive_count': 0,
            'drop_count': 0,
            'last_publish_time': 0.0,
            'last_stats_print': 0.0,
            'publish_intervals': [],
            'process_times': [],
        }
        self._stats_lock = threading.Lock()
        self._running = False
        self._first_frame_received_logged: Dict[int, bool] = {}
        self._first_depth_publish_logged: Dict[str, bool] = {}
        self._first_depth_info_publish_logged: Dict[str, bool] = {}

        self.get_logger().info("DepthRosPublisher initialized")

    def connect_and_subscribe(self) -> None:
        try:
            if not self._camera_client.is_connected():
                self.get_logger().info("Camera client not connected; starting camera WebSocket client before metadata subscription")
                self._camera_client.connect()
            self._camera_client.subscribe_camera_metadata(self._on_camera_metadata)
            self.get_logger().info("Subscribed to camera metadata")
        except Exception as e:
            self.get_logger().error(f"Failed to connect/subscribe camera metadata: {e}")
            traceback.print_exc()

    def start_publishing(self) -> None:
        self._running = True
        self.get_logger().info("Depth publishing started (per-camera threads)")

    def _on_camera_metadata(self, metadata: CameraMetadata) -> None:
        camera_id = metadata.camera_id
        if camera_id not in self._camera_metadata:
            self._camera_metadata[camera_id] = _CameraMetadataBuffer()
            self.get_logger().info(
                f"Registered camera {camera_id} ({metadata.camera_name}) {metadata.width}x{metadata.height}"
            )

            cam_queue: queue.Queue = queue.Queue(maxsize=2)
            self._per_camera_queues[camera_id] = cam_queue

            def on_frame(frame: CameraFrameData):
                with self._stats_lock:
                    self._stats['receive_count'] += 1
                if not self._first_frame_received_logged.get(camera_id, False):
                    self._first_frame_received_logged[camera_id] = True
                    self.get_logger().info(
                        f"First depth camera frame received camera_id={camera_id} "
                        f"name={frame.camera_name} seq={frame.frame_sequence} "
                        f"timestamp={frame.timestamp:.3f}"
                    )
                try:
                    cam_queue.put_nowait(frame)
                except queue.Full:
                    try:
                        cam_queue.get_nowait()
                    except queue.Empty:
                        pass
                    try:
                        cam_queue.put_nowait(frame)
                    except queue.Full:
                        with self._stats_lock:
                            self._stats['drop_count'] += 1

            self._camera_client.subscribe_camera_frame(camera_id, on_frame)
            self.get_logger().info(f"Subscribed to camera_frame_{camera_id} for depth publishing")

            t = threading.Thread(
                target=self._camera_publish_loop,
                args=(camera_id, cam_queue),
                daemon=True,
                name=f"DepthPub-{camera_id}",
            )
            self._per_camera_threads[camera_id] = t
            t.start()
            self.get_logger().info(f"Started depth publish thread for camera {camera_id}")

        with self._camera_metadata[camera_id].lock:
            self._camera_metadata[camera_id].metadata = metadata

    def on_simulation_state(self, state: SimulationStateData) -> None:
        """接收权威机器人拓扑；作用域变化时销毁全部旧 publisher。"""
        if not self._topology.update(state):
            return
        with self._publisher_lock:
            for publishers in (self._depth_raw_publishers, self._depth_info_publishers):
                for publisher in publishers.values():
                    self.destroy_publisher(publisher)
                publishers.clear()
            self._first_depth_publish_logged.clear()
            self._first_depth_info_publish_logged.clear()

    def _get_or_create_depth_publisher(self, topic: str):
        """按需懒创建 depth/image_raw publisher。"""
        if topic not in self._depth_raw_publishers:
            qos = rclpy.qos.QoSProfile(depth=1, reliability=rclpy.qos.ReliabilityPolicy.RELIABLE)
            self._depth_raw_publishers[topic] = self.create_publisher(Image, topic, qos_profile=qos)
            self.get_logger().info(f"Created publisher: {topic}")
        return self._depth_raw_publishers[topic]

    def _get_or_create_depth_info_publisher(self, topic: str):
        """按需懒创建 depth/camera_info publisher。"""
        if topic not in self._depth_info_publishers:
            qos = rclpy.qos.QoSProfile(depth=1, reliability=rclpy.qos.ReliabilityPolicy.RELIABLE)
            self._depth_info_publishers[topic] = self.create_publisher(CameraInfo, topic, qos_profile=qos)
            self.get_logger().info(f"Created publisher: {topic}")
        return self._depth_info_publishers[topic]

    def _camera_publish_loop(self, camera_id: int, cam_queue: queue.Queue) -> None:
        while self._running:
            try:
                frame = cam_queue.get(timeout=0.1)
            except queue.Empty:
                continue

            # 丢弃积压帧，只发布最新帧
            while True:
                try:
                    frame = cam_queue.get_nowait()
                except queue.Empty:
                    break

            self._publish_frame(camera_id, frame)

    def _publish_frame(self, camera_id: int, frame: CameraFrameData) -> None:
        robot_name, _ = split_robot_scoped_name(frame.camera_name)
        try:
            t0 = time.perf_counter()
            with self._camera_metadata[camera_id].lock:
                metadata = self._camera_metadata[camera_id].metadata
            if metadata is None:
                return
            ros_time = self._to_ros_time(frame.timestamp)
            with self._publisher_lock:
                scope = self._topology.scope_for(robot_name)
                if scope is None:
                    return
                self._publish_depth(camera_id, frame, ros_time, scope)
                self._publish_depth_info(camera_id, frame, metadata, ros_time, scope)

            elapsed = time.perf_counter() - t0
            real_now = time.time()
            with self._stats_lock:
                s = self._stats
                s['frame_count'] += 1
                s['process_times'].append(elapsed)
                if s['last_publish_time'] > 0:
                    s['publish_intervals'].append(real_now - s['last_publish_time'])
                s['last_publish_time'] = real_now
                MAX = 100
                for k in ('process_times', 'publish_intervals'):
                    if len(s[k]) > MAX:
                        s[k].pop(0)
                if real_now - s['last_stats_print'] >= 10.0:
                    self._print_stats()
                    s['last_stats_print'] = real_now
        except Exception as e:
            self.get_logger().error(
                f"Error publishing depth camera_id={camera_id} "
                f"name={getattr(frame, 'camera_name', '<unknown>')} seq={getattr(frame, 'frame_sequence', '<unknown>')}: {e}",
                throttle_duration_sec=5,
            )

    DEPTH_PUB_WIDTH = 544
    DEPTH_PUB_HEIGHT = 448

    def _publish_depth(
        self,
        camera_id: int,
        frame: CameraFrameData,
        ros_time: BuiltinTime,
        scope: RobotScope,
    ) -> None:
        if frame.depth_mm is None or frame.depth_mm.size == 0:
            return
        depth = frame.depth_mm
        if depth.shape[:2] != (self.DEPTH_PUB_HEIGHT, self.DEPTH_PUB_WIDTH):
            src_h, src_w = depth.shape[:2]
            ys = (np.arange(self.DEPTH_PUB_HEIGHT) * src_h // self.DEPTH_PUB_HEIGHT)
            xs = (np.arange(self.DEPTH_PUB_WIDTH) * src_w // self.DEPTH_PUB_WIDTH)
            depth = np.ascontiguousarray(depth[np.ix_(ys, xs)])
        _, camera_real_name = split_robot_scoped_name(frame.camera_name)
        ros_names = SimulatorRobotRosNames(scope)
        topic = ros_names.depth_image(camera_real_name)
        pub = self._get_or_create_depth_publisher(topic)
        msg = self._numpy_to_image_msg(depth, ros_time)
        msg.header.frame_id = ros_names.camera_frame(camera_real_name)
        try:
            pub.publish(msg)
        except Exception as e:
            self.get_logger().error(
                f"ROS2 publish failed topic={topic} camera_id={camera_id} "
                f"name={frame.camera_name} seq={frame.frame_sequence}: {e}"
            )
            raise
        if not self._first_depth_publish_logged.get(topic, False):
            self._first_depth_publish_logged[topic] = True
            self.get_logger().info(
                f"First depth ROS2 publish succeeded topic={topic} "
                f"camera_id={camera_id} name={frame.camera_name} seq={frame.frame_sequence}"
            )

    def _publish_depth_info(self, camera_id: int, frame: CameraFrameData,
                            metadata: CameraMetadata, ros_time: BuiltinTime,
                            scope: RobotScope) -> None:
        _, camera_real_name = split_robot_scoped_name(frame.camera_name)
        ros_names = SimulatorRobotRosNames(scope)
        topic = ros_names.depth_camera_info(camera_real_name)
        pub = self._get_or_create_depth_info_publisher(topic)
        msg = self._make_camera_info(metadata, ros_time)
        sx = self.DEPTH_PUB_WIDTH / float(metadata.width)
        sy = self.DEPTH_PUB_HEIGHT / float(metadata.height)
        fx = float(metadata.K[0, 0]) * sx
        fy = float(metadata.K[1, 1]) * sy
        cx = float(metadata.K[0, 2]) * sx
        cy = float(metadata.K[1, 2]) * sy
        msg.width = self.DEPTH_PUB_WIDTH
        msg.height = self.DEPTH_PUB_HEIGHT
        msg.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        msg.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        msg.header.frame_id = ros_names.camera_frame(camera_real_name)
        try:
            pub.publish(msg)
        except Exception as e:
            self.get_logger().error(
                f"ROS2 publish failed topic={topic} camera_id={camera_id} "
                f"name={frame.camera_name} seq={frame.frame_sequence}: {e}"
            )
            raise
        if not self._first_depth_info_publish_logged.get(topic, False):
            self._first_depth_info_publish_logged[topic] = True
            self.get_logger().info(
                f"First depth CameraInfo ROS2 publish succeeded topic={topic} "
                f"camera_id={camera_id} name={frame.camera_name} seq={frame.frame_sequence}"
            )

    def _print_stats(self) -> None:
        s = self._stats
        if not s['publish_intervals'] or not s['process_times']:
            return
        n = max(1, len(self._camera_metadata))
        avg_iv = np.mean(s['publish_intervals'])
        fps = 1.0 / avg_iv if avg_iv > 0 else 0
        avg_proc = np.mean(s['process_times']) * 1000
        drop_rate = s['drop_count'] / max(1, s['receive_count']) * 100
        self.get_logger().info(
            f"[DepthPub] {n} cameras: FPS={fps/n:.1f}/cam, "
            f"proc={avg_proc:.2f}ms, "
            f"frames={s['frame_count']}, dropped={s['drop_count']} ({drop_rate:.1f}%)"
        )

    # ── helpers ───────────────────────────────────────────────────

    def _numpy_to_image_msg(self, data: np.ndarray, timestamp: BuiltinTime) -> Image:
        msg = Image()
        msg.header.stamp = timestamp
        msg.height = data.shape[0]
        msg.width = data.shape[1]
        if len(data.shape) == 3 and data.shape[2] == 3:
            msg.encoding = "rgb8" if data.dtype == np.uint8 else "rgb16"
        elif len(data.shape) == 2:
            msg.encoding = "mono8" if data.dtype == np.uint8 else "mono16"
        else:
            raise ValueError(f"Unsupported image shape: {data.shape}")
        msg.is_bigendian = False
        msg.step = data.strides[0]
        msg.data = data.tobytes()
        return msg

    def _make_camera_info(self, metadata: CameraMetadata, timestamp: BuiltinTime) -> CameraInfo:
        msg = CameraInfo()
        msg.header.stamp = timestamp
        msg.width = metadata.width
        msg.height = metadata.height
        msg.k = list(metadata.K.flatten())
        msg.d = list(metadata.D.flatten()) if metadata.D is not None else [0.0] * 5
        msg.r = list(metadata.R.flatten()) if metadata.R is not None else list(np.eye(3).flatten())
        msg.p = (list(metadata.P.flatten()) if metadata.P is not None
                 else list(np.hstack([metadata.K, np.zeros((3, 1))]).flatten()))
        return msg

    def _to_ros_time(self, timestamp: float) -> BuiltinTime:
        t = BuiltinTime()
        t.sec = int(timestamp)
        t.nanosec = int((timestamp - t.sec) * 1e9)
        return t

    def stop(self) -> None:
        self._running = False
        for t in self._per_camera_threads.values():
            if t.is_alive():
                t.join(timeout=2.0)


# ── Extension protocol class ──────────────────────────────────────

class DepthPublisherExtension:
    """
    DepthPublisherExtension — 只发布 depth/image_raw 和 depth/camera_info。

    XML 属性：（无额外参数）
    """

    def __init__(self, model: Any, data: Any, context: ExtensionContext):
        self._context = context
        self._camera_client: CameraTransportClient = context.get_service('camera_client')
        self._physics_client = context.get_service('physics_client')
        self._ros_node: Optional[_DepthRosPublisher] = None
        self._rclpy_initialized = False

        print("[DepthPublisherExtension] Initialized")

    def on_start(self) -> None:
        from tools.process_name import set_process_name
        set_process_name("bs-ext-depth-publisher")
        if self._camera_client is None:
            print("[DepthPublisherExtension] WARNING: camera_client is None, cannot start")
            return
        try:
            if not rclpy.ok():
                rclpy.init()
                self._rclpy_initialized = True

            self._ros_node = _DepthRosPublisher(
                camera_client=self._camera_client,
                node_name='booster_depth_publisher',
            )
            self._ros_node.connect_and_subscribe()
            self._ros_node.start_publishing()

            # 订阅权威场景机器人拓扑，用于 topic/frame 作用域和相机归属过滤。
            if self._physics_client is not None:
                self._physics_client.subscribe_simulation_state(self._on_simulation_state)
                print("[DepthPublisherExtension] Subscribed to simulation state")
            else:
                print("[DepthPublisherExtension] WARNING: physics_client is None")

            print("[DepthPublisherExtension] Started")
        except Exception as e:
            print(f"[DepthPublisherExtension] Failed to start: {e}")
            traceback.print_exc()

    def _on_simulation_state(self, state: SimulationStateData) -> None:
        """仿真控制状态回调。"""
        if self._ros_node is not None:
            self._ros_node.on_simulation_state(state)

    def on_stop(self) -> None:
        try:
            if self._ros_node is not None:
                self._ros_node.stop()
                try:
                    self._ros_node.destroy_node()
                except Exception as e:
                    print(f"[DepthPublisherExtension] Error destroying node: {e}")
                self._ros_node = None

            if self._rclpy_initialized and rclpy.ok():
                try:
                    rclpy.shutdown()
                except Exception as e:
                    print(f"[DepthPublisherExtension] Error shutting down rclpy: {e}")
        except Exception as e:
            print(f"[DepthPublisherExtension] Cleanup error: {e}")
        print("[DepthPublisherExtension] Stopped")
