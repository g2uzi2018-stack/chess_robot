"""Independent RGB-D measurement node. No arm messages, audit or task state."""
import json
import os
import signal
import threading
import time
import uuid
from collections import Counter, deque
from pathlib import Path

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from chess_robot_interface.msg import FrameInfo

from chess_robot_perception.benchmark_lease import BenchmarkLease
from chess_robot_perception.measurement_contract import CAMERA_FRAME, ContractError, RoiHint, camera_measurement, decode_json, encode
from chess_robot_perception.shared_pipeline import Pipeline
from chess_robot_perception.spin_guard import SpinGuard
from chess_robot_perception.log_events import RepeatedFault

MEASUREMENTS_TOPIC = '/perception/xiangqi/measurements'
ROI_TOPIC = '/perception/xiangqi/roi_hint'


def stamp(message):
    return message.header.stamp.sec*10**9+message.header.stamp.nanosec


def image_qualified(image, depth, info, frame):
    return bool(frame.stream_ok and image.encoding == 'bgr8' and depth.encoding == '32FC1'
                and image.width == depth.width == info.width == 1280
                and image.height == depth.height == info.height == 720 and not any(info.d)
                and all(m.header.frame_id == CAMERA_FRAME for m in (image, depth, info, frame))
                and np.isfinite(info.k).all() and info.k[0] > 0 and info.k[4] > 0
                and np.allclose(np.array(info.k).reshape(3, 3), np.array(info.p).reshape(3, 4)[:, :3]))


def main():
    out = Path(os.environ.get('XIANGQI_RUN_DIR', str(Path(os.environ.get('CHESS_ROBOT_ROOT', '/home/kuang/workspace/chess_robot'))/'runs/vision')))
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('xiangqi_perception')
    payload_fault = RepeatedFault(node.get_logger(), 'camera_payload_rejected')
    latest_fault = RepeatedFault(node.get_logger(), 'perception_latest_write_failed')
    bridge = CvBridge()
    pipeline = Pipeline(camera_only=True)
    lease = BenchmarkLease()
    lock = threading.RLock()
    cache = {k: {} for k in ('color', 'depth', 'info', 'frame')}
    hints = deque(maxlen=1)
    source_epoch = uuid.uuid4().hex
    hint = RoiHint()
    published = deque(maxlen=64)
    last_rgbd = None
    last = 0
    sequence = detection_count = count = 0
    rejects = Counter()
    running = True
    written = 0
    begin = time.monotonic()
    qos = QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT)
    publisher = node.create_publisher(String, MEASUREMENTS_TOPIC, qos)
    image_pub = node.create_publisher(Image, '/pose/xiangqi/slow_debug_image', qos_profile_sensor_data)

    def receive(kind, message):
        with lock:
            cache[kind][stamp(message)] = message
            while len(cache[kind]) > 8:
                del cache[kind][min(cache[kind])]

    def receive_hint(message):
        try:
            data = decode_json(message.data, max_bytes=4096)
        except ContractError:
            with lock:
                rejects['invalid ROI JSON'] += 1
            return
        with lock:
            hints.append(data)

    subscriptions = [node.create_subscription(cls, topic, lambda m, k=k: receive(k, m), qos_profile_sensor_data)
                     for k, cls, topic in [('color', Image, '/vision/color/image_rect'),
                                           ('depth', Image, '/vision/aligned_depth/image_rect'),
                                           ('info', CameraInfo, '/vision/color/camera_info'),
                                           ('frame', FrameInfo, '/vision/frame_info')]]
    subscriptions.append(node.create_subscription(String, ROI_TOPIC, receive_hint, 1))

    def stop(*args):
        nonlocal running
        running = False

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    spin = SpinGuard(lambda: rclpy.spin(node))

    def publish(record, metadata):
        nonlocal sequence, count, written
        now = node.get_clock().now().nanoseconds
        try:
            packet = camera_measurement(record, metadata, source_epoch, sequence, now)
            wire = encode(packet)
        except (ContractError, ValueError, TypeError, OverflowError, RecursionError) as error:
            rejects['camera payload rejected'] += 1
            payload_fault.failure(str(error), source_epoch, 'measurement not published')
            return False
        payload_fault.recover()
        publisher.publish(String(data=wire))
        published.append((sequence, packet['stamp_ns']))
        sequence += 1
        count += 1
        if time.monotonic()-written > 3:
            packet.update(published_frames=count, running_seconds=time.monotonic()-begin,
                          perception_rejection_counts=dict(rejects))
            tmp = out/'perception-latest.json.tmp'
            try:
                tmp.write_text(json.dumps(packet, indent=2, allow_nan=False))
                tmp.replace(out/'perception-latest.json')
            except (OSError, ValueError, TypeError) as error:
                latest_fault.failure(str(error), str(out/'perception-latest.json'), 'measurement publication continues')
            else:
                latest_fault.recover()
            written = time.monotonic()
            node.get_logger().info('measurement_summary '+json.dumps(dict(
                frames=count, source_epoch=source_epoch, configuration_valid=True,
                rejected_total=sum(rejects.values()), record=str(out/'perception-latest.json'))))
        return True

    try:
        while running and rclpy.ok():
            spin.ensure_alive()
            now = node.get_clock().now().nanoseconds
            with lock:
                latest_hint = hints.pop() if hints else None
                hints.clear()
            if latest_hint is not None:
                hint.receive(latest_hint, now, source_epoch, published)
            completed = pipeline.poll()
            can_submit = lease.can_submit(pipeline.busy()) and pipeline.can_submit()
            chosen = None
            invalid_measurement = None
            # Dispatch the next GPU frame before serializing completed CPU results.
            if can_submit:
                with lock:
                    now = node.get_clock().now().nanoseconds
                    common = set.intersection(*(set(cache[k]) for k in cache))
                    eligible = [t for t in common if t > last and 0 <= (now-t)*1e-9 <= .2]
                    if eligible:
                        t = max(eligible)
                        last = t
                        image, depth, info, frame = (cache[k][t] for k in ('color', 'depth', 'info', 'frame'))
                        rgbd = (int(frame.color_frame_number), int(frame.depth_frame_number))
                        repeated = last_rgbd is not None and (rgbd[0] == last_rgbd[0] or rgbd[1] == last_rgbd[1])
                        if last_rgbd is not None and (rgbd[0] < last_rgbd[0] or rgbd[1] < last_rgbd[1]):
                            source_epoch = uuid.uuid4().hex
                            sequence = 0
                            hint = RoiHint()
                            published.clear()
                        last_rgbd = rgbd
                        metadata = dict(stamp_ns=t, K=[float(v) for v in info.k], base_eligible=False,
                                        rgbd_frame_key=[source_epoch, *rgbd], camera_epoch=source_epoch)
                        if image_qualified(image, depth, info, frame) and not repeated:
                            chosen = (image, depth, metadata)
                        else:
                            rejects['image/RGB-D/intrinsics qualification failed'] += 1
                            invalid_measurement = (dict(stamp_ns=t, detection_valid=False, camera_geometry_valid=False,
                                                        detections=[], image_size=[1280, 720],
                                                        reason='image/RGB-D/intrinsics qualification failed'), metadata)
                if chosen is not None:
                    image, depth, metadata = chosen
                    decode_start = time.monotonic()
                    color = bridge.imgmsg_to_cv2(image, 'bgr8')
                    depth_array = bridge.imgmsg_to_cv2(depth, '32FC1')
                    context = dict(source_epoch=source_epoch, decode_ms=(time.monotonic()-decode_start)*1000,
                                   image_age_ms=(node.get_clock().now().nanoseconds-metadata['stamp_ns'])*1e-6,
                                   shared_copy_ms=0.)
                    # Optional hint chooses classification context only. Every submitted
                    # frame still receives its own full-image candidate scan.
                    current_roi = hint.roi(node.get_clock().now().nanoseconds, source_epoch)
                    copy_start = time.monotonic()
                    pipeline.submit(color, depth_array, metadata, current_roi, draw=bool(image_pub.get_subscription_count()), context=context)
                    context['shared_copy_ms'] = (time.monotonic()-copy_start)*1000
                    detection_count += 1
            for job, record, overlay in completed:
                context = job['context']
                if context['source_epoch'] != source_epoch:
                    rejects['in-flight result from retired camera epoch'] += 1
                    continue
                now = node.get_clock().now().nanoseconds
                if not 0 <= (now-record['stamp_ns'])*1e-9 <= .5:
                    rejects['image observation expired during pipeline'] += 1
                    record.update(detection_valid=False, camera_geometry_valid=False, detections=[])
                    overlay = None
                record['live_stage_ms'] = dict(image_decode=context['decode_ms'], shared_memory_copy=context['shared_copy_ms'],
                                               image_age_at_processing_start=context['image_age_ms'],
                                               analysis=record['processing_s']*1000, gpu_stage=record['detector_ms'],
                                               geometry_stage=record['geometry_ms'], tracking=0.,
                                               frame_pipeline_elapsed=(time.monotonic()-job['started'])*1000,
                                               debug_image_generated=job['draw'])
                publish(record, job['metadata'])
                if overlay is not None:
                    message = bridge.cv2_to_imgmsg(overlay, 'bgr8')
                    t = record['stamp_ns']
                    message.header.stamp.sec, message.header.stamp.nanosec = t//10**9, t % 10**9
                    message.header.frame_id = CAMERA_FRAME
                    image_pub.publish(message)
            if invalid_measurement is not None:
                publish(*invalid_measurement)
            if chosen is None:
                time.sleep(.002 if can_submit else .001)
    finally:
        try:
            pipeline.close()
        finally:
            lease.close()
            rclpy.shutdown()
            spin.join(timeout=2)
            node.destroy_node()


if __name__ == '__main__':
    main()
