"""Scene/identity/observation ROS adapter. No image subscription, model or motion API."""
import json
import math
import os
import signal
import threading
import time
import uuid
from collections import Counter, deque
from pathlib import Path

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict as convert
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterType
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from chess_robot_interface.msg import ArmState

from chess_robot_perception.base_geometry import BaseGeometry
from chess_robot_perception.measurement_contract import ContractError, MAX_MESSAGE_BYTES, decode, decode_json, encode_json
from chess_robot_perception.scene_state import SceneState
from chess_robot_perception.spin_guard import SpinGuard
from chess_robot_perception.log_events import RepeatedFault
from chess_robot_perception.stable_observation import FeedbackWindow, Policy


def stamp(message):
    return message.header.stamp.sec*10**9+message.header.stamp.nanosec


def main():
    out = Path(os.environ.get('XIANGQI_RUN_DIR', str(Path(os.environ.get('CHESS_ROBOT_ROOT', '/home/kuang/workspace/chess_robot'))/'runs/vision')))
    out.mkdir(parents=True, exist_ok=True)
    session = uuid.uuid4().hex
    policy_path = os.environ.get('XIANGQI_OBSERVATION_POLICY')
    policy = Policy(**json.loads(Path(policy_path).read_text())) if policy_path else Policy()
    feedback = FeedbackWindow(policy)
    rclpy.init()
    node = rclpy.create_node('xiangqi_scene')
    packet_fault = RepeatedFault(node.get_logger(), 'scene_measurement_rejected')
    output_fault = RepeatedFault(node.get_logger(), 'scene_output_rejected')
    latest_fault = RepeatedFault(node.get_logger(), 'scene_latest_write_failed')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    data_pub = node.create_publisher(String, '/pose/xiangqi/detections', 10)
    response_pub = node.create_publisher(String, '/pose/xiangqi/observation/response', 32)
    status_pub = node.create_publisher(String, '/pose/xiangqi/observation/status', qos)
    snapshot_pub = node.create_publisher(String, '/pose/xiangqi/observation/snapshot', qos)
    hint_pub = node.create_publisher(String, '/perception/xiangqi/roi_hint', 1)

    # 参数服务未就绪时继续收图，取得驱动的 rad/s 容差后才开始停稳计时。
    params = node.create_client(GetParameters, '/chess_robot_arm/get_parameters')
    parameter_future = None

    def read_stationary_threshold():
        nonlocal parameter_future
        if feedback.stationary_rad_s is not None:
            return
        if parameter_future is not None:
            if not parameter_future.done():
                return
            try:
                value = parameter_future.result().values[0]
                if (value.type == ParameterType.PARAMETER_DOUBLE
                        and math.isfinite(value.double_value) and value.double_value > 0):
                    feedback.stationary_rad_s = value.double_value
                    return
            except Exception as error:
                node.get_logger().warning(f'arm stationary parameter unavailable: {error}')
            finally:
                parameter_future = None
        if params.service_is_ready():
            try:
                parameter_future = params.call_async(GetParameters.Request(names=['tolerances.stationary_rad_s']))
            except Exception as error:
                node.get_logger().warning(f'arm stationary parameter request failed: {error}')

    node.create_timer(1.0, read_stationary_threshold)

    def save(event):
        try:
            event_wire = encode_json(event)
            snapshot = event.get('snapshot')
            snapshot_wire = encode_json(snapshot) if event['event'] == 'locked' else None
        except ContractError as error:
            node.get_logger().error(f'snapshot output JSON rejected: {error}')
            return
        if snapshot_wire is not None:
            snapshot_pub.publish(String(data=snapshot_wire))
        try:
            with (out/'snapshot-audit.jsonl').open('a') as stream:
                stream.write(event_wire+'\n')
            if snapshot_wire is not None:
                (out/('snapshot-'+snapshot['snapshot_id']+'.json')).write_text(snapshot_wire)
        except OSError as error:
            node.get_logger().error(f'snapshot JSON write failed: {error}')

    from chess_robot_perception.piece_tracker import PieceTracker
    state = SceneState(policy=policy, base=BaseGeometry(),
                       tracker=PieceTracker(out/('track-state-v2-'+session+'.json'), logger=node.get_logger()),
                       save=save, session=session)
    lock = threading.RLock()
    cache = {k: {} for k in ('arm', 'joint')}
    pairs = deque(maxlen=512)
    measurements = deque(maxlen=4)
    requests = deque(maxlen=32)
    input_rejections = Counter()
    running = True
    overflow = False
    measurement_overflow = False

    def receive_feedback(kind, message):
        nonlocal overflow
        with lock:
            t = stamp(message)
            cache[kind][t] = message
            while len(cache[kind]) > 120:
                del cache[kind][min(cache[kind])]
            if t in cache['arm'] and t in cache['joint']:
                if len(pairs) == pairs.maxlen:
                    overflow = True
                pairs.append((t, convert(cache['arm'][t]), convert(cache['joint'][t])))

    def receive_measurement(message):
        nonlocal measurement_overflow
        # The byte bound also prevents arbitrary nested detector payloads.
        if len(message.data) > MAX_MESSAGE_BYTES:
            with lock:
                measurement_overflow = True
            return
        with lock:
            if len(measurements) == measurements.maxlen:
                measurement_overflow = True
            measurements.append(message.data)

    def receive_request(message):
        try:
            command = decode_json(message.data, max_bytes=4096)
        except ContractError:
            with lock:
                input_rejections['invalid request JSON'] += 1
            return
        with lock:
            if isinstance(command, dict) and len(requests) < requests.maxlen:
                requests.append(command)

    subscriptions = [node.create_subscription(cls, topic, lambda m, k=k: receive_feedback(k, m), 100)
                     for k, cls, topic in [('arm', ArmState, '/arm/state'), ('joint', JointState, '/arm/joint_states')]]
    subscriptions.append(node.create_subscription(String, '/perception/xiangqi/measurements', receive_measurement,
                                                 QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT)))
    subscriptions.append(node.create_subscription(String, '/pose/xiangqi/observation/request', receive_request, 32))

    def stop(*args):
        nonlocal running
        running = False

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    spin = SpinGuard(lambda: rclpy.spin(node))
    last_status = last_hint = written = 0
    stale_sent = False
    count = 0
    begin = time.monotonic()

    def publish(record):
        nonlocal count, written
        now = node.get_clock().now().nanoseconds
        # This is the final publisher; preserve acquisition-based total latency.
        record['publish_latency_s'] = (now-record['stamp_ns'])*1e-9
        try:
            wire = encode_json(record, max_bytes=2*MAX_MESSAGE_BYTES)
        except ContractError as error:
            input_rejections['output measurement JSON rejected'] += 1
            output_fault.failure(str(error), '/pose/xiangqi/detections', 'output discarded')
            return
        output_fault.recover()
        data_pub.publish(String(data=wire))
        count += 1
        if time.monotonic()-written > 3:
            record.update(published_frames=count, running_seconds=time.monotonic()-begin)
            tmp = out/'live-latest.json.tmp'
            try:
                tmp.write_text(json.dumps(record, indent=2, allow_nan=False))
                tmp.replace(out/'live-latest.json')
            except (OSError, ValueError, TypeError) as error:
                latest_fault.failure(str(error), str(out/'live-latest.json'), 'scene publication continues')
            else:
                latest_fault.recover()
            written = time.monotonic()
            node.get_logger().info('scene_summary '+json.dumps(dict(
                frames=count, base_valid=record['base_transform_valid'],
                observation=record['observation']['state'],
                rejected_total=sum(state.packet_rejections.values()), record=str(out/'live-latest.json'))))

    try:
        while running and rclpy.ok():
            spin.ensure_alive()
            now = node.get_clock().now().nanoseconds
            with lock:
                pending = list(pairs)
                pairs.clear()
                incoming = list(measurements)
                measurements.clear()
                commands = list(requests)
                requests.clear()
                dropped, measurement_dropped = overflow, measurement_overflow
                overflow = measurement_overflow = False
            # 回调可能在循环开始后收到反馈，使用取出队列后的时间核对原始时间戳。
            now = node.get_clock().now().nanoseconds
            if dropped:
                node.get_logger().warning('feedback queue overflow; restarting stationary interval')
                feedback._break('feedback queue overflow')
            for t, arm, joint in sorted(pending, key=lambda row: row[0]):
                feedback.ingest(t, arm, joint, now, session)
            now = node.get_clock().now().nanoseconds
            raw_good = feedback.at(now, now)['ok']
            state.tick(now, feedback, raw_good, session)
            if measurement_dropped:
                node.get_logger().warning('scene measurement queue overflow or oversized packet; dropped input')
            for wire in incoming:
                try:
                    packet = decode(wire)
                    now = node.get_clock().now().nanoseconds
                    record = state.process(packet, now, feedback, feedback.at(now, now)['ok'], session)
                except (ContractError, KeyError, TypeError, ValueError, OverflowError, RecursionError) as error:
                    packet_fault.failure(str(error), '/perception/xiangqi/measurements',
                                         'scene measurement rejected; current coordinates invalidated')
                    record = state.reject_packet(str(error), now)
                else:
                    packet_fault.recover()
                if record is not None:
                    publish(record)
                stale_sent = False
            now = node.get_clock().now().nanoseconds
            state.tick(now, feedback, feedback.at(now, now)['ok'], session)
            if not state.source_fresh(now) and not stale_sent:
                record = state.expired_record(now)
                if record is not None:
                    publish(record)
                stale_sent = True
            for command in commands:
                response = state.observation.request(command, now)
                try:
                    response_wire = encode_json(response)
                except ContractError as error:
                    input_rejections['response JSON rejected'] += 1
                    node.get_logger().error(f'observation response JSON rejected: {error}')
                    continue
                response_pub.publish(String(data=response_wire))
            if time.monotonic()-last_status > .1:
                status = state.observation.status(now)
                status['transport_rejections'] = dict(input_rejections)
                try:
                    status_pub.publish(String(data=encode_json(status)))
                except ContractError as error:
                    node.get_logger().error(f'observation status JSON rejected: {error}')
                last_status = time.monotonic()
            if time.monotonic()-last_hint > .1:
                hint = state.hint(now)
                if hint is not None:
                    try:
                        hint_pub.publish(String(data=encode_json(hint, max_bytes=4096)))
                    except ContractError as error:
                        node.get_logger().error(f'ROI hint JSON rejected: {error}')
                last_hint = time.monotonic()
            time.sleep(.002)
    finally:
        rclpy.shutdown()
        spin.join(timeout=2)
        node.destroy_node()


if __name__ == '__main__':
    main()
