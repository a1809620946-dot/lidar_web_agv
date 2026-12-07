#!/usr/bin/env python3
"""Minimal supervisor bridge for the IMU permit channel (P1).

The full motion supervisor lives in :mod:`simple_follower_ros2.motion_supervisor`
and will be driven by the station control thread in P2.  Until that wiring
exists the field still needs a *controlled* way to start a calibration and to
allow stationary residual learning, so this node provides exactly that:

* one process owns ``/motion/imu_policy`` (5 Hz, JSON schema v1);
* calibration starts only through ``/motion/calibration/start``, which marks the
  single activity slot, publishes ``allow_calibrate`` with a request id, waits
  for the IMU node to acknowledge (``/imu_bias/policy_ack``) and only then calls
  ``/imu_bias/calibrate``;
* ``/motion/residual/allow`` is a separate, explicit operator confirmation;
  learning is denied by default and after a timeout;
* a second policy publisher, a lost ack or an operator cancel drops the
  permission immediately.

This node never publishes velocity and never starts a mission.
"""

import json
import time
import uuid

from rclpy.node import Node
from rclpy.qos import QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

from simple_follower_ros2.motion_supervisor import (
    ACK_TOPIC,
    POLICY_RATE_HZ,
    POLICY_SCHEMA_VERSION,
    POLICY_TOPIC,
    POLICY_TTL_SECONDS,
    CalibrationWatch,
    MotionPolicy,
    MotionState,
    ProtocolError,
    parse_ack,
)


STATUS_TOPIC = '/motion/supervisor/status'


class MotionPolicyNode(Node):
    """Publish the IMU permission channel and gate calibration requests."""

    def __init__(self):
        super().__init__('motion_policy_node')
        self.declare_parameter('residual_allow_seconds', 900.0)
        self.declare_parameter('calibration_ack_timeout', 2.0)
        self.declare_parameter('policy_topic', POLICY_TOPIC)
        self.declare_parameter('ack_topic', ACK_TOPIC)
        self.declare_parameter('calibrate_service', '/imu_bias/calibrate')
        self.declare_parameter('cancel_service', '/imu_bias/cancel')

        self.policy_topic = str(self.get_parameter('policy_topic').value)
        self.ack_topic = str(self.get_parameter('ack_topic').value)
        self.ack_timeout = float(
            self.get_parameter('calibration_ack_timeout').value)
        self.residual_allow_seconds = float(
            self.get_parameter('residual_allow_seconds').value)

        self.session = uuid.uuid4().hex[:16]
        self.seq = 0
        self.mode = 'IDLE'
        self.request_id = ''
        self.request_started = 0.0
        self.trigger_sent = False
        self.residual_deadline = 0.0
        self.last_ack = None
        self.last_ack_at = 0.0
        self.last_result = ''
        self.message = '等待操作者确认静止'
        self.watch = CalibrationWatch(timeout=180.0)

        self.policy_pub = self.create_publisher(
            String, self.policy_topic, QoSProfile(depth=10))
        self.status_pub = self.create_publisher(
            String, STATUS_TOPIC, QoSProfile(depth=10))
        self.ack_sub = self.create_subscription(
            String, self.ack_topic, self._on_ack, QoSProfile(depth=10))

        self.calibrate_client = self.create_client(
            Trigger, str(self.get_parameter('calibrate_service').value))
        self.cancel_client = self.create_client(
            Trigger, str(self.get_parameter('cancel_service').value))

        self.create_service(
            Trigger, '/motion/calibration/start', self._on_calibration_start)
        self.create_service(
            Trigger, '/motion/calibration/cancel', self._on_calibration_cancel)
        self.create_service(
            Trigger, '/motion/residual/allow', self._on_residual_allow)
        self.create_service(
            Trigger, '/motion/residual/revoke', self._on_residual_revoke)

        self.create_timer(1.0 / POLICY_RATE_HZ, self._tick)
        self.get_logger().info(
            f'motion_policy_node ready: session={self.session} '
            f'policy={self.policy_topic} ack={self.ack_topic}；'
            '默认禁止校准与残差学习')

    # ------------------------------------------------------------------
    # Permission state
    # ------------------------------------------------------------------
    def _allow_calibrate(self, now):
        return self.mode == 'CALIBRATING' and bool(self.request_id)

    def _allow_residual(self, now):
        return self.mode == 'RESIDUAL' and now < self.residual_deadline

    def _motion_state(self):
        if self.mode == 'CALIBRATING':
            return MotionState.CALIBRATING.value
        if self.mode == 'RESIDUAL':
            return MotionState.IDLE.value
        return MotionState.IDLE.value

    def _tick(self):
        now = time.monotonic()
        self._expire(now)
        self._check_publishers()
        policy = MotionPolicy(
            session=self.session,
            seq=self.seq,
            motion_state=self._motion_state(),
            allow_calibrate=self._allow_calibrate(now),
            allow_residual=self._allow_residual(now),
            calibration_request_id=self.request_id,
            received_at=now)
        self.seq += 1
        message = String()
        message.data = policy.to_json()
        self.policy_pub.publish(message)
        self._publish_status(now)
        if self.mode == 'CALIBRATING':
            self._advance_calibration(now)

    def _expire(self, now):
        if self.mode == 'RESIDUAL' and now >= self.residual_deadline:
            self.mode = 'IDLE'
            self.message = '残差学习授权已到期'
        if self.mode == 'CALIBRATING':
            budget = (self.ack_timeout + 120.0
                      if self.trigger_sent else self.ack_timeout)
            if now - self.request_started > budget:
                self.mode = 'IDLE'
                self.request_id = ''
                self.watch.reset()
                self.message = '校准授权超时，已撤销'
                self.get_logger().warning(self.message)

    def _check_publishers(self):
        try:
            count = self.count_publishers(self.policy_topic)
        except Exception:
            return
        if count > 1:
            self.mode = 'FAULT'
            self.request_id = ''
            self.message = f'检测到 {count} 个策略发布者，授权已撤销'
            self.get_logger().error(self.message)

    def _ack_current(self, now):
        if self.last_ack is None:
            return None
        if now - self.last_ack_at > POLICY_TTL_SECONDS * 3.0:
            return None
        return self.last_ack

    def _advance_calibration(self, now):
        ack = self._ack_current(now)
        if ack is None:
            return
        self.watch.observe(ack, now)
        status = self.watch.check(now)
        if status == 'READY':
            self.mode = 'IDLE'
            self.message = f'校准完成: bias_epoch={ack.bias_epoch}'
            self.last_result = self.message
            self.get_logger().info(self.message)
            self.request_id = ''
            self.watch.reset()
            return
        if status == 'REJECTED':
            self.mode = 'IDLE'
            self.message = '校准被拒绝，请查看去偏节点诊断'
            self.get_logger().warning(self.message)
            self.request_id = ''
            self.watch.reset()
            return
        if status == 'TIMEOUT':
            self.mode = 'IDLE'
            self.message = '校准结果超时，已撤销授权'
            self.get_logger().warning(self.message)
            self.request_id = ''
            self.watch.reset()
            return
        if not self.trigger_sent:
            # Only call the node after it has acknowledged this exact request.
            if (ack.session == self.session
                    and ack.calibration_request_id == self.request_id
                    and ack.seq >= self.watch.seq):
                self._call_calibrate()
                self.trigger_sent = True

    def _call_calibrate(self):
        if not self.calibrate_client.service_is_ready():
            self.message = '去偏节点校准服务不可用'
            self.get_logger().warning(self.message)
            self.mode = 'IDLE'
            self.request_id = ''
            self.watch.reset()
            return
        future = self.calibrate_client.call_async(Trigger.Request())
        future.add_done_callback(self._on_calibrate_result)

    def _on_calibrate_result(self, future):
        try:
            response = future.result()
        except Exception as error:
            self.message = f'校准调用失败: {error}'
            self.get_logger().error(self.message)
            self.mode = 'IDLE'
            self.request_id = ''
            self.watch.reset()
            return
        if not response.success:
            self.message = f'校准未武装: {response.message}'
            self.get_logger().warning(self.message)
            self.mode = 'IDLE'
            self.request_id = ''
            self.watch.reset()
            return
        self.message = response.message

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------
    def _on_calibration_start(self, request, response):
        del request
        now = time.monotonic()
        if self.mode == 'FAULT':
            response.success = False
            response.message = self.message
            return response
        if self.mode == 'CALIBRATING':
            response.success = False
            response.message = f'校准已在进行中: {self.request_id}'
            return response
        if self.mode == 'RESIDUAL':
            response.success = False
            response.message = '请先撤销残差学习授权'
            return response
        if not self.calibrate_client.service_is_ready():
            response.success = False
            response.message = '去偏节点校准服务不可用'
            return response
        self.mode = 'CALIBRATING'
        self.request_id = uuid.uuid4().hex[:12]
        self.request_started = now
        self.trigger_sent = False
        ack = self._ack_current(now)
        self.watch.start(
            self.request_id,
            ack.bias_epoch if ack is not None else 0,
            self.seq,
            now)
        self.message = '已授权一次校准；请保持车辆物理静止'
        response.success = True
        response.message = f'{self.message} request={self.request_id}'
        self.get_logger().info(response.message)
        return response

    def _on_calibration_cancel(self, request, response):
        del request
        was_active = self.mode == 'CALIBRATING'
        self.mode = 'IDLE'
        self.request_id = ''
        self.watch.reset()
        self.message = '校准授权已撤销'
        if self.cancel_client.service_is_ready():
            future = self.cancel_client.call_async(Trigger.Request())
            future.add_done_callback(lambda _f: None)
        response.success = was_active
        response.message = self.message if was_active else '当前没有进行中的校准'
        return response

    def _on_residual_allow(self, request, response):
        del request
        now = time.monotonic()
        ack = self._ack_current(now)
        if self.mode == 'CALIBRATING':
            response.success = False
            response.message = '校准进行中，不能同时允许残差学习'
            return response
        if ack is None or not ack.ready:
            response.success = False
            response.message = 'IMU 尚未完成有效校准，不能允许残差学习'
            return response
        self.mode = 'RESIDUAL'
        self.residual_deadline = now + self.residual_allow_seconds
        self.message = (f'已允许残差学习 {self.residual_allow_seconds:.0f}s；'
                        '出现任务、接管或运动迹象时必须撤销')
        response.success = True
        response.message = self.message
        self.get_logger().info(response.message)
        return response

    def _on_residual_revoke(self, request, response):
        del request
        was_active = self.mode == 'RESIDUAL'
        if was_active:
            self.mode = 'IDLE'
            self.message = '残差学习授权已撤销'
        response.success = True
        response.message = self.message
        return response

    # ------------------------------------------------------------------
    # Inputs and outputs
    # ------------------------------------------------------------------
    def _on_ack(self, message):
        now = time.monotonic()
        try:
            self.last_ack = parse_ack(message.data, now)
        except ProtocolError as error:
            self.get_logger().warning(f'忽略无效 ack: {error}')
            return
        self.last_ack_at = now

    def _publish_status(self, now):
        ack = self._ack_current(now)
        payload = {
            'schema': POLICY_SCHEMA_VERSION,
            'session': self.session,
            'seq': self.seq,
            'mode': self.mode,
            'motion_state': self._motion_state(),
            'request_id': self.request_id,
            'allow_calibrate': self._allow_calibrate(now),
            'allow_residual': self._allow_residual(now),
            'residual_remaining': (max(0.0, self.residual_deadline - now)
                                   if self.mode == 'RESIDUAL' else 0.0),
            'bias_epoch': None if ack is None else ack.bias_epoch,
            'imu_ready': None if ack is None else ack.ready,
            'imu_state': None if ack is None else ack.state,
            'frozen': None if ack is None else ack.frozen,
            'message': self.message,
            'last_result': self.last_result,
        }
        message = String()
        message.data = json.dumps(payload, sort_keys=True)
        self.status_pub.publish(message)


def main():
    import rclpy

    rclpy.init()
    node = MotionPolicyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
