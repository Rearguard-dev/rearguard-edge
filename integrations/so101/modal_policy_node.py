#!/usr/bin/env python3
"""ROS 2 bridge from physical SO-101 observations to Modal policy chunks."""

from __future__ import annotations

import argparse
import base64
import io
import json
import math
import os
import queue
import threading
import time
import urllib.error
import urllib.request
import uuid
from collections import deque
from typing import Any

import numpy as np
import rclpy
from PIL import Image as PillowImage
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import CompressedImage, Image, JointState
from std_msgs.msg import Bool, Float64MultiArray, MultiArrayDimension, String
from std_srvs.srv import SetBool

from recovery_client import RecoveryClientGate


JOINT_ORDER = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
]
JOINT_LIMITS = np.array(
    [
        (-1.91986, 1.91986),
        (-1.74533, 1.74533),
        (-1.69, 1.69),
        (-1.65806, 1.65806),
        (-2.74385, 2.84121),
        (-0.174533, 1.74533),
    ],
    dtype=np.float64,
)


class ModalHTTPError(RuntimeError):
    def __init__(self, status: int, detail: str):
        self.status = status
        super().__init__(f"Modal HTTP {status}: {detail}")


def _limit_command_step(
    target: np.ndarray, current: np.ndarray, max_step_degrees: float
) -> tuple[np.ndarray, bool]:
    """Scale the full joint delta so its largest component fits the limit."""
    max_step = math.radians(max_step_degrees)
    delta = target - current
    largest = float(np.max(np.abs(delta)))
    if largest <= max_step:
        return target.copy(), False
    return current + delta * (max_step / largest), True


def _blend_action_chunk(
    actions: np.ndarray, anchor: np.ndarray, blend_steps: int
) -> np.ndarray:
    """Ease a fresh chunk away from the measured pose at its activation time."""
    blended = np.asarray(actions, dtype=np.float64).copy()
    count = min(max(0, blend_steps), len(blended))
    if count == 0:
        return blended
    weights = np.linspace(1.0 / count, 1.0, count, dtype=np.float64)[:, None]
    blended[:count] = anchor + weights * (blended[:count] - anchor)
    return blended


def _rotate_image(image: np.ndarray, degrees: int) -> np.ndarray:
    if degrees == 0:
        return image
    if degrees == 180:
        return np.ascontiguousarray(image[::-1, ::-1])
    raise ValueError(f"unsupported image rotation: {degrees}")


def _camera_topic(topic: str, transport: str) -> str:
    if transport == "raw":
        if topic.endswith(("/compressed", "/zstd", "/compressedDepth")):
            raise ValueError("raw camera transport requires a sensor_msgs/Image topic")
        return topic
    if topic.endswith(("/zstd", "/compressedDepth")):
        raise ValueError("compressed policy transport requires color JPEG, not Zstd/depth")
    return topic if topic.endswith("/compressed") else topic.rstrip("/") + "/compressed"


def _degrees(values: np.ndarray) -> str:
    """Render a six-joint radians vector compactly for operator diagnostics."""
    return "[" + ", ".join(f"{value:.1f}" for value in np.rad2deg(values)) + "]"


def _http_json(
    url: str,
    proxy_token: str,
    timeout: float,
    payload: dict[str, Any] | None = None,
) -> dict[str, Any]:
    try:
        token_id, token_secret = proxy_token.split(".", 1)
    except ValueError as exc:
        raise RuntimeError(
            "Modal Proxy Token must be the combined wk-<id>.ws-<secret> value"
        ) from exc
    if not token_id.startswith("wk-") or not token_secret.startswith("ws-"):
        raise RuntimeError(
            "Modal Proxy Token must be the combined wk-<id>.ws-<secret> value"
        )
    # Send Modal's native pair. Some HTTP redirect/proxy paths do not preserve
    # the generic Authorization header, while these headers are explicitly
    # recognized by Modal's proxy-auth layer.
    headers = {
        "Modal-Key": token_id,
        "Modal-Secret": token_secret,
        "Accept": "application/json",
    }
    data = None
    method = "GET"
    if payload is not None:
        data = json.dumps(payload, allow_nan=False, separators=(",", ":")).encode(
            "utf-8"
        )
        headers["Content-Type"] = "application/json"
        method = "POST"
    request = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            body = response.read()
    except urllib.error.HTTPError as exc:
        detail = exc.read(2048).decode("utf-8", errors="replace")
        raise ModalHTTPError(exc.code, detail) from exc
    except urllib.error.URLError as exc:
        raise RuntimeError(f"Modal connection failed: {exc.reason}") from exc
    try:
        decoded = json.loads(body)
    except json.JSONDecodeError as exc:
        raise RuntimeError("Modal returned non-JSON data") from exc
    if not isinstance(decoded, dict):
        raise RuntimeError("Modal response must be a JSON object")
    return decoded


class ModalPolicyBridge(Node):
    def __init__(self, args: argparse.Namespace):
        super().__init__("modal_policy_bridge")
        self.args = args
        self.camera_transport = args.camera_transport
        self.camera_topics = [
            _camera_topic(args.external_topic, self.camera_transport),
            _camera_topic(args.wrist_topic, self.camera_transport),
        ]
        self.latest_state: np.ndarray | None = None
        self.latest_state_at = 0.0
        self.latest_images: dict[str, np.ndarray | bytes] = {}
        self.latest_image_at: dict[str, float] = {}
        self.armed = False
        self.healthy = False
        self.gate_epoch = 0
        self.actions: deque[np.ndarray] = deque()
        self.completed: queue.SimpleQueue[dict[str, Any]] = queue.SimpleQueue()
        self.inflight: dict[str, Any] | None = None
        self.step_count = 0
        self.command_count = 0
        self.observation_id = 0
        self.ever_published = False
        self.starved_at: float | None = None
        self.finished = False
        self.disarm_requested = False
        self.limited_command_count = 0
        self.episode_start_state: np.ndarray | None = None
        self.last_command: np.ndarray | None = None
        self.recovery_gate = None
        self.recovery_started_at = None
        self.recovery_observation_ns = -1
        self.sensor_source_ns = {}
        if args.recovery_binding:
            with open(args.recovery_binding, encoding='utf-8') as source:
                snapshot = json.load(source)
            if snapshot['binding']['joint_order'] != JOINT_ORDER:
                raise ValueError('recovery binding joint order differs from SO101')
            self.recovery_gate = RecoveryClientGate(snapshot)
            if any(a < lo or b > hi for a, b, (lo, hi) in
                   zip(self.recovery_gate.lower, self.recovery_gate.upper, JOINT_LIMITS)):
                raise ValueError('recovery limits exceed SO101 hardware limits')

        self.control_callbacks = MutuallyExclusiveCallbackGroup()
        # Serialize input snapshots, recovery transitions and sole command output.
        # HTTP inference remains on its worker thread.
        self.sensor_callbacks = self.control_callbacks if self.recovery_gate else ReentrantCallbackGroup()
        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            JointState,
            "/joint_states",
            self._on_joints,
            10,
            callback_group=self.sensor_callbacks,
        )
        camera_type = CompressedImage if self.camera_transport == "compressed" else Image
        camera_callback = (
            self._on_compressed_image if self.camera_transport == "compressed" else self._on_image
        )
        active_camera_topics = self.camera_topics[:1] if args.scene_only else self.camera_topics
        for topic in dict.fromkeys(active_camera_topics):
            self.create_subscription(
                camera_type,
                topic,
                lambda msg, selected=topic: camera_callback(msg, selected),
                sensor_qos,
                callback_group=self.sensor_callbacks,
            )
        self.create_subscription(
            Bool,
            "/so101/armed",
            self._on_armed,
            latched_qos,
            callback_group=self.control_callbacks,
        )
        self.create_subscription(
            Bool,
            "/so101/healthy",
            self._on_healthy,
            latched_qos,
            callback_group=self.control_callbacks,
        )
        self.command_publisher = self.create_publisher(
            Float64MultiArray,
            self.recovery_gate.command_topic if self.recovery_gate else "/arm_controller/commands", 10
        )
        if self.recovery_gate:
            self.recovery_ack_publisher = self.create_publisher(String, self.recovery_gate.ack_topic, 10)
            self.create_subscription(String, self.recovery_gate.request_topic,
                                     self._on_recovery_request, 10,
                                     callback_group=self.control_callbacks)
            self.get_logger().warning(
                'recovery client enabled for binding ' + self.recovery_gate.binding_hash +
                '; controller ownership and workcell readiness require separate integration'
            )
        self.disarm_client = self.create_client(SetBool, "/so101/enable")

        self.get_logger().info(
            "warming authenticated Modal inference endpoint with a discarded request..."
        )
        health = self._warm_endpoint()
        self.chunk_steps = health.get("actions_per_chunk")
        if (
            health.get("action_units") != "radians"
            or health.get("action_dimension") != 6
            or health.get("image_roles") != ["external", "wrist"]
            or type(self.chunk_steps) is not int
            or not 1 <= self.chunk_steps <= 1000
        ):
            raise RuntimeError("incompatible Modal policy contract")
        self.checkpoint = health.get("checkpoint")
        self.policy_type = health.get("policy_type")
        self.coordinate_convention = health.get("coordinate_convention")
        self.policy_seed = health.get("policy_seed")
        if not self.checkpoint:
            raise RuntimeError("Modal health omitted checkpoint")
        if self.policy_type == "molmoact2" and type(self.policy_seed) is not int:
            raise RuntimeError("MolmoAct2 health omitted deterministic policy seed")
        if args.refill_threshold is None:
            args.refill_threshold = (
                0 if self.policy_type == "molmoact2" else int(self.chunk_steps * 0.7)
            )
        if args.wrist_rotation is None:
            args.wrist_rotation = 180 if self.policy_type == "molmoact2" else 0
        if args.chunk_blend_steps is None:
            args.chunk_blend_steps = 10 if self.policy_type == "molmoact2" else 0
        if args.starvation_grace is None:
            args.starvation_grace = 2.0 if self.policy_type == "molmoact2" else 0.2
        if not 0 <= args.refill_threshold < self.chunk_steps:
            raise ValueError("refill threshold must be smaller than the model chunk")
        self.get_logger().info(
            "Modal policy ready: "
            f"{health.get('checkpoint', 'unknown checkpoint')} on "
            f"{health.get('gpu', health.get('device', 'unknown device'))}; "
            f"chunk={health.get('actions_per_chunk', '?')}; "
            f"seed={self.policy_seed if self.policy_seed is not None else 'model-default'}"
        )
        self.get_logger().info(
            f"effective policy settings: task={args.task!r}; "
            f"units={self.coordinate_convention}; hz={args.hz:g}; "
            f"camera_transport={self.camera_transport}; "
            f"external={self.camera_topics[0]}; wrist={self.camera_topics[1]}; "
            f"scene_only={args.scene_only}; wrist_rotation={args.wrist_rotation}; "
            f"blend_steps={args.chunk_blend_steps}; refill={args.refill_threshold}; "
            f"max_step_degrees={args.max_step_degrees:g}"
        )
        self.create_timer(
            1.0 / args.hz, self._step, callback_group=self.control_callbacks
        )
        self.get_logger().info(
            "bridge up; waiting for fresh /joint_states, external+wrist images, "
            "/so101/healthy=true, and /so101/armed=true"
        )
        if args.scene_only:
            self.get_logger().warning(
                "scene-only mode enabled; duplicating the external camera into both "
                "MolmoAct2 image inputs and ignoring the wrist image"
            )
        elif args.wrist_rotation:
            self.get_logger().info(
                f"rotating wrist camera {args.wrist_rotation} degrees for policy input"
            )

    def _warm_endpoint(self) -> dict[str, Any]:
        deadline = time.monotonic() + self.args.warm_timeout
        last_error: Exception | None = None
        warmup_id = f"warmup-{uuid.uuid4().hex}"
        gray_image = np.full((240, 320, 3), 127, dtype=np.uint8)
        encoded_image = self._encode_jpeg(gray_image)
        payload = {
            "request_id": warmup_id,
            "observation_id": 0,
            "state": [0.0] * len(JOINT_ORDER),
            "external_image_jpeg_b64": encoded_image,
            "wrist_image_jpeg_b64": encoded_image,
            "task": self.args.task,
        }
        while time.monotonic() < deadline:
            try:
                result = _http_json(
                    self.args.infer_url,
                    self.args.proxy_token,
                    max(1.0, deadline - time.monotonic()),
                    payload,
                )
                if (
                    result.get("status") != "ready"
                    or result.get("request_id") != warmup_id
                    or result.get("observation_id") != 0
                ):
                    raise RuntimeError("unexpected inference warmup response")
                return result
            except ModalHTTPError as exc:
                if exc.status in (400, 401, 403, 404, 422):
                    raise RuntimeError(
                        "Modal inference warmup is not retryable; check the endpoint URL "
                        f"and Proxy Token: {exc}"
                    ) from exc
                last_error = exc
                self.get_logger().warning(f"Modal inference not ready yet: {exc}")
                time.sleep(min(5.0, max(0.0, deadline - time.monotonic())))
            except Exception as exc:  # startup retries include cold-start timeouts
                last_error = exc
                self.get_logger().warning(f"Modal inference not ready yet: {exc}")
                time.sleep(min(5.0, max(0.0, deadline - time.monotonic())))
        raise RuntimeError(
            f"Modal inference endpoint did not become ready: {last_error}"
        )

    def _on_joints(self, msg: JointState) -> None:
        by_name = dict(zip(msg.name, msg.position))
        if all(name in by_name for name in JOINT_ORDER):
            self.latest_state = np.array(
                [by_name[name] for name in JOINT_ORDER], dtype=np.float64
            )
            self.latest_state_at = time.monotonic()
            self._record_source_stamp('joints', msg)

    def _record_source_stamp(self, name, msg):
        if getattr(self, 'recovery_gate', None) is None:
            return
        now = self.get_clock().now().nanoseconds
        try:
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            valid = 0 < stamp <= now and now - stamp <= self.args.max_observation_age * 1e9
        except AttributeError:
            valid, stamp = False, -1
        self.sensor_source_ns[name] = stamp if valid else -1

    def _recovery_input_stamp(self):
        topics = self.camera_topics[:1] if self.args.scene_only else self.camera_topics
        return min(self.sensor_source_ns.get(key, -1) for key in ['joints', *topics])

    def _invalidate_policy_work(self):
        self.gate_epoch += 1
        self.actions.clear()
        self.inflight = None  # Network work may finish; its request identity is retired.
        self.starved_at = None
        self.last_command = None

    def _on_recovery_request(self, msg):
        def nonfinite(value):
            raise ValueError('nonfinite recovery JSON')
        try:
            if len(msg.data) > 1024 * 1024:
                return
            request = json.loads(msg.data, parse_constant=nonfinite)
        except (ValueError, TypeError, RecursionError):
            return
        gate = self.recovery_gate
        before = (gate.blocked, gate.transaction)
        if gate.handle(request):
            self._invalidate_policy_work()
            self.recovery_started_at = time.monotonic()
            self.recovery_observation_ns = -1
            self.get_logger().warning('recovery prepare: policy queue invalidated; awaiting new observations')
        elif gate.blocked and before != (gate.blocked, gate.transaction):
            self._invalidate_policy_work()
        elif before[0] and not gate.blocked:
            self.recovery_started_at = None
            self.starved_at = None
            self.get_logger().info('verified recovery authority transfer received; releasing staged command')

    def _recovery_step(self):
        gate = self.recovery_gate
        if gate.transaction is None:
            return
        if time.monotonic() - self.recovery_started_at > self.args.recovery_handback_timeout:
            self._request_disarm('recovery client handback timed out')
            return
        if gate.candidate is None:
            if self._recovery_input_stamp() < gate.transaction['prepared_after_ns']:
                return
            if self.actions:
                target = np.clip(self.actions.popleft(), gate.lower, gate.upper)
                target, _ = _limit_command_step(target, self.latest_state, self.args.max_step_degrees)
                if not gate.stage(gate.command_epoch, target.tolist(), self.recovery_observation_ns):
                    self._request_disarm('recovery client could not stage a fresh command')
                    return
            elif self.inflight is None:
                self._start_request()
        acknowledgement = gate.acknowledgement(self.get_clock().now().nanoseconds)
        if acknowledgement:
            self.recovery_ack_publisher.publish(String(data=json.dumps(acknowledgement, allow_nan=False)))

    def _on_image(self, msg: Image, topic: str) -> None:
        if msg.encoding not in ("rgb8", "bgr8"):
            self.get_logger().warning(
                f"unsupported image encoding {msg.encoding} on {topic}", once=True
            )
            return
        try:
            rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
            image = rows[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
        except ValueError:
            self.get_logger().warning(
                f"malformed image on {topic}", throttle_duration_sec=1.0
            )
            return
        if msg.encoding == "bgr8":
            image = image[:, :, ::-1]
        self.latest_images[topic] = image.copy()
        self.latest_image_at[topic] = time.monotonic()
        self._record_source_stamp(topic, msg)

    def _on_compressed_image(self, msg: CompressedImage, topic: str) -> None:
        # Retain immutable JPEG bytes from ROS. Header validation does not
        # decode RGB pixels; malformed/unsupported frames never refresh liveness.
        data = bytes(msg.data)
        codec = msg.format.lower()
        if (codec and "jpeg" not in codec and "jpg" not in codec) or not (
            4 <= len(data) <= 16 * 1024 * 1024
            and data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9")
        ):
            self.get_logger().warning(
                f"unsupported or malformed JPEG on {topic}", throttle_duration_sec=1.0
            )
            return
        try:
            with PillowImage.open(io.BytesIO(data)) as image:
                if image.format != "JPEG" or not 0 < image.width * image.height <= 16777216:
                    raise ValueError("invalid JPEG dimensions")
                image.verify()
        except (OSError, ValueError, PillowImage.DecompressionBombError):
            self.get_logger().warning(
                f"malformed JPEG on {topic}", throttle_duration_sec=1.0
            )
            return
        self.latest_images[topic] = data
        self.latest_image_at[topic] = time.monotonic()
        self._record_source_stamp(topic, msg)

    def _on_armed(self, msg: Bool) -> None:
        was_armed = self.armed
        self.armed = bool(msg.data)
        if self.armed == was_armed:
            return
        if not self.armed and getattr(self, 'recovery_gate', None):
            self.recovery_gate.abort()
            self.inflight = None
        self.gate_epoch += 1
        self.actions.clear()
        self.starved_at = None
        if self.armed:
            if self.finished:
                # A bounded run is one-shot. Require a fresh process before a
                # second episode so an accidental arm command cannot repeat
                # the completed action budget.
                self.disarm_requested = False
                self._request_disarm(
                    "episode already completed; restart the policy bridge before re-arming"
                )
                return
            self.step_count = 0
            self.command_count = 0
            self.limited_command_count = 0
            self.episode_start_state = None
            self.last_command = None
            self.ever_published = False
            self.disarm_requested = False
            self.get_logger().warning(
                "hardware gate ARMED; requesting a fresh Modal action chunk"
            )
        else:
            self.get_logger().warning("hardware gate DISARMED; cloud policy paused")

    def _on_healthy(self, msg: Bool) -> None:
        was_healthy = self.healthy
        self.healthy = bool(msg.data)
        if not self.healthy:
            self.actions.clear()
            if getattr(self, 'recovery_gate', None) and (was_healthy or self.recovery_gate.transaction):
                self.recovery_gate.abort()
                self._invalidate_policy_work()

    def _observation_ages(self) -> dict[str, float | None]:
        now = time.monotonic()
        external_age = (
            None
            if self.camera_topics[0] not in self.latest_images
            else now - self.latest_image_at[self.camera_topics[0]]
        )
        wrist_age = (
            external_age
            if getattr(self.args, "scene_only", False)
            else (
                None
                if self.camera_topics[1] not in self.latest_images
                else now - self.latest_image_at[self.camera_topics[1]]
            )
        )
        return {
            "joint_states": (
                None if self.latest_state is None else now - self.latest_state_at
            ),
            "external_camera": external_age,
            "wrist_camera": wrist_age,
        }

    def _observations_fresh(self) -> bool:
        fresh = all(
            age is not None and age <= self.args.max_observation_age
            for age in self._observation_ages().values()
        )
        if fresh and getattr(self, 'recovery_gate', None):
            stamp = self._recovery_input_stamp()
            now = self.get_clock().now().nanoseconds
            fresh = 0 < stamp <= now and now - stamp <= self.args.max_observation_age * 1e9
        return fresh

    def _stale_observation_reason(self) -> str:
        rendered = ", ".join(
            f"{name}={'missing' if age is None else f'{age:.3f}s'}"
            for name, age in self._observation_ages().items()
        )
        return (
            f"joint or camera observations became stale ({rendered}; "
            f"limit={self.args.max_observation_age:.3f}s)"
        )

    def _encode_jpeg(self, image: np.ndarray) -> str:
        output = io.BytesIO()
        PillowImage.fromarray(image, mode="RGB").save(
            output, format="JPEG", quality=self.args.jpeg_quality, optimize=False
        )
        return base64.b64encode(output.getvalue()).decode("ascii")

    def _camera_payload(self, frame: np.ndarray | bytes, rotation: int = 0) -> str:
        if isinstance(frame, bytes):
            if rotation == 0:
                return base64.b64encode(frame).decode("ascii")
            with PillowImage.open(io.BytesIO(frame)) as image:
                frame = np.asarray(image.convert("RGB"))
        return self._encode_jpeg(_rotate_image(frame, rotation))

    def _start_request(self) -> None:
        if self.inflight is not None or not self._observations_fresh():
            return
        # Snapshot frame references once. JPEG bytes are immutable; raw callbacks
        # replace arrays rather than modifying an in-flight observation.
        external_frame = self.latest_images[self.camera_topics[0]]
        wrist_frame = (
            external_frame if self.args.scene_only else self.latest_images[self.camera_topics[1]]
        )
        self.observation_id += 1
        request_id = f"{uuid.uuid4().hex}-{self.observation_id}"
        metadata = {
            "request_id": request_id,
            "observation_id": self.observation_id,
            "epoch": self.gate_epoch,
            "command_count": self.command_count,
            "started": time.monotonic(),
        }
        if getattr(self, 'recovery_gate', None):
            metadata['recovery_command_epoch'] = self.recovery_gate.command_epoch
            metadata['recovery_observation_ns'] = self._recovery_input_stamp()
        external_payload = self._camera_payload(external_frame)
        wrist_payload = (
            external_payload if self.args.scene_only
            else self._camera_payload(wrist_frame, self.args.wrist_rotation)
        )
        payload = {
            "request_id": request_id,
            "observation_id": self.observation_id,
            "state": self.latest_state.astype(float).tolist(),
            "external_image_jpeg_b64": external_payload,
            "wrist_image_jpeg_b64": wrist_payload,
            "task": self.args.task,
        }
        metadata["input_state"] = payload["state"]
        self.inflight = metadata

        def worker() -> None:
            try:
                response = _http_json(
                    self.args.infer_url,
                    self.args.proxy_token,
                    self.args.request_timeout,
                    payload,
                )
                self.completed.put({"metadata": metadata, "response": response})
            except Exception as exc:
                self.completed.put({"metadata": metadata, "error": str(exc)})

        threading.Thread(
            target=worker, daemon=True, name="modal-policy-request"
        ).start()
        self.get_logger().info(
            f"sent observation {self.observation_id} to Modal "
            f"(local queue={len(self.actions)})"
        )

    def _take_completion(self) -> None:
        try:
            completed = self.completed.get_nowait()
        except queue.Empty:
            return
        metadata = completed["metadata"]
        if (
            self.inflight is None
            or metadata["request_id"] != self.inflight["request_id"]
        ):
            self.get_logger().warning("ignored an obsolete Modal response")
            return
        self.inflight = None
        if "error" in completed:
            self.get_logger().error(f"Modal inference failed: {completed['error']}")
            if self.armed:
                self._request_disarm("Modal inference failure")
            return
        if metadata["epoch"] != self.gate_epoch or not self.armed or not self.healthy:
            self.get_logger().warning(
                "discarded Modal response after gate/health changed"
            )
            return
        if getattr(self, 'recovery_gate', None):
            if metadata.get('recovery_command_epoch') != self.recovery_gate.command_epoch:
                return
            self.recovery_observation_ns = metadata['recovery_observation_ns']

        response = completed["response"]
        if (
            response.get("request_id") != metadata["request_id"]
            or response.get("observation_id") != metadata["observation_id"]
            or response.get("action_units") != "radians"
            or response.get("checkpoint") != self.checkpoint
            or response.get("policy_type") != self.policy_type
            or response.get("coordinate_convention") != self.coordinate_convention
            or response.get("policy_seed") != self.policy_seed
        ):
            self.get_logger().error(
                "Modal response identity or units did not match the request"
            )
            self._request_disarm("invalid Modal response metadata")
            return
        try:
            actions = np.asarray(response["actions"], dtype=np.float64)
        except (KeyError, TypeError, ValueError):
            actions = np.empty((0, 0), dtype=np.float64)
        if actions.shape != (self.chunk_steps, 6) or not np.isfinite(actions).all():
            self.get_logger().error(
                f"invalid Modal action array shape/content: {actions.shape}"
            )
            self._request_disarm("invalid Modal action chunk")
            return

        elapsed_steps = self.command_count - metadata["command_count"]
        if elapsed_steps >= len(actions):
            self.get_logger().error(
                f"Modal response was obsolete by {elapsed_steps} control steps"
            )
            self._request_disarm("obsolete Modal action chunk")
            return
        if metadata["observation_id"] <= 3:
            input_state = metadata.get("input_state")
            self.get_logger().info(
                f"raw model observation {metadata['observation_id']} "
                "(joint order: shoulder_pan, shoulder_lift, elbow_flex, "
                "wrist_flex, wrist_roll, gripper; before blending/clipping): "
                f"input={_degrees(np.asarray(input_state)) if input_state is not None else 'unavailable'} deg; "
                f"first={_degrees(actions[0])} deg; "
                f"next={_degrees(actions[max(0, elapsed_steps)])} deg; "
                f"min={_degrees(actions.min(axis=0))} deg; "
                f"max={_degrees(actions.max(axis=0))} deg"
            )
        fresh_actions = actions[max(0, elapsed_steps) :]
        fresh_actions = _blend_action_chunk(
            fresh_actions, self.latest_state, self.args.chunk_blend_steps
        )
        self.actions = deque(fresh_actions)
        self.starved_at = None
        elapsed = time.monotonic() - metadata["started"]
        timings = response.get("timings_ms", {})
        self.get_logger().info(
            f"received observation {metadata['observation_id']} in {elapsed:.3f}s; "
            f"server inference={timings.get('inference', '?')}ms, "
            f"skipped={elapsed_steps}, queued={len(self.actions)}"
        )

    def _request_disarm(self, reason: str) -> None:
        if self.disarm_requested:
            return
        self.disarm_requested = True
        self.actions.clear()
        if getattr(self, 'recovery_gate', None):
            self.recovery_gate.abort()
            self._invalidate_policy_work()
        self.get_logger().error(f"requesting hardware disarm: {reason}")
        if not self.disarm_client.service_is_ready():
            self.get_logger().error("/so101/enable is unavailable; use ./arm.sh off")
            return
        request = SetBool.Request()
        request.data = False
        self.disarm_client.call_async(request)

    def _step(self) -> None:
        self._take_completion()
        if self.finished or self.disarm_requested or not self.armed or not self.healthy:
            return
        if not self._observations_fresh():
            self._request_disarm(self._stale_observation_reason())
            return
        gate = getattr(self, 'recovery_gate', None)
        if gate and gate.blocked:
            self._recovery_step()
            return
        resumed_command = gate.take() if gate else None

        actions_remaining = (
            self.args.max_actions - self.step_count if self.args.max_actions else None
        )
        needs_more_actions = (
            actions_remaining is None or len(self.actions) < actions_remaining
        )
        if (
            self.inflight is None
            and len(self.actions) <= self.args.refill_threshold
            and needs_more_actions
        ):
            self._start_request()

        if not self.actions and resumed_command is None:
            if not self.ever_published:
                return
            if self.starved_at is None:
                self.starved_at = time.monotonic()
                self.get_logger().warning(
                    "local action queue empty; waiting briefly for Modal"
                )
            elif time.monotonic() - self.starved_at >= self.args.starvation_grace:
                self._request_disarm("cloud action queue starvation")
            return

        self.starved_at = None
        target = np.asarray(resumed_command) if resumed_command is not None else self.actions.popleft()
        target = np.clip(target, gate.lower if gate else JOINT_LIMITS[:, 0],
                         gate.upper if gate else JOINT_LIMITS[:, 1])
        policy_target = target.copy()
        measured_state = self.latest_state.copy()
        target, was_limited = _limit_command_step(
            target, measured_state, self.args.max_step_degrees
        )
        if was_limited:
            if resumed_command is not None:
                self._request_disarm('staged recovery command no longer matches the measured start')
                return
            self.limited_command_count += 1
            if self.limited_command_count == 1 or self.limited_command_count % 25 == 0:
                self.get_logger().warning(
                    "limited policy command to "
                    f"{self.args.max_step_degrees:g} degrees from measured state "
                    f"(count={self.limited_command_count})"
                )
        if not all(math.isfinite(float(value)) for value in target):
            self._request_disarm("non-finite command after validation")
            return
        if self.episode_start_state is None:
            self.episode_start_state = measured_state.copy()
        self.last_command = target.copy()
        if gate:
            if not gate.submit(gate.command_epoch, target.tolist()):
                self._request_disarm('recovery client refused nominal output')
                return
            target = np.asarray(gate.take())
        command = Float64MultiArray(data=target.tolist())
        if gate:
            # Keep the existing vector message type and tag its layout for the
            # serial driver's independent epoch/freshness gate. Bare publishers
            # cannot bypass recovery by writing to the nominal command topic.
            command.layout.dim = [MultiArrayDimension(size=len(target), stride=len(target), label=json.dumps({
                'schema_version': 1, 'binding_hash': gate.binding_hash,
                **({'execution_binding_hash':gate.execution_hash} if gate.execution_hash is not None else {}),
                'command_epoch': gate.command_epoch, 't_ns': self.get_clock().now().nanoseconds}, allow_nan=False))]
        self.command_publisher.publish(command)
        self.command_count += 1
        self.step_count += 1
        self.ever_published = True
        if self.step_count <= 5 or self.step_count % 25 == 0:
            self.get_logger().info(
                f"[step {self.step_count}] measured={_degrees(measured_state)} deg; "
                f"policy={_degrees(policy_target)} deg; "
                f"sent={_degrees(target)} deg; "
                f"delta={_degrees(target - measured_state)} deg; "
                f"queue={len(self.actions)}, "
                f"inference={'pending' if self.inflight else 'idle'}"
            )
        if self.args.max_actions and self.step_count >= self.args.max_actions:
            self.finished = True
            time.sleep(0.05)
            observed = self.latest_state.copy()
            self.get_logger().info(
                "episode measured motion: "
                f"start={_degrees(self.episode_start_state)} deg; "
                f"observed={_degrees(observed)} deg; "
                f"change={_degrees(observed - self.episode_start_state)} deg; "
                f"last-command-error={_degrees(self.last_command - observed)} deg"
            )
            self._request_disarm(
                f"episode limit reached ({self.args.max_actions} actions)"
            )


def _derive_health_url(infer_url: str) -> str:
    for label in ("policy", "smolvla"):
        if f"{label}-infer" in infer_url:
            return infer_url.replace(f"{label}-infer", f"{label}-health")
    raise ValueError(
        "--health-url is required when it cannot be derived from --infer-url"
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--infer-url", default=os.environ.get("SO101_MODAL_INFER_URL", "").strip()
    )
    parser.add_argument(
        "--health-url", default=os.environ.get("SO101_MODAL_HEALTH_URL", "").strip()
    )
    parser.add_argument(
        "--proxy-token", default=os.environ.get("SO101_MODAL_PROXY_TOKEN", "").strip()
    )
    parser.add_argument(
        "--task",
        required=True,
        help="natural-language instruction sent to the selected policy",
    )
    parser.add_argument("--hz", type=float, default=30.0)
    parser.add_argument("--refill-threshold", type=int, default=None)
    parser.add_argument(
        "--camera-transport", choices=("compressed", "raw"), default="compressed",
        help="ROS 2 image transport; compressed reuses published color JPEG frames",
    )
    parser.add_argument("--external-topic", default="/camera/image_raw")
    parser.add_argument("--wrist-topic", default="/wrist_camera/image_raw")
    parser.add_argument(
        "--scene-only",
        action="store_true",
        help="duplicate the external frame into both model inputs (MolmoAct2 diagnostic)",
    )
    parser.add_argument(
        "--wrist-rotation",
        type=int,
        choices=(0, 180),
        default=None,
        help="policy-input wrist rotation; default is 180 for MolmoAct2 and 0 otherwise",
    )
    parser.add_argument(
        "--chunk-blend-steps",
        type=int,
        default=None,
        help="fresh-chunk easing steps; default is 10 for MolmoAct2 and 0 otherwise",
    )
    parser.add_argument("--max-actions", type=int, default=750)
    parser.add_argument('--recovery-binding', help='exported approved workflow snapshot with recovery binding')
    parser.add_argument('--recovery-handback-timeout', type=float, default=30.0)
    parser.add_argument("--max-observation-age", type=float, default=0.25)
    parser.add_argument(
        "--jpeg-quality", type=int, default=85,
        help="JPEG encoding quality for raw or rotated frames; unrotated ROS JPEG is reused unchanged",
    )
    parser.add_argument("--request-timeout", type=float, default=30.0)
    parser.add_argument("--warm-timeout", type=float, default=900.0)
    parser.add_argument("--starvation-grace", type=float, default=None)
    parser.add_argument(
        "--max-step-degrees",
        type=float,
        default=5.0,
        help="maximum commanded change per control tick from measured state",
    )
    args = parser.parse_args()
    if not math.isfinite(args.recovery_handback_timeout) or not 0 < args.recovery_handback_timeout <= 120:
        parser.error('--recovery-handback-timeout must be greater than 0 and at most 120 seconds')
    if not args.infer_url:
        parser.error("--infer-url or SO101_MODAL_INFER_URL is required")
    if not args.health_url:
        args.health_url = _derive_health_url(args.infer_url)
    if not args.proxy_token:
        parser.error("--proxy-token or SO101_MODAL_PROXY_TOKEN is required")
    token_parts = args.proxy_token.split(".", 1)
    if (
        len(token_parts) != 2
        or not token_parts[0].startswith("wk-")
        or not token_parts[1].startswith("ws-")
    ):
        parser.error("Modal Proxy Token must be the combined wk-<id>.ws-<secret> value")
    if args.refill_threshold is not None and args.refill_threshold < 0:
        parser.error("--refill-threshold must be nonnegative")
    if args.chunk_blend_steps is not None and not 0 <= args.chunk_blend_steps <= 1000:
        parser.error("--chunk-blend-steps must be between 0 and 1000")
    try:
        external = _camera_topic(args.external_topic, args.camera_transport)
        wrist = _camera_topic(args.wrist_topic, args.camera_transport)
    except ValueError as exc:
        parser.error(str(exc))
    if external == wrist:
        parser.error("external and wrist topics must be distinct")
    if not math.isfinite(args.hz) or not 5 <= args.hz <= 50:
        parser.error("--hz must be between 5 and 50 for the follower watchdog")
    if not math.isfinite(args.max_step_degrees) or not 0 < args.max_step_degrees <= 15:
        parser.error("--max-step-degrees must be greater than 0 and at most 15")
    if args.starvation_grace is not None and (
        not math.isfinite(args.starvation_grace) or args.starvation_grace <= 0
    ):
        parser.error("--starvation-grace must be greater than 0")
    if not (1 <= args.jpeg_quality <= 95):
        parser.error("--jpeg-quality must be between 1 and 95")
    return args


def main() -> None:
    args = parse_args()
    rclpy.init()
    node: ModalPolicyBridge | None = None
    try:
        node = ModalPolicyBridge(args)
        executor = MultiThreadedExecutor(num_threads=3)
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
