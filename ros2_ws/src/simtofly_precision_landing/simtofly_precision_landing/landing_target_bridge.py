"""Fail-closed, timestamp-paired bridge from SIMTOFLY tracking to MAVROS raw LandingTarget."""
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import LandingTarget
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from simtofly_precision_landing_msgs.msg import LandingGuidance
from rcl_interfaces.msg import SetParametersResult
from .coordinate_frames import (
    compute_target_distance,
    prepare_mavros_body_frd_raw_pose,
)


class LandingTargetBridge(Node):
    """Join PoseStamped + LandingGuidance by exact source stamp and publish BODY_FRD."""

    def __init__(self):
        super().__init__("simtofly_landing_target_bridge")
        defaults = {
            "pose_topic": "/simtofly/target_tracking/pose",
            "guidance_topic": "/simtofly/landing_guidance",
            "output_topic": "/mavros/landing_target/raw",
            "expected_frame_id": "base_link",
            "target_num": 0,
            "mavlink_frame": 12,
            "publish_enabled": False,
            "max_measurement_age_sec": 0.15,
            "future_stamp_tolerance_sec": 0.03,
            "min_measurement_quality": 0.65,
            "max_pose_guidance_position_delta_m": 0.03,
            "max_guidance_age_delta_sec": 0.05,
            "pair_timeout_sec": 0.25,
            "pair_cache_size": 30,
            "diagnostics_period_sec": 2.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value

        if int(p("mavlink_frame")) != 12:
            raise ValueError("Only MAV_FRAME_BODY_FRD (12) is supported")
        if int(p("pair_cache_size")) < 1:
            raise ValueError("pair_cache_size must be positive")
        if float(p("pair_timeout_sec")) <= 0.0:
            raise ValueError("pair_timeout_sec must be positive")
        self.add_on_set_parameters_callback(
            self.on_parameters_changed
        )
        self.publish_enabled = bool(p("publish_enabled"))
        self.expected_frame = str(p("expected_frame_id"))
        self.max_cache = int(p("pair_cache_size"))
        self.pair_timeout_ns = int(float(p("pair_timeout_sec")) * 1e9)
        # stamp -> (message, monotonic arrival time). Wall time makes expiry work
        # even while /clock is paused; measurement freshness still uses ROS time.
        self.pose_cache = {}
        self.guidance_cache = {}
        self.stats = {key: 0 for key in (
            "pose_received", "guidance_received", "matched_pairs", "published",
            "disabled_valid_pairs", "rejected", "pose_pair_timeouts",
            "guidance_pair_timeouts", "cache_evicted", "duplicate_pose_stamps",
            "duplicate_guidance_stamps",
        )}

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.publisher = self.create_publisher(LandingTarget, str(p("output_topic")), qos)
        self.pose_sub = self.create_subscription(
            PoseStamped, str(p("pose_topic")), self.on_pose, qos)
        self.guidance_sub = self.create_subscription(
            LandingGuidance, str(p("guidance_topic")), self.on_guidance, qos)

        # Run cache expiry independently of simulated ROS time.
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.expiry_timer = self.create_timer(
            0.05, self.expire_unmatched, clock=self._steady_clock)
        self.diagnostics_timer = self.create_timer(
            float(p("diagnostics_period_sec")), self.report)
        self.get_logger().info(
            "Bridge ready: PoseStamped=%s, LandingGuidance=%s, output=%s, "
            "BODY_FRD, publish_enabled=%s" %
            (str(p("pose_topic")), str(p("guidance_topic")),
             str(p("output_topic")), self.publish_enabled))


    def on_parameters_changed(self, params):
        for param in params:
            if param.name == "publish_enabled":
                if param.type_ != param.Type.BOOL:
                    return SetParametersResult(
                        successful=False,
                        reason="publish_enabled must be boolean"
                    )

                self.publish_enabled = param.value

        return SetParametersResult(successful=True)
    
    @staticmethod
    def stamp_ns(stamp):
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)

    @staticmethod
    def finite(values):
        return all(math.isfinite(float(value)) for value in values)

    def on_pose(self, msg):
        self.stats["pose_received"] += 1
        self._store(self.pose_cache, self.stamp_ns(msg.header.stamp), msg,
                    "duplicate_pose_stamps")
        
    def on_guidance(self, msg):
        self.stats["guidance_received"] += 1
        self._store(self.guidance_cache, self.stamp_ns(msg.header.stamp), msg,
                    "duplicate_guidance_stamps")

    def _store(self, cache, stamp, msg, duplicate_counter):
        if stamp <= 0:
            self.stats["rejected"] += 1
            self.get_logger().warning("Rejecting message with zero/negative source timestamp")
            return
        if stamp in cache:
            self.stats[duplicate_counter] += 1
        cache[stamp] = (msg, time.monotonic_ns())
        self._trim(cache)
        self._try_pair(stamp)

    def _trim(self, cache):
        while len(cache) > self.max_cache:
            oldest = min(cache, key=lambda key: cache[key][1])
            del cache[oldest]
            self.stats["cache_evicted"] += 1

    def _try_pair(self, stamp):
        pose_entry = self.pose_cache.get(stamp)
        guidance_entry = self.guidance_cache.get(stamp)
        if pose_entry is None or guidance_entry is None:
            return

        # Consume exactly once, including rejected pairs.
        pose, _ = self.pose_cache.pop(stamp)
        guidance, _ = self.guidance_cache.pop(stamp)
        self.stats["matched_pairs"] += 1

        reason = self.validate_pair(pose, guidance)
        if reason:
            self.stats["rejected"] += 1
            self.get_logger().warning("LandingTarget pair rejected: " + reason)
            return

        if not self.publish_enabled:
            self.stats["disabled_valid_pairs"] += 1
            return

        try:
            position, orientation = prepare_mavros_body_frd_raw_pose(
                (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z),
                (pose.pose.orientation.x, pose.pose.orientation.y,
                 pose.pose.orientation.z, pose.pose.orientation.w),
            )
            distance = compute_target_distance(position)
        except ValueError as exc:
            self.stats["rejected"] += 1
            self.get_logger().warning("LandingTarget input pose rejected: %s" % exc)
            return

        out = LandingTarget()
        # Raw BODY_FRD input is supplied in ROS base_link FLU convention;
        # MAVROS 2.17's landtarget_cb performs base_link -> aircraft FRD.
        out.header = pose.header
        out.target_num = int(self.get_parameter("target_num").value)
        out.frame = 12  # MAV_FRAME_BODY_FRD; MAVROS transforms the raw pose internally.
        out.type = LandingTarget.VISION_FIDUCIAL
        out.distance = distance
        out.pose.position.x, out.pose.position.y, out.pose.position.z = position
        (out.pose.orientation.x, out.pose.orientation.y,
         out.pose.orientation.z, out.pose.orientation.w) = orientation
        self.publisher.publish(out)
        self.stats["published"] += 1

    def validate_pair(self, pose, guidance):
        p = lambda name: self.get_parameter(name).value
        if pose.header.frame_id != self.expected_frame:
            return "pose_frame_mismatch:" + str(pose.header.frame_id)
        if guidance.header.frame_id != self.expected_frame:
            return "guidance_frame_mismatch:" + str(guidance.header.frame_id)
        if self.stamp_ns(pose.header.stamp) != self.stamp_ns(guidance.header.stamp):
            return "source_timestamp_mismatch"
        if not guidance.valid:
            return "guidance_invalid:" + str(guidance.rejection_reason)
        if int(guidance.tracking_status) != int(LandingGuidance.STATUS_TRACKING):
            return "tracking_status=%d" % int(guidance.tracking_status)
        if str(guidance.measurement_source) != "aruco":
            return "unsupported_source:" + str(guidance.measurement_source)

        quality = float(guidance.measurement_quality)
        if not math.isfinite(quality) or quality < float(p("min_measurement_quality")):
            return "measurement_quality_below_threshold"
        reported_age = float(guidance.measurement_age_sec)
        if not math.isfinite(reported_age):
            return "non_finite_measurement_age"

        now_ns = self.get_clock().now().nanoseconds
        stamp = self.stamp_ns(pose.header.stamp)
        age = (now_ns - stamp) / 1e9
        if age < -float(p("future_stamp_tolerance_sec")):
            return "future_measurement"
        if age > float(p("max_measurement_age_sec")):
            return "stale_measurement"
        if reported_age < -float(p("future_stamp_tolerance_sec")):
            return "guidance_reports_future_measurement"
        if reported_age > float(p("max_measurement_age_sec")):
            return "guidance_reports_stale_measurement"
        if abs(reported_age - age) > float(p("max_guidance_age_delta_sec")):
            return "measurement_age_disagreement"

        pose_position = (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z)
        guidance_position = (
            guidance.target_position.x, guidance.target_position.y,
            guidance.target_position.z)
        if not self.finite(pose_position + guidance_position):
            return "non_finite_position"
        delta = math.sqrt(sum(
            (float(a) - float(b)) ** 2
            for a, b in zip(pose_position, guidance_position)))
        if delta > float(p("max_pose_guidance_position_delta_m")):
            return "pose_guidance_position_mismatch:%.4fm" % delta

        quaternion = (
            pose.pose.orientation.x, pose.pose.orientation.y,
            pose.pose.orientation.z, pose.pose.orientation.w)
        if not self.finite(quaternion):
            return "non_finite_orientation"
        norm = math.sqrt(sum(float(value) ** 2 for value in quaternion))
        if norm < 1e-6:
            return "invalid_orientation"
        return ""

    def expire_unmatched(self):
        now = time.monotonic_ns()
        for cache, counter in (
            (self.pose_cache, "pose_pair_timeouts"),
            (self.guidance_cache, "guidance_pair_timeouts"),
        ):
            expired = [
                stamp for stamp, (_, arrival) in cache.items()
                if now - arrival > self.pair_timeout_ns
            ]
            for stamp in expired:
                del cache[stamp]
                self.stats[counter] += 1

    def report(self):
        values = " ".join("%s=%d" % (key, value) for key, value in self.stats.items())
        self.get_logger().info(
            "BRIDGE %s pose_cache=%d guidance_cache=%d publish_enabled=%s" %
            (values, len(self.pose_cache), len(self.guidance_cache),
             self.publish_enabled))


def main(args=None):
    rclpy.init(args=args)
    node = LandingTargetBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
