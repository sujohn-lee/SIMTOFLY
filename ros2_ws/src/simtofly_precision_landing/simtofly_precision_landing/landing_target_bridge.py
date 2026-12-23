"""Fail-closed pairing bridge from SIMTOFLY tracking to MAVROS raw LandingTarget."""
import math
import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import LandingTarget
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from simtofly_precision_landing_msgs.msg import LandingGuidance


class LandingTargetBridge(Node):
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
            "diagnostics_period_sec": 2.0,
            "pair_cache_size": 30,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value
        if int(p("mavlink_frame")) != 12:
            raise ValueError("Only MAV_FRAME_BODY_FRD (12) is supported in v0.3.5")
        if int(p("pair_cache_size")) < 1:
            raise ValueError("pair_cache_size must be positive")
        self.publish_enabled = bool(p("publish_enabled"))
        self.expected_frame = str(p("expected_frame_id"))
        self.max_cache = int(p("pair_cache_size"))
        self.pose_cache, self.guidance_cache = {}, {}
        self.stats = {k: 0 for k in (
            "pose_received", "guidance_received", "matched_pairs", "published",
            "disabled_valid_pairs", "rejected", "waiting_for_pair", "cache_evicted")}
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(LandingTarget, str(p("output_topic")), qos)
        self.pose_sub = self.create_subscription(
            PoseStamped, str(p("pose_topic")), self.on_pose, qos)
        self.guidance_sub = self.create_subscription(
            LandingGuidance, str(p("guidance_topic")), self.on_guidance, qos)
        self.timer = self.create_timer(float(p("diagnostics_period_sec")), self.report)
        self.get_logger().info(
            "Bridge subscribed to PoseStamped %s and LandingGuidance %s; publish_enabled=%s" %
            (str(p("pose_topic")), str(p("guidance_topic")), self.publish_enabled))

    @staticmethod
    def stamp_ns(stamp):
        return int(stamp.sec) * 1000000000 + int(stamp.nanosec)

    @staticmethod
    def finite(values):
        return all(math.isfinite(float(v)) for v in values)

    def on_pose(self, msg):
        self.stats["pose_received"] += 1
        stamp = self.stamp_ns(msg.header.stamp)
        if stamp <= 0:
            self.stats["rejected"] += 1
            return
        self.pose_cache[stamp] = msg
        self.trim(self.pose_cache)
        self.try_pair(stamp)

    def on_guidance(self, msg):
        self.stats["guidance_received"] += 1
        stamp = self.stamp_ns(msg.header.stamp)
        if stamp <= 0:
            self.stats["rejected"] += 1
            return
        self.guidance_cache[stamp] = msg
        self.trim(self.guidance_cache)
        self.try_pair(stamp)

    def trim(self, cache):
        while len(cache) > self.max_cache:
            del cache[min(cache)]
            self.stats["cache_evicted"] += 1

    def try_pair(self, stamp):
        pose = self.pose_cache.get(stamp)
        guidance = self.guidance_cache.get(stamp)
        if pose is None or guidance is None:
            self.stats["waiting_for_pair"] += 1
            return
        # Consume a timestamp pair exactly once, even if validation rejects it.
        del self.pose_cache[stamp]
        del self.guidance_cache[stamp]
        self.stats["matched_pairs"] += 1
        reason = self.validate_pair(pose, guidance)
        if reason:
            self.stats["rejected"] += 1
            self.get_logger().warning("LandingTarget pair rejected: " + reason)
            return
        if not self.publish_enabled:
            self.stats["disabled_valid_pairs"] += 1
            return
        out = LandingTarget()
        out.header = pose.header
        out.target_num = int(self.get_parameter("target_num").value)
        out.frame = 12  # MAV_FRAME_BODY_FRD
        out.type = LandingTarget.VISION_FIDUCIAL
        out.pose.position = pose.pose.position
        out.pose.orientation.x = 0.0
        out.pose.orientation.y = 0.0
        out.pose.orientation.z = 0.0
        out.pose.orientation.w = 1.0
        self.publisher.publish(out)
        self.stats["published"] += 1

    def validate_pair(self, pose, guidance):
        p = lambda name: self.get_parameter(name).value
        if pose.header.frame_id != self.expected_frame:
            return "pose_frame_mismatch:" + str(pose.header.frame_id)
        if guidance.header.frame_id != self.expected_frame:
            return "guidance_frame_mismatch:" + str(guidance.header.frame_id)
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
        pp = (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z)
        gp = (guidance.target_position.x, guidance.target_position.y, guidance.target_position.z)
        if not self.finite(pp + gp):
            return "non_finite_position"
        delta = math.sqrt(sum((float(a) - float(b)) ** 2 for a, b in zip(pp, gp)))
        if delta > float(p("max_pose_guidance_position_delta_m")):
            return "pose_guidance_position_mismatch:%.4fm" % delta
        q = (pose.pose.orientation.x, pose.pose.orientation.y,
             pose.pose.orientation.z, pose.pose.orientation.w)
        if not self.finite(q) or math.sqrt(sum(float(v) ** 2 for v in q)) < 1e-6:
            return "invalid_orientation"
        return ""

    def report(self):
        values = " ".join("%s=%d" % (k, v) for k, v in self.stats.items())
        self.get_logger().info(
            "BRIDGE %s pose_cache=%d guidance_cache=%d publish_enabled=%s" %
            (values, len(self.pose_cache), len(self.guidance_cache), self.publish_enabled))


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
