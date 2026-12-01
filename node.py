"""ROS 2 adapter for the ASU RISE Lab FURI ArduCopter mission."""

from math import atan2, cos, isfinite, sin, sqrt
from time import monotonic

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ExtendedState, State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .mission import Config, Mission, Phase, Telemetry


class FlightNode(Node):
    def __init__(self):
        super().__init__("furi_takeoff_landing")

        def parameter(name, default):
            return self.declare_parameter(
                name, default, ParameterDescriptor(read_only=True)
            ).value

        self.enabled = parameter("commands_enabled", False)
        self.frame = parameter("pose_frame", "map")
        prefix = parameter("mavros_prefix", "/mavros").rstrip("/")
        rate = parameter("rate_hz", 10.0)
        self.pose_timeout = parameter("pose_timeout_s", 0.75)
        self.state_timeout = parameter("state_timeout_s", 3.5)
        config = Config(
            takeoff_m=parameter("takeoff_height_m", 2.0),
            waypoints=tuple(parameter("waypoints_enu_m", [0.0, 0.0, 2.0])),
            radius_m=parameter("flight_radius_m", 3.5),
            ceiling_m=parameter("flight_ceiling_m", 3.5),
            xy_tolerance_m=parameter("xy_tolerance_m", 0.35),
            z_tolerance_m=parameter("z_tolerance_m", 0.25),
            dwell_s=parameter("dwell_s", 2.0),
            command_s=parameter("command_timeout_s", 6.0),
            climb_s=parameter("climb_timeout_s", 25.0),
            waypoint_s=parameter("waypoint_timeout_s", 25.0),
            land_s=parameter("land_timeout_s", 45.0),
        )
        if not self.frame or not prefix:
            raise ValueError("pose_frame and mavros_prefix must be nonempty")
        if not isfinite(rate) or not 2.0 <= rate <= 50.0:
            raise ValueError("rate_hz must be between 2 and 50")
        if any(not isfinite(limit) or limit <= 2.0 / rate
               for limit in (self.pose_timeout, self.state_timeout)):
            raise ValueError("Telemetry timeouts must exceed two timer periods")

        self.mission = Mission(config)
        self.state = self.extended = self.pose = None
        self.state_at = self.extended_at = self.pose_at = float("-inf")
        self.yaw = self.takeoff_yaw = 0.0
        self.pending = None

        telemetry = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(State, f"{prefix}/state", self.on_state, telemetry)
        self.create_subscription(ExtendedState, f"{prefix}/extended_state",
                                 self.on_extended, telemetry)
        self.create_subscription(PoseStamped, f"{prefix}/local_position/pose",
                                 self.on_pose, telemetry)
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, "~/status", status_qos)
        if self.enabled:
            self.setpoints = self.create_publisher(
                PoseStamped, f"{prefix}/setpoint_position/local", 1
            )
            self.mode = self.create_client(SetMode, f"{prefix}/set_mode")
            self.arm = self.create_client(CommandBool, f"{prefix}/cmd/arming")
            self.takeoff = self.create_client(CommandTOL, f"{prefix}/cmd/takeoff")
            self.create_service(Trigger, "~/abort", self.abort)
        self.create_service(Trigger, "~/start", self.start)
        self.timer = self.create_timer(
            1.0 / rate, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )
        self.report("Commands enabled. Waiting for explicit start." if self.enabled
                    else "Monitor only. Flight commands disabled.")

    def report(self, detail=""):
        message = f"{self.mission.phase.name}: {detail or self.mission.reason}".rstrip(": ")
        self.status.publish(String(data=message))
        if self.mission.phase == Phase.FAILED:
            self.get_logger().error(message)
        else:
            self.get_logger().info(message)

    def on_state(self, msg):
        self.state, self.state_at = msg, monotonic()

    def on_extended(self, msg):
        self.extended, self.extended_at = msg, monotonic()

    def on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        position, quaternion = (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
        self.pose = None
        if msg.header.frame_id != self.frame or not all(map(isfinite, position + quaternion)):
            return
        norm = sqrt(sum(value * value for value in quaternion))
        if not 0.5 <= norm <= 1.5:
            return
        x, y, z, w = (value / norm for value in quaternion)
        self.yaw = atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self.pose, self.pose_at = position, monotonic()

    def observe(self, now):
        state = self.state
        link = state is not None and state.connected and now - self.state_at <= self.state_timeout
        ground = None
        if self.extended is not None and now - self.extended_at <= self.state_timeout:
            landed = self.extended.landed_state
            if landed == ExtendedState.LANDED_STATE_ON_GROUND:
                ground = True
            elif landed in (ExtendedState.LANDED_STATE_IN_AIR, ExtendedState.LANDED_STATE_TAKEOFF,
                            ExtendedState.LANDED_STATE_LANDING):
                ground = False

        return Telemetry(
            link=link,
            mode=state.mode if link else "",
            armed=bool(link and state.armed),
            ground=ground,
            position=self.pose if now - self.pose_at <= self.pose_timeout else None,
            # MAV_STATE critical, emergency, poweroff and flight termination.
            critical=bool(link and state.system_status in (5, 6, 7, 8)),
        )

    def readiness(self):
        if not all(client.service_is_ready() for client in (self.mode, self.arm, self.takeoff)):
            return "MAVROS set_mode, cmd/arming or cmd/takeoff service unavailable"
        if self.setpoints.get_subscription_count() == 0:
            return "No subscriber on the MAVROS setpoint topic"
        return None

    def start(self, request, response):
        del request
        if not self.enabled:
            response.message = "Monitor only. Restart with commands_enabled:=true for SITL."
            return response
        now = monotonic()
        error = self.readiness() or self.mission.start(now, self.observe(now))
        response.success = error is None
        response.message = error or "Mission started"
        if response.success:
            self.report(response.message)
        return response

    def abort(self, request, response):
        del request
        response.success = self.mission.abort(monotonic(), "Operator requested abort")
        response.message = "Abort started" if response.success else "No mission phase to abort"
        if response.success:
            self.report()
        return response

    def tick(self):
        if not self.enabled:
            return
        now = monotonic()
        previous = self.mission.phase
        self.check_response(now)
        if previous == Phase.TRACK and self.setpoints.get_subscription_count() == 0:
            self.mission.abort(now, "MAVROS setpoint subscriber disappeared")
        old_index = self.mission.index
        action = self.mission.step(now, self.observe(now))
        if self.mission.phase != previous:
            self.report()
        elif self.mission.index != old_index:
            self.report(f"Tracking waypoint {self.mission.index + 1}/{len(self.mission.points)}")
        if action is None:
            return
        name, target = action
        if name == "setpoint":
            self.publish_target(target)
        else:
            if name == "arm":
                self.takeoff_yaw = self.yaw
                self.report(f"Launch reference ENU {self.mission.home}")
            self.send_command(now, name)

    def publish_target(self, target):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = target
        msg.pose.orientation.z = sin(self.takeoff_yaw / 2)
        msg.pose.orientation.w = cos(self.takeoff_yaw / 2)
        self.setpoints.publish(msg)

    def send_command(self, now, name):
        if name in ("guided", "land"):
            client = self.mode
            request = SetMode.Request(custom_mode=name.upper())
        elif name == "arm":
            client = self.arm
            request = CommandBool.Request(value=True)
        else:
            client = self.takeoff
            request = CommandTOL.Request(altitude=self.mission.config.takeoff_m)
        if not client.service_is_ready():
            self.get_logger().error(f"MAVROS service unavailable for {name}")
            self.mission.ack = False
            return
        try:
            future = client.call_async(request)
        except Exception as error:
            self.get_logger().error(f"Could not send {name} request: {error}")
            self.mission.ack = False
            return
        self.pending = (self.mission.phase, name, future, now + self.mission.config.command_s)

    def check_response(self, now):
        if self.pending is None:
            return
        phase, name, future, deadline = self.pending
        if phase != self.mission.phase:
            future.cancel()
        elif future.done():
            try:
                response = future.result()
                accepted = response.mode_sent if name in ("guided", "land") else response.success
                self.mission.ack = bool(accepted)
                if not accepted:
                    self.get_logger().error(f"{name} request declined: {response}")
            except Exception as error:
                self.mission.ack = False
                self.get_logger().error(f"{name} service call failed: {error}")
        elif now >= deadline:
            future.cancel()
            self.mission.ack = False
            self.get_logger().error(f"{name} acknowledgement timed out")
        else:
            return
        self.pending = None


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = FlightNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
