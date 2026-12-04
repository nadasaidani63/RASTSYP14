"""ROS wrappers of the TCP long-distance link. Same topics as living_map_link_sim.

gateway_uplink (on the gateway laptop, TCP client -> command post):
  in  link/gateway_tx (String)   snapshots from the gateway node
  out gateway/link_rx (String)   commands from the command post
  out link/status     (Bool)     link up/down: the gateway holds snapshots during an outage
command_post_uplink (on the command-post laptop, TCP server):
  out command_post/link_rx (String)   snapshots for the dashboard
  in  link/command_post_tx (String)   missions / E-STOP / demo controls
  out link/status (Bool)
  srv link/set_enabled (SetBool)      "Link cut" rehearsal, used by the dashboard harness
"""
from __future__ import annotations

import os

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from .link import Endpoint, Outbox

STATUS_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class UplinkNode(Node):
    def __init__(self, side: str) -> None:
        super().__init__(f"{side}_uplink", namespace="/living_map")
        self.side = side
        self.declare_parameter("host", "0.0.0.0" if side == "command_post" else "192.168.1.10")
        self.declare_parameter("port", 5600)
        self.declare_parameter("retry_s", 3.0)
        self.declare_parameter("queue_path", os.path.join(os.environ.get("LIVING_MAP_RUNTIME_DIR", "/tmp/living_map"),
                                                          f"{side}_uplink_queue.json"))
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        outbox = Outbox(persist_path=str(p("queue_path")) if side == "command_post" else None)
        self.status_pub = self.create_publisher(Bool, "link/status", STATUS_QOS)
        if side == "gateway":
            self.rx_pub = self.create_publisher(String, "gateway/link_rx", 20)
            self.create_subscription(String, "link/gateway_tx", lambda m: self.ep.outbox.add("snapshot", m.data), 50)
            mode = "client"
        else:
            self.rx_pub = self.create_publisher(String, "command_post/link_rx", 50)
            self.create_subscription(String, "link/command_post_tx", lambda m: self.ep.outbox.add("command", m.data), 20)
            self.create_service(SetBool, "link/set_enabled", self.on_set_enabled)
            mode = "server"
        self.ep = Endpoint(mode, str(p("host")), int(p("port")), outbox, self.on_message, self.on_status,
                           retry_s=float(p("retry_s")), log=lambda text: self.get_logger().info(text)).start()
        self.create_timer(1.0, lambda: self.status_pub.publish(Bool(data=self.ep.up)))
        self.get_logger().info(f"{side} uplink ({mode}) {p('host')}:{p('port')}; {len(outbox)} queued")

    def on_message(self, kind: str, data: str) -> None:
        expected = "command" if self.side == "gateway" else "snapshot"
        if kind == expected:
            self.rx_pub.publish(String(data=data))

    def on_status(self, up: bool) -> None:
        self.status_pub.publish(Bool(data=up))
        (self.get_logger().info if up else self.get_logger().warning)(
            f"long-distance link {'UP' if up else 'DOWN'} ({len(self.ep.outbox)} message(s) waiting)")

    def on_set_enabled(self, request, response):
        self.ep.set_enabled(bool(request.data))
        response.success = True
        response.message = "link restored" if request.data else "link outage enabled"
        return response

    def destroy_node(self) -> None:
        self.ep.stop()
        super().destroy_node()


def _spin(side: str) -> None:
    rclpy.init()
    node = UplinkNode(side)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def gateway_main() -> None:
    _spin("gateway")


def command_post_main() -> None:
    _spin("command_post")
