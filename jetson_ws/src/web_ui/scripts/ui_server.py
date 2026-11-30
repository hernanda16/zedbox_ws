#!/usr/bin/python3

import os
import subprocess
import sys

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node


class HttpServerNode(Node):
    def __init__(self):
        super().__init__("http_server_node")

        self.declare_parameter("ui_root_path", "")
        self.declare_parameter("http_host", "0.0.0.0")
        self.declare_parameter("http_port", 8000)

        self.http_server_process = None
        self.start_http_server()

    def start_http_server(self):
        ui_root_path = self.get_parameter("ui_root_path").value
        http_host = self.get_parameter("http_host").value
        http_port = self.get_parameter("http_port").value

        if not ui_root_path:
            ui_root_path = os.path.join(
                get_package_share_directory("web_ui"),
                "web",
            )

        if not os.path.isdir(ui_root_path):
            self.get_logger().error(
                f"Web root does not exist: {ui_root_path}"
            )
            return

        command = [
            sys.executable,
            "-m",
            "http.server",
            str(http_port),
            "--bind",
            str(http_host),
            "--directory",
            ui_root_path,
        ]

        try:
            self.http_server_process = subprocess.Popen(command)
            self.get_logger().info(
                f"HTTP server started at http://{http_host}:{http_port}"
            )
            self.get_logger().info(f"Web root: {ui_root_path}")
        except OSError as exception:
            self.get_logger().error(f"Unable to start HTTP server: {exception}")

    def stop_http_server(self):
        if self.http_server_process is None:
            return

        if self.http_server_process.poll() is None:
            self.get_logger().info("Stopping HTTP server.")
            self.http_server_process.terminate()
            try:
                self.http_server_process.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self.http_server_process.kill()

        self.http_server_process = None

    def destroy_node(self):
        self.stop_http_server()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = HttpServerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
