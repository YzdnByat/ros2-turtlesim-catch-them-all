#!/usr/bin/env python3
"""Spawn targets, track alive turtles and process catch requests."""

import math
import random
from functools import partial

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from turtlesim.srv import Spawn, Kill
from turtle_catch_interfaces.msg import Turtle, TurtleArray
from turtle_catch_interfaces.srv import CatchTurtle


class TurtleSpawnerNode(Node):

    def __init__(self):
        super().__init__("turtle_spawner")

        self.declare_parameter("spawn_frequency", 0.5)
        self.declare_parameter("turtle_name_prefix", "my_turtle")
        self.spawn_frequency_ = self.get_parameter("spawn_frequency").value
        self.turtle_name_prefix_ = self.get_parameter("turtle_name_prefix").value

        if (not math.isfinite(self.spawn_frequency_) or
                self.spawn_frequency_ <= 0.0):
            raise ValueError("Spawn frequency must be positive and finite.")

        self.turtle_counter_ = 0
        self.alive_turtles_ = []

        self.alive_turtles_publisher_ = self.create_publisher(
            TurtleArray, "alive_turtles", 10
        )
        self.spawn_client_ = self.create_client(Spawn, "/spawn")
        self.kill_client_ = self.create_client(Kill, "/kill")

        # The catch service has a separate callback group so the kill client
        # can receive a response while the catch callback is suspended.
        self.catch_callback_group_ = MutuallyExclusiveCallbackGroup()
        self.catch_service_ = self.create_service(
            CatchTurtle, "/catch_turtle", self.callback_catch_turtle,
            callback_group=self.catch_callback_group_
        )

        self.timer_ = self.create_timer(
            1.0 / self.spawn_frequency_, self.callback_spawn_timer
        )

        self.get_logger().info("Turtle spawner has started.")
        self.get_logger().info(f"Spawn frequency: {self.spawn_frequency_} Hz")
        self.get_logger().info(f"Turtle name prefix: {self.turtle_name_prefix_}")

    def callback_spawn_timer(self):
        if not self.spawn_client_.service_is_ready():
            self.get_logger().info(
                "Waiting for spawn service...", throttle_duration_sec=2.0
            )
            return

        x = random.uniform(0.5, 10.5)
        y = random.uniform(0.5, 10.5)
        theta = random.uniform(-math.pi, math.pi)

        self.turtle_counter_ += 1
        name = f"{self.turtle_name_prefix_}{self.turtle_counter_}"
        self.call_spawn(x, y, theta, name)

    def call_spawn(self, x, y, theta, name):
        request = Spawn.Request()
        request.x = x
        request.y = y
        request.theta = theta
        request.name = name

        try:
            future = self.spawn_client_.call_async(request)
            future.add_done_callback(
                partial(self.callback_spawn_response, request=request)
            )
        except Exception as exc:
            self.get_logger().error(f"Failed to send spawn request: {exc}")

    def callback_spawn_response(self, future, request):
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(f"Failed to spawn turtle: {exc}")
            return

        if not response.name:
            self.get_logger().error("Turtle spawning failed.")
            return

        turtle = Turtle()
        turtle.name = response.name
        turtle.x = request.x
        turtle.y = request.y
        turtle.theta = request.theta
        self.alive_turtles_.append(turtle)

        self.get_logger().info(
            f"Spawned {response.name} at "
            f"x={request.x:.2f}, y={request.y:.2f}, theta={request.theta:.2f}"
        )
        self.publish_alive_turtles()

    def publish_alive_turtles(self):
        msg = TurtleArray()
        msg.turtles = self.alive_turtles_
        self.alive_turtles_publisher_.publish(msg)

    async def callback_catch_turtle(
            self, request: CatchTurtle.Request, response: CatchTurtle.Response):

        for turtle in self.alive_turtles_:
            if turtle.name == request.name:
                break
        else:
            response.success = False
            return response

        if not self.kill_client_.service_is_ready():
            response.success = False
            return response

        kill_request = Kill.Request()
        kill_request.name = request.name

        try:
            # Suspend the callback until /kill responds.
            await self.kill_client_.call_async(kill_request)
        except Exception as exc:
            self.get_logger().error(f"Failed to kill turtle: {exc}")
            response.success = False
            return response

        # The spawner owns the authoritative target list.
        self.alive_turtles_.remove(turtle)
        self.publish_alive_turtles()
        self.get_logger().info(f"Caught turtle: {request.name}")

        response.success = True
        return response


def main(args=None):
    rclpy.init(args=args)
    node = TurtleSpawnerNode()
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
