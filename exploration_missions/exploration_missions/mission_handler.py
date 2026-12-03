"""
Created on November 19, 2026

@author: Evan Fergyson (fergysone@cardiff.ac.uk)

Purpose: Mission handler for an exploration task. Generates random waypoints inside
the given bounds of the environment, sends them one at a time to the navigator and
saves the map once the mission is over.
"""

import math
import os
import random
import subprocess
import time
import rclpy
import rclpy.node
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
from nav_msgs.msg import OccupancyGrid, Path


class MissionHandler(rclpy.node.Node):
    """MissionHandler class

    Only decides which waypoint to send next and when. The navigator plans the
    paths, the path follower moves the robot and nav2_map_server saves the map.
    """

    def __init__(self):
        """MissionHandler constructor"""

        super().__init__("mission_handler")

        # ===============================================================================
        # ! Parameters
        # ===============================================================================

        self.n_waypoints = self.declare_parameter("n_waypoints", 20).value

        # bounds of the environment in the map frame
        x_min = float(self.declare_parameter("x_min", -4.2).value)
        x_max = float(self.declare_parameter("x_max", 9.9).value)
        y_min = float(self.declare_parameter("y_min", -6.0).value)
        y_max = float(self.declare_parameter("y_max", 3.9).value)

        # rectangles inside the bounds that are outside the house, e.g. the courtyard
        # between the two wings, given as a flat list [x_min, x_max, y_min, y_max, ...]
        zones = self.declare_parameter(
            "exclude_zones", [-2.4, 7.7, -6.0, -1.0, -4.2, -2.3, -6.0, -4.9]
        ).value
        zones = [float(v) for v in zones]
        self.exclude_zones = [zones[i : i + 4] for i in range(0, len(zones), 4)]

        # a waypoint is dropped if at least explored_ratio of the /map cells within
        # explored_radius (m) of it are already known, because visiting it would add little
        self.explored_radius = float(
            self.declare_parameter("explored_radius", 1.0).value
        )
        self.explored_ratio = float(self.declare_parameter("explored_ratio", 0.9).value)

        # seconds before a waypoint the robot is not reaching is skipped
        self.waypoint_timeout = float(
            self.declare_parameter("waypoint_timeout", 180.0).value
        )

        # file name of the saved map, the date and time are appended to it
        self.map_path = self.declare_parameter("map_path", "~/exploration_map").value

        # ===============================================================================
        # ! Mission state
        # ===============================================================================

        # one random waypoint per grid cell, leaving out cells outside the house; the
        # grid is made finer until there are enough allowed cells for n_waypoints
        k = self.n_waypoints
        while True:
            cols = max(1, round(math.sqrt(k * (x_max - x_min) / (y_max - y_min))))
            rows = math.ceil(k / cols)
            cell_w, cell_h = (x_max - x_min) / cols, (y_max - y_min) / rows
            cells = [
                (c, r)
                for c in range(cols)
                for r in range(rows)
                if not self.is_excluded(
                    x_min + (c + 0.5) * cell_w, y_min + (r + 0.5) * cell_h
                )
            ]
            if len(cells) >= self.n_waypoints or k > 100 * self.n_waypoints:
                break
            k += 1

        self.waypoints = []
        for c, r in random.sample(cells, min(self.n_waypoints, len(cells))):
            # a cell can be partly excluded, so draw again until the point is allowed
            while True:
                x = x_min + (c + random.random()) * cell_w
                y = y_min + (r + random.random()) * cell_h
                if not self.is_excluded(x, y):
                    break
            self.waypoints.append((x, y))

        self.robot_xy = (
            0.0,
            0.0,
        )  # last point the robot reached, starts at the map origin
        self.goal = None  # waypoint currently sent to the navigator
        self.path_received = (
            False  # True once the navigator has sent a path for self.goal
        )
        self.sent_time = 0.0  # when self.goal was sent
        self.reached = 0  # number of waypoints reached
        self.skipped = []  # waypoints that could not be reached
        self.done = False  # True once the map has been saved

        self.get_logger().info(
            f"Generated {self.n_waypoints} waypoints in "
            f"x [{x_min}, {x_max}], y [{y_min}, {y_max}]"
        )

        self.map = None  # latest gmapping map
        self.dropped = []  # waypoints dropped because their area is already mapped

        # =======================================
        #! PUBLISHERS
        # =======================================
        # sends each waypoint to the navigator, same message as RViz's 2D Goal Pose
        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)

        # =======================================
        #! SUBSCRIBERS
        # =======================================
        # the path follower publishes True when the robot has reached the goal
        self.create_subscription(Bool, "/goal_reached", self.goal_reached_callback, 10)

        # the navigator publishes a path with no poses when it cannot plan to the goal
        self.create_subscription(Path, "/path", self.path_callback, 10)

        # gmapping publishes the map built so far, used to check if a waypoint is already explored
        self.create_subscription(OccupancyGrid, "/map", self.map_callback, 10)

        # starts the mission and checks the waypoint timeout
        self.timer = self.create_timer(1.0, self.timer_callback)

    # =======================================
    #! CALLBACKS
    # =======================================
    def timer_callback(self):
        """Timer callback

        Sends the first waypoint once the navigator is running, then skips the
        current waypoint if the robot has not reached it within waypoint_timeout
        """
        if self.goal is None:
            # the navigator subscribes to /goal_pose, so a subscriber means it is running
            if self.goal_pub.get_subscription_count() > 0:
                self.send_next_waypoint()
        elif time.monotonic() - self.sent_time > self.waypoint_timeout:
            self.skip_waypoint("timed out")

    def path_callback(self, path: Path):
        """Path callback

        Listens to the paths sent by the navigator to the path follower

        Args:
            path (nav_msgs.msg.Path): solution path, with no poses if the navigator
            could not find a path to the goal
        """
        if self.goal is None or self.done:
            return

        if path.poses:
            self.path_received = True
        else:
            self.skip_waypoint("no path found")

    def goal_reached_callback(self, goal_reached: Bool):
        """Goal reached callback

        Sends the next waypoint once the path follower reports the goal as reached

        Args:
            goal_reached (std_msgs.msg.Bool): True when the robot has reached the goal
        """
        # a message that arrives before the path for this goal belongs to the previous one
        if goal_reached.data and self.path_received and not self.done:
            self.reached += 1
            self.robot_xy = self.goal
            self.send_next_waypoint()

    def map_callback(self, map_msg: OccupancyGrid):
        """Map callback

        Stores the latest map from gmapping for the explored check

        Args:
            map_msg (nav_msgs.msg.OccupancyGrid): occupancy grid, -1 for unknown cells
        """
        self.map = map_msg

    # =======================================
    #! MISSION
    # =======================================

    def is_excluded(self, x: float, y: float) -> bool:
        """Is excluded

        Args:
            x (float): x coordinate in the map frame
            y (float): y coordinate in the map frame

        Returns:
            bool: True if the point is inside one of the exclusion zones
        """
        return any(
            x0 <= x <= x1 and y0 <= y <= y1 for x0, x1, y0, y1 in self.exclude_zones
        )

    def send_next_waypoint(self):
        """Send next waypoint

        Sends the closest waypoint not yet visited to the navigator, or ends the
        mission if there are none left
        """

        while True:
            if not self.waypoints:
                self.finish_mission()
                return
            self.goal = min(self.waypoints, key=lambda w: math.dist(w, self.robot_xy))
            self.waypoints.remove(self.goal)
            if not self.is_explored(*self.goal):
                break
            self.dropped.append(self.goal)
            self.get_logger().info(
                f"Waypoint ({self.goal[0]:.2f}, {self.goal[1]:.2f}) dropped: area already mapped"
            )

        goal_msg = PoseStamped()
        goal_msg.header.frame_id = "map"
        goal_msg.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.position.x, goal_msg.pose.position.y = self.goal

        self.goal_pub.publish(goal_msg)

        self.path_received = False
        self.sent_time = time.monotonic()

        number = self.n_waypoints - len(self.waypoints)
        self.get_logger().info(
            f"Waypoint {number}/{self.n_waypoints} sent: "
            f"({self.goal[0]:.2f}, {self.goal[1]:.2f})"
        )

    def skip_waypoint(self, reason: str):
        """Skip waypoint

        Gives up on the current waypoint and sends the next one

        Args:
            reason (str): why the waypoint is skipped, shown in the log
        """
        self.get_logger().warning(
            f"Waypoint ({self.goal[0]:.2f}, {self.goal[1]:.2f}) skipped: {reason}"
        )
        self.skipped.append(self.goal)
        self.send_next_waypoint()

    def is_explored(self, x: float, y: float) -> bool:
        """Is explored

        Checks the /map cells within explored_radius of a waypoint. Cells outside the
        map count as unknown

        Args:
            x (float): x coordinate in the map frame
            y (float): y coordinate in the map frame

        Returns:
            bool: True if at least explored_ratio of the cells are known (not -1)
        """

        if self.map is None:
            return False
        info = self.map.info
        res, w, h = info.resolution, info.width, info.height
        ci = int((x - info.origin.position.x) / res)
        cj = int((y - info.origin.position.y) / res)
        r = int(self.explored_radius / res)
        known = total = 0
        for j in range(cj - r, cj + r + 1):
            for i in range(ci - r, ci + r + 1):
                if (i - ci) ** 2 + (j - cj) ** 2 > r * r:
                    continue  # only cells inside the circle
                total += 1
                if 0 <= i < w and 0 <= j < h and self.map.data[j * w + i] != -1:
                    known += 1  # cells outside the map count as unknown
        return known / total >= self.explored_ratio

    def finish_mission(self):
        """Finish mission

        Saves the map with map_saver_cli (nav2_map_server) and shows a summary
        """
        self.done = True
        self.timer.cancel()

        map_name = os.path.expanduser(self.map_path) + time.strftime("_%Y%m%d_%H%M%S")
        result = subprocess.run(
            [
                "ros2",
                "run",
                "nav2_map_server",
                "map_saver_cli",
                "-f",
                map_name,
                "--ros-args",
                "-p",
                "save_map_timeout:=10.0",
            ]
        )

        skipped = [(round(x, 2), round(y, 2)) for x, y in self.skipped]
        self.get_logger().info(
            f"Mission complete: {self.reached}/{self.n_waypoints} waypoints reached, "
            f"{len(skipped)} skipped {skipped}, "
            f"{len(self.dropped)} dropped"
        )
        if result.returncode == 0:
            self.get_logger().info(f"Map saved to {map_name}.pgm and {map_name}.yaml")
        else:
            self.get_logger().error("Map could not be saved")


def main(args=None):
    rclpy.init(args=args)
    mission_handler = MissionHandler()
    try:
        # spin until the mission is over
        while rclpy.ok() and not mission_handler.done:
            rclpy.spin_once(mission_handler)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        mission_handler.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
