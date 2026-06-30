#!/usr/bin/env python3

import heapq
import math
import os
import struct
import time

import rospy
import tf
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import GetModelState, GetModelStateRequest
from gazebo_msgs.srv import SetModelState, SetModelStateRequest
from geometry_msgs.msg import Point32, PolygonStamped, PoseArray, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import PointCloud2, PointField
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from unitree_legged_msgs.msg import MotorCmd


MOTOR_MODE_PMSM = 0x0A
GREEN_RGB_FLOAT = struct.unpack("f", struct.pack("I", 0x00FF00))[0]


def clamp(value, low, high):
    return max(low, min(high, value))


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_pose(pose):
    q = pose.orientation
    return euler_from_quaternion([q.x, q.y, q.z, q.w])[2]


def make_pose_stamped(frame_id, x, y, z, yaw):
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = z
    q = quaternion_from_euler(0.0, 0.0, yaw)
    pose.pose.orientation.x = q[0]
    pose.pose.orientation.y = q[1]
    pose.pose.orientation.z = q[2]
    pose.pose.orientation.w = q[3]
    return pose


class DemoMap:
    def __init__(self, yaml_path, robot_radius):
        self.yaml_path = yaml_path
        self.robot_radius = robot_radius
        self.loaded = False
        self.resolution = 0.05
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.width = 0
        self.height = 0
        self.grid = []
        self.inflated = []
        self.cloud_points = []
        self.occupancy_grid_msg = None

        if yaml_path:
            self._load(yaml_path)

    def _load(self, yaml_path):
        try:
            config = self._read_yaml(yaml_path)
            image_path = config.get("image", "")
            if not os.path.isabs(image_path):
                image_path = os.path.join(os.path.dirname(yaml_path), image_path)

            self.resolution = float(config.get("resolution", 0.05))
            origin = config.get("origin", [0.0, 0.0, 0.0])
            self.origin_x = float(origin[0])
            self.origin_y = float(origin[1])
            self.width, self.height, self.grid = self._read_pgm(image_path)
            self.inflated = self._inflate_grid()
            self.cloud_points = self._make_cloud_points()
            self.occupancy_grid_msg = self._make_occupancy_grid()
            self.loaded = True
            rospy.loginfo("Loaded demo map for path planning: %s", yaml_path)
        except Exception as exc:
            rospy.logwarn("Could not load planning map %s: %s", yaml_path, exc)

    def _read_yaml(self, path):
        data = {}
        with open(path, "r", encoding="ascii") as yaml_file:
            for line in yaml_file:
                line = line.split("#", 1)[0].strip()
                if not line or ":" not in line:
                    continue
                key, value = line.split(":", 1)
                key = key.strip()
                value = value.strip().strip("\"'")
                if value.startswith("[") and value.endswith("]"):
                    value = [float(item.strip()) for item in value[1:-1].split(",")]
                data[key] = value
        return data

    def _read_pgm(self, path):
        with open(path, "rb") as pgm_file:
            tokens = []
            while len(tokens) < 4:
                line = pgm_file.readline()
                if not line:
                    raise RuntimeError("PGM header ended early")
                line = line.split(b"#", 1)[0]
                tokens.extend(line.split())

            magic = tokens[0].decode("ascii")
            width = int(tokens[1])
            height = int(tokens[2])
            max_value = int(tokens[3])
            if max_value <= 0:
                raise RuntimeError("PGM max value must be positive")

            if magic == "P2":
                rest = pgm_file.read().split()
                pixels = [int(value) for value in tokens[4:] + rest]
            elif magic == "P5":
                pixels = list(pgm_file.read(width * height))
            else:
                raise RuntimeError("Unsupported PGM format: %s" % magic)

        if len(pixels) < width * height:
            raise RuntimeError("PGM image does not contain enough pixels")

        grid = []
        for row in range(height):
            start = row * width
            grid.append([pixels[start + col] < 90 for col in range(width)])
        return width, height, grid

    def _inflate_grid(self):
        radius_cells = max(1, int(math.ceil(self.robot_radius / self.resolution)))
        inflated = [[False for _ in range(self.width)] for _ in range(self.height)]
        offsets = []
        for dy in range(-radius_cells, radius_cells + 1):
            for dx in range(-radius_cells, radius_cells + 1):
                if dx * dx + dy * dy <= radius_cells * radius_cells:
                    offsets.append((dx, dy))

        for row in range(self.height):
            for col in range(self.width):
                if not self.grid[row][col]:
                    continue
                for dx, dy in offsets:
                    ncol = col + dx
                    nrow = row + dy
                    if 0 <= ncol < self.width and 0 <= nrow < self.height:
                        inflated[nrow][ncol] = True
        return inflated

    def _make_cloud_points(self):
        points = []
        step = 2
        for row in range(0, self.height, step):
            for col in range(0, self.width, step):
                if not self.grid[row][col]:
                    continue
                x, y = self.grid_to_world((col, row))
                points.append((x, y, 0.06))
                if (row + col) % 6 == 0:
                    points.append((x, y, 0.42))
                if len(points) >= 18000:
                    return points
        return points

    def _make_occupancy_grid(self):
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.info.resolution = self.resolution
        msg.info.width = self.width
        msg.info.height = self.height
        msg.info.origin.position.x = self.origin_x
        msg.info.origin.position.y = self.origin_y
        msg.info.origin.orientation.w = 1.0

        data = []
        for grid_y in range(self.height):
            row = self.height - 1 - grid_y
            for col in range(self.width):
                data.append(100 if self.inflated[row][col] else 0)
        msg.data = data
        return msg

    def world_to_grid(self, x, y):
        col = int((x - self.origin_x) / self.resolution)
        row = int(self.height - 1 - ((y - self.origin_y) / self.resolution))
        return col, row

    def grid_to_world(self, cell):
        col, row = cell
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (self.height - row - 0.5) * self.resolution
        return x, y

    def is_free(self, cell):
        col, row = cell
        return 0 <= col < self.width and 0 <= row < self.height and not self.inflated[row][col]

    def nearest_free(self, cell, max_radius=24):
        if self.is_free(cell):
            return cell
        col, row = cell
        for radius in range(1, max_radius + 1):
            for dy in range(-radius, radius + 1):
                for dx in range(-radius, radius + 1):
                    if abs(dx) != radius and abs(dy) != radius:
                        continue
                    candidate = (col + dx, row + dy)
                    if self.is_free(candidate):
                        return candidate
        return None

    def plan(self, start_xy, goal_xy):
        if not self.loaded:
            return [start_xy, goal_xy]

        start = self.nearest_free(self.world_to_grid(start_xy[0], start_xy[1]))
        goal = self.nearest_free(self.world_to_grid(goal_xy[0], goal_xy[1]))
        if start is None or goal is None:
            rospy.logwarn("Start or goal is inside obstacles; falling back to a straight segment.")
            return [start_xy, goal_xy]

        cells = self._astar(start, goal)
        if not cells:
            rospy.logwarn("A* could not find a free path; falling back to a straight segment.")
            return [start_xy, goal_xy]

        cells = self._smooth_path(cells)
        points = [self.grid_to_world(cell) for cell in cells]
        points[0] = start_xy
        points[-1] = goal_xy
        return points

    def _astar(self, start, goal):
        neighbors = [
            (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142),
        ]
        frontier = [(0.0, start)]
        came_from = {start: None}
        cost_so_far = {start: 0.0}

        while frontier:
            _, current = heapq.heappop(frontier)
            if current == goal:
                break

            for dx, dy, step_cost in neighbors:
                nxt = (current[0] + dx, current[1] + dy)
                if not self.is_free(nxt):
                    continue
                new_cost = cost_so_far[current] + step_cost
                if nxt not in cost_so_far or new_cost < cost_so_far[nxt]:
                    cost_so_far[nxt] = new_cost
                    priority = new_cost + math.hypot(goal[0] - nxt[0], goal[1] - nxt[1])
                    heapq.heappush(frontier, (priority, nxt))
                    came_from[nxt] = current

        if goal not in came_from:
            return []

        path = []
        current = goal
        while current is not None:
            path.append(current)
            current = came_from[current]
        path.reverse()
        return path

    def _smooth_path(self, cells):
        if len(cells) <= 2:
            return cells

        smoothed = [cells[0]]
        index = 0
        while index < len(cells) - 1:
            next_index = len(cells) - 1
            while next_index > index + 1:
                if self._line_is_free(cells[index], cells[next_index]):
                    break
                next_index -= 1
            smoothed.append(cells[next_index])
            index = next_index
        return smoothed

    def _line_is_free(self, start, end):
        x0, y0 = start
        x1, y1 = end
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy

        x, y = x0, y0
        while True:
            if not self.is_free((x, y)):
                return False
            if x == x1 and y == y1:
                return True
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x += sx
            if e2 < dx:
                err += dx
                y += sy


class Go2GoalDrive:
    def __init__(self):
        self.model_name = rospy.get_param("~model_name", "go2_gazebo")
        self.world_frame = rospy.get_param("~world_frame", "world")
        self.map_frame = rospy.get_param("~map_frame", "map")
        self.base_frame = rospy.get_param("~base_frame", "base")
        self.map_file = rospy.get_param("~map_file", "")

        self.rate_hz = float(rospy.get_param("~rate", 30.0))
        self.linear_speed = float(rospy.get_param("~linear_speed", 0.45))
        self.angular_speed = float(rospy.get_param("~angular_speed", 1.4))
        self.position_tolerance = float(rospy.get_param("~position_tolerance", 0.06))
        self.yaw_tolerance = float(rospy.get_param("~yaw_tolerance", 0.04))
        self.robot_radius = float(rospy.get_param("~robot_radius", 0.32))
        self.gait_frequency = float(rospy.get_param("~gait_frequency", 2.0))

        self.current = {
            "x": float(rospy.get_param("~initial_x", 0.0)),
            "y": float(rospy.get_param("~initial_y", 0.0)),
            "yaw": float(rospy.get_param("~initial_yaw", 0.0)),
        }
        self.base_z = float(rospy.get_param("~initial_z", 0.38))
        self.body_bob = 0.0
        self.goal_yaw = self.current["yaw"]
        self.goal_active = False
        self.path_points = []
        self.path_index = 0
        self.next_service_retry = 0.0
        self.last_mono = time.monotonic()
        self.gait_phase = 0.0

        self.demo_map = DemoMap(self.map_file, self.robot_radius)

        self.tf_listener = tf.TransformListener()
        self.tf_broadcaster = tf.TransformBroadcaster()

        self.get_model_state = None
        self.set_model_state = None
        self._connect_gazebo_services()
        self._load_current_pose_from_gazebo()

        self.path_pub = rospy.Publisher("/move_base/GlobalPlanner/plan", Path, queue_size=1, latch=True)
        self.local_path_pub = rospy.Publisher("/move_base/DWAPlannerROS/local_plan", Path, queue_size=1)
        self.cloud_pub = rospy.Publisher("/kinect2/qhd/points", PointCloud2, queue_size=1, latch=True)
        self.particle_pub = rospy.Publisher("/particlecloud", PoseArray, queue_size=1)
        self.global_costmap_pub = rospy.Publisher("/move_base/global_costmap/costmap", OccupancyGrid, queue_size=1, latch=True)
        self.local_costmap_pub = rospy.Publisher("/move_base/local_costmap/costmap", OccupancyGrid, queue_size=1, latch=True)
        self.footprint_pub = rospy.Publisher("/move_base/global_costmap/footprint", PolygonStamped, queue_size=1)
        self.local_footprint_pub = rospy.Publisher("/move_base/local_costmap/footprint", PolygonStamped, queue_size=1)
        self.motor_pubs = self._make_motor_publishers()

        rospy.Subscriber("/move_base_simple/goal", PoseStamped, self._goal_callback, queue_size=1)

        self._publish_static_visuals()

    def _connect_gazebo_services(self):
        now = time.monotonic()
        if now < self.next_service_retry:
            return

        try:
            rospy.wait_for_service("/gazebo/get_model_state", timeout=1.0)
            rospy.wait_for_service("/gazebo/set_model_state", timeout=1.0)
        except rospy.ROSException as exc:
            rospy.logwarn("Gazebo model-state services are not ready yet: %s", exc)
            self.next_service_retry = time.monotonic() + 5.0
            return

        self.get_model_state = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
        self.set_model_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
        self.next_service_retry = 0.0

    def _load_current_pose_from_gazebo(self):
        if self.get_model_state is None:
            return

        request = GetModelStateRequest()
        request.model_name = self.model_name
        request.relative_entity_name = self.world_frame

        try:
            response = self.get_model_state(request)
        except rospy.ServiceException as exc:
            rospy.logwarn("Could not query initial Go2 pose: %s", exc)
            return

        if not response.success:
            rospy.logwarn("Gazebo did not return initial pose for %s: %s",
                          self.model_name, response.status_message)
            return

        self.current["x"] = response.pose.position.x
        self.current["y"] = response.pose.position.y
        self.current["yaw"] = yaw_from_pose(response.pose)
        if response.pose.position.z > 0.05:
            self.base_z = response.pose.position.z

    def _make_motor_publishers(self):
        controllers = [
            "FR_hip", "FR_thigh", "FR_calf",
            "FL_hip", "FL_thigh", "FL_calf",
            "RR_hip", "RR_thigh", "RR_calf",
            "RL_hip", "RL_thigh", "RL_calf",
        ]
        publishers = {}
        for controller in controllers:
            topic = "/%s/%s_controller/command" % (self.model_name, controller)
            publishers[controller] = rospy.Publisher(topic, MotorCmd, queue_size=1)
        return publishers

    def _goal_callback(self, goal):
        pose_world = self._goal_as_world_pose(goal)
        if pose_world is None:
            return

        goal_xy = (pose_world.pose.position.x, pose_world.pose.position.y)
        start_xy = (self.current["x"], self.current["y"])
        self.goal_yaw = yaw_from_pose(pose_world.pose)
        self.path_points = self.demo_map.plan(start_xy, goal_xy)
        self.path_index = 1 if len(self.path_points) > 1 else 0
        self.goal_active = len(self.path_points) > 1

        self._publish_path()
        rospy.loginfo("Go2 planned path with %d waypoints to x=%.2f y=%.2f yaw=%.2f",
                      len(self.path_points), goal_xy[0], goal_xy[1], self.goal_yaw)

    def _goal_as_world_pose(self, goal):
        frame_id = goal.header.frame_id.strip() if goal.header.frame_id else self.map_frame
        stamped = PoseStamped()
        stamped.header.frame_id = frame_id
        stamped.header.stamp = rospy.Time(0)
        stamped.pose = goal.pose

        if frame_id == self.world_frame:
            return stamped

        try:
            self.tf_listener.waitForTransform(self.world_frame, frame_id,
                                              rospy.Time(0), rospy.Duration(1.0))
            return self.tf_listener.transformPose(self.world_frame, stamped)
        except (tf.Exception, tf.LookupException, tf.ConnectivityException,
                tf.ExtrapolationException) as exc:
            if frame_id == self.map_frame:
                rospy.logwarn_throttle(
                    5.0,
                    "Using map goal as world coordinates because TF is not ready: %s",
                    exc,
                )
                return stamped

            rospy.logwarn("Cannot transform goal from %s to %s: %s",
                          frame_id, self.world_frame, exc)
            return None

    def _step_toward_goal(self):
        if not self.goal_active or not self.path_points:
            return

        target_x, target_y = self.path_points[self.path_index]
        dx = target_x - self.current["x"]
        dy = target_y - self.current["y"]
        distance = math.hypot(dx, dy)

        if distance <= self.position_tolerance:
            self.current["x"] = target_x
            self.current["y"] = target_y
            if self.path_index < len(self.path_points) - 1:
                self.path_index += 1
                return
        else:
            step = min(self.linear_speed / self.rate_hz, distance)
            self.current["x"] += dx / distance * step
            self.current["y"] += dy / distance * step

        at_final_point = self.path_index >= len(self.path_points) - 1
        if at_final_point and distance <= self.position_tolerance:
            desired_yaw = self.goal_yaw
        else:
            desired_yaw = math.atan2(dy, dx)

        yaw_error = normalize_angle(desired_yaw - self.current["yaw"])
        max_yaw_step = self.angular_speed / self.rate_hz
        self.current["yaw"] = normalize_angle(
            self.current["yaw"] + clamp(yaw_error, -max_yaw_step, max_yaw_step)
        )

        final_yaw_error = abs(normalize_angle(self.goal_yaw - self.current["yaw"]))
        if at_final_point and distance <= self.position_tolerance and final_yaw_error <= self.yaw_tolerance:
            self.current["yaw"] = self.goal_yaw
            self.goal_active = False

    def _make_model_state(self):
        q = quaternion_from_euler(0.0, 0.0, self.current["yaw"])

        state = ModelState()
        state.model_name = self.model_name
        state.reference_frame = self.world_frame
        state.pose.position.x = self.current["x"]
        state.pose.position.y = self.current["y"]
        state.pose.position.z = self.base_z + self.body_bob
        state.pose.orientation.x = q[0]
        state.pose.orientation.y = q[1]
        state.pose.orientation.z = q[2]
        state.pose.orientation.w = q[3]
        return state

    def _publish_model_state(self):
        if self.set_model_state is None:
            self._connect_gazebo_services()
            if self.set_model_state is None:
                return

        request = SetModelStateRequest()
        request.model_state = self._make_model_state()

        try:
            response = self.set_model_state(request)
        except rospy.ServiceException as exc:
            rospy.logwarn_throttle(5.0, "Could not set Go2 pose in Gazebo: %s", exc)
            self.set_model_state = None
            self.next_service_retry = time.monotonic() + 5.0
            return

        if not response.success:
            rospy.logwarn_throttle(5.0, "Gazebo rejected Go2 pose update: %s",
                                   response.status_message)

    def _broadcast_tf(self):
        q = quaternion_from_euler(0.0, 0.0, self.current["yaw"])
        self.tf_broadcaster.sendTransform(
            (self.current["x"], self.current["y"], self.base_z + self.body_bob),
            q,
            rospy.Time.now(),
            self.base_frame,
            self.world_frame,
        )

    def _publish_path(self):
        if not self.path_points:
            return

        full_path = self._path_msg(self.path_points)
        self.path_pub.publish(full_path)
        self.local_path_pub.publish(self._path_msg(self.path_points[self.path_index:self.path_index + 8]))

    def _path_msg(self, points):
        msg = Path()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = rospy.Time.now()

        for index, point in enumerate(points):
            if index < len(points) - 1:
                next_point = points[index + 1]
                yaw = math.atan2(next_point[1] - point[1], next_point[0] - point[0])
            else:
                yaw = self.goal_yaw
            pose = make_pose_stamped(self.map_frame, point[0], point[1], 0.03, yaw)
            pose.header.stamp = msg.header.stamp
            msg.poses.append(pose)
        return msg

    def _publish_static_visuals(self):
        if self.demo_map.occupancy_grid_msg is not None:
            self.demo_map.occupancy_grid_msg.header.stamp = rospy.Time.now()
            self.global_costmap_pub.publish(self.demo_map.occupancy_grid_msg)
            self.local_costmap_pub.publish(self.demo_map.occupancy_grid_msg)

        if self.demo_map.cloud_points:
            self.cloud_pub.publish(self._cloud_msg(self.demo_map.cloud_points))

    def _cloud_msg(self, points):
        msg = PointCloud2()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = rospy.Time.now()
        msg.height = 1
        msg.width = len(points)
        msg.fields = [
            PointField("x", 0, PointField.FLOAT32, 1),
            PointField("y", 4, PointField.FLOAT32, 1),
            PointField("z", 8, PointField.FLOAT32, 1),
            PointField("rgb", 12, PointField.FLOAT32, 1),
        ]
        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = msg.point_step * msg.width
        msg.is_dense = True
        msg.data = b"".join(struct.pack("ffff", x, y, z, GREEN_RGB_FLOAT) for x, y, z in points)
        return msg

    def _publish_particles_and_footprint(self):
        now = rospy.Time.now()
        particles = PoseArray()
        particles.header.frame_id = self.map_frame
        particles.header.stamp = now

        for index in range(90):
            angle = index * 2.399963 + self.gait_phase * 0.06
            radius = 0.08 + 0.55 * ((index * 37) % 100) / 100.0
            x = self.current["x"] + math.cos(angle) * radius
            y = self.current["y"] + math.sin(angle) * radius * 0.65
            pose = make_pose_stamped(self.map_frame, x, y, 0.02, self.current["yaw"] + math.sin(angle) * 0.4)
            particles.poses.append(pose.pose)
        self.particle_pub.publish(particles)

        footprint = PolygonStamped()
        footprint.header.frame_id = self.map_frame
        footprint.header.stamp = now
        half_x = 0.34
        half_y = 0.22
        corners = [(half_x, half_y), (half_x, -half_y), (-half_x, -half_y), (-half_x, half_y)]
        cos_yaw = math.cos(self.current["yaw"])
        sin_yaw = math.sin(self.current["yaw"])
        for x, y in corners:
            point = Point32()
            point.x = self.current["x"] + cos_yaw * x - sin_yaw * y
            point.y = self.current["y"] + sin_yaw * x + cos_yaw * y
            point.z = 0.02
            footprint.polygon.points.append(point)
        self.footprint_pub.publish(footprint)
        self.local_footprint_pub.publish(footprint)

    def _publish_gait(self, dt):
        moving = self.goal_active
        if moving:
            self.gait_phase = (self.gait_phase + dt * self.gait_frequency * 2.0 * math.pi) % (2.0 * math.pi)
            self.body_bob = 0.012 * (1.0 - math.cos(self.gait_phase * 2.0))
        else:
            self.body_bob *= 0.85

        stand = {
            "hip": 0.0,
            "thigh": 0.67,
            "calf": -1.30,
        }
        phase_offsets = {
            "FR": 0.0,
            "FL": math.pi,
            "RR": math.pi,
            "RL": 0.0,
        }
        lateral = {
            "FR": -1.0,
            "FL": 1.0,
            "RR": -1.0,
            "RL": 1.0,
        }

        for leg in ("FR", "FL", "RR", "RL"):
            if moving:
                phase = self.gait_phase + phase_offsets[leg]
                swing = math.sin(phase)
                lift = max(0.0, swing)
                hip = 0.045 * lateral[leg] * math.sin(phase + math.pi / 2.0)
                thigh = stand["thigh"] + 0.23 * swing + 0.04 * lift
                calf = stand["calf"] - 0.18 * swing + 0.16 * lift
            else:
                hip = stand["hip"]
                thigh = stand["thigh"]
                calf = stand["calf"]

            self._publish_motor("%s_hip" % leg, hip, 70.0, 3.0)
            self._publish_motor("%s_thigh" % leg, thigh, 180.0, 8.0)
            self._publish_motor("%s_calf" % leg, calf, 300.0, 15.0)

    def _publish_motor(self, name, position, kp, kd):
        publisher = self.motor_pubs.get(name)
        if publisher is None:
            return
        cmd = MotorCmd()
        cmd.mode = MOTOR_MODE_PMSM
        cmd.q = position
        cmd.dq = 0.0
        cmd.tau = 0.0
        cmd.Kp = kp
        cmd.Kd = kd
        publisher.publish(cmd)

    def spin(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            now = time.monotonic()
            dt = min(0.1, max(0.0, now - self.last_mono))
            self.last_mono = now

            self._step_toward_goal()
            self._publish_gait(dt)
            self._publish_model_state()
            self._broadcast_tf()
            self._publish_particles_and_footprint()
            if self.goal_active:
                self._publish_path()

            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("go2_goal_drive")
    Go2GoalDrive().spin()
