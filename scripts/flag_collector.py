#!/usr/bin/env python3
"""
Flag collector for TurtleBot3 Burger.

Workflow:
  1. Wait for 5 PointStamped messages on /clicked_point (RViz Publish Point tool).
     Each click is drawn as a red sphere with a label ("1".."5").
  2. Record robot's current AMCL pose as the home pose (captured on the 1st click).
  3. For each decision: query move_base's make_plan service for every uncaptured
     flag, pick the one with the shortest planned path, send a MoveBase goal.
  4. While travelling, check capture (< capture_radius m). On capture: delete
     marker, print log, replan-select for the next flag.
  5. After the last flag: drive back to the home pose.
"""

import math
import time
import threading
import rospy
import tf2_ros
import actionlib

from geometry_msgs.msg import PointStamped, PoseStamped, Pose, Point, Quaternion
from visualization_msgs.msg import Marker, MarkerArray
from nav_msgs.srv import GetPlan
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from actionlib_msgs.msg import GoalStatus


CAPTURE_RADIUS = 0.30       # meters
NUM_FLAGS = 5
MAP_FRAME = "map"
BASE_FRAME = "base_footprint"
PLAN_TOLERANCE = 0.15
HUGE = 1e9


def yaw_to_quat(yaw):
    return Quaternion(0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class FlagCollector:
    def __init__(self):
        rospy.init_node("flag_collector")

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.flags = []        
        self.captured = set()   
        self.home = None

        self.marker_pub = rospy.Publisher(
            "/flag_markers", MarkerArray, queue_size=1, latch=True
        )

        rospy.loginfo("Waiting for move_base action server...")
        self.mb_client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        self.mb_client.wait_for_server()
        rospy.loginfo("move_base connected.")

        rospy.loginfo("Waiting for /move_base/make_plan service...")
        rospy.wait_for_service("/move_base/make_plan")
        self.make_plan = rospy.ServiceProxy("/move_base/make_plan", GetPlan)
        rospy.loginfo("make_plan ready.")

        self.click_sub = rospy.Subscriber(
            "/clicked_point", PointStamped, self.on_clicked_point, queue_size=10
        )

        rospy.loginfo(
            "Ready. Click %d points in RViz using the 'Publish Point' tool.",
            NUM_FLAGS,
        )

    def on_clicked_point(self, msg):
        if len(self.flags) >= NUM_FLAGS:
            return
        if msg.header.frame_id and msg.header.frame_id != MAP_FRAME:
            rospy.logwarn(
                "Clicked point frame is '%s', expected '%s'. Ignoring.",
                msg.header.frame_id, MAP_FRAME,
            )
            return

        fid = len(self.flags) + 1
        self.flags.append((fid, msg.point.x, msg.point.y))
        rospy.loginfo("Flag %d placed at (%.2f, %.2f)", fid, msg.point.x, msg.point.y)
        self.publish_markers()

        if fid == 1:
            self.home = self.get_current_pose()
            if self.home is None:
                rospy.logerr("Could not read robot pose for home. "
                             "Did you set the 2D Pose Estimate?")
            else:
                rospy.loginfo(
                    "Home pose recorded: (%.2f, %.2f)",
                    self.home.pose.position.x, self.home.pose.position.y,
                )

        if fid == NUM_FLAGS:
            rospy.loginfo("All %d flags placed. Starting mission.", NUM_FLAGS)
            threading.Thread(target=self.run_mission, daemon=True).start()

    def publish_markers(self):
        arr = MarkerArray()
        stamp = rospy.Time.now()
        for (fid, x, y) in self.flags:
            if fid in self.captured:
                continue
            m = Marker()
            m.header.frame_id = MAP_FRAME
            m.header.stamp = stamp
            m.ns = "flags"
            m.id = fid
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position = Point(x, y, 0.10)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.15
            m.color.r = 1.0
            m.color.g = 0.0
            m.color.b = 0.0
            m.color.a = 1.0
            arr.markers.append(m)

            t = Marker()
            t.header.frame_id = MAP_FRAME
            t.header.stamp = stamp
            t.ns = "flag_labels"
            t.id = fid
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position = Point(x, y, 0.30)
            t.pose.orientation.w = 1.0
            t.scale.z = 0.20
            t.color.r = t.color.g = t.color.b = 1.0
            t.color.a = 1.0
            t.text = str(fid)
            arr.markers.append(t)
        self.marker_pub.publish(arr)

    def delete_marker(self, fid):
        arr = MarkerArray()
        for ns in ("flags", "flag_labels"):
            m = Marker()
            m.header.frame_id = MAP_FRAME
            m.header.stamp = rospy.Time.now()
            m.ns = ns
            m.id = fid
            m.action = Marker.DELETE
            arr.markers.append(m)
        self.marker_pub.publish(arr)

    def get_current_pose(self, timeout=2.0):
        try:
            tf = self.tf_buffer.lookup_transform(
                MAP_FRAME, BASE_FRAME, rospy.Time(0), rospy.Duration(timeout)
            )
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as e:
            rospy.logwarn("TF lookup failed: %s", e)
            return None
        ps = PoseStamped()
        ps.header.frame_id = MAP_FRAME
        ps.header.stamp = rospy.Time.now()
        ps.pose.position.x = tf.transform.translation.x
        ps.pose.position.y = tf.transform.translation.y
        ps.pose.position.z = 0.0
        ps.pose.orientation = tf.transform.rotation
        return ps

    def planned_path_length(self, start, goal_xy):
        """Returns total path length in meters, or HUGE if no plan."""
        goal = PoseStamped()
        goal.header.frame_id = MAP_FRAME
        goal.header.stamp = rospy.Time.now()
        goal.pose.position.x = goal_xy[0]
        goal.pose.position.y = goal_xy[1]
        goal.pose.orientation.w = 1.0
        try:
            resp = self.make_plan(start=start, goal=goal, tolerance=PLAN_TOLERANCE)
        except rospy.ServiceException as e:
            rospy.logwarn("make_plan failed for (%.2f,%.2f): %s",
                          goal_xy[0], goal_xy[1], e)
            return HUGE
        poses = resp.plan.poses
        if not poses:
            return HUGE
        total = 0.0
        for i in range(1, len(poses)):
            dx = poses[i].pose.position.x - poses[i-1].pose.position.x
            dy = poses[i].pose.position.y - poses[i-1].pose.position.y
            total += math.hypot(dx, dy)
        return total

    def select_nearest_flag(self, start):
        """Return (id, x, y, path_len) of nearest reachable uncaptured flag."""
        best = None
        rospy.loginfo("---- Nearest-flag selection ----")
        for (fid, x, y) in self.flags:
            if fid in self.captured:
                continue
            plen = self.planned_path_length(start, (x, y))
            if plen >= HUGE:
                rospy.loginfo("  flag %d (%.2f,%.2f): UNREACHABLE", fid, x, y)
            else:
                rospy.loginfo("  flag %d (%.2f,%.2f): path=%.2f m",
                              fid, x, y, plen)
            if plen < HUGE and (best is None or plen < best[3]):
                best = (fid, x, y, plen)
        if best is None:
            rospy.logwarn("No reachable flag found; falling back to Euclidean.")
            sx, sy = start.pose.position.x, start.pose.position.y
            for (fid, x, y) in self.flags:
                if fid in self.captured:
                    continue
                d = math.hypot(x - sx, y - sy)
                if best is None or d < best[3]:
                    best = (fid, x, y, d)
        if best is not None:
            rospy.loginfo(">> selected flag %d (path=%.2f m)", best[0], best[3])
        return best

    def drive_to(self, x, y, check_capture_id=None):
        """Send goal to move_base. If check_capture_id is given, monitor proximity
        and cancel the goal + return True once within CAPTURE_RADIUS."""
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = MAP_FRAME
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        goal.target_pose.pose.orientation.w = 1.0
        self.mb_client.send_goal(goal)

        r = rospy.Rate(5.0)
        while not rospy.is_shutdown():
            state = self.mb_client.get_state()
            if check_capture_id is not None:
                pose = self.get_current_pose(timeout=0.5)
                if pose is not None:
                    d = math.hypot(
                        pose.pose.position.x - x,
                        pose.pose.position.y - y,
                    )
                    if d <= CAPTURE_RADIUS:
                        self.mb_client.cancel_goal()
                        return True
            if state in (GoalStatus.SUCCEEDED,):
                return True
            if state in (GoalStatus.ABORTED, GoalStatus.REJECTED,
                         GoalStatus.LOST):
                return False
            r.sleep()
        return False

    def run_mission(self):
        if self.home is None:
            self.home = self.get_current_pose()
            if self.home is None:
                rospy.logerr("No home pose; aborting mission.")
                return

        start_time = time.time()
        capture_order = []

        while len(self.captured) < NUM_FLAGS and not rospy.is_shutdown():
            current = self.get_current_pose()
            if current is None:
                rospy.logwarn_throttle(2.0, "No current pose; retrying...")
                rospy.sleep(0.5)
                continue
            target = self.select_nearest_flag(current)
            if target is None:
                rospy.logerr("No selectable flag; aborting.")
                return
            fid, fx, fy, _plen = target
            rospy.loginfo("Driving to flag %d at (%.2f, %.2f)", fid, fx, fy)

            ok = self.drive_to(fx, fy, check_capture_id=fid)

            cur = self.get_current_pose(timeout=1.0)
            dist = math.hypot(cur.pose.position.x - fx,
                              cur.pose.position.y - fy) if cur else HUGE
            if dist <= CAPTURE_RADIUS:
                self.captured.add(fid)
                capture_order.append(fid)
                elapsed = time.time() - start_time
                rospy.loginfo("*** CAPTURED flag %d (dist=%.2f m, elapsed=%.1fs) ***",
                              fid, dist, elapsed)
                self.delete_marker(fid)
            elif ok:
                rospy.logwarn("move_base succeeded but dist=%.2f > %.2f; "
                              "treating as capture anyway.", dist, CAPTURE_RADIUS)
                self.captured.add(fid)
                capture_order.append(fid)
                self.delete_marker(fid)
            else:
                rospy.logwarn("Goal to flag %d failed; will replan.", fid)
                rospy.sleep(1.0)

        rospy.loginfo("All flags captured. Order: %s",
                      " -> ".join(str(f) for f in capture_order))
        rospy.loginfo("Total time so far: %.1fs", time.time() - start_time)

        hx = self.home.pose.position.x
        hy = self.home.pose.position.y
        rospy.loginfo("Returning home to (%.2f, %.2f)", hx, hy)
        ok = self.drive_to(hx, hy)
        cur = self.get_current_pose(timeout=1.0)
        if cur is not None:
            d = math.hypot(cur.pose.position.x - hx, cur.pose.position.y - hy)
            rospy.loginfo("Home reached: dist=%.2f m (success=%s)", d, ok)
        rospy.loginfo("Mission complete. Total time: %.1fs",
                      time.time() - start_time)


if __name__ == "__main__":
    try:
        FlagCollector()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
