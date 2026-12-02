#!/usr/bin/env python3
import math
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from ring_routes.geometry import waypoints, sample_route, inside


def yaw_of(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class Planner:
    def __init__(self):
        self.cfg = rospy.get_param('/ring_mission')
        topics = self.cfg['topics']
        self.waypoint_pub = rospy.Publisher(topics['waypoints'], Path, queue_size=1, latch=True)
        self.path_pub = rospy.Publisher(topics['path'], Path, queue_size=1, latch=True)
        rospy.Subscriber(topics['ring_map'], PoseStamped, self.callback, queue_size=1)

    def path(self, values, header):
        path = Path(header=header)
        for x,y,z,yaw in values:
            pose = PoseStamped(header=header)
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x,y,z
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            path.poses.append(pose)
        return path

    def callback(self, msg):
        if msg.header.frame_id != self.cfg['map']['frame_id']:
            return
        p = msg.pose.position
        ring, landing = self.cfg['ring'], self.cfg['landing']
        values = waypoints((p.x,p.y,p.z), yaw_of(msg.pose.orientation),
                           ring['before_distance_m'], ring['after_distance_m'],
                           (landing['x_m'], landing['y_m'], landing['hover_height_m'],
                            math.radians(landing['yaw_deg'])))
        if not all(inside(point, self.cfg['map']) for point in values):
            rospy.logerr('Route rejected: waypoint outside configured flight bounds')
            return
        # Preserve ring-estimate stamp as a plan identity; never stamp an old plan as new.
        self.waypoint_pub.publish(self.path(values, msg.header))
        self.path_pub.publish(self.path(sample_route(values, self.cfg['planning']['spacing_m']), msg.header))


if __name__ == '__main__':
    rospy.init_node('ring_route_planner')
    Planner()
    rospy.spin()
