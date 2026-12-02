#!/usr/bin/env python3
"""Single command owner. Launching does not take off; call the start service."""
import copy
import math
import threading
import time
from collections import deque
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, QuaternionStamped, Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import Range
from std_msgs.msg import Empty, String, UInt8
from std_srvs.srv import Trigger, TriggerResponse
from ring_mission.core import rotation, mount, fuse_ring, validate, body_velocity, wrap


def qvalues(q):
    return [q.x,q.y,q.z,q.w]


def xyz(p):
    return np.array([p.x,p.y,p.z], float)


class Mission:
    def __init__(self):
        self.cfg=rospy.get_param('/ring_mission')
        self.lock=threading.RLock()
        self.state='IDLE'
        self.state_at=time.monotonic()
        self.pose=None
        self.pose_at=0.
        self.pad_id=None
        self.pad_at=0.
        self.history=deque(maxlen=200)
        self.samples=deque(maxlen=self.cfg['acquisition']['samples'])
        self.normal=None
        self.normal_at=0.
        self.route=None
        self.plan_stamp=None
        self.hold=None
        self.goal=None
        self.arrived_at=None
        self.last_velocity=np.zeros(3)
        self.landing_sent=False
        self.range=None
        self.range_at=0.
        self.start_stamp=rospy.Time(0)
        topics=self.cfg['topics']
        self.cmd_pub=rospy.Publisher(topics['cmd_vel'],Twist,queue_size=1)
        self.takeoff_pub=rospy.Publisher(topics['takeoff'],Empty,queue_size=1)
        self.land_pub=rospy.Publisher(topics['land'],Empty,queue_size=1)
        self.state_pub=rospy.Publisher(topics['state'],String,queue_size=1,latch=True)
        self.ring_pub=rospy.Publisher(topics['ring_map'],PoseStamped,queue_size=1,latch=True)
        self.goal_pub=rospy.Publisher(topics['target'],PoseStamped,queue_size=1)
        rospy.Subscriber(topics['pose'],PoseStamped,self.pose_cb,queue_size=10)
        rospy.Subscriber(topics['pad_id'],UInt8,self.pad_cb,queue_size=1)
        rospy.Subscriber(topics['tof'],Range,self.range_cb,queue_size=1)
        rospy.Subscriber(topics['plane_camera'],QuaternionStamped,self.normal_cb,queue_size=1)
        rospy.Subscriber(topics['ring_camera'],PoseStamped,self.ring_cb,queue_size=1)
        rospy.Subscriber(topics['waypoints'],Path,self.route_cb,queue_size=1)
        rospy.Service('~start',Trigger,self.start)
        rospy.Service('~stop',Trigger,self.stop)
        rospy.Service('~land',Trigger,self.land)
        self.state_pub.publish(String(data=self.state))

    def state_to(self,state):
        self.state=state
        self.state_at=time.monotonic()
        self.arrived_at=None
        self.state_pub.publish(String(data=state))
        rospy.loginfo('Ring mission: %s',state)

    def pose_cb(self,msg):
        try:
            if msg.header.frame_id != self.cfg['localization']['input_frame_id']:
                return
            age=(rospy.Time.now()-msg.header.stamp).to_sec()
            if msg.header.stamp.is_zero() or not -0.05 <= age <= self.cfg['localization']['timeout_s']:
                return
            r=rotation(qvalues(msg.pose.orientation))
            p=xyz(msg.pose.position)*self.cfg['localization']['position_scale_m']
            if not np.isfinite(p).all():
                return
            yaw=math.atan2(r[1,0],r[0,0])
            with self.lock:
                self.pose=(p,r,yaw)
                self.pose_at=time.monotonic()
                self.history.append((msg.header.stamp.to_sec(),p,r))
        except ValueError:
            return

    def pad_cb(self,msg):
        with self.lock:
            self.pad_id=msg.data
            self.pad_at=time.monotonic()

    def range_cb(self,msg):
        with self.lock:
            if math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range:
                self.range=msg.range
                self.range_at=time.monotonic()

    def localized(self):
        timeout=self.cfg['localization']['timeout_s']
        now=time.monotonic()
        return (self.pose is not None and now-self.pose_at < timeout and
                self.pad_id==self.cfg['localization']['expected_pad_id'] and now-self.pad_at < timeout)

    def observation_pose(self,msg):
        if (not self.localized() or msg.header.frame_id.strip('/') != self.cfg['camera']['frame_id'].strip('/')
                or msg.header.stamp.is_zero()):
            return None
        age=(rospy.Time.now()-msg.header.stamp).to_sec()
        if not -0.05 <= age <= self.cfg['detection']['max_age_s'] or not self.history:
            return None
        matched=min(self.history,key=lambda item:abs(item[0]-msg.header.stamp.to_sec()))
        if abs(matched[0]-msg.header.stamp.to_sec()) > self.cfg['localization']['image_pose_skew_s']:
            return None
        return matched[1],matched[2]

    def normal_cb(self,msg):
        with self.lock:
            if self.state!='SEARCH':
                return
            matched=self.observation_pose(msg)
            if matched is None:
                return
            try:
                cam=self.cfg['camera']
                normal=matched[1] @ mount(cam['pitch_deg'],cam['yaw_deg']) @ rotation(qvalues(msg.quaternion))[:,2]
                yaw=math.atan2(normal[1],normal[0])-math.radians(cam['qr_plane_yaw_offset_deg'])
                if abs(wrap(yaw-self.pose[2])) > math.pi/2:
                    yaw=wrap(yaw+math.pi)
                self.normal=yaw
                self.normal_at=time.monotonic()
            except ValueError:
                return

    def ring_cb(self,msg):
        with self.lock:
            if self.state!='SEARCH':
                return
            matched=self.observation_pose(msg)
            if matched is None:
                return
            try:
                position,yaw=fuse_ring(xyz(msg.pose.position),rotation(qvalues(msg.pose.orientation))[:,2],
                                       matched[0],matched[1],self.cfg)
            except ValueError:
                return
            tolerance=math.radians(self.cfg['control']['yaw_tolerance_deg'])
            if abs(wrap(yaw-self.pose[2])) > tolerance:
                self.samples.clear()
                return
            self.samples.append((time.monotonic(),position,yaw))
            acq=self.cfg['acquisition']
            if len(self.samples) < acq['samples'] or self.samples[-1][0]-self.samples[0][0] > acq['window_s']:
                return
            positions=np.array([item[1] for item in self.samples])
            angles=np.array([item[2] for item in self.samples])
            mean_yaw=math.atan2(np.sin(angles).mean(),np.cos(angles).mean())
            if (np.max(positions.std(axis=0)) > acq['position_std_m'] or
                    np.std([wrap(a-mean_yaw) for a in angles]) > math.radians(acq['yaw_std_deg'])):
                return
            estimate=PoseStamped()
            estimate.header.frame_id=self.cfg['map']['frame_id']
            estimate.header.stamp=rospy.Time.now()
            estimate.pose.position.x,estimate.pose.position.y,estimate.pose.position.z=positions.mean(axis=0)
            estimate.pose.orientation.z=math.sin(mean_yaw/2)
            estimate.pose.orientation.w=math.cos(mean_yaw/2)
            self.plan_stamp=estimate.header.stamp
            self.state_to('WAIT_ROUTE')
            self.ring_pub.publish(estimate)

    def route_cb(self,msg):
        with self.lock:
            if (self.state!='WAIT_ROUTE' or msg.header.stamp!=self.plan_stamp or
                    msg.header.frame_id!=self.cfg['map']['frame_id'] or len(msg.poses)!=4):
                return
            points=[]
            for pose in msg.poses:
                try:
                    r=rotation(qvalues(pose.pose.orientation))
                except ValueError:
                    return
                p=xyz(pose.pose.position)
                if not np.isfinite(p).all() or not all(lo<=v<=hi for v,lo,hi in
                        zip(p,self.cfg['map']['min_xyz_m'],self.cfg['map']['max_xyz_m'])):
                    return
                points.append(tuple(p)+(math.atan2(r[1,0],r[0,0]),))
            self.route=points
            self.goal=points[0]
            self.state_to('PRE_RING')

    def start(self,_):
        with self.lock:
            if self.state not in ('IDLE','DONE'):
                return TriggerResponse(False,'Mission already active or held; land and restart the node')
            try:
                validate(self.cfg)
            except (ValueError,KeyError,TypeError) as error:
                return TriggerResponse(False,str(error))
            self.route=None
            self.samples.clear()
            self.history.clear()
            self.normal=None
            self.landing_sent=False
            self.start_stamp=rospy.Time.now()
            self.last_velocity=np.zeros(3)
            self.state_to('TAKEOFF')
            self.takeoff_pub.publish(Empty())
            return TriggerResponse(True,'Takeoff requested; waiting for valid flight-map localization')

    def stop(self,_):
        with self.lock:
            self.state_to('HOLD')
            self.send_zero()
            return TriggerResponse(True,'Held; use land service or manual control')

    def land(self,_):
        with self.lock:
            self.state_to('LAND')
            self.landing_sent=False
            self.send_zero()
            return TriggerResponse(True,'Landing requested')

    def send_zero(self):
        self.last_velocity=np.zeros(3)
        self.cmd_pub.publish(Twist())

    def send_target(self,target,yaw_rate=None):
        position,_,yaw=self.pose
        body,angular=body_velocity(position,yaw,target,self.cfg['control'])
        # Limit acceleration in normal flight; stop/invalid localization bypasses the ramp.
        delta=body-self.last_velocity
        maximum=self.cfg['control']['acceleration_mps2']/20.
        if np.linalg.norm(delta)>maximum:
            delta*=maximum/np.linalg.norm(delta)
        body=self.last_velocity+delta
        self.last_velocity=body
        command=Twist()
        command.linear.x,command.linear.y,command.linear.z=body
        command.angular.z=angular if yaw_rate is None else yaw_rate
        self.cmd_pub.publish(command)
        goal=PoseStamped()
        goal.header.frame_id=self.cfg['map']['frame_id']
        goal.header.stamp=rospy.Time.now()
        goal.pose.position.x,goal.pose.position.y,goal.pose.position.z=target[:3]
        goal.pose.orientation.z,goal.pose.orientation.w=math.sin(target[3]/2),math.cos(target[3]/2)
        self.goal_pub.publish(goal)

    def arrived(self,target):
        p,_,yaw=self.pose
        ok=(np.linalg.norm(p-np.array(target[:3])) <= self.cfg['control']['position_tolerance_m']
            and abs(wrap(target[3]-yaw)) <= math.radians(self.cfg['control']['yaw_tolerance_deg']))
        if not ok:
            self.arrived_at=None
            return False
        if self.arrived_at is None:
            self.arrived_at=time.monotonic()
        return time.monotonic()-self.arrived_at >= self.cfg['control']['dwell_s']

    def step(self):
        if self.state in ('IDLE','DONE'):
            return
        if self.state=='HOLD':
            self.send_zero()
            return
        if self.state=='LAND':
            if not self.landing_sent:
                self.send_zero()
                self.land_pub.publish(Empty())
                self.landing_sent=True
            if (self.range is not None and time.monotonic()-self.range_at < 0.5 and
                    self.range < self.cfg['flight']['landed_tof_m']):
                if self.arrived_at is None:
                    self.arrived_at=time.monotonic()
                elif time.monotonic()-self.arrived_at > 1.:
                    self.state_to('DONE')
            else:
                self.arrived_at=None
            return  # Do not fight the onboard landing controller with cmd_vel.
        if not self.localized():
            self.send_zero()
            if self.state!='TAKEOFF' or time.monotonic()-self.state_at > self.cfg['flight']['takeoff_timeout_s']:
                self.state_to('HOLD')
            return
        p,_,yaw=self.pose
        if not all(lo<=v<=hi for v,lo,hi in zip(p,self.cfg['map']['min_xyz_m'],self.cfg['map']['max_xyz_m'])):
            self.state_to('HOLD')
            self.send_zero()
            return
        if self.state=='TAKEOFF':
            if self.hold is None:
                self.hold=(p[0],p[1],self.cfg['flight']['takeoff_height_m'],yaw)
            self.send_target(self.hold)
            if self.arrived(self.hold):
                self.hold=tuple(p)+(yaw,)
                self.state_to('SEARCH')
        elif self.state=='SEARCH':
            if time.monotonic()-self.state_at > self.cfg['acquisition']['search_timeout_s']:
                self.state_to('HOLD')
                self.send_zero()
                return
            if self.normal is not None and time.monotonic()-self.normal_at < self.cfg['detection']['max_age_s']:
                target=self.hold[:3]+(self.normal,)
                self.send_target(target)
            else:
                self.samples.clear()
                self.send_target(self.hold,self.cfg['acquisition']['search_yaw_rate_rps'])
        elif self.state=='WAIT_ROUTE':
            self.send_zero()
            if time.monotonic()-self.state_at > self.cfg['planning']['timeout_s']:
                self.state_to('HOLD')
        elif self.state=='PRE_RING':
            self.send_target(self.goal)
            if self.arrived(self.goal):
                self.goal=self.route[2]
                self.state_to('CROSS_RING')
        elif self.state=='CROSS_RING':
            start,end=np.array(self.route[0][:3]),np.array(self.route[2][:3])
            axis=(end-start)/np.linalg.norm(end-start)
            cross_track=np.linalg.norm((p-start)-np.dot(p-start,axis)*axis)
            clearance=self.cfg['ring']['inner_diameter_m']/2-self.cfg['flight']['drone_radius_m']-self.cfg['flight']['clearance_m']
            if cross_track > clearance or abs(wrap(self.goal[3]-yaw)) > math.radians(self.cfg['flight']['cross_yaw_limit_deg']):
                self.state_to('HOLD')
                self.send_zero()
                return
            self.send_target(self.goal)
            if self.arrived(self.goal):
                self.goal=self.route[3]
                self.state_to('GO_LAND')
        elif self.state=='GO_LAND':
            self.send_target(self.goal)
            if self.arrived(self.goal):
                self.state_to('LAND')
        if self.state in ('PRE_RING','CROSS_RING','GO_LAND') and time.monotonic()-self.state_at > self.cfg['flight']['segment_timeout_s']:
            self.state_to('HOLD')
            self.send_zero()

    def run(self):
        try:
            while not rospy.is_shutdown():
                with self.lock:
                    self.step()
                time.sleep(0.05)
        finally:
            if self.state not in ('IDLE','DONE','LAND'):
                self.send_zero()


if __name__=='__main__':
    rospy.init_node('mission_control')
    Mission().run()
