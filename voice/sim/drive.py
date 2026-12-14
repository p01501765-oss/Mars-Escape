"""Closed-loop short actions for the ME332 Gazebo course."""
import math
import time
import xml.etree.ElementTree as ET
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from me332_action import behavior


def walls():
    path=get_package_share_directory('quadx_gazebo')+'/world/me332_course.sdf'
    scene=ET.parse(path)
    boxes=[]
    for name in ('wall_simple','maze_walls'):
        model=scene.find(f"world/model[@name='{name}']")
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                poses=[np.fromstring(item.findtext('pose','0 0 0 0 0 0'),sep=' ')
                       for item in (model,link,collision)]
                if any(np.any(p[3:]) for p in poses):
                    raise RuntimeError('Expected axis-aligned course walls')
                center=sum(poses)[:2]
                half=np.fromstring(collision.findtext('geometry/box/size'),sep=' ')[:2]/2
                boxes.append([center-half,center+half])
    return np.array(boxes)


def clearance(boxes,xy,direction):
    # Sweep a 48 cm wide square down the path, including wall corners.
    lo,hi=boxes[:,0]-.24-xy,boxes[:,1]+.24-xy
    d=np.where(abs(direction)<1e-9,1e-9,direction)
    a,b=lo/d,hi/d
    entry=np.minimum(a,b).max(axis=1)
    leave=np.maximum(a,b).min(axis=1)
    return float(np.min(entry[leave>=np.maximum(entry,0)],initial=np.inf))


def yaw(rot):
    return math.atan2(rot[1,0],rot[0,0])


class Drive:
    def __init__(self,node,stream):
        self.node=node
        self.stream=stream
        self.boxes=walls()
        self.pub=node.create_publisher(Twist,'/cmd_vel',1)

    def pose(self):
        p,r=self.stream.pose(self.stream.read(),'mars_escape')
        if not np.isfinite(p).all() or not np.isfinite(r).all() or r[2,2]<.94 or p[2]>.34:
            raise RuntimeError('Need level floor and valid pose')
        return p,r

    def run(self,action):
        self.reason='stand'
        started=time.monotonic()
        p0,r0=self.pose()
        turn=action in ('left','right')
        sign=1 if action in ('come','left') else -1
        goal=yaw(r0)+sign*math.pi/2
        reason='timeout'
        first=None
        try:
            if action in ('sit','up'):
                behavior(self.node,action)
                while time.monotonic()-started<3:
                    time.sleep(.08)
                    p,_=self.pose()
                    if time.monotonic()-started>.6 and (p[2]<.19 if action=='sit' else .25<p[2]<.32):
                        reason='pose'
                        break
            else:
                if p0[2]<.21:
                    print('Stand up first')
                    return
                behavior(self.node,'walk')
                while time.monotonic()-started<18:
                    p,r=self.pose()
                    cmd=Twist()
                    if turn:
                        delta=np.maximum(np.maximum(self.boxes[:,0]-p[:2],p[:2]-self.boxes[:,1]),0)
                        if np.linalg.norm(delta,axis=1).min()<.40:
                            reason='wall'
                            break
                        error=math.remainder(goal-yaw(r),2*math.pi)
                        if abs(error)<.018:
                            reason='angle'
                            break
                        cmd.angular.z=math.copysign(min(.90,max(.09,1.65*abs(error))),error)
                        dx,dy=r[:2,:2].T @ (p0[:2]-p[:2])
                        cmd.linear.x=float(np.clip(1.5*dx,-.10,.10))
                        cmd.linear.y=float(np.clip(3*dy,-.17,.17))
                    else:
                        gap=clearance(self.boxes,p[:2],sign*r[:2,0])
                        remaining=.30-sign*float((p-p0)@r0[:,0])
                        if gap<=.23:
                            reason='wall'
                            break
                        if remaining<=.015:
                            reason='distance'
                            break
                        cmd.linear.x=sign*min(.32,max(.08,3*min(remaining,gap-.23)))
                    if first is None:
                        first=time.monotonic()-started
                    self.pub.publish(cmd)
                    time.sleep(.025)
        finally:
            for _ in range(5):
                if not rclpy.ok():
                    break
                self.pub.publish(Twist())
                time.sleep(.04)
        time.sleep(.18)
        p,r=self.pose()
        angle=math.degrees(math.remainder(yaw(r)-yaw(r0),2*math.pi))
        self.reason=reason
        print(action,reason,'start',p0.round(3),'end',p.round(3),'angle',round(angle,2),
              'first_cmd_s',round(first or 0,3),'elapsed_s',round(time.monotonic()-started,2),flush=True)
        if reason=='timeout':
            raise RuntimeError('Motion timed out')
