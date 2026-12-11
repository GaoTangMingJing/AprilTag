"""Metric top-down map; actual footprint, target and planar trajectory."""
from collections import deque
import cv2
import numpy as np

class MapView:
    def __init__(self,tags,config=None):
        self.tags=tags
        self.length=(config or {}).get("vehicle_length_m",0.64)
        self.width=(config or {}).get("vehicle_width_m",0.57)
        x,y,yaw=(config or {}).get("target_xy_yaw_deg",[0.,0.,0.])
        self.target=np.array([x,y])
        self.target_yaw=np.deg2rad(yaw)
        points=np.array([[0.,0.],self.target.tolist()]+[t.map_from_tag.position[:2].tolist() for t in tags.values()])
        self.lower=points.min(axis=0)-0.8
        self.upper=points.max(axis=0)+0.8
        self.wall=(config or {}).get("wall_x_min",-0.5),(config or {}).get("wall_x_max",0.),(config or {}).get("wall_y_min",-1.5),(config or {}).get("wall_y_max",-0.5)
        self.last_pose=None
        self.history=deque(maxlen=2000)

    def draw(self,pose,visible_ids,status=(),source=None):
        canvas=np.full((850,850,3),245,dtype=np.uint8)
        if pose is not None:
            self.last_pose=pose
            xy=pose.position[:2].copy()
            if not self.history or np.linalg.norm(xy-self.history[-1])>0.01:
                self.history.append(xy)
        lower,upper=self.lower.copy(),self.upper.copy()
        if self.last_pose is not None:
            lower=np.minimum(lower,self.last_pose.position[:2]-0.65)
            upper=np.maximum(upper,self.last_pose.position[:2]+0.65)
        # Header is reserved for status. Fixed metric axes: X up, Y left.
        scale=min(600/(upper[0]-lower[0]),710/(upper[1]-lower[1]))
        def pixel(xy):
            x,y=xy
            return (int(70+(upper[1]-y)*scale),int(195+(upper[0]-x)*scale))
        def text(label,point,color=(60,60,60),size=0.47):
            cv2.putText(canvas,label,point,cv2.FONT_HERSHEY_SIMPLEX,size,color,1,cv2.LINE_AA)
        for x in np.arange(np.ceil(lower[0]*2)/2,upper[0]+0.001,0.5):
            a,b=pixel((x,lower[1])),pixel((x,upper[1]))
            cv2.line(canvas,a,b,(220,220,220),1)
            text(f'{x:.1f}',(b[0]-38,b[1]+4))
        for y in np.arange(np.ceil(lower[1]*2)/2,upper[1]+0.001,0.5):
            a,b=pixel((lower[0],y)),pixel((upper[0],y))
            cv2.line(canvas,a,b,(220,220,220),1)
            text(f'{y:.1f}',(a[0]-10,a[1]+20))
        x0,x1,y0,y1=self.wall
        a,b=pixel((x1,y1)),pixel((x0,y0))
        cv2.rectangle(canvas,a,b,(70,70,190),-1)
        text('WALL',(min(a[0],b[0])+8,min(a[1],b[1])+24),(255,255,255))
        origin=pixel((0,0))
        cv2.drawMarker(canvas,origin,(110,110,110),cv2.MARKER_CROSS,14,2)
        for xy,label in [((0.45,0),'+X'),((0,0.45),'+Y')]:
            cv2.arrowedLine(canvas,origin,pixel(xy),(110,110,110),1,tipLength=0.15)
            text(label,pixel(xy))
        def footprint(centre,yaw,color,thickness):
            c,s=np.cos(yaw),np.sin(yaw)
            R=np.array([[c,-s],[s,c]])
            corners=np.array([[self.length/2,self.width/2],[self.length/2,-self.width/2],
                              [-self.length/2,-self.width/2],[-self.length/2,self.width/2]])
            vertices=np.array([pixel(p) for p in corners@R.T+centre],np.int32)
            cv2.polylines(canvas,[vertices],True,color,thickness)
            cv2.arrowedLine(canvas,pixel(centre),pixel(centre+R[:,0]*self.length/2),color,2,tipLength=0.25)
        footprint(self.target,self.target_yaw,(190,80,160),1)
        pt=pixel(self.target)
        text('Target',(pt[0]+8,pt[1]+30),(190,80,160))
        if len(self.history)>1:
            cv2.polylines(canvas,[np.array([pixel(p) for p in self.history],np.int32)],False,(180,150,70),1)
        for number,tag in self.tags.items():
            centre=tag.map_from_tag.position[:2]
            normal=tag.map_from_tag.rotation[:2,2]
            tangent=np.array([-normal[1],normal[0]])
            half=np.linalg.norm(tag.corners[0]-tag.corners[1])/2
            color=(40,160,40) if number in visible_ids else (180,100,30)
            cv2.line(canvas,pixel(centre-tangent*half),pixel(centre+tangent*half),color,5)
            cv2.arrowedLine(canvas,pixel(centre),pixel(centre+normal*0.28),color,2,tipLength=0.25)
            pt=pixel(centre)
            text(f'Tag {number}',(pt[0]+10,pt[1]-10),color)
        if self.last_pose is not None:
            current=self.last_pose
            yaw=np.arctan2(current.rotation[1,0],current.rotation[0,0])
            predicted=source in ("DEAD_RECKONING","TAG_REJECTED")
            color=(30,150,230) if predicted else (40,150,40)
            if pose is None:
                color=(150,150,150)
            footprint(current.position[:2],yaw,color,2)
            pt=pixel(current.position[:2])
            text('Vehicle' if pose is not None else 'Last pose',(pt[0]+10,pt[1]+15),color)
        text('Parking map | metres | 0.5 m grid | X up, Y left',(18,25),size=0.6)
        if pose is None:
            text('NO VALID POSE - grey footprint is last known only',(18,50),(40,40,210))
        else:
            yaw=np.rad2deg(np.arctan2(pose.rotation[1,0],pose.rotation[0,0]))
            text(f'X {pose.position[0]:+.3f}  Y {pose.position[1]:+.3f}  Yaw {yaw:+.1f} deg',(18,50))
        for i,line in enumerate(status[:5]):
            text(line,(18,75+22*i))
        text('Green: visual | Orange: predicted | Purple: target | q / Esc exits',(18,838))
        return canvas
