"""Connect localization to parking; output disabled unless explicitly requested."""
import math
from collections import deque
import time
import numpy as np
from scipy.spatial.transform import Rotation
from localization import Pose
from parking import State,PoseTracker,ReverseController,CommandOdometry,load_config

class ParkingSession:
    def __init__(self,path,execute=False):
        self.config=load_config(path)
        self.tracker=PoseTracker(self.config)
        self.controller=ReverseController(self.config)
        self.execute=execute
        self.backend=None
        self.stationary=CommandOdometry()
        self.start=time.monotonic()
        self.finished_at=None
        self.lines=()
        self.source="WAITING_TAG"
        self.last_pose=None
        self.visual_window=deque(maxlen=5)
        self.visible_ids=None
        if execute:
            from scout_control import ScoutControl
            self.backend=ScoutControl(self.config)
        self.start=time.monotonic()
        print("Parking: "+("EXECUTE (vehicle can move)" if execute else "PREVIEW (no ROS output or fictitious motion)"),flush=True)
    def update(self,visual_pose,visible_ids=()):
        now=time.monotonic()
        visible_ids=frozenset(visible_ids)
        if not self.execute and visible_ids and visible_ids!=self.visible_ids:
            self.visual_window.clear()
            self.tracker=PoseTracker(self.config)
            self.controller=ReverseController(self.config)
            self.finished_at=None
            self.start=now
            self.last_pose=None
        if visible_ids:
            self.visible_ids=visible_ids
        if now-self.start>self.config["mission_timeout_s"]:
            self.controller.abort("Session timeout")
        snapshot=self.backend.snapshot() if self.backend else self.stationary.snapshot()
        visual=None if visual_pose is None else State(float(visual_pose.position[0]),float(visual_pose.position[1]),math.atan2(visual_pose.rotation[1,0],visual_pose.rotation[0,0]))
        # Median of recent accepted visual fixes suppresses isolated PnP flips.
        # Reject large single-frame jumps; never let them steer the vehicle.
        if visual is not None:
            if self.visual_window:
                anchor=self.visual_window[-1]
                if (math.hypot(visual.x-anchor.x,visual.y-anchor.y)>0.08
                        or abs(math.atan2(math.sin(visual.yaw-anchor.yaw),math.cos(visual.yaw-anchor.yaw)))>math.radians(8)):
                    visual=None
            if visual is not None:
                self.visual_window.append(visual)
                xs=sorted(v.x for v in self.visual_window)
                ys=sorted(v.y for v in self.visual_window)
                yaws=[v.yaw for v in self.visual_window]
                yaw=math.atan2(sum(math.sin(a) for a in yaws),sum(math.cos(a) for a in yaws))
                visual=State(xs[len(xs)//2],ys[len(ys)//2],yaw)
        warming=now-self.start<self.config["warmup_s"]
        estimate=self.tracker.update(now,snapshot,visual)
        self.source=self.tracker.source
        if self.source=="INVALID":
            if self.execute:
                self.controller.abort(self.tracker.reason)
            else:
                # Preview can reacquire after a tag switch or a sustained jump.
                self.visual_window.clear()
                self.tracker=PoseTracker(self.config)
                self.controller=ReverseController(self.config)
                self.finished_at=None
                self.start=now
                self.source="WAITING_TAG"
                estimate=None
        if warming:
            # Keep displaying localization, but send zero during startup.
            v,w=0.,0.
        elif not self.execute and self.source!="TAG":
            estimate=None
        if warming:
            v,w=0.,0.
        elif not self.execute and estimate is None and self.source!="INVALID":
            v,w=0.,0.
        else:
            v,w=self.controller.command(estimate,self.source,now)
        if self.backend:
            self.backend.set_command(v,w)
        mode="RUN" if self.execute else "PREVIEW"
        self.lines=(f'{mode} {"WARMUP" if warming else self.controller.state} | {self.source}',f'Command v {v:+.3f} m/s  w {w:+.3f} rad/s')
        if estimate:
            distance,yaw_error=self.controller.errors(estimate)
            self.lines+=(f'Goal distance {distance:.3f} m  yaw error {math.degrees(yaw_error):+.1f} deg',)
            self.last_pose=Pose(Rotation.from_euler("z",estimate.yaw).as_matrix(),np.array([estimate.x,estimate.y,0.]))
        if self.controller.fault:
            self.lines+=(self.controller.fault,)
        elif self.tracker.reason:
            self.lines+=(self.tracker.reason,)
        terminal=self.controller.state in ("DONE","PREDICTED_STOP","ABORTED")
        if terminal and self.finished_at is None:
            self.finished_at=now
            print("Parking stopped: "+" | ".join(self.lines),flush=True)
        return None if estimate is None else self.last_pose
    @property
    def finished(self):
        return self.execute and self.finished_at is not None and time.monotonic()-self.finished_at>2.
    def close(self):
        if self.backend:
            self.backend.close()
