"""Planar reverse parking and command-integrated pose. No ROS or IMU."""
from dataclasses import dataclass
import math
from pathlib import Path
import yaml

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

@dataclass
class State:
    x: float
    y: float
    yaw: float

def compose(a, b):
    c, s = math.cos(a.yaw), math.sin(a.yaw)
    return State(a.x+c*b.x-s*b.y, a.y+s*b.x+c*b.y, wrap(a.yaw+b.yaw))

def inverse(a):
    c, s = math.cos(a.yaw), math.sin(a.yaw)
    return State(-c*a.x-s*a.y, s*a.x-c*a.y, -a.yaw)

class CommandOdometry:
    def __init__(self):
        self.pose = State(0., 0., 0.)
        self.distance = self.rotation = 0.
    def advance(self, v, w, dt):
        if not all(math.isfinite(x) for x in (v, w, dt)) or dt < 0:
            raise ValueError("Invalid integration input")
        a = w*dt
        delta = State(v*dt, 0., a) if abs(w)<1e-9 else State(v*math.sin(a)/w, v*(1-math.cos(a))/w, a)
        self.pose = compose(self.pose, delta)
        self.distance += abs(v)*dt
        self.rotation += abs(w)*dt
    def snapshot(self):
        return State(self.pose.x, self.pose.y, self.pose.yaw), self.distance, self.rotation

def load_config(path):
    config = yaml.safe_load(Path(path).read_text())
    target = config["target_xy_yaw_deg"]
    if len(target)!=3 or not all(math.isfinite(float(v)) for v in target):
        raise ValueError("Invalid target")
    for key, value in config.items():
        if key=="target_xy_yaw_deg" or key.startswith("wall_"):
            continue
        if isinstance(value, bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or value<=0:
            raise ValueError("Invalid positive parameter: "+key)
    if type(config["initial_stable_frames"]) is not int:
        raise ValueError("initial_stable_frames must be integer")
    if config["alignment_tolerance_deg"]>=config["realign_threshold_deg"]:
        raise ValueError("Invalid alignment thresholds")
    if config["visual_correction_gain"]>1:
        raise ValueError("Invalid correction gain")
    if not (config["wall_x_min"] < config["wall_x_max"]
            and config["wall_y_min"] < config["wall_y_max"]):
        raise ValueError("Invalid wall rectangle")
    return config

class PoseTracker:
    def __init__(self, config):
        self.c=config
        self.anchor=self.odom_anchor=self.last_visual=None
        self.distance_anchor=self.rotation_anchor=0.
        self.pending=None
        self.pending_count=0
        self.source="WAITING_TAG"
        self.reason=""
    def update(self, now, snapshot, visual):
        odom,distance,rotation=snapshot
        if visual is not None and not all(math.isfinite(v) for v in (visual.x,visual.y,visual.yaw)):
            visual=None
        predicted=None if self.anchor is None else compose(self.anchor,compose(inverse(self.odom_anchor),odom))
        if predicted is None:
            if visual is None:
                self.pending_count=0
            else:
                consistent=(self.pending is not None and math.hypot(visual.x-self.pending.x,visual.y-self.pending.y)<self.c["initial_consistency_m"]
                            and abs(wrap(visual.yaw-self.pending.yaw))<math.radians(self.c["initial_consistency_deg"]))
                self.pending_count=self.pending_count+1 if consistent else 1
                self.pending=visual
                if self.pending_count>=self.c["initial_stable_frames"]:
                    predicted=visual
            if predicted is None:
                self.source="WAITING_TAG"
                return None
        if visual is not None:
            error=math.hypot(visual.x-predicted.x,visual.y-predicted.y)
            angle=abs(wrap(visual.yaw-predicted.yaw))
            if error<=self.c["max_visual_correction_m"] and angle<=math.radians(self.c["max_visual_correction_deg"]):
                gain=self.c["visual_correction_gain"]
                predicted=State(predicted.x+gain*(visual.x-predicted.x),predicted.y+gain*(visual.y-predicted.y),wrap(predicted.yaw+gain*wrap(visual.yaw-predicted.yaw)))
                self.anchor,self.odom_anchor=predicted,odom
                self.last_visual=now
                self.distance_anchor,self.rotation_anchor=distance,rotation
                self.source,self.reason="TAG",""
                return predicted
        self.source="DEAD_RECKONING" if visual is None else "TAG_REJECTED"
        if (now-self.last_visual>self.c["max_dead_reckoning_s"]
                or distance-self.distance_anchor>self.c["max_dead_reckoning_distance_m"]
                or rotation-self.rotation_anchor>math.radians(self.c["max_dead_reckoning_rotation_deg"])):
            self.source,self.reason="INVALID","Dead-reckoning limit exceeded; check tags and restart"
            return None
        self.reason="No tag" if visual is None else "Visual jump rejected"
        return predicted

class ReverseController:
    def __init__(self,config):
        self.c=config
        x,y,yaw=config["target_xy_yaw_deg"]
        self.target=State(x,y,math.radians(yaw))
        self.state,self.fault="WAITING",""
        self.started=self.hold_started=None
        self.y_arrival_count=0
    def errors(self,pose):
        return math.hypot(pose.x-self.target.x,pose.y-self.target.y),wrap(self.target.yaw-pose.yaw)
    def abort(self,reason):
        self.state,self.fault="ABORTED",reason
    def safe_command(self, pose, v, w):
        return v,w

    def command(self,pose,source,now):
        if self.state in ("ABORTED","DONE","PREDICTED_STOP"):
            return 0.,0.
        if pose is None:
            if self.started is not None:
                self.abort("Pose unavailable")
            return 0.,0.
        distance,yaw_error=self.errors(pose)
        if self.started is None:
            relative=compose(inverse(self.target),pose)
            if distance>self.c["max_start_distance_m"] or relative.x < -self.c["position_tolerance_m"]:
                self.abort("Start in front of target within max_start_distance_m")
                return 0.,0.
            self.started=now
        if now-self.started>self.c["mission_timeout_s"]:
            self.abort("Mission timeout")
            return 0.,0.
        cap=self.c["max_angular_speed_rps"]
        def angular(error):
            return max(-cap,min(cap,self.c["angular_gain"]*error))
        tol=self.c["position_tolerance_m"]/2
        yaw_tol=math.radians(self.c["yaw_tolerance_deg"])
        # First reverse along Y, then turn to face +X and reverse along X.
        if self.state in ("WAITING","ALIGN_Y","REVERSE_Y"):
            if abs(pose.y-self.target.y)>=tol:
                self.y_arrival_count=0
                desired=wrap(self.target.yaw+(math.pi/2 if pose.y>self.target.y else -math.pi/2))
                error=wrap(desired-pose.yaw)
                if abs(error)>=math.radians(self.c["alignment_tolerance_deg"]):
                    self.state="ALIGN_Y"
                    return self.safe_command(pose,0.,angular(error))
                self.state="REVERSE_Y"
                return self.safe_command(pose,-min(self.c["max_reverse_speed_mps"],self.c["linear_gain"]*abs(pose.y-self.target.y)),angular(error))
            if self.state!="REVERSE_Y":
                self.abort("Y already near zero at startup; no Y approach observed")
                return 0.,0.
            if source!="TAG":
                self.y_arrival_count=0
                return 0.,0.
            self.y_arrival_count+=1
            if self.y_arrival_count<5:
                return 0.,0.
            self.state="TURN_X"
        if self.state=="TURN_X":
            error=wrap(self.target.yaw-pose.yaw)
            if abs(error)>=yaw_tol:
                return self.safe_command(pose,0.,angular(error))
            self.state="REVERSE_X"
        if self.state=="REVERSE_X":
            if distance<self.c["position_tolerance_m"]:
                self.state="FINAL_ALIGN"
            elif pose.x<self.target.x:
                self.abort("Passed parking target X with position error")
                return 0.,0.
            else:
                # Reverse heading follows the vector away from the goal;
                # it corrects lateral Y while X decreases.
                desired=math.atan2(pose.y-self.target.y,pose.x-self.target.x)
                error=wrap(desired-pose.yaw)
                if abs(error)>math.radians(self.c["realign_threshold_deg"]):
                    self.state="TURN_X"
                    return 0.,0.
                return self.safe_command(pose,-min(self.c["max_reverse_speed_mps"],self.c["linear_gain"]*distance),angular(error))
        if self.state=="FINAL_ALIGN":
            if distance>=self.c["position_tolerance_m"]:
                self.abort("X reached target but lateral Y error prevents parking")
                return 0.,0.
            if abs(yaw_error)>=yaw_tol:
                return self.safe_command(pose,0.,angular(yaw_error))
            if source!="TAG":
                self.state="PREDICTED_STOP"
            else:
                self.state="VERIFY"
                self.hold_started=now
            return 0.,0.
        if self.state=="VERIFY":
            if distance>=self.c["position_tolerance_m"] or abs(yaw_error)>=yaw_tol:
                self.state="FINAL_ALIGN"
                self.hold_started=None
                return 0.,0.
            if source!="TAG":
                self.state="PREDICTED_STOP"
            elif now-self.hold_started>=self.c["arrival_hold_s"]:
                self.state="DONE"
            return 0.,0.
        self.abort("Unexpected parking state")
        return 0.,0.
