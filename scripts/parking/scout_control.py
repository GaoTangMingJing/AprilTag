"""ROS output with independent heartbeat watchdog and command odometry."""
import math
import threading
import time
from parking import CommandOdometry

class ScoutControl:
    def __init__(self,config):
        import rospy
        from geometry_msgs.msg import Twist
        from scout_msgs.msg import ScoutStatus
        self.rospy,self.Twist,self.c=rospy,Twist,config
        self.lock=threading.Lock()
        self.odom=CommandOdometry()
        self.command=(0.,0.)
        self.motion_started=False
        self.heartbeat=self.last_step=time.monotonic()
        self.feedback=None
        self.fault=""
        self.stop=threading.Event()
        self.pub=None
        rospy.init_node("apriltag_reverse_parking",anonymous=True,disable_signals=True)
        driver="/scout_base_node"
        if (rospy.get_param(driver+"/simulated_robot",True) or rospy.get_param(driver+"/port_name","")!="can0"):
            raise RuntimeError("Expected real Scout driver on can0")
        code,_,state=rospy.get_master().getSystemState()
        if code!=1:
            raise RuntimeError("Cannot inspect ROS publishers")
        others=[node for topic,nodes in state[0] if topic=="/cmd_vel" for node in nodes if node!=rospy.get_name()]
        if others:
            raise RuntimeError("Stop other /cmd_vel publishers first: "+", ".join(others))
        self.sub=rospy.Subscriber("/scout_status",ScoutStatus,self.receive,queue_size=1)
        deadline=time.monotonic()+3.
        while self.feedback is None and time.monotonic()<deadline:
            time.sleep(0.05)
        if self.feedback is None:
            self.sub.unregister()
            raise RuntimeError("No Scout status")
        self.pub=rospy.Publisher("/cmd_vel",Twist,queue_size=1)
        while self.pub.get_num_connections()==0 and time.monotonic()<deadline+3.:
            time.sleep(0.05)
        if self.pub.get_num_connections()==0:
            self.close()
            raise RuntimeError("No Scout /cmd_vel subscriber")
        self.heartbeat=self.last_step=time.monotonic()
        self.thread=threading.Thread(target=self.loop,daemon=True)
        self.thread.start()
    def receive(self,message):
        with self.lock:
            self.feedback=(time.monotonic(),message.battery_voltage,message.fault_code)
    def set_command(self,v,w):
        if not all(math.isfinite(x) for x in (v,w)) or v>0 or abs(v)>self.c["max_reverse_speed_mps"] or abs(w)>self.c["max_angular_speed_rps"]:
            raise RuntimeError("Invalid or out-of-limit parking command")
        with self.lock:
            if self.fault:
                raise RuntimeError(self.fault)
            self.command=(v,w)
            if v!=0. or w!=0.:
                self.motion_started=True
            self.heartbeat=time.monotonic()
    def snapshot(self):
        with self.lock:
            if self.fault:
                raise RuntimeError(self.fault)
            return self.odom.snapshot()
    def loop(self):
        previous=(0.,0.)
        try:
            while not self.stop.is_set():
                now=time.monotonic()
                with self.lock:
                    self.odom.advance(previous[0],previous[1],now-self.last_step)
                    self.last_step=now
                    if self.motion_started and now-self.heartbeat>self.c["control_watchdog_s"]:
                        self.fault="Control loop stalled"
                    feedback=self.feedback
                    if feedback is None or now-feedback[0]>self.c["feedback_timeout_s"]:
                        self.fault="Scout status stale"
                    elif feedback[1]<=0 or feedback[2]!=0:
                        self.fault="Scout feedback fault"
                    if self.pub.get_num_connections()==0 or self.rospy.is_shutdown():
                        self.fault="Scout or ROS disconnected"
                    command=(0.,0.) if self.fault else self.command
                message=self.Twist()
                message.linear.x,message.angular.z=command
                self.pub.publish(message)
                previous=command
                self.stop.wait(0.05)
        except Exception as exc:
            with self.lock:
                self.fault="Output failed: "+str(exc)
        finally:
            self.zero()
    def zero(self):
        if self.pub is None:
            return
        for _ in range(5):
            try:
                self.pub.publish(self.Twist())
            except Exception:
                pass
            time.sleep(0.05)
    def close(self):
        self.stop.set()
        if hasattr(self,"thread"):
            self.thread.join(timeout=2.)
        self.zero()
        if hasattr(self,"sub"):
            self.sub.unregister()
