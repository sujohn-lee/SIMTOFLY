"""SIMTOFLY v0.4.1 integrated Streamlit control station."""
import json,math,os,signal,subprocess,sys,threading,time,uuid,csv,io,shlex,tempfile
from pathlib import Path
import streamlit as st

ROOT=Path.home()/"SIMTOFLY"
THERMAL_ROOT=ROOT/"ros2_ws/src/simtofly_thermal_diagnosis"
if str(THERMAL_ROOT) not in sys.path: sys.path.insert(0,str(THERMAL_ROOT))
st.set_page_config(page_title="SIMTOFLY v0.4.1",page_icon="🚁",layout="wide")
ROS=Path("/opt/ros/humble/setup.bash")
GZ=ROOT/"gz_ws/install/setup.bash"
WS=ROOT/"ros2_ws/install/setup.bash"
IMAGE="/world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image"
STREAM=IMAGE+"/enable_streaming"
ZOOM="/model/gimbal/sensor/camera/zoom/cmd_zoom"
THERMAL_IMAGE="/thermal_camera/image"
THERMAL_INFO="/thermal_camera/camera_info"
THERMAL_STREAM=THERMAL_IMAGE+"/enable_streaming"
THERMAL_ZOOM="/model/gimbal/sensor/thermal_camera/zoom/cmd_zoom"
VEL="/mavros/setpoint_velocity/cmd_vel_unstamped"

class ProcessManager:
    """Tracks only processes started by this dashboard; no global pkill."""
    def __init__(self): self.procs={}; self.logs=[]; self.lock=threading.RLock()
    def log(self,s):
        with self.lock: self.logs.append(time.strftime("%H:%M:%S ")+str(s)); self.logs=self.logs[-500:]
    def running(self,k): return k in self.procs and self.procs[k].poll() is None
    def start(self,k,cmd,env=None,gst=False):
        with self.lock:
            if self.running(k): return False
            setup=[f"source {ROS}",f"test ! -f {GZ} || source {GZ}",f"test ! -f {WS} || source {WS}"]
            if gst: setup+=['export GST_PREFIX=/opt/gstreamer-1.28.9','export PATH="$GST_PREFIX/bin:$PATH"','export LD_LIBRARY_PATH="$GST_PREFIX/lib/x86_64-linux-gnu:$GST_PREFIX/lib:${LD_LIBRARY_PATH:-}"','export GST_REGISTRY=/tmp/gst-registry-1.28.9.bin']
            shell="set -e; "+"; ".join(setup+["exec "+cmd])
            d=Path.home()/".ros/simtofly_dashboard/logs"; d.mkdir(parents=True,exist_ok=True)
            f=open(d/f"{k}.log","a",buffering=1)
            try: p=subprocess.Popen(["bash","-lc",shell],cwd=str(ROOT),env={**os.environ,**(env or {})},stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
            except Exception: f.close(); raise
            self.procs[k]=p; self.log(f"[{k}] started PID={p.pid}"); return True
    def stop(self,k):
        with self.lock:
            p=self.procs.get(k)
            if p is None: self.log(f"[{k}] not managed by dashboard"); return
            if p.poll() is None:
                # ROS 2 launch handles SIGINT as an orderly shutdown request and
                # propagates it to its managed ExecuteProcess children.
                try:
                    os.killpg(p.pid,signal.SIGINT)
                    p.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    self.log(f"[{k}] still active after SIGINT; escalating to SIGTERM")
                    try: os.killpg(p.pid,signal.SIGTERM)
                    except ProcessLookupError: pass
                    try: p.wait(timeout=4)
                    except subprocess.TimeoutExpired:
                        self.log(f"[{k}] still active after SIGTERM; escalating to SIGKILL")
                        try: os.killpg(p.pid,signal.SIGKILL)
                        except ProcessLookupError: pass
                        try: p.wait(timeout=2)
                        except subprocess.TimeoutExpired: pass
                except ProcessLookupError: pass
            self.procs.pop(k,None); self.log(f"[{k}] stop sequence completed")
    
    
    def emergency_cleanup(self):
        """Force-stop processes matching the SIMTOFLY emergency cleanup list."""
        pattern = (
            r'gz sim|gzserver|gzclient|sim_vehicle.py|arducopter|'
            r'mavproxy.py|mavros|rviz2|rqt|mavmap|mavconsole|ros2 launch'
        )

        result = subprocess.run(
            ["pkill", "-9", "-f", pattern],
            capture_output=True,
            text=True,
        )

        with self.lock:
            for k, p in list(self.procs.items()):
                try:
                    p.wait(timeout=0.2)
                except subprocess.TimeoutExpired:
                    pass

                if p.poll() is not None:
                    self.procs.pop(k, None)

        if result.returncode == 0:
            self.log("[EMERGENCY] Force cleanup signal sent.")
        elif result.returncode == 1:
            self.log("[EMERGENCY] No matching processes found.")
        else:
            self.log(f"[EMERGENCY] pkill error: {result.stderr.strip()}")

        return result.returncode

    
    def status(self):
        with self.lock:
            for k,p in list(self.procs.items()):
                if p.poll() is not None: self.log(f"[{k}] exited rc={p.returncode}"); self.procs.pop(k,None)
            return {k:p.poll() is None for k,p in self.procs.items()}
    def tail(self,k,lines=35):
        path=Path.home()/".ros/simtofly_dashboard/logs"/f"{k}.log"
        try: return "\n".join(path.read_text(errors="replace").splitlines()[-lines:])
        except FileNotFoundError: return "No process log has been created yet."
    def run(self,cmd):
        shell=f"source {ROS}; test ! -f {GZ} || source {GZ}; test ! -f {WS} || source {WS}; "+cmd
        r=subprocess.run(["bash","-lc",shell],cwd=str(ROOT),text=True,capture_output=True,timeout=5)
        self.log(f"[command] rc={r.returncode} {r.stderr.strip()[-200:]}"); return r

class RosRuntime:
    """One persistent ROS 2 executor shared across Streamlit reruns."""
    def __init__(self):
        self.lock=threading.RLock(); self.ready=False; self.error=None
        self.data={"connected":None,"armed":None,"mode":"UNKNOWN","position":None,"velocity":None,"altitude":None,"battery":None,"gps":None,"joints":{},"image":None,"thermal_image":None,"annotated":None,"detections":None,"detection_received_monotonic":None,"thermal_temperature_c":None,"thermal_stamp_ns":None,"sim_time_ns":None,"rgb_stamp_ns":None,"annotated_stamp_ns":None,"topics":[]}
        self.timer=None
        self.camera_subs=[]
        self.camera_source_enabled=None
    def start(self):
        if self.ready or self.error: return
        try:
            import rclpy
            from rclpy.executors import MultiThreadedExecutor
            from mavros_msgs.msg import State
            from geometry_msgs.msg import Twist,PoseStamped,TwistStamped
            from sensor_msgs.msg import BatteryState,NavSatFix,JointState,Image
            from std_msgs.msg import Float64,String
            from rosgraph_msgs.msg import Clock
            try:
                from cv_bridge import CvBridge
                self.bridge=CvBridge()
                self.image_error=None
            except Exception as image_exc:
                # Camera previews are optional; never disable gimbal/MAVROS control
                # just because cv_bridge is missing from this Python environment.
                self.bridge=None
                self.image_error=f"{type(image_exc).__name__}: {image_exc}"
            if not rclpy.ok(): rclpy.init(args=None)
            self.node=rclpy.create_node("simtofly_streamlit_dashboard")
            self.vpub=self.node.create_publisher(Twist,VEL,10)
            self.gpub={a:self.node.create_publisher(Float64,f"/gimbal/cmd_{a}",10) for a in ("roll","pitch","yaw")}
            self.subs=[
              self.node.create_subscription(State,"/mavros/state",self.cb_state,10),
              self.node.create_subscription(PoseStamped,"/mavros/local_position/pose",self.cb_pose,10),
              self.node.create_subscription(TwistStamped,"/mavros/local_position/velocity_local",self.cb_vel,10),
              self.node.create_subscription(BatteryState,"/mavros/battery",self.cb_bat,10),
              self.node.create_subscription(NavSatFix,"/mavros/global_position/global",self.cb_gps,10),
              self.node.create_subscription(JointState,"/world/iris_runway/model/iris_with_gimbal/model/gimbal/joint_state",self.cb_joint,10),
              self.node.create_subscription(String,"/simtofly_yolo_tower/detections",self.cb_detections,10),
              self.node.create_subscription(Clock,"/clock",self.cb_clock,10)]
            # Camera subscriptions are enabled later by the global Camera Source selector.
            # MAVROS and flight-control subscriptions remain active in both modes.
            self.executor=MultiThreadedExecutor(); self.executor.add_node(self.node)
            self.thread=threading.Thread(target=self.executor.spin,daemon=True); self.thread.start()
            self.ready=True
            with self.lock: self.data["topics"]=sorted(n for n,_ in self.node.get_topic_names_and_types())
        except Exception as e: self.error=f"{type(e).__name__}: {e}"
    def cb_state(self,m):
        with self.lock: self.data.update(connected=bool(m.connected),armed=bool(m.armed),mode=m.mode)
    def cb_pose(self,m):
        p=m.pose.position
        with self.lock: self.data["position"]={"x":p.x,"y":p.y,"z":p.z}; self.data["altitude"]=p.z
    def cb_vel(self,m):
        v=m.twist.linear
        with self.lock: self.data["velocity"]={"x":v.x,"y":v.y,"z":v.z}
    def cb_bat(self,m):
        with self.lock: self.data["battery"]={"voltage":m.voltage,"percent":m.percentage*100 if m.percentage>=0 else None}
    def cb_gps(self,m):
        with self.lock: self.data["gps"]={"lat":m.latitude,"lon":m.longitude,"alt":m.altitude}
    def cb_joint(self,m):
        with self.lock: self.data["joints"]={n:float(v) for n,v in zip(m.name,m.position)}
    def cb_clock(self,m):
        stamp=m.clock
        with self.lock: self.data["sim_time_ns"]=int(stamp.sec)*1_000_000_000+int(stamp.nanosec)
    def cb_image(self,m):
        if self.bridge is None: return
        try:
            import cv2
            img=self.bridge.imgmsg_to_cv2(m,desired_encoding="bgr8"); ok,b=cv2.imencode(".jpg",img)
            if ok:
                stamp_ns=int(m.header.stamp.sec)*1_000_000_000+int(m.header.stamp.nanosec)
                with self.lock:
                    self.data["image"]=b.tobytes()
                    self.data["rgb_stamp_ns"]=stamp_ns
        except Exception: pass
    def cb_thermal_image(self,m):
        """Render native Gazebo L16 temperatures for the dashboard preview."""
        if self.bridge is None:
            return
        try:
            import cv2
            import numpy as np
            img=self.bridge.imgmsg_to_cv2(m,desired_encoding="passthrough")
            if img.ndim == 2 and img.dtype == np.uint16:
                temperature_c=img.astype(np.float32)*0.01-273.15
                thermal_stamp_ns=int(m.header.stamp.sec)*1_000_000_000+int(m.header.stamp.nanosec)
                with self.lock:
                    self.data["thermal_temperature_c"]=temperature_c.copy()
                    self.data["thermal_stamp_ns"]=thermal_stamp_ns
                # Match the L16 Kelvin scaling configured in model.sdf.
                temp_k=img.astype(np.float32)*0.01
                gray=np.clip(
                    (temp_k-253.15)/(655.35-253.15)*255.0,
                    0,255
                ).astype(np.uint8)
                img=cv2.applyColorMap(gray,cv2.COLORMAP_INFERNO)
            elif img.ndim == 2:
                img=cv2.cvtColor(img,cv2.COLOR_GRAY2BGR)
            elif getattr(m,"encoding","") == "rgb8":
                img=cv2.cvtColor(img,cv2.COLOR_RGB2BGR)
            elif getattr(m,"encoding","") == "rgba8":
                img=cv2.cvtColor(img,cv2.COLOR_RGBA2BGR)
            ok,b=cv2.imencode(".jpg",img)
            if ok:
                with self.lock:
                    self.data["thermal_image"]=b.tobytes()
        except Exception:
            # Keep the dashboard alive if an image encoding is not supported.
            pass
    def cb_annotated(self,m):
        self._store_image(m,"annotated")
    def cb_detections(self,m):
        try:
            payload=json.loads(m.data)
            with self.lock:
                self.data["detections"]=payload
                self.data["detection_received_monotonic"]=time.monotonic()
        except Exception: pass
    def _store_image(self,m,key):
        if self.bridge is None: return
        try:
            import cv2
            img=self.bridge.imgmsg_to_cv2(m,desired_encoding="bgr8"); ok,b=cv2.imencode(".jpg",img)
            if ok:
                stamp_ns=int(m.header.stamp.sec)*1_000_000_000+int(m.header.stamp.nanosec)
                with self.lock:
                    self.data[key]=b.tobytes()
                    self.data["annotated_stamp_ns" if key=="annotated" else "rgb_stamp_ns"]=stamp_ns
        except Exception: pass
    def set_camera_source(self,enabled):
        """Enable ROS camera subscriptions only for the Gazebo camera source."""
        enabled=bool(enabled)
        if not self.ready or self.bridge is None:
            self.camera_source_enabled=enabled
            return
        if self.camera_source_enabled == enabled:
            return
        if enabled:
            from sensor_msgs.msg import Image
            self.camera_subs=[
                self.node.create_subscription(Image,IMAGE,self.cb_image,2),
                self.node.create_subscription(Image,THERMAL_IMAGE,self.cb_thermal_image,2),
                self.node.create_subscription(Image,"/simtofly_yolo_tower/annotated",self.cb_annotated,2),
            ]
        else:
            for subscription in self.camera_subs:
                self.node.destroy_subscription(subscription)
            self.camera_subs=[]
        self.camera_source_enabled=enabled
    def snapshot(self):
        if not self.ready: self.start()
        if self.ready:
            try:
                topics=sorted(n for n,_ in self.node.get_topic_names_and_types())
                with self.lock: self.data["topics"]=topics
            except Exception: pass
        with self.lock: return {**self.data,"joints":dict(self.data["joints"]),"topics":list(self.data["topics"])}
    def pulse(self,f=0,r=0,u=0,y=0,duration=.35):
        if not self.ready: self.start()
        if not self.ready: raise RuntimeError(self.error or "ROS runtime unavailable")
        from geometry_msgs.msg import Twist
        m=Twist(); m.linear.x=float(f); m.linear.y=float(r); m.linear.z=float(u); m.angular.z=float(y); self.vpub.publish(m)
        if self.timer: self.timer.cancel()
        self.timer=threading.Timer(max(.1,min(float(duration),.75)),lambda:self.vpub.publish(Twist()))
        self.timer.daemon=True; self.timer.start()
    def stop_velocity(self):
        if self.ready:
            from geometry_msgs.msg import Twist
            if self.timer: self.timer.cancel(); self.timer=None
            self.vpub.publish(Twist())
    def gimbal(self,axis,degrees):
        if axis not in self.gpub: raise ValueError("Invalid axis")
        from std_msgs.msg import Float64
        m=Float64(); m.data=math.radians(float(degrees)); self.gpub[axis].publish(m)

class SessionStore:
    def __init__(self):
        self.path=Path.home()/".ros/simtofly_dashboard/sessions.jsonl"; self.path.parent.mkdir(parents=True,exist_ok=True)
    def append(self,r):
        with self.path.open("a",encoding="utf-8") as f: f.write(json.dumps(r,default=str)+"\n")
    def start(self,mission,source):
        r={"event":"session_start","session_id":f"SIMTOFLY_{time.strftime('%Y%m%d')}_{uuid.uuid4().hex[:6].upper()}","mission":mission,"source":source,"timestamp":time.time()}; self.append(r); return r
    def event(self,sid,name,**kw): self.append({"event":name,"session_id":sid,"timestamp":time.time(),**kw})
    def records(self):
        if not self.path.exists(): return []
        out=[]
        for x in self.path.read_text().splitlines():
            try: out.append(json.loads(x))
            except ValueError: pass
        return out
    def csv(self):
        rows=self.records()
        if not rows:return b""
        s=io.StringIO(); keys=sorted({k for r in rows for k in r}); w=csv.DictWriter(s,fieldnames=keys); w.writeheader(); w.writerows(rows); return s.getvalue().encode()

@st.cache_resource
def services(): return ProcessManager(),RosRuntime(),SessionStore()
pm,ros,store=services()
data=ros.snapshot(); running=pm.status()
def event(name,**kw):
    sid=st.session_state.get("session_id")
    if sid: store.event(sid,name,**kw)
def gz(cmd):
    try:
        r=pm.run(cmd)
        if r.returncode: st.error((r.stderr or r.stdout)[-900:]); return False
        return True
    except Exception as e: st.error(str(e)); return False

def _zoom_publish(value,camera="rgb"):
    value=max(1.0,min(30.0,round(float(value),1)))
    topic=ZOOM if camera=="rgb" else THERMAL_ZOOM
    key="zoom_factor" if camera=="rgb" else "thermal_zoom_factor"
    status_key="zoom_status" if camera=="rgb" else "thermal_zoom_status"
    st.session_state[key]=value
    try:
        r=pm.run(f"gz topic -t {topic} -m gz.msgs.Double -p 'data: {value}'")
        st.session_state[status_key]=(f"{camera.title()} zoom command sent: {value:.1f}x" if r.returncode==0
            else f"{camera.title()} zoom rejected: "+(r.stderr or r.stdout)[-300:])
    except Exception as exc:
        st.session_state[status_key]=f"{camera.title()} zoom failed: {exc}"

def _zoom_step(direction,camera="rgb"):
    key="zoom_factor" if camera=="rgb" else "thermal_zoom_factor"
    step_key="zoom_step" if camera=="rgb" else "thermal_zoom_step"
    current=float(st.session_state.get(key,1.0))
    step=float(st.session_state.get(step_key,.5))
    _zoom_publish(current+direction*step,camera)

def _zoom_reset(camera="rgb"):
    _zoom_publish(1.0,camera)

def _center_gimbal(axis):
    st.session_state["g_"+axis]=0.0
    try:
        ros.gimbal(axis,0.0)
        event("gimbal_center",axis=axis)
        st.session_state["gimbal_status"]=f"{axis.title()} centered (0 degrees)."
    except Exception as exc:
        st.session_state["gimbal_status"]=f"{axis.title()} center failed: {exc}"

def _reset_gimbal():
    for axis in ("roll","pitch","yaw"):
        st.session_state["g_"+axis]=0.0
    try:
        for axis in ("roll","pitch","yaw"): ros.gimbal(axis,0.0)
        event("gimbal_reset")
        st.session_state["gimbal_status"]="All gimbal axes commanded to zero."
    except Exception as exc:
        st.session_state["gimbal_status"]=f"Gimbal reset failed: {exc}"

def _send_gimbal(axis):
    try:
        degrees=float(st.session_state["g_"+axis])
        ros.gimbal(axis,degrees)
        event("gimbal_command",axis=axis,degrees=degrees)
        st.session_state["gimbal_status"]=f"{axis.title()} command sent."
    except Exception as exc:
        st.session_state["gimbal_status"]=f"{axis.title()} command failed: {exc}"

def _publish_gimbal_slider(axis):
    _send_gimbal(axis)

st.markdown("<style>.block-container{padding-top:1rem;max-width:1600px}[data-testid=stMetric]{background:rgba(128,128,128,.07);padding:10px;border-radius:8px}</style>",unsafe_allow_html=True)
st.title("SIMTOFLY | Integrated Control Station")
st.caption("v0.4.1 · Physical RGB + TC001 live diagnosis · RGB-to-thermal hotspot analysis")
m=st.columns(5)
m[0].metric("ROS runtime","READY" if ros.ready else "WAITING")
m[1].metric("MAVROS","CONNECTED" if data["connected"] else "OFFLINE")
m[2].metric("Flight mode",data["mode"])
m[3].metric("SITL","RUNNING" if running.get("sitl") else "STOPPED")
m[4].metric("Gimbal bridge","RUNNING" if running.get("gimbal_bridge") else "STOPPED")
st.divider()
page=st.sidebar.radio("SIMTOFLY modules",["Integration","Tower Detection","Gimbal Control","Drone Control","History & Output"])
CAMERA_GAZEBO="Gazebo Simulation Cameras (ROS 2)"
CAMERA_PHYSICAL="Physical Live Cameras (Direct Acquisition)"
camera_source=st.sidebar.radio("Camera Source",[CAMERA_PHYSICAL,CAMERA_GAZEBO],key="camera_source")
previous_camera_source=st.session_state.get("_previous_camera_source")
if previous_camera_source is not None and previous_camera_source != camera_source:
    old_pair=st.session_state.get("simtofly_live_pair")
    if old_pair is not None:
        old_worker=st.session_state.get("physical_yolo_worker")
        if old_worker is not None:
            try: old_worker.close()
            except Exception: pass
        st.session_state.physical_yolo_worker=None
        try: old_pair.close()
        except Exception: pass
        st.session_state.simtofly_live_pair=None
st.session_state["_previous_camera_source"]=camera_source
ros.set_camera_source(camera_source==CAMERA_GAZEBO)
st.sidebar.caption("This changes only the camera path. It does not start or stop SITL, Gazebo, MAVROS, or flight control.")
if ros.error: st.sidebar.error("ROS runtime: "+ros.error)
if st.sidebar.button("Refresh status"): st.rerun()

if page=="Integration":
    st.header("Integration")
    a,b=st.columns(2); ip=a.text_input("PC2 IPv4","192.168.1.115"); port=b.number_input("PC2 UDP port",1,65535,14551)
    st.code(f"--out=udp:{ip}:{port}")
    if st.button("STOP ALL DASHBOARD-MANAGED SERVICES",type="primary",use_container_width=True):
        ros.stop_velocity()
        for key in ("tower_detector","gimbal_bridge","sitl"): pm.stop(key)
        gz(f"gz topic -t {STREAM} -m gz.msgs.Boolean -p 'data: 0'")
        gz(f"gz topic -t {THERMAL_STREAM} -m gz.msgs.Boolean -p 'data: 0'")
        event("stop_all_managed")
        st.warning("Stopped only process groups started by this dashboard.")
    c1,c2,c3=st.columns(3)
    with c1:
        st.subheader("Gazebo + SITL")
        if st.button("Start simulation",use_container_width=True):
            import ipaddress
            try:
                ipaddress.IPv4Address(ip)
                pm.start("sitl","ros2 launch simtofly_mavros_sitl sitl_mission.launch.py mission:=guided_base use_gnome_terminal:=true",{"SIMTOFLY_PC2_OUT":f"--out=udp:{ip}:{int(port)}"},True); event("sitl_start",pc2_ip=ip,pc2_port=int(port)); st.success("Launch requested.")
            except Exception as e: st.error(str(e))
        
        if st.button("Stop simulation", use_container_width=True):
            pm.stop("sitl")
            event("sitl_stop")

        st.warning(
            "Emergency cleanup forcibly kills all processes "
            "matching the configured process names."
        )

        if st.button(
            "Emergency Cleanup (Force Kill)",
            use_container_width=True,
            type="secondary",
        ):
            result = pm.emergency_cleanup()

            if result == 0:
                st.success("Emergency cleanup executed.")
            elif result == 1:
                st.info("No matching processes were found.")
            else:
                st.error("Emergency cleanup encountered an error.")

    with c2:
        st.subheader("Gimbal bridge")
        if st.button("Start Gimbal Bridge",use_container_width=True):
            info=IMAGE.rsplit("/image",1)[0]+"/camera_info"; outer="/world/iris_runway/model/iris_with_gimbal/joint_state"; inner="/world/iris_runway/model/iris_with_gimbal/model/gimbal/joint_state"
            cmd=("ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock /gimbal/cmd_roll@std_msgs/msg/Float64]gz.msgs.Double /gimbal/cmd_pitch@std_msgs/msg/Float64]gz.msgs.Double /gimbal/cmd_yaw@std_msgs/msg/Float64]gz.msgs.Double "
                 f"{IMAGE}@sensor_msgs/msg/Image[gz.msgs.Image {info}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo "
                 f"{THERMAL_IMAGE}@sensor_msgs/msg/Image[gz.msgs.Image {THERMAL_INFO}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo {outer}@sensor_msgs/msg/JointState[gz.msgs.Model {inner}@sensor_msgs/msg/JointState[gz.msgs.Model /world/iris_runway/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V --ros-args -r /world/iris_runway/dynamic_pose/info:=/gazebo_ground_truth/tf")
            try: pm.start("gimbal_bridge",cmd); event("bridge_start"); st.success("Bridge requested.")
            except Exception as e: st.error(str(e))
        if st.button("Stop Gimbal Bridge",use_container_width=True): pm.stop("gimbal_bridge"); event("bridge_stop")
    with c3:
        st.subheader("QGroundControl video source")
        qgc_camera=st.selectbox("Select camera for QGC",["RGB","Thermal"],key="qgc_video_camera")
        qgc_stream=STREAM if qgc_camera=="RGB" else THERMAL_STREAM
        qgc_port=5600 if qgc_camera=="RGB" else 5601
        st.metric("Selected QGC UDP port",qgc_port)
        st.caption("Apply controls only the Gazebo GStreamer output. ROS 2 image topics and dashboard previews remain independent.")
        if camera_source==CAMERA_GAZEBO:
            if st.button("Apply QGC camera selection",use_container_width=True):
                other_stream=THERMAL_STREAM if qgc_camera=="RGB" else STREAM
                ok_other=gz(f"gz topic -t {other_stream} -m gz.msgs.Boolean -p 'data: 0'")
                ok_selected=gz(f"gz topic -t {qgc_stream} -m gz.msgs.Boolean -p 'data: 1'")
                if ok_other and ok_selected:
                    event("qgc_camera_selected",camera=qgc_camera,udp_port=qgc_port)
                    st.success(f"{qgc_camera} GStreamer stream enabled.")
            if st.button("Disable both QGC video streams",use_container_width=True):
                gz(f"gz topic -t {STREAM} -m gz.msgs.Boolean -p 'data: 0'")
                gz(f"gz topic -t {THERMAL_STREAM} -m gz.msgs.Boolean -p 'data: 0'")
                event("qgc_video_streams_disabled")
        else:
            st.info("Physical camera mode selected. Gazebo QGC stream controls are inactive.")
        st.caption(f"In QGC, set Video Source to UDP H.264 and UDP port to {qgc_port}. QGC's application setting is not changed automatically by this dashboard.")
    st.subheader("System health")
    for label,ok in [("ROS runtime",ros.ready),("MAVROS",bool(data["connected"])),("SITL process",bool(running.get("sitl"))),("Gimbal bridge",bool(running.get("gimbal_bridge"))),("RGB camera topic",IMAGE in data["topics"]),("Thermal camera topic",THERMAL_IMAGE in data["topics"]),("Tower detector",bool(running.get("tower_detector")))]:
        st.write(("🟢 " if ok else "⚪ ")+label)
    if camera_source==CAMERA_GAZEBO:
        st.subheader("Dual-camera preview")
        rgb_col,thermal_col=st.columns(2)
        with rgb_col:
            st.markdown("**RGB camera**")
            if data["image"]: st.image(data["image"],use_container_width=True)
            else: st.info("Waiting for RGB frames.")
        with thermal_col:
            st.markdown("**Thermal camera**")
            if data["thermal_image"]: st.image(data["thermal_image"],use_container_width=True)
            else: st.info("Waiting for thermal frames. Verify the thermal bridge.")
    st.subheader("ROS topics"); st.code("\n".join(data["topics"][:100]) or "No topics discovered")
    st.subheader("Recent process manager events"); st.code("\n".join(pm.logs[-30:]) or "No process events")
    st.subheader("SITL / Gazebo launch output"); st.code(pm.tail("sitl") or "No launch output yet.")

elif page=="Tower Detection":
    st.header("Tower Detection & Thermal Diagnosis")
    t1,t2,t3=st.tabs(["ROS live detector","Thermal diagnosis","RGB → Thermal Registration"])
    with t1:
        c=st.columns(3); conf=c[0].slider("Confidence",.05,.95,.35,.05); size=c[1].selectbox("Image size",[320,480,640,800,1024],2); allc=c[2].checkbox("Publish all classes",True)
        uploaded_model=st.file_uploader("Upload YOLO model (.pt)",type=["pt"],key="live_yolo_model_upload")
        model_dir=Path.home()/".ros/simtofly_dashboard/models"
        if uploaded_model is not None:
            try:
                import hashlib
                model_dir.mkdir(parents=True,exist_ok=True)
                safe_name=Path(uploaded_model.name).name
                if not safe_name.lower().endswith(".pt"):
                    raise ValueError("Only .pt model files are supported.")
                model_target=model_dir/safe_name
                model_bytes=uploaded_model.getvalue()
                digest=hashlib.sha256(model_bytes).hexdigest()
                if st.session_state.get("live_yolo_model_digest")!=digest or not model_target.exists():
                    temporary_target=model_target.with_suffix(model_target.suffix+".uploading")
                    temporary_target.write_bytes(model_bytes)
                    temporary_target.replace(model_target)
                    st.session_state["live_yolo_model_digest"]=digest
                st.session_state["live_yolo_model_path"]=str(model_target)
                st.success(f"YOLO model saved: {model_target}")
            except Exception as upload_error:
                st.error(f"Model upload failed: {type(upload_error).__name__}: {upload_error}")
        if "live_yolo_model_path" not in st.session_state:
            st.session_state["live_yolo_model_path"]=""
        model=st.text_input("Required YOLO model path (.pt)",key="live_yolo_model_path",help="Upload a .pt file above or enter an existing absolute path on this Ubuntu machine.")
        classes=st.text_input("Enabled classes","Tower,Insulator,Conductor")
        if st.button("Start tower detector",type="primary",disabled=(camera_source!=CAMERA_GAZEBO)):
            if not model.strip():
                st.error("Enter the absolute path to the YOLO .pt weights. No model weights are bundled in this branch.")
            else:
                args=f"confidence:={conf} image_size:={size} publish_all_classes:={'true' if allc else 'false'} "+shlex.quote(f"enabled_classes:={classes}")+" "+shlex.quote(f"model_path:={model.strip()}")
                try: pm.start("tower_detector",f"ros2 launch simtofly_yolo_tower tower_detector.launch.py {args}"); event("detector_start",confidence=conf,model=model); st.success("Detector requested.")
                except Exception as e: st.error(str(e))
        if st.button("Stop tower detector"): pm.stop("tower_detector"); event("detector_stop")
        st.write("Detector:", "RUNNING" if pm.running("tower_detector") else "STOPPED")
        if camera_source==CAMERA_GAZEBO:
            if data["annotated"]: st.image(data["annotated"],caption="Gazebo ROS 2 · YOLO annotated RGB")
            elif data["image"]: st.image(data["image"],caption="Gazebo ROS 2 · RGB camera stream")
            else: st.info("Start simulation, Gimbal Bridge and Gazebo camera stream for live frames.")
        else:
            st.info("Physical Live Cameras mode is selected. Open Thermal diagnosis to start and view the direct RGB + TC001 cameras.")
        if data["detections"] and camera_source==CAMERA_GAZEBO: st.json(data["detections"])
        snapshot_bytes=(data["annotated"] or data["image"]) if camera_source==CAMERA_GAZEBO else None
        if snapshot_bytes and st.button("Save current camera snapshot"):
            out=Path.home()/".ros/simtofly_dashboard/snapshots"
            out.mkdir(parents=True,exist_ok=True)
            target=out/(time.strftime("SIMTOFLY_%Y%m%d_%H%M%S")+".jpg")
            target.write_bytes(snapshot_bytes)
            event("camera_snapshot",path=str(target))
            st.success(f"Snapshot saved: {target}")
        st.caption("Launch defaults enable Tower and Insulator. Verify model metadata before enabling other classes.")
    with t2:
        st.caption("Camera Source: "+camera_source)
        st.subheader("Offline thermal diagnosis · temperature_frame.npy")
        st.caption("This upload is always available, including when Physical Live Cameras is selected. The uploaded matrix is analyzed independently of the live camera stream.")
        f=st.file_uploader("Upload temperature matrix .npy (Celsius)",type=["npy"],key="thermal_npy")
        threshold=st.number_input("Hotspot threshold °C",28.0,step=.5,key="thermal_diag_threshold")
        area=st.number_input("Minimum area pixels",1,10000,4,key="thermal_diag_min_area")
        warn=st.number_input("Warning delta °C",5.0,step=.5,key="thermal_diag_warning_delta")
        critical=st.number_input("Critical delta °C",10.0,step=.5,key="thermal_diag_critical_delta")
        from simtofly_thermal_diagnosis.pipeline import ThermalDiagnosisPipeline
        from simtofly_thermal_diagnosis.processing.visualizer import render_thermal
        if critical<=warn:
            st.error("Critical delta must be greater than warning delta.")
        elif f is not None:
            try:
                import numpy as np
                from simtofly_thermal_diagnosis.interfaces.models import ThermalFrame
                values=np.load(io.BytesIO(f.getvalue()),allow_pickle=False)
                if values.ndim!=2 or values.size==0:
                    raise ValueError("Expected a non-empty 2D temperature matrix.")
                if not np.issubdtype(values.dtype,np.number):
                    raise ValueError("The .npy matrix must contain numeric temperature values.")
                if not np.isfinite(values).all():
                    raise ValueError("The .npy matrix contains NaN or infinite values.")
                frame=ThermalFrame(values.astype(np.float32),source=f.name,metadata={"unit":"degC"})
                result=ThermalDiagnosisPipeline(threshold,area,warn,critical).process(frame)
                st.image(render_thermal(frame.temperature_c,result.hotspots),caption="Offline NPY thermal analysis",use_container_width=True)
                a,b,c=st.columns(3)
                a.metric("Maximum",f"{result.statistics['max_c']:.2f} °C")
                b.metric("Mean",f"{result.statistics['mean_c']:.2f} °C")
                c.metric("Hotspots",len(result.hotspots))
                rows=[{"id":h.hotspot_id,"area_px":h.area_pixels,"max_C":d.max_temperature_c,"severity":d.severity,"delta_C":d.delta_temperature_c,"message":d.message} for h,d in zip(result.hotspots,result.diagnoses)]
                st.dataframe(rows,use_container_width=True,hide_index=True)
                st.download_button("Download JSON report",json.dumps(rows,indent=2,default=str),file_name="thermal_diagnosis.json",key="thermal_npy_report")
            except Exception as e:
                st.error(f"NPY analysis failed: {type(e).__name__}: {e}")
        else:
            st.info("Choose a temperature_frame.npy file to run offline thermal analysis.")

        if camera_source==CAMERA_PHYSICAL:
            st.divider()
            st.subheader("Physical live diagnosis · RGB + TC001")
            st.caption("Live camera acquisition runs independently of the offline NPY uploader above. The two cameras are not hardware-synchronized or geometrically registered.")
            rgb_device=st.text_input(
                "RGB camera device",
                value="/dev/v4l/by-id/usb-Alpha_Imaging_Tech._Corp._WN_Camera-video-index0",
                key="dashboard_rgb_camera_device",
            )
            thermal_device=st.text_input(
                "TC001 thermal device",
                value="/dev/v4l/by-id/usb-Generic_USB_Camera_200901010001-video-index0",
                key="dashboard_tc001_camera_device",
            )
            if "simtofly_live_pair" not in st.session_state:
                st.session_state.simtofly_live_pair=None
            a,b=st.columns(2)
            if a.button("Start live RGB + TC001"):
                try:
                    from simtofly_thermal_diagnosis.camera.live_camera_pair import LiveCameraPair
                    pair=st.session_state.get("simtofly_live_pair")
                    if pair is None or not pair.is_open:
                        pair=LiveCameraPair(rgb_device=rgb_device,thermal_device=thermal_device,fps=15)
                        pair.open()
                        st.session_state.simtofly_live_pair=pair
                    st.success("Both camera devices are open.")
                except Exception as e:
                    st.session_state.simtofly_live_pair=None
                    st.error(f"{type(e).__name__}: {e}")
            if b.button("Stop live cameras"):
                worker=st.session_state.get("physical_yolo_worker")
                if worker is not None:
                    worker.close()
                st.session_state.physical_yolo_worker=None
                pair=st.session_state.get("simtofly_live_pair")
                if pair is not None:
                    pair.close()
                st.session_state.simtofly_live_pair=None
            if st.session_state.simtofly_live_pair is not None:
                @st.fragment(run_every="100ms")
                def live_thermal_panel():
                    pair=st.session_state.get("simtofly_live_pair")
                    if pair is None:
                        st.info("Live cameras stopped.")
                        return
                    try:
                        import cv2
                        import numpy as np
                        latest=pair.read_latest(timeout=1.5)
                        rgb_bgr=latest["rgb_bgr"]
                        frame=latest["thermal_decoded"].thermal_frame
                        rgb=cv2.cvtColor(rgb_bgr,cv2.COLOR_BGR2RGB)
                        values=np.asarray(frame.temperature_c,dtype=np.float32)
                        normalized=cv2.normalize(values,None,0,255,cv2.NORM_MINMAX)
                        thermal_bgr=cv2.applyColorMap(normalized.astype(np.uint8),cv2.COLORMAP_INFERNO)
                        thermal_img=cv2.cvtColor(thermal_bgr,cv2.COLOR_BGR2RGB)
                        left,right=st.columns(2)
                        with left:
                            st.image(rgb,caption="RGB camera · direct capture",use_container_width=True)
                        with right:
                            st.image(thermal_img,caption="TC001 thermal · direct capture",use_container_width=True)
                        now=time.monotonic()
                        rgb_age_ms=max(0.0,(now-latest["rgb_timestamp"])*1000.0)
                        thermal_age_ms=max(0.0,(now-latest["thermal_timestamp"])*1000.0)
                        st.caption(
                            f"Latest-frame age · RGB: {rgb_age_ms:.0f} ms · "
                            f"Thermal: {thermal_age_ms:.0f} ms · "
                            f"RGB frame: {latest['rgb_frame_index']} · "
                            f"Thermal frame: {latest['thermal_frame_index']}"
                        )
                        x,y=st.columns(2)
                        x.metric("Maximum",f"{float(np.max(values)):.2f} °C")
                        y.metric("Mean",f"{float(np.mean(values)):.2f} °C")
                        st.caption("Live thermal preview only — hotspot detection and overlays are disabled here. Use RGB → Thermal Registration for YOLO-guided component diagnosis.")
                    except TimeoutError as e:
                        st.info(str(e))
                    except Exception as e:
                        st.error(f"Live camera read/analysis failed: {type(e).__name__}: {e}")
                live_thermal_panel()
    with t3:
        st.subheader("Manual RGB → Thermal coordinate transformation")
        st.caption("Gazebo and physical live fusion. The six controls are empirical alignment parameters, not camera calibration values.")
        if "_registration_profiles" not in st.session_state:
            profile_path=Path.home()/".ros/simtofly_dashboard/rgb_thermal_profiles.json"
            defaults={
                "Near (~3 m)":{"offset_x_px":0.0,"offset_y_px":0.0,"scale_x":1.0,"scale_y":1.0,"rotation_deg":0.0,"roi_margin_percent":10.0},
                "Medium (~5 m)":{"offset_x_px":0.0,"offset_y_px":0.0,"scale_x":1.0,"scale_y":1.0,"rotation_deg":0.0,"roi_margin_percent":10.0},
                "Far (~8 m)":{"offset_x_px":0.0,"offset_y_px":0.0,"scale_x":1.0,"scale_y":1.0,"rotation_deg":0.0,"roi_margin_percent":10.0},
            }
            try:
                if profile_path.exists():
                    loaded=json.loads(profile_path.read_text(encoding="utf-8"))
                    for name in defaults:
                        if isinstance(loaded.get(name),dict):
                            defaults[name].update({k:float(v) for k,v in loaded[name].items() if k in defaults[name]})
            except Exception as exc:
                st.warning(f"Could not load saved registration profiles: {exc}")
            st.session_state["_registration_profiles"]=defaults
        profile_name=st.selectbox("Inspection-distance profile",["Near (~3 m)","Medium (~5 m)","Far (~8 m)"],key="registration_profile")
        profile_values=st.session_state["_registration_profiles"][profile_name]
        profile_key=profile_name.split()[0].lower()
        slider_specs=[
            ("Horizontal offset (thermal px)","offset_x_px",-200.0,200.0,1.0),
            ("Vertical offset (thermal px)","offset_y_px",-200.0,200.0,1.0),
            ("Horizontal scale","scale_x",0.50,2.00,0.01),
            ("Vertical scale","scale_y",0.50,2.00,0.01),
            ("Rotation (degrees)","rotation_deg",-15.0,15.0,0.1),
            ("ROI margin (%)","roi_margin_percent",0.0,50.0,1.0),
        ]
        values={}
        left_controls,right_controls=st.columns(2)
        for index,(label,param,minimum,maximum,step) in enumerate(slider_specs):
            key=f"registration_{profile_key}_{param}"
            if key not in st.session_state:
                st.session_state[key]=float(profile_values[param])
            column=left_controls if index%2==0 else right_controls
            with column:
                values[param]=st.slider(label,minimum,maximum,step=step,key=key)
        max_detection_age_ms=st.number_input("Maximum RGB detection age (ms)",50,2000,300,50,key="registration_max_detection_age_ms")
        if st.button("Save current profile",key="save_registration_profile"):
            st.session_state["_registration_profiles"][profile_name]={k:float(v) for k,v in values.items()}
            profile_path=Path.home()/".ros/simtofly_dashboard/rgb_thermal_profiles.json"
            profile_path.parent.mkdir(parents=True,exist_ok=True)
            profile_path.write_text(json.dumps(st.session_state["_registration_profiles"],indent=2),encoding="utf-8")
            st.success(f"Saved {profile_name} registration parameters.")
        st.divider()
        if camera_source==CAMERA_PHYSICAL:
            physical_classes=st.text_input("Physical-camera YOLO classes","Tower,Insulator,Conductor",key="physical_yolo_classes")
            start_col,stop_col=st.columns(2)
            if start_col.button("Start physical dual-camera diagnosis",type="primary",use_container_width=True):
                try:
                    model_path=st.session_state.get("live_yolo_model_path","").strip()
                    if not model_path or not Path(model_path).is_file():
                        raise RuntimeError("Upload a YOLO .pt model in Tower Detection → ROS live detector first.")
                    from simtofly_thermal_diagnosis.camera.live_camera_pair import LiveCameraPair
                    from simtofly_thermal_diagnosis.camera.live_yolo_worker import PhysicalYoloWorker
                    pair=st.session_state.get("simtofly_live_pair")
                    if pair is None or not pair.is_open:
                        pair=LiveCameraPair(rgb_device=st.session_state.get("dashboard_rgb_camera_device","/dev/v4l/by-id/usb-Alpha_Imaging_Tech._Corp._WN_Camera-video-index0"),thermal_device=st.session_state.get("dashboard_tc001_camera_device","/dev/v4l/by-id/usb-Generic_USB_Camera_200901010001-video-index0"),fps=15)
                        pair.open()
                        st.session_state.simtofly_live_pair=pair
                    old_worker=st.session_state.get("physical_yolo_worker")
                    if old_worker is not None: old_worker.close()
                    worker=PhysicalYoloWorker(pair,model_path,enabled_classes=physical_classes)
                    worker.start()
                    st.session_state.physical_yolo_worker=worker
                    st.success("Physical RGB + TC001 acquisition and YOLO worker started.")
                except Exception as exc:
                    st.error(f"Could not start physical diagnosis: {type(exc).__name__}: {exc}")
            if stop_col.button("Stop physical diagnosis",use_container_width=True):
                worker=st.session_state.get("physical_yolo_worker")
                if worker is not None: worker.close()
                st.session_state.physical_yolo_worker=None
                pair=st.session_state.get("simtofly_live_pair")
                if pair is not None: pair.close()
                st.session_state.simtofly_live_pair=None
                st.info("Physical RGB and thermal capture stopped.")
        @st.fragment(run_every="200ms")
        def live_registration_panel():
            st.markdown("**Live RGB detection → latest thermal image → hotspot analysis**")
            if camera_source==CAMERA_PHYSICAL:
                pair=st.session_state.get("simtofly_live_pair")
                worker=st.session_state.get("physical_yolo_worker")
                if pair is None or not pair.is_open or worker is None:
                    st.info("Start physical dual-camera diagnosis above to acquire both cameras and run YOLO.")
                else:
                    snap=worker.snapshot()
                    payload=snap.get("detections")
                    annotated=snap.get("annotated_bgr")
                    try:
                        latest=pair.read_latest(timeout=0.05)
                    except TimeoutError as exc:
                        st.info(str(exc))
                        latest=None
                    if latest is not None:
                        import numpy as np
                        import cv2
                        from simtofly_thermal_diagnosis.registration.manual_transform import transform_bbox_xyxy
                        from simtofly_thermal_diagnosis.interfaces.models import ThermalFrame
                        from simtofly_thermal_diagnosis.pipeline import ThermalDiagnosisPipeline
                        thermal_array=np.asarray(latest["thermal_decoded"].thermal_frame.temperature_c,dtype=np.float32)
                        thermal_bgr=cv2.applyColorMap(cv2.normalize(thermal_array,None,0,255,cv2.NORM_MINMAX).astype(np.uint8),cv2.COLORMAP_INFERNO)
                        if payload is None:
                            st.info("Waiting for the first physical RGB YOLO result.")
                        else:
                            source_timestamp=float(payload.get("capture_monotonic",0.0))
                            now_monotonic=time.monotonic()
                            age_ms=(now_monotonic-source_timestamp)*1000.0 if source_timestamp>0 else float("inf")
                            inference_started=float(payload.get("inference_started_monotonic",0.0))
                            inference_completed=float(payload.get("inference_completed_monotonic",0.0))
                            yolo_ms=float(payload.get("yolo_inference_ms",0.0))
                            pre_yolo_ms=max(0.0,(inference_started-source_timestamp)*1000.0) if source_timestamp>0 and inference_started>0 else 0.0
                            postprocess_ms=float(payload.get("postprocess_ms",0.0))
                            processing_ms=(inference_completed-source_timestamp)*1000.0 if source_timestamp>0 and inference_completed>0 else 0.0
                            st.metric("RGB detection age · capture to now",f"{age_ms:.1f} ms" if source_timestamp>0 else "Unavailable",delta=f"limit {max_detection_age_ms} ms",delta_color="inverse")
                            timing_cols=st.columns(4)
                            timing_cols[0].metric("Frame wait / pre-YOLO",f"{pre_yolo_ms:.1f} ms")
                            timing_cols[1].metric("YOLO inference",f"{yolo_ms:.1f} ms")
                            timing_cols[2].metric("Post-processing",f"{postprocess_ms:.1f} ms")
                            timing_cols[3].metric("Capture → YOLO result",f"{processing_ms:.1f} ms")
                            if source_timestamp<=0 or age_ms>float(max_detection_age_ms):
                                st.warning("RGB detection expired. Waiting for a newer YOLO result.")
                            else:
                                rgb_shape=(int(payload.get("image_height",0)),int(payload.get("image_width",0)))
                                class_names=payload.get("class_names",{})
                                detections=payload.get("detections",[])
                                class_options=sorted(int(k) for k in class_names.keys()) or sorted({int(d.get("class_id",-1)) for d in detections}) or [1]
                                selected_class_id=st.selectbox("YOLO class ID for thermal hotspot diagnosis",class_options,index=(class_options.index(1) if 1 in class_options else 0),format_func=lambda cid:f"ID {cid} — {class_names.get(str(cid),'Class '+str(cid))}",key="physical_registration_selected_class_id")
                                selected=[d for d in detections if int(d.get("class_id",-1))==int(selected_class_id)]
                                st.caption(f"RGB detections: {len(detections)} · Selected class detections: {len(selected)}")
                                overlay_cols=st.columns(2)
                                with overlay_cols[0]:
                                    show_component_roi=st.checkbox("Show component ROI rectangle (cyan)",value=False,key="physical_show_component_roi_rectangle")
                                with overlay_cols[1]:
                                    show_hotspot_boxes=st.checkbox("Show detected hotspot rectangles (yellow)",value=True,key="physical_show_hotspot_rectangles")
                                pipeline=ThermalDiagnosisPipeline(threshold,area,warn,critical)
                                rows=[]
                                for detection in selected:
                                    bbox=detection.get("bbox_xyxy")
                                    if not bbox or len(bbox)!=4 or min(rgb_shape)<=0: continue
                                    roi_box=transform_bbox_xyxy(bbox,rgb_shape,thermal_array.shape[:2],offset_x_px=values["offset_x_px"],offset_y_px=values["offset_y_px"],scale_x=values["scale_x"],scale_y=values["scale_y"],rotation_deg=values["rotation_deg"],roi_margin_percent=values["roi_margin_percent"])
                                    if roi_box is None: continue
                                    roi_age_ms=(time.monotonic()-source_timestamp)*1000.0
                                    if roi_age_ms>float(max_detection_age_ms):
                                        st.warning("RGB detection expired before thermal ROI extraction; skipping remaining detections.")
                                        break
                                    x1,y1,x2,y2=roi_box
                                    roi=thermal_array[y1:y2,x1:x2]
                                    if roi.size==0: continue
                                    if show_component_roi:
                                        cv2.rectangle(thermal_bgr,(x1,y1),(x2-1,y2-1),(255,255,0),2)
                                    frame=ThermalFrame(roi,source="physical_tc001_latest_roi",metadata={"unit":"degC","rgb_frame_index":payload.get("frame_index"),"thermal_frame_index":latest["thermal_frame_index"]})
                                    analysis=pipeline.process(frame)
                                    roi_max_c=float(np.max(roi))
                                    component_label=str(detection.get("class_name","object"))
                                    temperature_label=f"{component_label}: {roi_max_c:.1f} C"
                                    font=cv2.FONT_HERSHEY_SIMPLEX
                                    font_scale=0.48
                                    text_thickness=1
                                    (text_width,text_height),baseline=cv2.getTextSize(
                                        temperature_label,font,font_scale,text_thickness
                                    )
                                    pad=4
                                    label_x=max(0,min(x1,thermal_bgr.shape[1]-text_width-2*pad))
                                    label_bottom=max(text_height+2*pad,min(y1-3,thermal_bgr.shape[0]-baseline-pad))
                                    label_top=label_bottom-text_height-baseline-2*pad
                                    cv2.rectangle(
                                        thermal_bgr,
                                        (label_x,label_top),
                                        (label_x+text_width+2*pad,label_bottom),
                                        (20,20,20),
                                        cv2.FILLED
                                    )
                                    cv2.putText(
                                        thermal_bgr,temperature_label,
                                        (label_x+pad,label_bottom-baseline-pad),
                                        font,font_scale,(255,255,255),
                                        text_thickness,cv2.LINE_AA
                                    )
                                    hot=[]
                                    for h,d in zip(analysis.hotspots,analysis.diagnoses):
                                        hx,hy,hw,hh=h.bbox_xywh
                                        if show_hotspot_boxes:
                                            cv2.rectangle(thermal_bgr,(x1+hx,y1+hy),(x1+hx+hw,y1+hy+hh),(0,255,255),2)
                                        hot.append({"id":h.hotspot_id,"max_C":round(h.max_temperature_c,2),"mean_C":round(h.mean_temperature_c,2),"delta_C":round(d.delta_temperature_c,2) if d.delta_temperature_c is not None else None,"severity":d.severity})
                                    rows.append({"class_id":detection.get("class_id"),"component":detection.get("class_name"),"confidence":detection.get("confidence"),"thermal_roi_xyxy":list(roi_box),"rgb_age_ms":round(roi_age_ms,1),"roi_max_C":round(float(np.max(roi)),2),"roi_mean_C":round(float(np.mean(roi)),2),"hotspots":len(analysis.hotspots),"hotspot_details":hot})
                                left,right=st.columns(2)
                                if annotated is not None:
                                    display_width=int(annotated.shape[1])
                                    display_height=int(annotated.shape[0])
                                    thermal_display=cv2.resize(thermal_bgr,(display_width,display_height),interpolation=cv2.INTER_NEAREST)
                                    with left:
                                        st.image(cv2.cvtColor(annotated,cv2.COLOR_BGR2RGB),caption="Physical RGB · YOLO annotated",use_container_width=True)
                                    with right:
                                        st.image(cv2.cvtColor(thermal_display,cv2.COLOR_BGR2RGB),caption="Physical TC001 · component ROI temperatures / hotspots",use_container_width=True)
                                else:
                                    with left:
                                        st.info("Waiting for annotated RGB frame.")
                                    with right:
                                        st.image(cv2.cvtColor(thermal_bgr,cv2.COLOR_BGR2RGB),caption="Physical TC001 · component ROI temperatures / hotspots",use_container_width=True)
                                if rows: st.dataframe(rows,use_container_width=True,hide_index=True)
                                else: st.info("No valid detections for the selected class in the latest YOLO result.")
                        st.caption(f"Camera frame ages · RGB {(time.monotonic()-latest['rgb_timestamp'])*1000.0:.0f} ms · thermal {(time.monotonic()-latest['thermal_timestamp'])*1000.0:.0f} ms. Thermal age is informational only; no thermal-age rejection gate is applied.")
                    if worker.error: st.error("Physical YOLO worker: "+worker.error)
            else:
                snap=ros.snapshot()
                payload=snap.get("detections")
                thermal_values=snap.get("thermal_temperature_c")
                annotated_bytes=snap.get("annotated")
                if payload is None:
                    st.info("Waiting for /simtofly_yolo_tower/detections. Start the ROS live detector and verify the YOLO model.")
                elif thermal_values is None:
                    st.info("Waiting for native L16 thermal frames on /thermal_camera/image.")
                else:
                    import numpy as np
                    import cv2
                    from simtofly_thermal_diagnosis.registration.manual_transform import transform_bbox_xyxy
                    from simtofly_thermal_diagnosis.interfaces.models import ThermalFrame
                    from simtofly_thermal_diagnosis.pipeline import ThermalDiagnosisPipeline
                    stamp=payload.get("stamp",{})
                    source_stamp_ns=int(stamp.get("sec",0))*1_000_000_000+int(stamp.get("nanosec",0))
                    current_sim_ns=snap.get("sim_time_ns")
                    if not source_stamp_ns or not current_sim_ns:
                        st.warning("Cannot validate RGB detection age yet. Waiting for valid RGB and Gazebo /clock timestamps.")
                    else:
                        detection_age_ms=(int(current_sim_ns)-source_stamp_ns)/1_000_000.0
                        st.metric("RGB detection age",f"{detection_age_ms:.1f} ms",delta=f"limit {max_detection_age_ms} ms",delta_color="inverse")
                        if detection_age_ms<0:
                            st.warning("RGB detection timestamp is ahead of the current simulation clock; skipping this result.")
                        elif detection_age_ms>float(max_detection_age_ms):
                            st.warning("RGB detection expired. Waiting for a newer YOLO result; the thermal camera continues capturing.")
                        else:
                            annotated_matches=(snap.get("annotated_stamp_ns")==source_stamp_ns)
                            rgb_buffer=np.frombuffer(annotated_bytes,np.uint8) if annotated_bytes is not None and annotated_matches else None
                            rgb_bgr=cv2.imdecode(rgb_buffer,cv2.IMREAD_COLOR) if rgb_buffer is not None else None
                            rgb_shape=(int(payload.get("image_height",0)),int(payload.get("image_width",0)))
                            if min(rgb_shape)<=0 and rgb_bgr is not None:
                                rgb_shape=rgb_bgr.shape[:2]
                            thermal_array=np.asarray(thermal_values,dtype=np.float32)
                            if min(rgb_shape)<=0:
                                st.warning("YOLO payload does not contain valid RGB image dimensions.")
                            else:
                                thermal_bgr=cv2.applyColorMap(
                                    cv2.normalize(thermal_array,None,0,255,cv2.NORM_MINMAX).astype(np.uint8),
                                    cv2.COLORMAP_INFERNO)
                                threshold_c=st.number_input("Hotspot threshold (°C)",-40.0,300.0,28.0,0.5,key="registration_hotspot_threshold")
                                min_area=st.number_input("Minimum hotspot area (pixels)",1,10000,4,1,key="registration_min_area")
                                warning_delta=st.number_input("Warning temperature delta (°C)",0.0,100.0,5.0,0.5,key="registration_warning_delta")
                                critical_delta=st.number_input("Critical temperature delta (°C)",0.1,150.0,10.0,0.5,key="registration_critical_delta")
                                if critical_delta<=warning_delta:
                                    st.error("Critical temperature delta must be greater than warning delta.")
                                else:
                                    pipeline=ThermalDiagnosisPipeline(threshold_c,min_area,warning_delta,critical_delta)
                                    detection_rows=[]
                                    detections=payload.get("detections",[])
                                    # The detector publishes the model's authoritative class-ID map.
                                    # The selection filters diagnosis only; YOLO may still detect
                                    # tower, insulator and conductor in the same RGB frame.
                                    class_names=payload.get("class_names",{})
                                    class_options=sorted(
                                        int(class_id) for class_id in class_names.keys()
                                    )
                                    if not class_options:
                                        class_options=sorted({
                                            int(item.get("class_id",-1))
                                            for item in detections
                                            if item.get("class_id") is not None
                                        })
                                    if not class_options:
                                        class_options=[1]
                                    selected_class_id=st.selectbox(
                                        "YOLO class ID for thermal hotspot diagnosis",
                                        options=class_options,
                                        index=(class_options.index(1) if 1 in class_options else 0),
                                        format_func=lambda cid: (
                                            f"ID {cid} — {class_names.get(str(cid), 'Class '+str(cid))}"
                                        ),
                                        key="registration_selected_class_id",
                                    )
                                    selected_detections=[
                                        item for item in detections
                                        if int(item.get("class_id",-1))==int(selected_class_id)
                                    ]
                                    st.caption(
                                        f"YOLO detections in frame: {len(detections)} · "
                                        f"Selected class detections: {len(selected_detections)} · "
                                        f"Only selected-class bounding boxes are sent to thermal diagnosis."
                                    )
                                    for index,detection in enumerate(selected_detections):
                                        bbox=detection.get("bbox_xyxy")
                                        if not bbox or len(bbox)!=4:
                                            continue
                                        thermal_bbox=transform_bbox_xyxy(
                                            bbox,
                                            rgb_shape,
                                            thermal_array.shape[:2],
                                            offset_x_px=values["offset_x_px"],
                                            offset_y_px=values["offset_y_px"],
                                            scale_x=values["scale_x"],
                                            scale_y=values["scale_y"],
                                            rotation_deg=values["rotation_deg"],
                                            roi_margin_percent=values["roi_margin_percent"])
                                        if thermal_bbox is None:
                                            continue
                                        x1,y1,x2,y2=thermal_bbox
                                        # Re-check at the ROI-processing boundary so this
                                        # age includes YOLO and coordinate transformation.
                                        roi_start_clock_ns=ros.snapshot().get("sim_time_ns")
                                        if not roi_start_clock_ns:
                                            st.warning("Gazebo clock unavailable at thermal ROI extraction; skipping this detection.")
                                            break
                                        roi_detection_age_ms=(int(roi_start_clock_ns)-source_stamp_ns)/1_000_000.0
                                        if roi_detection_age_ms<0 or roi_detection_age_ms>float(max_detection_age_ms):
                                            st.warning(f"RGB detection expired before thermal ROI extraction ({roi_detection_age_ms:.1f} ms). Waiting for a newer YOLO result.")
                                            break
                                        cv2.rectangle(thermal_bgr,(x1,y1),(x2-1,y2-1),(255,255,0),2)
                                        roi=thermal_array[y1:y2,x1:x2]
                                        if roi.size==0:
                                            continue
                                        frame=ThermalFrame(roi,source="gazebo_latest_l16_roi",metadata={"unit":"degC","detection_class":detection.get("class_name","unknown")})
                                        analysis=pipeline.process(frame)
                                        hotspot_details=[]
                                        for hotspot,diagnosis in zip(analysis.hotspots,analysis.diagnoses):
                                            hx,hy,hw,hh=hotspot.bbox_xywh
                                            cv2.rectangle(thermal_bgr,(x1+hx,y1+hy),(x1+hx+hw,y1+hy+hh),(0,255,255),2)
                                            hotspot_details.append({
                                                "id":hotspot.hotspot_id,
                                                "max_C":round(hotspot.max_temperature_c,2),
                                                "mean_C":round(hotspot.mean_temperature_c,2),
                                                "delta_C":(round(diagnosis.delta_temperature_c,2) if diagnosis.delta_temperature_c is not None else None),
                                                "severity":diagnosis.severity})
                                        detection_rows.append({
                                            "class_id":int(detection.get("class_id",-1)),
                                            "component":detection.get("class_name","unknown"),
                                            "confidence":detection.get("confidence"),
                                            "thermal_roi_xyxy":[x1,y1,x2,y2],
                                            "rgb_detection_age_at_roi_ms":round(roi_detection_age_ms,1),
                                            "roi_max_C":round(float(np.max(roi)),2),
                                            "roi_mean_C":round(float(np.mean(roi)),2),
                                            "hotspots":len(analysis.hotspots),
                                            "hotspot_details":hotspot_details})
                                    rgb_col,thermal_col=st.columns(2)
                                    with rgb_col:
                                        if rgb_bgr is not None:
                                            st.image(rgb_bgr[:,:,::-1],caption="RGB frame matching YOLO detection",use_container_width=True)
                                        else:
                                            st.info("Waiting for the annotated RGB frame with the same capture timestamp as the YOLO result.")
                                    with thermal_col:
                                        st.image(thermal_bgr[:,:,::-1],caption="Latest thermal image · transformed ROI (cyan) / hotspots (yellow)",use_container_width=True)
                                    if detection_rows:
                                        st.dataframe(detection_rows,use_container_width=True,hide_index=True)
                                    else:
                                        st.info(
                                            f"No valid detections for selected class ID {selected_class_id} "
                                            "are available in this RGB frame. Other YOLO classes are ignored."
                                        )
                                    st.caption("Thermal acquisition is independent. No thermal-frame age gate is applied; this uses the latest thermal image received by the dashboard.")
        live_registration_panel()
                
elif page=="Gimbal Control":
    st.header("Gimbal Control")
    st.caption("ROS topics: /gimbal/cmd_roll, /gimbal/cmd_pitch, /gimbal/cmd_yaw. Gazebo movement requires the Gimbal Bridge to be running.")
    if "gimbal_status" not in st.session_state: st.session_state["gimbal_status"]="Ready"
    for axis in ("roll","pitch","yaw"):
        value=st.slider(axis.title(),-180.0,180.0,0.0,.5,key="g_"+axis,on_change=_publish_gimbal_slider,args=(axis,))
        a,b=st.columns(2)
        a.button("Send "+axis,key="send_"+axis,on_click=_send_gimbal,args=(axis,))
        b.button("Center "+axis,key="center_"+axis,on_click=_center_gimbal,args=(axis,))
    st.button("Reset all axes",type="primary",on_click=_reset_gimbal)
    st.info(st.session_state["gimbal_status"])
    st.subheader("Independent camera zoom")
    if "zoom_factor" not in st.session_state: st.session_state["zoom_factor"]=1.0
    if "zoom_step" not in st.session_state: st.session_state["zoom_step"]=.5
    st.slider("Zoom factor",
              1.0,30.0,step=.1,
              key="zoom_factor",
              on_change=lambda:_zoom_publish(st.session_state["zoom_factor"]))
    st.slider("Zoom speed / step",.1,5.0,step=.1,key="zoom_step")
    a,b,c=st.columns(3)
    a.button("Zoom in",on_click=_zoom_step,args=(1,))
    b.button("Zoom out",on_click=_zoom_step,args=(-1,))
    c.button("Reset zoom",on_click=_zoom_reset)
    st.caption(st.session_state.get("zoom_status","RGB zoom command not sent yet."))
    st.markdown("**Thermal camera zoom**")
    st.caption("Temporarily unavailable with the native Gazebo thermal sensor. RGB zoom remains fully available; thermal zoom will be restored with a thermal-sensor-aware zoom adapter.")
    if "thermal_zoom_factor" not in st.session_state: st.session_state["thermal_zoom_factor"]=1.0
    if "thermal_zoom_step" not in st.session_state: st.session_state["thermal_zoom_step"]=.5
    st.slider("Thermal zoom factor",
              1.0,30.0,
              step=.1,
              key="thermal_zoom_factor",
              disabled=True)
    st.slider("Thermal zoom speed / step",.1,5.0,step=.1,key="thermal_zoom_step",disabled=True)
    ta,tb,tc=st.columns(3)
    ta.button("Thermal zoom in",disabled=True)
    tb.button("Thermal zoom out",disabled=True)
    tc.button("Reset thermal zoom",disabled=True)
    st.subheader("Measured joint feedback"); st.json({name:{"radians":round(value,4),"degrees":round(math.degrees(value),2)} for name,value in data["joints"].items()} if data["joints"] else {"status":"No JointState received; command values are not measured feedback."})
    if camera_source==CAMERA_GAZEBO:
        rgb_preview,thermal_preview=st.columns(2)
        with rgb_preview:
            if data["image"]: st.image(data["image"],caption="RGB · Gazebo ROS 2",use_container_width=True)
        with thermal_preview:
            if data["thermal_image"]: st.image(data["thermal_image"],caption="Thermal · Gazebo ROS 2",use_container_width=True)
    elif camera_source==CAMERA_PHYSICAL: st.info("Physical camera preview is available in Tower Detection → Thermal diagnosis.")

elif page=="Drone Control":
    st.header("Drone Control")
    st.warning("Use an appropriate ArduPilot mode (normally GUIDED) and confirm MAVROS is connected. No arm, takeoff or land commands are provided. Each click sends a bounded velocity pulse; the backend automatically publishes zero velocity within 0.75 seconds. This is not continuous hold-to-move.")
    a,b=st.columns(2)
    speed=a.slider("Translation speed m/s",.1,3.0,.5,.1,key="drone_speed")
    yaw_rate=b.slider("Yaw rate deg/s",5,90,20,5,key="drone_yaw_rate")
    yaw=math.radians(yaw_rate)
    actions=[("Forward",speed,0,0,0),("Backward",-speed,0,0,0),("Left",0,speed,0,0),("Right",0,-speed,0,0),("Up",0,0,speed,0),("Down",0,0,-speed,0),("Yaw left",0,0,0,yaw),("Yaw right",0,0,0,-yaw)]
    cols=st.columns(4)
    for i,(label,x,y,z,w) in enumerate(actions):
        if cols[i%4].button(label,use_container_width=True):
            try:
                latest=ros.snapshot()
                if latest["connected"] is not True:
                    raise RuntimeError("MAVROS is not connected. Start SITL and wait for /mavros/state connected=true.")
                if latest["mode"] != "GUIDED":
                    raise RuntimeError(f"Flight mode is {latest['mode']}; switch ArduPilot to GUIDED before sending velocity commands.")
                ros.pulse(x,y,z,w)
                st.session_state["last_velocity_command"]={"direction":label,"linear_m_s":{"x":x,"y":y,"z":z},"yaw_deg_s":math.degrees(w),"translation_setting_m_s":speed,"yaw_setting_deg_s":yaw_rate}
                event("velocity_pulse",direction=label,linear_x=x,linear_y=y,linear_z=z,yaw_rad_s=w)
                st.toast("Bounded pulse sent.")
            except Exception as e: st.error(str(e))
    st.subheader("Last commanded movement")
    st.json(st.session_state.get("last_velocity_command",{"status":"No movement command sent in this dashboard session."}))
    if st.button("EMERGENCY STOP — ZERO VELOCITY",type="primary",use_container_width=True):
        ros.stop_velocity(); event("velocity_stop"); st.success("Zero velocity published.")
    st.subheader("MAVROS telemetry")
    a,b,c,d=st.columns(4); a.metric("Connected","YES" if data["connected"] else "NO"); b.metric("Armed","YES" if data["armed"] else "NO"); c.metric("Mode",data["mode"]); d.metric("Altitude",f"{data['altitude']:.2f} m" if data["altitude"] is not None else "N/A")
    st.write("Local position",data["position"] or "N/A"); st.write("Local velocity",data["velocity"] or "N/A"); st.write("Battery",data["battery"] or "N/A"); st.write("GPS",data["gps"] or "N/A")

else:
    st.header("History & Output")
    sid=st.session_state.get("session_id")
    if sid:
        st.success("Active session: "+sid)
        if st.button("End session"): store.event(sid,"session_end"); st.session_state.session_id=None; st.rerun()
    else:
        mission=st.selectbox("Mission type",["tower_inspection","thermal_inspection","precision_landing_test","simulation_test"]); source=st.selectbox("Input source",["Gazebo SITL","RGB + TC001","Uploaded files"])
        if st.button("Start session",type="primary"):
            r=store.start(mission,source); st.session_state.session_id=r["session_id"]; st.success(r["session_id"])
    records=store.records(); st.dataframe(records[-200:],use_container_width=True,hide_index=True)
    st.download_button("Export CSV",store.csv(),file_name="simtofly_history.csv",mime="text/csv")
    st.download_button("Export JSON",json.dumps(records,indent=2),file_name="simtofly_history.json",mime="application/json")
    st.caption("History is stored locally in ~/.ros/simtofly_dashboard/sessions.jsonl. Video recording and synchronized RGB/thermal fusion are not yet implemented.")
