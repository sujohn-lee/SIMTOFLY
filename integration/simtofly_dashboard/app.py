"""SIMTOFLY v0.3.8 integrated Streamlit control station."""
import json,math,os,signal,subprocess,sys,threading,time,uuid,csv,io,shlex
from pathlib import Path
import streamlit as st

ROOT=Path.home()/"SIMTOFLY"
THERMAL_ROOT=ROOT/"ros2_ws/src/simtofly_thermal_diagnosis"
if str(THERMAL_ROOT) not in sys.path: sys.path.insert(0,str(THERMAL_ROOT))
st.set_page_config(page_title="SIMTOFLY v0.3.8",page_icon="🚁",layout="wide")
ROS=Path("/opt/ros/humble/setup.bash")
GZ=ROOT/"gz_ws/install/setup.bash"
WS=ROOT/"ros2_ws/install/setup.bash"
IMAGE="/world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image"
STREAM=IMAGE+"/enable_streaming"
ZOOM="/model/gimbal/sensor/camera/zoom/cmd_zoom"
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
            shell="set -e; "+"; ".join(setup+[cmd])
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
                try: os.killpg(p.pid,signal.SIGTERM); p.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    try: os.killpg(p.pid,signal.SIGKILL)
                    except ProcessLookupError: pass
                except ProcessLookupError: pass
            self.procs.pop(k,None); self.log(f"[{k}] stopped")
    def status(self):
        with self.lock:
            for k,p in list(self.procs.items()):
                if p.poll() is not None: self.log(f"[{k}] exited rc={p.returncode}"); self.procs.pop(k,None)
            return {k:p.poll() is None for k,p in self.procs.items()}
    def run(self,cmd):
        shell=f"source {ROS}; test ! -f {GZ} || source {GZ}; test ! -f {WS} || source {WS}; "+cmd
        r=subprocess.run(["bash","-lc",shell],cwd=str(ROOT),text=True,capture_output=True,timeout=5)
        self.log(f"[command] rc={r.returncode} {r.stderr.strip()[-200:]}"); return r

class RosRuntime:
    """One persistent ROS 2 executor shared across Streamlit reruns."""
    def __init__(self):
        self.lock=threading.RLock(); self.ready=False; self.error=None
        self.data={"connected":None,"armed":None,"mode":"UNKNOWN","position":None,"velocity":None,"altitude":None,"battery":None,"gps":None,"joints":{},"image":None,"annotated":None,"detections":None,"topics":[]}
        self.timer=None
    def start(self):
        if self.ready or self.error: return
        try:
            import rclpy
            from rclpy.executors import MultiThreadedExecutor
            from mavros_msgs.msg import State
            from geometry_msgs.msg import Twist,PoseStamped,TwistStamped
            from sensor_msgs.msg import BatteryState,NavSatFix,JointState,Image
            from std_msgs.msg import Float64,String
            from cv_bridge import CvBridge
            if not rclpy.ok(): rclpy.init(args=None)
            self.node=rclpy.create_node("simtofly_streamlit_dashboard"); self.bridge=CvBridge()
            self.vpub=self.node.create_publisher(Twist,VEL,10)
            self.gpub={a:self.node.create_publisher(Float64,f"/gimbal/cmd_{a}",10) for a in ("roll","pitch","yaw")}
            self.subs=[
              self.node.create_subscription(State,"/mavros/state",self.cb_state,10),
              self.node.create_subscription(PoseStamped,"/mavros/local_position/pose",self.cb_pose,10),
              self.node.create_subscription(TwistStamped,"/mavros/local_position/velocity_local",self.cb_vel,10),
              self.node.create_subscription(BatteryState,"/mavros/battery",self.cb_bat,10),
              self.node.create_subscription(NavSatFix,"/mavros/global_position/global",self.cb_gps,10),
              self.node.create_subscription(JointState,"/world/iris_runway/model/iris_with_gimbal/model/gimbal/joint_state",self.cb_joint,10),
              self.node.create_subscription(Image,IMAGE,self.cb_image,2),
              self.node.create_subscription(Image,"/simtofly_yolo_tower/annotated",self.cb_annotated,2),
              self.node.create_subscription(String,"/simtofly_yolo_tower/detections",self.cb_detections,10)]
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
    def cb_image(self,m):
        try:
            import cv2
            img=self.bridge.imgmsg_to_cv2(m,desired_encoding="bgr8"); ok,b=cv2.imencode(".jpg",img)
            if ok:
                with self.lock: self.data["image"]=b.tobytes()
        except Exception: pass
    def cb_annotated(self,m):
        self._store_image(m,"annotated")
    def cb_detections(self,m):
        try:
            payload=json.loads(m.data)
            with self.lock: self.data["detections"]=payload
        except Exception: pass
    def _store_image(self,m,key):
        try:
            import cv2
            img=self.bridge.imgmsg_to_cv2(m,desired_encoding="bgr8"); ok,b=cv2.imencode(".jpg",img)
            if ok:
                with self.lock: self.data[key]=b.tobytes()
        except Exception: pass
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

st.markdown("<style>.block-container{padding-top:1rem;max-width:1600px}[data-testid=stMetric]{background:rgba(128,128,128,.07);padding:10px;border-radius:8px}</style>",unsafe_allow_html=True)
st.title("SIMTOFLY | Integrated Control Station")
st.caption("v0.3.8 · Streamlit Main GUI · ROS 2 Humble / Gazebo Harmonic")
m=st.columns(5)
m[0].metric("ROS runtime","READY" if ros.ready else "WAITING")
m[1].metric("MAVROS","CONNECTED" if data["connected"] else "OFFLINE")
m[2].metric("Flight mode",data["mode"])
m[3].metric("SITL","RUNNING" if running.get("sitl") else "STOPPED")
m[4].metric("Gimbal bridge","RUNNING" if running.get("gimbal_bridge") else "STOPPED")
st.divider()
page=st.sidebar.radio("SIMTOFLY modules",["Integration","Tower Detection","Gimbal Control","Drone Control","History & Output"])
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
        event("stop_all_managed")
        st.warning("Stopped only process groups started by this dashboard.")
    c1,c2,c3=st.columns(3)
    with c1:
        st.subheader("Gazebo + SITL")
        if st.button("Start simulation",use_container_width=True):
            import ipaddress
            try:
                ipaddress.IPv4Address(ip)
                pm.start("sitl","ros2 launch simtofly_mavros_sitl sitl_mission.launch.py mission:=guided_base",{"SIMTOFLY_PC2_OUT":f"--out=udp:{ip}:{int(port)}"},True); event("sitl_start",pc2_ip=ip,pc2_port=int(port)); st.success("Launch requested.")
            except Exception as e: st.error(str(e))
        if st.button("Stop simulation",use_container_width=True): pm.stop("sitl"); event("sitl_stop")
    with c2:
        st.subheader("Gimbal bridge")
        if st.button("Start Gimbal Bridge",use_container_width=True):
            info=IMAGE.rsplit("/image",1)[0]+"/camera_info"; outer="/world/iris_runway/model/iris_with_gimbal/joint_state"; inner="/world/iris_runway/model/iris_with_gimbal/model/gimbal/joint_state"
            cmd=("ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock /gimbal/cmd_roll@std_msgs/msg/Float64]gz.msgs.Double /gimbal/cmd_pitch@std_msgs/msg/Float64]gz.msgs.Double /gimbal/cmd_yaw@std_msgs/msg/Float64]gz.msgs.Double "
                 f"{IMAGE}@sensor_msgs/msg/Image[gz.msgs.Image {info}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo {outer}@sensor_msgs/msg/JointState[gz.msgs.Model {inner}@sensor_msgs/msg/JointState[gz.msgs.Model /world/iris_runway/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V --ros-args -r /world/iris_runway/dynamic_pose/info:=/gazebo_ground_truth/tf")
            try: pm.start("gimbal_bridge",cmd); event("bridge_start"); st.success("Bridge requested.")
            except Exception as e: st.error(str(e))
        if st.button("Stop Gimbal Bridge",use_container_width=True): pm.stop("gimbal_bridge"); event("bridge_stop")
    with c3:
        st.subheader("Camera stream")
        if st.button("Enable camera",use_container_width=True):
            if gz(f"gz topic -t {STREAM} -m gz.msgs.Boolean -p 'data: 1'"): event("camera_stream",enabled=True)
        if st.button("Disable camera",use_container_width=True):
            gz(f"gz topic -t {STREAM} -m gz.msgs.Boolean -p 'data: 0'"); event("camera_stream",enabled=False)
    st.subheader("System health")
    for label,ok in [("ROS runtime",ros.ready),("MAVROS",bool(data["connected"])),("SITL process",bool(running.get("sitl"))),("Gimbal bridge",bool(running.get("gimbal_bridge"))),("Camera topic",IMAGE in data["topics"]),("Tower detector",bool(running.get("tower_detector")))]:
        st.write(("🟢 " if ok else "⚪ ")+label)
    st.subheader("ROS topics"); st.code("\n".join(data["topics"][:100]) or "No topics discovered")
    st.subheader("Recent process log"); st.code("\n".join(pm.logs[-30:]) or "No process events")

elif page=="Tower Detection":
    st.header("Tower Detection & Thermal Diagnosis")
    t1,t2,t3=st.tabs(["ROS live detector","RGB file inference","Thermal diagnosis"])
    with t1:
        c=st.columns(3); conf=c[0].slider("Confidence",.05,.95,.35,.05); size=c[1].selectbox("Image size",[320,480,640,800,1024],2); allc=c[2].checkbox("Publish all classes",True)
        model=st.text_input("Required YOLO model path (.pt)"); classes=st.text_input("Enabled classes","Tower,Insulator")
        if st.button("Start tower detector",type="primary"):
            if not model.strip():
                st.error("Enter the absolute path to the YOLO .pt weights. No model weights are bundled in this branch.")
            else:
                args=f"confidence:={conf} image_size:={size} publish_all_classes:={'true' if allc else 'false'} "+shlex.quote(f"enabled_classes:={classes}")+" "+shlex.quote(f"model_path:={model.strip()}")
                try: pm.start("tower_detector",f"ros2 launch simtofly_yolo_tower tower_detector.launch.py {args}"); event("detector_start",confidence=conf,model=model); st.success("Detector requested.")
                except Exception as e: st.error(str(e))
        if st.button("Stop tower detector"): pm.stop("tower_detector"); event("detector_stop")
        st.write("Detector:", "RUNNING" if pm.running("tower_detector") else "STOPPED")
        if data["annotated"]: st.image(data["annotated"],caption="YOLO annotated RGB stream")
        elif data["image"]: st.image(data["image"],caption="Raw Gazebo RGB stream; waiting for detector output")
        else: st.info("Start simulation, bridge and camera stream for live frames.")
        if data["detections"]: st.json(data["detections"])
        snapshot_bytes=data["annotated"] or data["image"]
        if snapshot_bytes and st.button("Save current camera snapshot"):
            out=Path.home()/".ros/simtofly_dashboard/snapshots"
            out.mkdir(parents=True,exist_ok=True)
            target=out/(time.strftime("SIMTOFLY_%Y%m%d_%H%M%S")+".jpg")
            target.write_bytes(snapshot_bytes)
            event("camera_snapshot",path=str(target))
            st.success(f"Snapshot saved: {target}")
        st.caption("Launch defaults enable Tower and Insulator. Verify model metadata before enabling other classes.")
    with t2:
        image=st.file_uploader("RGB image",["png","jpg","jpeg"],key="rgb_image"); weights=st.file_uploader("Ultralytics model (.pt)",["pt"],key="rgb_weights"); confidence=st.slider("Confidence",.05,.95,.5,.05,key="rgb_conf")
        if image and weights and st.button("Run RGB inference"):
            try:
                import cv2,numpy as np
                from simtofly_thermal_diagnosis.detection.yolo_detector import YOLODetector
                with tempfile.NamedTemporaryFile(suffix=".pt") as f:
                    f.write(weights.getvalue()); f.flush(); det=YOLODetector(f.name,confidence)
                    bgr=cv2.imdecode(np.frombuffer(image.getvalue(),np.uint8),cv2.IMREAD_COLOR); annotated,items=det.detect(bgr)
                    st.image(annotated); st.json(items); event("offline_yolo",detections=items)
            except Exception as e: st.error(f"{type(e).__name__}: {e}")
        elif bool(image)!=bool(weights): st.info("Upload both image and model.")
    with t3:
        source=st.radio("Thermal input source",["Upload temperature_frame.npy","Live RGB + TC001 cameras"],horizontal=True)
        threshold=st.number_input("Hotspot threshold °C",28.0,step=.5); area=st.number_input("Minimum area pixels",1,10000,4); warn=st.number_input("Warning delta °C",5.0,step=.5); critical=st.number_input("Critical delta °C",10.0,step=.5)
        from simtofly_thermal_diagnosis.pipeline import ThermalDiagnosisPipeline
        from simtofly_thermal_diagnosis.processing.visualizer import render_thermal
        if source=="Upload temperature_frame.npy":
            f=st.file_uploader("Temperature matrix .npy (Celsius)",["npy"],key="thermal_npy")
            if f:
                try:
                    import numpy as np
                    from simtofly_thermal_diagnosis.interfaces.models import ThermalFrame
                    frame=ThermalFrame(np.load(io.BytesIO(f.getvalue()),allow_pickle=False),source=f.name,metadata={"unit":"degC"})
                    result=ThermalDiagnosisPipeline(threshold,area,warn,critical).process(frame)
                    st.image(render_thermal(frame.temperature_c,result.hotspots))
                    a,b,c=st.columns(3); a.metric("Maximum",f"{result.statistics['max_c']:.2f} °C"); b.metric("Mean",f"{result.statistics['mean_c']:.2f} °C"); c.metric("Hotspots",len(result.hotspots))
                    rows=[{"id":h.hotspot_id,"area_px":h.area_pixels,"max_C":d.max_temperature_c,"severity":d.severity,"delta_C":d.delta_temperature_c,"message":d.message} for h,d in zip(result.hotspots,result.diagnoses)]
                    st.dataframe(rows,use_container_width=True,hide_index=True); st.download_button("Download JSON report",json.dumps(rows,indent=2,default=str),file_name="thermal_diagnosis.json")
                except Exception as e: st.error(f"{type(e).__name__}: {e}")
            else: st.info("Upload the temperature_frame.npy matrix in Celsius.")
        else:
            st.caption("The two cameras are acquired sequentially and are not hardware-synchronized or geometrically registered.")
            rgb_device=st.text_input("RGB camera device","/dev/video2"); thermal_device=st.text_input("TC001 thermal device","/dev/video0")
            if "simtofly_live_pair" not in st.session_state: st.session_state.simtofly_live_pair=None
            a,b=st.columns(2)
            if a.button("Start live RGB + TC001"):
                try:
                    from simtofly_thermal_diagnosis.camera.live_camera_pair import LiveCameraPair
                    pair=LiveCameraPair(rgb_device=rgb_device,thermal_device=thermal_device,fps=15)
                    pair.open(); st.session_state.simtofly_live_pair=pair; st.success("Both camera devices opened.")
                except Exception as e: st.session_state.simtofly_live_pair=None; st.error(f"{type(e).__name__}: {e}")
            if b.button("Stop live cameras"):
                pair=st.session_state.simtofly_live_pair
                if pair is not None: pair.close()
                st.session_state.simtofly_live_pair=None
            if st.session_state.simtofly_live_pair is not None:
                @st.fragment(run_every="500ms")
                def live_thermal_panel():
                    pair=st.session_state.get("simtofly_live_pair")
                    if pair is None:
                        st.info("Live cameras stopped.")
                        return
                    try:
                        import cv2
                        from simtofly_thermal_diagnosis.pipeline import ThermalDiagnosisPipeline
                        rgb_bgr,decoded=pair.read()
                        frame=decoded.thermal_frame
                        result=ThermalDiagnosisPipeline(threshold,area,warn,critical).process(frame)
                        rgb=cv2.cvtColor(rgb_bgr,cv2.COLOR_BGR2RGB)
                        thermal_img=render_thermal(frame.temperature_c,result.hotspots)
                        left,right=st.columns(2)
                        with left: st.image(rgb,caption="RGB camera",use_container_width=True)
                        with right: st.image(thermal_img,caption="TC001 thermal view",use_container_width=True)
                        x,y,z=st.columns(3)
                        x.metric("Maximum",f"{result.statistics['max_c']:.2f} °C")
                        y.metric("Mean",f"{result.statistics['mean_c']:.2f} °C")
                        z.metric("Hotspots",len(result.hotspots))
                        rows=[{"id":h.hotspot_id,"area_px":h.area_pixels,"max_C":d.max_temperature_c,"severity":d.severity,"delta_C":d.delta_temperature_c,"message":d.message} for h,d in zip(result.hotspots,result.diagnoses)]
                        st.dataframe(rows,use_container_width=True,hide_index=True)
                    except Exception as e:
                        st.error(f"Live camera read/analysis failed: {type(e).__name__}: {e}")
                live_thermal_panel()

elif page=="Gimbal Control":
    st.header("Gimbal Control")
    for axis in ("roll","pitch","yaw"):
        value=st.slider(axis.title(),-180.0,180.0,0.0,.5,key="g_"+axis)
        a,b=st.columns(2)
        if a.button("Send "+axis,key="send_"+axis):
            try: ros.gimbal(axis,value); event("gimbal_command",axis=axis,degrees=value); st.success("Command sent.")
            except Exception as e: st.error(str(e))
        if b.button("Center "+axis,key="center_"+axis):
            try: ros.gimbal(axis,0); event("gimbal_center",axis=axis)
            except Exception as e: st.error(str(e))
    if st.button("Reset all axes",type="primary"):
        for axis in ("roll","pitch","yaw"): ros.gimbal(axis,0)
        event("gimbal_reset")
    st.subheader("Gazebo camera zoom")
    zoom=st.slider("Zoom factor",1.0,30.0,1.0,.1)
    zoom_step=st.slider("Zoom speed / step",.1,5.0,.5,.1)
    a,b,c=st.columns(3)
    if a.button("Zoom in"):
        value=min(30.0,zoom+zoom_step)
        if gz(f"gz topic -t {ZOOM} -m gz.msgs.Double -p 'data: {value}'"): event("zoom",value=value)
    if b.button("Zoom out"):
        value=max(1.0,zoom-zoom_step)
        if gz(f"gz topic -t {ZOOM} -m gz.msgs.Double -p 'data: {value}'"): event("zoom",value=value)
    if c.button("Reset zoom"):
        if gz(f"gz topic -t {ZOOM} -m gz.msgs.Double -p 'data: 1.0'"): event("zoom",value=1.0)
    st.subheader("Measured joint feedback"); st.json({name:{"radians":round(value,4),"degrees":round(math.degrees(value),2)} for name,value in data["joints"].items()} if data["joints"] else {"status":"No JointState received; command values are not measured feedback."})
    if data["image"]: st.image(data["image"],caption="Gimbal camera preview")

elif page=="Drone Control":
    st.header("Drone Control")
    st.warning("Use an appropriate ArduPilot mode (normally GUIDED) and confirm MAVROS is connected. No arm, takeoff or land commands are provided. Each click sends a bounded velocity pulse; the backend automatically publishes zero velocity within 0.75 seconds. This is not continuous hold-to-move.")
    a,b=st.columns(2); speed=a.slider("Translation speed m/s",.1,3.0,.5,.1); yaw=math.radians(b.slider("Yaw rate deg/s",5,90,20,5))
    actions=[("Forward",speed,0,0,0),("Backward",-speed,0,0,0),("Left",0,speed,0,0),("Right",0,-speed,0,0),("Up",0,0,speed,0),("Down",0,0,-speed,0),("Yaw left",0,0,0,yaw),("Yaw right",0,0,0,-yaw)]
    cols=st.columns(4)
    for i,(label,x,y,z,w) in enumerate(actions):
        if cols[i%4].button(label,use_container_width=True):
            try: ros.pulse(x,y,z,w); event("velocity_pulse",direction=label); st.toast("Bounded pulse sent.")
            except Exception as e: st.error(str(e))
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
