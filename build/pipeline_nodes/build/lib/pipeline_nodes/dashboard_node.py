#!/usr/bin/env python3
"""
dashboard_node.py — Full dashboard with:
  - MJPEG composite stream
  - YOLO detection stream (RGB with boxes drawn)
  - Depth colourmap stream
  - Three.js 3D point cloud viewer
  - Node health panel
  - GPS track on Leaflet map
  - Capture START/STOP control
"""
import rclpy, json, threading, time, math
from rclpy.node import Node
from std_msgs.msg import Bool, String
from vision_msgs.msg import Detection2DArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, Image, PointCloud2
from cv_bridge import CvBridge
from flask import Flask, jsonify, render_template_string, Response, send_file
import cv2, numpy as np, struct, json as _json
from pathlib import Path

app   = Flask(__name__)
_node = None

DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<title>Photogrammetry Pipeline</title>
<link rel="stylesheet"
  href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css"/>
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
<script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{background:#0B2545;color:#E0E0E0;font-family:'Segoe UI',Arial,sans-serif;
     overflow:hidden;height:100vh}
.header{background:#0a1a35;border-bottom:2px solid #00D4FF;padding:10px 16px;
        display:flex;align-items:center;justify-content:space-between;height:48px}
.header h1{color:#00D4FF;font-size:1.0em;font-weight:600}
.pill{padding:3px 12px;border-radius:20px;font-size:0.8em;font-weight:bold}
.pill-on{background:#1A6B3C;color:#90EE90}
.pill-off{background:#5C2020;color:#FFB3B3}
.main{display:grid;grid-template-columns:280px 1fr 1fr;
      grid-template-rows:1fr 1fr;gap:8px;padding:8px;
      height:calc(100vh - 48px)}
.panel{background:#112244;border:1px solid #1E3A5F;border-radius:6px;
       padding:10px;overflow:hidden;display:flex;flex-direction:column}
.panel h3{color:#00D4FF;font-size:0.75em;text-transform:uppercase;
          letter-spacing:1px;margin-bottom:8px;border-bottom:1px solid #1E3A5F;
          padding-bottom:5px;flex-shrink:0}
.sidebar{grid-row:1/3;display:flex;flex-direction:column;gap:8px;overflow-y:auto}
.btn-row{display:flex;gap:6px;margin-bottom:8px}
.btn{flex:1;padding:8px;border:none;border-radius:5px;font-size:0.85em;
     font-weight:bold;cursor:pointer}
.btn-start{background:#1A6B3C;color:#fff}
.btn-stop{background:#8B1A1A;color:#fff}
.stats{display:grid;grid-template-columns:1fr 1fr;gap:5px;margin-bottom:8px}
.stat{background:#0B2545;border-radius:4px;padding:6px;text-align:center}
.stat-v{font-size:1.2em;font-weight:bold;color:#00D4FF}
.stat-l{font-size:0.65em;color:#7A9BBF;text-transform:uppercase}
.node-list{display:flex;flex-direction:column;gap:3px}
.nrow{display:flex;align-items:center;justify-content:space-between;
      background:#0B2545;border-radius:4px;padding:4px 8px;font-size:0.75em}
.nname{color:#B0C8E0}
.ndot{width:8px;height:8px;border-radius:50%;flex-shrink:0}
.dg{background:#2ECC71;box-shadow:0 0 5px #2ECC71}
.dr{background:#E74C3C}
.dgr{background:#555}
.ndet{color:#7A9BBF;font-size:0.85em}
.gps{background:#0B2545;border-radius:4px;padding:6px;font-size:0.75em;
     color:#7A9BBF;line-height:1.7}
.gps span{color:#00D4FF}
/* Streams */
.stream-img{width:100%;flex:1;object-fit:contain;background:#000;
            border-radius:4px;min-height:0}
/* Map */
#map{flex:1;border-radius:4px;min-height:0}
/* Three.js canvas */
#pc-canvas{flex:1;border-radius:4px;background:#050f1a;min-height:0;
           display:block;width:100%}
.pc-info{font-size:0.7em;color:#7A9BBF;text-align:center;margin-top:4px;flex-shrink:0}
</style>
</head>
<body>

<div class="header">
  <h1>&#9992; Jetson Orin Nano — Photogrammetry Pipeline</h1>
  <span class="pill" id="hpill">Loading...</span>
</div>

<div class="main">

  <!-- ── Sidebar ── -->
  <div class="sidebar">

    <!-- Capture control -->
    <div class="panel" style="flex-shrink:0">
      <h3>Capture Control</h3>
      <div class="btn-row">
        <button class="btn btn-start" onclick="cap(true)">&#9654; START</button>
        <button class="btn btn-stop"  onclick="cap(false)">&#9646; STOP</button>
      </div>
      <div class="stats">
        <div class="stat">
          <div class="stat-v" id="s-frames">—</div>
          <div class="stat-l">Frames</div>
        </div>
        <div class="stat">
          <div class="stat-v" id="s-qc">—</div>
          <div class="stat-l">QC Pass</div>
        </div>
        <div class="stat">
          <div class="stat-v" id="s-clean">—</div>
          <div class="stat-l">Clean</div>
        </div>
        <div class="stat">
          <div class="stat-v" id="s-dets">—</div>
          <div class="stat-l">Detections</div>
        </div>
        <div class="stat">
          <div class="stat-v" id="s-pts">—</div>
          <div class="stat-l">3D Points</div>
        </div>
        <div class="stat">
          <div class="stat-v" id="s-depth">—</div>
          <div class="stat-l">Depth ms</div>
        </div>
      </div>
    </div>

    <!-- Node health -->
    <div class="panel" style="flex-shrink:0">
      <h3>Node Health</h3>
      <div class="node-list" id="nlist">
        <div class="nrow"><span class="nname">Loading...</span></div>
      </div>
    </div>

    <!-- GPS -->
    <div class="panel" style="flex-shrink:0">
      <h3>GPS / VIO Position</h3>
      <div class="gps">
        Lat: <span id="g-lat">—</span><br>
        Lon: <span id="g-lon">—</span><br>
        Alt: <span id="g-alt">—</span> m<br>
        VIO: <span id="g-vio">—</span>
      </div>
    </div>

  </div>

  <!-- ── Composite stream ── -->
  <div class="panel">
    <h3>Live Composite Stream</h3>
    <img class="stream-img" src="/stream/mjpeg"
         onerror="this.style.opacity=0.3" alt="composite"/>
  </div>

  <!-- ── YOLO detection stream ── -->
  <div class="panel">
    <h3>YOLO Detections</h3>
    <img class="stream-img" src="/stream/yolo"
         onerror="this.style.opacity=0.3" alt="yolo"/>
  </div>

  <!-- ── Depth stream ── -->
  <div class="panel">
    <h3>Depth Map (Depth Anything V2)</h3>
    <img class="stream-img" src="/stream/depth"
         onerror="this.style.opacity=0.3" alt="depth"/>
  </div>

  <!-- ── Point cloud viewer ── -->
  <div class="panel">
    <h3>Live 3D Point Cloud</h3>
    <canvas id="pc-canvas"></canvas>
    <div class="pc-info" id="pc-info">Waiting for depth frames...</div>
  </div>

  <!-- ── GPS Map ── -->
  <div class="panel">
    <h3>GPS Track</h3>
    <div id="map"></div>
  </div>

</div>

<script>
// ── Capture ────────────────────────────────────────────────────
function cap(en) {
  fetch(en ? '/api/capture/start' : '/api/capture/stop', {method:'POST'})
    .then(() => update());
}

// ── Map ────────────────────────────────────────────────────────
const map = L.map('map', {center:[20.59,78.96], zoom:15});
L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png',
  {attribution:'© OSM', maxZoom:22}).addTo(map);
const track = L.polyline([], {color:'#00D4FF', weight:2}).addTo(map);
const pts   = [];
let marker  = null;

// ── Three.js point cloud ───────────────────────────────────────
const canvas   = document.getElementById('pc-canvas');
const renderer = new THREE.WebGLRenderer({canvas, antialias:true, alpha:true});
renderer.setClearColor(0x050f1a, 1);
const scene    = new THREE.Scene();
const camera3d = new THREE.PerspectiveCamera(60, 1, 0.01, 1000);
camera3d.position.set(0, 0, 3);

// Orbit controls via mouse
let isDragging=false, lastX=0, lastY=0, rotX=0, rotY=0, zoom=2;
canvas.addEventListener('mousedown', e=>{isDragging=true;lastX=e.clientX;lastY=e.clientY});
canvas.addEventListener('mouseup',   ()=>isDragging=false);
canvas.addEventListener('mousemove', e=>{
  if(!isDragging) return;
  rotY += (e.clientX-lastX)*0.01;
  rotX += (e.clientY-lastY)*0.01;
  lastX=e.clientX; lastY=e.clientY;
});
canvas.addEventListener('wheel', e=>{zoom=Math.max(0.5,Math.min(10,zoom+e.deltaY*0.005))});

let pcMesh = null;

function updatePointCloud(data) {
  if (!data || !data.points || data.points.length === 0) return;

  const n      = data.points.length;
  const geom   = new THREE.BufferGeometry();
  const posArr = new Float32Array(n * 3);
  const colArr = new Float32Array(n * 3);

  for (let i=0; i<n; i++) {
    posArr[i*3]   = data.points[i][0];
    posArr[i*3+1] = data.points[i][1];
    posArr[i*3+2] = data.points[i][2];
    colArr[i*3]   = (data.colors[i][0]||128) / 255;
    colArr[i*3+1] = (data.colors[i][1]||128) / 255;
    colArr[i*3+2] = (data.colors[i][2]||128) / 255;
  }

  geom.setAttribute('position', new THREE.BufferAttribute(posArr, 3));
  geom.setAttribute('color',    new THREE.BufferAttribute(colArr, 3));

  if (pcMesh) scene.remove(pcMesh);
  pcMesh = new THREE.Points(geom,
    new THREE.PointsMaterial({size:0.02, vertexColors:true}));
  scene.add(pcMesh);

  document.getElementById('pc-info').textContent =
    `${data.count} points displayed (${data.total} total, frame ${data.frame})`;
}

function animatePC() {
  requestAnimationFrame(animatePC);
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
  if (renderer.domElement.width !== w || renderer.domElement.height !== h) {
    renderer.setSize(w, h, false);
    camera3d.aspect = w / h;
    camera3d.updateProjectionMatrix();
  }
  camera3d.position.set(
    zoom * Math.sin(rotY) * Math.cos(rotX),
    zoom * Math.sin(rotX),
    zoom * Math.cos(rotY) * Math.cos(rotX));
  camera3d.lookAt(0, 0, 0);
  renderer.render(scene, camera3d);
}
animatePC();

// ── Status update ──────────────────────────────────────────────
const NODES = ['capture','qc','thermal','gps','yolo',
               'depth','compositor','pointcloud','odm','power'];

function update() {
  fetch('/api/status').then(r=>r.json()).then(d=>{
    // Pill
    const p = document.getElementById('hpill');
    p.textContent = d.capturing ? '● CAPTURING' : '● PAUSED';
    p.className   = 'pill ' + (d.capturing ? 'pill-on' : 'pill-off');

    // Stats
    const n  = d.nodes||{};
    const cn = n.capture_node||{};
    const qn = n.qc_node||{};
    const yn = n.yolo_node||{};
    const dn = n.depth_node||{};
    const pn = n.pointcloud_node||{};
    document.getElementById('s-frames').textContent = cn.frames||'—';
    document.getElementById('s-qc').textContent =
      qn.pass_rate_pct!=null ? qn.pass_rate_pct+'%' : '—';
    document.getElementById('s-clean').textContent = qn.passed||'—';
    document.getElementById('s-dets').textContent  = d.detections||0;
    document.getElementById('s-pts').textContent   =
      pn.total_points!=null ? pn.total_points : '—';
    document.getElementById('s-depth').textContent =
      dn.inference_ms!=null ? dn.inference_ms : '—';

    // Node health
    const list = document.getElementById('nlist');
    list.innerHTML = '';
    NODES.forEach(name => {
      const key  = name+'_node';
      const info = n[key];
      const ok   = info != null;
      let det = '';
      if (name==='capture' && info) det = info.frames+' frames';
      if (name==='qc'      && info) det = info.pass_rate_pct+'%';
      if (name==='yolo'    && info) det = (info.moving?'⚠ ':'')+(info.detections||0)+' det';
      if (name==='depth'   && info) det = info.inference_ms+'ms';
      if (name==='pointcloud'&&info)det = info.total_points+' pts';
      const row = document.createElement('div');
      row.className = 'nrow';
      row.innerHTML = `<span class="nname">${name}</span>
                       <span class="ndet">${det}</span>
                       <div class="ndot ${ok?'dg':'dgr'}"></div>`;
      list.appendChild(row);
    });

    // GPS
    const g = d.last_gps||{};
    if (g.lat) {
      document.getElementById('g-lat').textContent = g.lat.toFixed(6);
      document.getElementById('g-lon').textContent = g.lon.toFixed(6);
      document.getElementById('g-alt').textContent = g.alt.toFixed(1);
      const ll = [g.lat, g.lon];
      pts.push(ll);
      track.setLatLngs(pts);
      if (!marker) {
        marker = L.circleMarker(ll,
          {radius:7,color:'#00D4FF',fillColor:'#00D4FF',fillOpacity:0.9}
        ).addTo(map);
        map.setView(ll, 18);
      } else {
        marker.setLatLng(ll);
      }
    }
    if (d.pose) {
      const p = d.pose;
      document.getElementById('g-vio').textContent =
        `x=${p.x} y=${p.y} z=${p.z}`;
    }
  }).catch(()=>{});

  // Point cloud — update less frequently
  fetch('/api/pointcloud').then(r=>r.json())
    .then(updatePointCloud).catch(()=>{});
}

update();
setInterval(update, 2000);
setInterval(() => {
  fetch('/api/pointcloud').then(r=>r.json())
    .then(updatePointCloud).catch(()=>{});
}, 5000);
</script>
</body>
</html>
"""

# ── Flask routes ─────────────────────────────────────────────────────────────

@app.route('/')
def index():
    return render_template_string(DASHBOARD_HTML)

@app.route('/api/status')
def api_status():
    return jsonify(_node.state)

@app.route('/api/capture/start', methods=['POST'])
def cap_start():
    _node.trigger(True)
    return jsonify({'ok': True})

@app.route('/api/capture/stop', methods=['POST'])
def cap_stop():
    _node.trigger(False)
    return jsonify({'ok': True})

@app.route('/api/pointcloud')
def api_pointcloud():
    if _node and _node.oak_pc_json:
        return _json.dumps(_node.oak_pc_json), 200,             {'Content-Type':'application/json'}
    # Fallback to file
    pc_path = Path('/data/latest_pointcloud.json')
    if pc_path.exists():
        return pc_path.read_text(), 200, {'Content-Type':'application/json'}
    return jsonify({'points':[],'colors':[],'count':0,'total':0,'frame':0})

def _mjpeg_stream(frame_fn, fps=1):
    """Generic MJPEG stream generator."""
    def generate():
        while True:
            frame = frame_fn()
            if frame is not None:
                _, buf = cv2.imencode('.jpg', frame,
                    [cv2.IMWRITE_JPEG_QUALITY, 75])
                yield (b'--frame\r\n'
                       b'Content-Type: image/jpeg\r\n\r\n'
                       + buf.tobytes() + b'\r\n')
            time.sleep(1.0 / fps)
    return Response(generate(),
        mimetype='multipart/x-mixed-replace; boundary=frame')

@app.route('/stream/mjpeg')
def stream_composite():
    return _mjpeg_stream(lambda: _node.latest_composite)

@app.route('/stream/yolo')
def stream_yolo():
    return _mjpeg_stream(lambda: _node.latest_yolo_frame)

@app.route('/stream/depth')
def stream_depth():
    return _mjpeg_stream(lambda: _node.latest_depth_frame)

@app.route('/stream/oak/rgb')
def stream_oak_rgb():
    return _mjpeg_stream(lambda: _node.latest_oak_rgb)

@app.route('/stream/oak/depth')
def stream_oak_depth():
    return _mjpeg_stream(lambda: _node.latest_oak_depth)

# ── ROS2 Node ─────────────────────────────────────────────────────────────────

class DashboardNode(Node):
    def __init__(self):
        super().__init__('dashboard_node')
        self.declare_parameter('port', 8080)
        self.port   = self.get_parameter('port').value
        self.bridge = CvBridge()

        self.state = {
            'capturing':     False,
            'nodes':         {},
            'pose':          None,
            'detections':    0,
            'last_gps':      {},
            'running_nodes': [],
        }

        # Latest frames for MJPEG streams
        self.latest_composite   = None
        self.latest_yolo_frame  = None
        self.latest_depth_frame = None
        self.latest_oak_rgb     = None
        self.latest_oak_depth   = None
        self.oak_pc_json        = None

        # Latest detections for drawing boxes
        self.latest_dets = []
        self.latest_rgb  = None

        # Publishers
        self.pub_trig = self.create_publisher(Bool, '/capture/trigger', 10)

        # Subscribers
        self.create_subscription(
            String,          '/pipeline/status',   self._on_status,    10)
        self.create_subscription(
            Odometry,        '/odometry',           self._on_pose,      10)
        self.create_subscription(
            Detection2DArray,'/detections/rgb',     self._on_dets,      10)
        self.create_subscription(
            NavSatFix,       '/gopro/gps',          self._on_gps,       10)
        self.create_subscription(
            Image,           '/stream/composite',   self._on_composite, 5)
        self.create_subscription(
            Image,           '/depth/colourmap',    self._on_depth_col, 10)
        self.create_subscription(
            Image,           '/camera/rgb/geotagged',self._on_rgb,      10)
        self.create_subscription(
            Image,           '/oak/rgb',             self._on_oak_rgb,  10)
        self.create_subscription(
            Image,           '/oak/depth_colour',    self._on_oak_depth,  10)
        self.create_subscription(
            PointCloud2,     '/oak/points',          self._on_oak_points, 5)

        # Timer to draw YOLO boxes on latest RGB
        self.create_timer(2.0, self._draw_yolo)
        self.create_timer(5.0, self._check_nodes)

        # Start Flask
        threading.Thread(
            target=lambda: app.run(
                host='0.0.0.0', port=self.port,
                debug=False, use_reloader=False),
            daemon=True).start()

        self.get_logger().info(f'Dashboard: http://0.0.0.0:{self.port}')

    def _on_status(self, msg):
        try:
            d  = json.loads(msg.data)
            nd = d.get('node', '')
            self.state['nodes'][nd] = d
            if nd == 'capture_node':
                self.state['capturing'] = d.get('capturing', False)
        except:
            pass

    def _on_pose(self, msg):
        p = msg.pose.pose.position
        self.state['pose'] = {
            'x': round(p.x,2), 'y': round(p.y,2), 'z': round(p.z,2)}

    def _on_dets(self, msg):
        self.state['detections'] = len(msg.detections)
        self.latest_dets = msg.detections

    def _on_gps(self, msg):
        if msg.latitude != 0.0:
            self.state['last_gps'] = {
                'lat': round(msg.latitude,  6),
                'lon': round(msg.longitude, 6),
                'alt': round(msg.altitude,  1),
            }

    def _on_composite(self, msg):
        try:
            self.latest_composite = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except:
            pass

    def _on_depth_col(self, msg):
        try:
            self.latest_depth_frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except:
            pass

    def _on_rgb(self, msg):
        try:
            self.latest_rgb = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except:
            pass

    def _on_oak_points(self, msg):
        try:
            # Convert PointCloud2 to Three.js JSON
            n = msg.width
            if n == 0:
                return
            # Downsample to max 5000 points for browser
            step  = max(1, n // 5000)
            pts   = []
            cols  = []
            ps    = msg.point_step
            data  = msg.data
            for i in range(0, n, step):
                off = i * ps
                x, y, z = struct.unpack_from('fff', data, off)
                r = data[off+12]
                g = data[off+13]
                b = data[off+14]
                if abs(x)<50 and abs(y)<50 and 0<z<20:
                    pts.append([round(float(x),3),
                                round(float(y),3),
                                round(float(z),3)])
                    cols.append([int(r),int(g),int(b)])
            # Normalise for Three.js
            if pts:
                import numpy as _np
                arr = _np.array(pts)
                centre = arr.mean(axis=0)
                arr   -= centre
                scale  = _np.abs(arr).max()
                if scale > 0:
                    arr /= scale
                self.oak_pc_json = {
                    'points': arr.tolist(),
                    'colors': cols[:len(arr)],
                    'count':  len(arr),
                    'total':  n,
                    'frame':  getattr(self,'_oak_frame',0)+1,
                }
                self._oak_frame = self.oak_pc_json['frame']
        except Exception as e:
            self.get_logger().warn(f'PC convert error: {e}')

    def _on_oak_rgb(self, msg):
        try:
            self.latest_oak_rgb = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except: pass

    def _on_oak_depth(self, msg):
        try:
            self.latest_oak_depth = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except: pass

    def _draw_yolo(self):
        """Draw YOLO bounding boxes on latest RGB frame."""
        if self.latest_rgb is None:
            return
        frame = self.latest_rgb.copy()
        h, w  = frame.shape[:2]

        for d in self.latest_dets:
            cx = int(d.bbox.center.position.x)
            cy = int(d.bbox.center.position.y)
            bw = int(d.bbox.size_x / 2)
            bh = int(d.bbox.size_y / 2)
            cv2.rectangle(frame,
                (max(0,cx-bw), max(0,cy-bh)),
                (min(w,cx+bw), min(h,cy+bh)),
                (0, 0, 255), 3)

        # Label count
        cv2.putText(frame,
            f'{len(self.latest_dets)} detections  {time.strftime("%H:%M:%S")}',
            (10, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0,255,0), 2)

        self.latest_yolo_frame = frame

    def _check_nodes(self):
        self.state['running_nodes'] = list(self.state['nodes'].keys())

    def trigger(self, en: bool):
        self.pub_trig.publish(Bool(data=en))
        self.state['capturing'] = en

def main(args=None):
    global _node
    rclpy.init(args=args)
    _node = DashboardNode()
    rclpy.spin(_node)
    rclpy.shutdown()

if __name__ == '__main__': main()
