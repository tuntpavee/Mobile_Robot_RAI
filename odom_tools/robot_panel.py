#!/usr/bin/env python3
"""iRED competition control panel: a web page served BY THE ROBOT (standard library only).
Open http://<robot-ip>:8000 from a laptop/phone on the same network.

Live (ROS, panel_ros.py): map with the robot pose, lidar scan and wall match, click-and-drag to set the
pose, camera view, hold-to-move teleop (lidar-guarded, clamped, zero 0.3 s after release).
Buttons: bringup start/stop, Nav2 start, RefBox link start/stop (+ referee broker IP), localize at home,
RTH check, record home, RTH, Mission 1, Mission 2, STOP, Reset. One task at a time; motion buttons ask for
confirmation; STOP interrupts the task (SIGINT -> its own cancel + zero /cmd_vel), then zeroes /cmd_vel again.
Optional PIN: ~/odom_tools/panel_config.json {"pin": "1234"}.
  robot_panel.py [--port 8000]       (or: panel.sh start|stop|status)
"""
import argparse
import json
import math
import os
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HOME = os.path.expanduser('~/odom_tools')
LOGS = os.path.join(HOME, 'panel_logs')
MAP = '/home/ired/maps/ilc_field_20261113_walls.yaml'
ENV = 'source /opt/ros/jazzy/setup.bash && source ~/ired_ws/install/setup.bash && export ROS_DOMAIN_ID=101 && cd ~/odom_tools && '
PANEL_CFG = os.path.join(HOME, 'panel_config.json')
REFBOX_CFG = os.path.join(HOME, 'refbox_config.json')
LAYOUT = os.path.join(HOME, 'test_layout.json')     # boxes to place for a test: [{"name","zone","rotation"}]


def parse_layout(text):
    """'BS C_Z45 0, CS1 C_Z12 270' -> [{'name': 'C-BS', 'zone': 'C_Z45', 'rotation': 0}, ...]"""
    out = []
    for part in text.replace(';', ',').split(','):
        w = part.split()
        if not w:
            continue
        if len(w) != 3:
            raise ValueError(f'"{part.strip()}": need NAME ZONE ROTATION')
        name, zone, rot = w[0].upper(), w[1].upper(), int(w[2])
        name = name if name.startswith(('C-', 'M-')) else 'C-' + name
        zone = zone if zone.startswith(('C_', 'M_')) else 'C_' + zone
        if not (len(zone) == 5 and zone[3] in '12345' and zone[4] in '12345') or rot % 45 or not 0 <= rot < 360:
            raise ValueError(f'"{part.strip()}": zone like C_Z45, rotation 0..315 in 45 deg steps')
        out.append({'name': name, 'zone': zone, 'rotation': rot})
    return out


def latest_found(max_age=6 * 3600):
    """Boxes in the newest Mission 2 report (field position + rotation), if recent."""
    import glob
    fs = sorted(glob.glob(os.path.join(HOME, 'explore_report_*.json')), key=os.path.getmtime)
    if not fs or time.time() - os.path.getmtime(fs[-1]) > max_age:
        return []
    try:
        rep = json.load(open(fs[-1])).get('report', {})
    except Exception:
        return []
    return [{'name': v.get('type', k), 'zone': v.get('zone'), 'rotation': v.get('rotation_deg'), 'field': v.get('field'),
             'time': time.strftime('%H:%M', time.localtime(os.path.getmtime(fs[-1])))}
            for k, v in rep.items() if v.get('found') and v.get('confirmed') and v.get('field')]

# name: (label, command, moves_robot)
TASKS = {
    'bringup_start': ('Bringup start', './bringup.sh start && sleep 12 && ./bringup.sh status | head -5', False),
    'bringup_stop': ('Bringup stop', './bringup.sh stop', False),
    'nav_start': ('Nav2 start / restart', f'bash nav_restart.sh {MAP}', False),
    'localize_home': ('Localize at home', 'python3 -u localize_home.py', False),
    'check': ('RTH check', 'python3 -u rth.py check', False),
    'record_home': ('Record home here', 'python3 -u rth.py record', False),
    'rth': ('Return to home', 'python3 -u rth.py go', True),
    'mission1': ('Mission 1 (navigation)', 'python3 -u mission1_refbox.py run', True),
    'mission2': ('Mission 2 (exploration)', 'python3 -u explore_mps.py run --refbox', True),
    'refine': ('Refine pose (scan match)', 'python3 -u refine_pose.py --publish && sleep 2 && python3 -u scan_match_check.py | grep -E "wall|pose"', False),
    'reset': ('Reset (zero + clear costmaps)', 'python3 -u -c "from rth import clear_costmaps; clear_costmaps()"', False),
}
# tasks that need the robot localized on the map: refused (with the reason) until Bringup and Nav2 run
NEEDS_NAV = {'refine', 'localize_home', 'check', 'record_home', 'rth', 'mission1', 'mission2', 'reset'}
DAEMONS = {'link': ('RefBox link', 'python3 -u refbox_link.py')}
ZERO = ENV + 'timeout 4 ros2 topic pub --times 5 -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{}" >/dev/null 2>&1'


class Manager:
    def __init__(self):
        os.makedirs(LOGS, exist_ok=True)
        self.lock = threading.Lock()
        self.task = None          # dict(name, proc, log, start)
        self.last = None          # dict(name, log, rc, end)
        self.daemons = {}         # name -> dict(proc, log, start)
        self.ros = None           # panel_ros.PanelRos (live view, teleop), None without ROS
        self.cam = None           # panel_ros.Camera

    def _spawn(self, cmd, tag):
        log = os.path.join(LOGS, time.strftime(f'{tag}_%Y%m%d_%H%M%S.log'))
        f = open(log, 'w')
        p = subprocess.Popen(['bash', '-c', ENV + cmd], stdout=f, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                             start_new_session=True)
        return p, log

    def busy(self):
        if self.task and self.task['proc'].poll() is not None:
            t = self.task
            self.last = {'name': t['name'], 'log': t['log'], 'rc': t['proc'].returncode, 'end': time.time()}
            self.task = None
        return self.task is not None

    def run(self, name):
        with self.lock:
            if name not in TASKS:
                return False, 'unknown task'
            if self.busy():
                return False, f'busy: {self.task["name"]} is running (STOP it first)'
            if name in NEEDS_NAV:
                procs = subprocess.run(['ps', '-eo', 'args'], capture_output=True, text=True).stdout
                missing = [n for n, ok in (('Bringup', 'robot_localization/ekf_node' in procs),
                                           ('Nav2', 'nav2_container' in procs or 'bt_navigator' in procs)) if not ok]
                if missing:
                    return False, (f'NOT STARTED: {" and ".join(missing)} not running. Press Bringup start, '
                                   'then Nav2 start, then Localize at home (robot at home).')
            if self.ros:
                self.ros.halt()                 # no teleop under a task
            if self.cam:
                self.cam.release_now()          # Mission 2's detector needs the camera device
            p, log = self._spawn(TASKS[name][1], name)
            self.task = {'name': name, 'proc': p, 'log': log, 'start': time.time()}
            return True, f'started {TASKS[name][0]}'

    def stop(self):
        with self.lock:
            msg = 'nothing running'
            if self.busy():
                pg = self.task['proc'].pid
                try:
                    os.killpg(pg, signal.SIGINT)
                except ProcessLookupError:
                    pass
                for _ in range(30):
                    if self.task['proc'].poll() is not None:
                        break
                    time.sleep(0.2)
                if self.task['proc'].poll() is None:
                    try:
                        os.killpg(pg, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
                msg = f'stopped {self.task["name"]}'
                self.busy()
        if self.ros:
            self.ros.halt()
        subprocess.Popen(['bash', '-c', ZERO], start_new_session=True)
        return True, msg + '; /cmd_vel zeroed'

    def daemon(self, name, on):
        with self.lock:
            d = self.daemons.get(name)
            alive = d and d['proc'].poll() is None
            if on and not alive:
                p, log = self._spawn(DAEMONS[name][1], name)
                self.daemons[name] = {'proc': p, 'log': log, 'start': time.time()}
                return True, f'{DAEMONS[name][0]} started'
            if not on and alive:
                os.killpg(d['proc'].pid, signal.SIGINT)
                return True, f'{DAEMONS[name][0]} stopped'
            return True, f'{DAEMONS[name][0]} already {"running" if alive else "stopped"}'

    def status(self):
        with self.lock:
            self.busy()
            t, last = self.task, self.last
            ds = {n: (d['proc'].poll() is None) for n, d in self.daemons.items()}
        tail = lambda f, n=40: open(f).read().splitlines()[-n:] if f and os.path.exists(f) else []
        procs = subprocess.run(['ps', '-eo', 'args'], capture_output=True, text=True).stdout
        st = {}
        try:
            st = json.load(open(os.path.join(HOME, 'refbox_state.json')))
        except Exception:
            pass
        cfg = json.load(open(REFBOX_CFG)) if os.path.exists(REFBOX_CFG) else {}
        return {
            'time': time.strftime('%H:%M:%S'),
            'bringup': 'robot_localization/ekf_node' in procs,
            'nav2': 'nav2_container' in procs or 'bt_navigator' in procs,
            'link': ds.get('link', False),
            'task': {'name': t['name'], 'label': TASKS[t['name']][0], 'secs': int(time.time() - t['start']),
                     'log': tail(t['log'])} if t else None,
            'last': {'name': last['name'], 'label': TASKS[last['name']][0], 'rc': last['rc'],
                     'log': tail(last['log'])} if last else None,
            'refbox': st, 'refbox_cfg': cfg,
            'layout': json.load(open(LAYOUT)) if os.path.exists(LAYOUT) else [],
            'found': latest_found(),
            'link_log': tail(self.daemons['link']['log'], 6) if 'link' in self.daemons else [],
        }


PAGE = r'''<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>iRED panel</title><style>
:root{--bg:#f6f6f4;--card:#fff;--tx:#222;--mut:#666;--bd:#ddd;--ok:#1d9e75;--bad:#c33;--warn:#ba7517;--acc:#185fa5}
@media (prefers-color-scheme:dark){:root{--bg:#1b1b1a;--card:#262624;--tx:#eee;--mut:#aaa;--bd:#444}}
body{margin:0;font:15px system-ui,sans-serif;background:var(--bg);color:var(--tx)}
main{max-width:960px;margin:auto;padding:12px 16px}h1{font-size:20px;margin:6px 0 12px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:12px}
.card{background:var(--card);border:1px solid var(--bd);border-radius:12px;padding:12px}
.card h2{font-size:15px;margin:0 0 8px;color:var(--mut);font-weight:500}
button{font:inherit;padding:10px 12px;margin:4px 4px 4px 0;border-radius:8px;border:1px solid var(--bd);background:var(--card);color:var(--tx);cursor:pointer}
button.move{border-color:var(--warn)}button.go{background:var(--acc);color:#fff;border-color:var(--acc)}
#stop{width:100%;padding:18px;font-size:22px;background:var(--bad);color:#fff;border:none;margin:0 0 12px}
.dot{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:6px;background:var(--bad)}.on{background:var(--ok)}
pre{white-space:pre-wrap;font:12px ui-monospace,monospace;background:var(--bg);padding:8px;border-radius:8px;max-height:320px;overflow:auto;margin:6px 0 0}
input{font:inherit;padding:8px;border:1px solid var(--bd);border-radius:8px;width:150px;background:var(--card);color:var(--tx)}
.kv{display:grid;grid-template-columns:auto 1fr;gap:2px 10px}.mut{color:var(--mut)}#msg{min-height:20px;color:var(--acc)}
</style></head><body><main>
<h1>iRED control panel <span class="mut" id="clock"></span></h1>
<button id="stop" onclick="act('stop')">STOP</button><div id="msg"></div>
<div class="grid">
<div class="card"><h2>System</h2><div id="sys"></div>
<button onclick="act('bringup_start')">Bringup start</button><button onclick="act('bringup_stop')">Bringup stop</button>
<button onclick="act('nav_start')">Nav2 start</button>
<div style="margin-top:8px">RefBox broker <input id="broker" placeholder="referee IP"> <button onclick="saveCfg()">Save</button></div>
<div class="mut" style="font-size:13px">topic IP <input id="tip" placeholder="auto" style="width:110px"></div>
<button onclick="act('link_on')">Link start</button><button onclick="act('link_off')">Link stop</button></div>
<div class="card"><h2>Localize and home</h2>
<button onclick="act('localize_home')">Localize at home</button><button onclick="act('check')">RTH check</button>
<button onclick="act('record_home',1)">Record home here</button><br>
<button class="move" onclick="act('rth',2)">Return to home</button>
<button onclick="act('reset')">Reset</button></div>
<div class="card"><h2>Missions</h2>
<button class="move go" onclick="act('mission1',2)">Mission 1 · navigation</button>
<button class="move go" onclick="act('mission2',2)">Mission 2 · exploration</button>
<div class="mut" style="font-size:13px;margin-top:6px">Both wait at home for PRODUCTION, pass C_Z32, then return home.</div></div>
<div class="card"><h2>RefBox</h2><div id="rb" class="kv"></div><pre id="linklog"></pre></div>
</div>
<div class="grid" style="margin-top:12px;grid-template-columns:repeat(auto-fit,minmax(340px,1fr))">
<div class="card"><h2>Map · robot position</h2>
<div class="kv" id="pos"></div>
<canvas id="map" style="width:100%;aspect-ratio:1;border-radius:8px;background:var(--bg);touch-action:none"></canvas>
<button id="setposeBtn" onclick="toggleSetPose()">Set pose on map</button><button onclick="act('refine')">Refine pose</button>
<button id="zoomBtn" onclick="toggleZoom()">Whole map</button>
<div style="margin-top:6px">Test boxes <input id="layout" placeholder="BS C_Z45 0, CS1 C_Z12 270" style="width:220px">
<button onclick="saveLayout()">Show</button></div>
<div class="mut" style="font-size:13px">Map: teal = Mission 1 zones still to visit, grey ✓ = reached. Boxes: blue edge = input side
(tag 122 BS / 102 CS1), orange = output. Solid purple = place here (test layout, or RefBox truth in PRODUCTION);
dashed = what the robot reported.</div>
<div class="mut" style="font-size:13px">Red = lidar now. When localized the red points sit on the walls. Set pose: click where the robot
stands and drag toward its front, then Refine pose.</div></div>
<div class="card"><h2>Camera</h2><button id="camBtn" onclick="toggleCam()">Camera on</button> <span class="mut" id="camNote"></span>
<img id="cam" style="width:100%;border-radius:8px;display:none;margin-top:6px" alt="camera">
<h2 style="margin-top:12px">Teleop</h2>
<label><input type="checkbox" id="teleOn" style="width:auto" onchange="teleToggle(this)"> enable (moves the robot)</label>
<div style="display:grid;grid-template-columns:repeat(3,64px);gap:6px;margin:8px 0" id="pad">
<button data-m="0,0,1">⟲ Q</button><button data-m="1,0,0">↑ W</button><button data-m="0,0,-1">⟳ E</button>
<button data-m="0,1,0">← A</button><button onclick="act('stop')" style="background:var(--bad);color:#fff;border:none">■</button><button data-m="0,-1,0">→ D</button>
<span></span><button data-m="-1,0,0">↓ S</button><span></span></div>
speed <input type="range" id="spd" min="0.05" max="0.25" step="0.05" value="0.15" style="width:120px;padding:0"> <span id="spdv">0.15</span> m/s
<div class="mut" style="font-size:13px">Hold a button or W/A/S/D (move, robot frame), Q/E (turn). Stops on release; blocked near obstacles.</div>
<div id="teleNote" style="color:var(--warn)"></div></div>
</div>
<div class="card" style="margin-top:12px"><h2 id="tasktitle">Task</h2><pre id="log"></pre></div>
</main><script>
const pin=()=>localStorage.getItem('pin')||'';
async function act(name,confirmLevel){
  if(confirmLevel===2&&!confirm('This MOVES THE ROBOT. Field clear and someone at the robot?'))return;
  if(confirmLevel===1&&!confirm('Overwrite the home pose with the current pose?'))return;
  const r=await fetch('/api/action',{method:'POST',headers:{'X-Pin':pin()},body:JSON.stringify({name})});
  const j=await r.json(); if(r.status===403){const p=prompt('Panel PIN');if(p){localStorage.setItem('pin',p);return act(name)}}
  const m=document.getElementById('msg');m.textContent=j.msg;m.style.color=j.ok?'':'var(--bad)'; refresh();}
async function saveCfg(){const b=document.getElementById('broker').value.trim(),t=document.getElementById('tip').value.trim()||'auto';
  const r=await fetch('/api/config',{method:'POST',headers:{'X-Pin':pin()},body:JSON.stringify({broker:b,port:1883,topic_ip:t})});
  document.getElementById('msg').textContent=(await r.json()).msg;}
let cfgLoaded=false;
let S=null,layoutLoaded=false;
async function saveLayout(){const r=await fetch('/api/layout',{method:'POST',headers:{'X-Pin':pin()},body:JSON.stringify({text:document.getElementById('layout').value})});
  document.getElementById('msg').textContent=(await r.json()).msg;refresh()}
async function refresh(){try{const s=await (await fetch('/api/status')).json();S=s;
  if(!layoutLoaded){document.getElementById('layout').value=(s.layout||[]).map(b=>b.name.replace('C-','')+' '+b.zone+' '+b.rotation).join(', ');layoutLoaded=true}
  document.getElementById('clock').textContent=s.time;
  const d=(on,l)=>`<div><span class="dot ${on?'on':''}"></span>${l}</div>`;
  const lk=(s.refbox.link||{});
  document.getElementById('sys').innerHTML=d(s.bringup,'Bringup')+d(s.nav2,'Nav2')+d(s.link,'RefBox link process')+d(lk.connected&&s.link,'Broker connected '+(lk.broker||''));
  if(!cfgLoaded&&s.refbox_cfg){document.getElementById('broker').value=s.refbox_cfg.broker||'';document.getElementById('tip').value=s.refbox_cfg.topic_ip||'auto';cfgLoaded=true}
  const rb=s.refbox||{}; const rows=[['Phase',(rb.phase||'-')+' / '+(rb.game_state||'-')],['Team',rb.team||'-'],['Topic IP',lk.topic_ip||'-'],
    ['Zones',rb.route&&rb.route.length?`${rb.route.length-rb.remaining.length}/${rb.route.length} reached`:'-'],['Remaining',(rb.remaining||[]).join(' ')||'-'],
    ['Machines',(rb.machines||[]).map(m=>m.name+' '+m.zone+' '+m.rotation).join(', ')||'-'],['Beacons',lk.beacons_sent||0],['Reports sent',lk.reports_sent||0]];
  document.getElementById('rb').innerHTML=rows.map(r=>`<span class="mut">${r[0]}</span><span>${r[1]}</span>`).join('');
  document.getElementById('linklog').textContent=(s.link_log||[]).join('\n')||(lk.error?'error: '+lk.error:'');
  const t=s.task||s.last; document.getElementById('tasktitle').textContent=s.task?`Running: ${t.label} (${t.secs} s)`:(t?`Last: ${t.label} (exit ${t.rc})`:'Task');
  const lg=document.getElementById('log'); lg.textContent=t?t.log.join('\n'):''; lg.scrollTop=lg.scrollHeight;
 }catch(e){document.getElementById('clock').textContent='(no connection)'}}
setInterval(refresh,1500);refresh();
// ---- map view
const cv=document.getElementById('map'),ctx=cv.getContext('2d');let M=null,mapImg=new Image(),L=null,whole=false,setPose=false,drag=null;
fetch('/api/map.json').then(r=>r.ok?r.json():null).then(j=>{if(!j)return;M=j;mapImg.onload=draw;mapImg.src='/api/map.png'});
const F=()=>M.frame||{tx:0,ty:0,th:0};
function m2f(x,y){const f=F(),c=Math.cos(f.th),s=Math.sin(f.th),dx=x-f.tx,dy=y-f.ty;return [c*dx+s*dy,-s*dx+c*dy]}
function f2m(x,y){const f=F(),c=Math.cos(f.th),s=Math.sin(f.th);return [f.tx+c*x-s*y,f.ty+s*x+c*y]}
function view(){if(!whole||!M)return [-0.7,5.7,-0.7,5.7];let xs=[],ys=[];for(const [c,r] of [[0,0],[M.w,0],[0,M.h],[M.w,M.h]]){
  const p=m2f(M.origin[0]+c*M.res,M.origin[1]+(M.h-r)*M.res);xs.push(p[0]);ys.push(p[1])}
  const x0=Math.min(...xs),x1=Math.max(...xs),y0=Math.min(...ys),y1=Math.max(...ys),sz=Math.max(x1-x0,y1-y0);return [x0,x0+sz,y0,y0+sz]}
let K=1,V=[0,1,0,1];const f2c=(x,y)=>[(x-V[0])*K,(V[3]-y)*K],c2f=(px,py)=>[px/K+V[0],V[3]-py/K];
function draw(){if(!M)return;const W=cv.clientWidth;cv.width=W*devicePixelRatio;cv.height=W*devicePixelRatio;V=view();K=cv.width/(V[1]-V[0]);
  ctx.setTransform(1,0,0,1,0,0);ctx.clearRect(0,0,cv.width,cv.height);const f=F(),c=Math.cos(f.th),s=Math.sin(f.th),r=M.res;
  const bx=M.origin[0]-f.tx,by=M.origin[1]+M.h*r-f.ty,qx=c*bx+s*by,qy=-s*bx+c*by;
  ctx.setTransform(K*c*r,K*s*r,-K*s*r,K*c*r,(qx-V[0])*K,(V[3]-qy)*K);ctx.imageSmoothingEnabled=false;ctx.drawImage(mapImg,0,0);
  ctx.setTransform(1,0,0,1,0,0);
  ctx.strokeStyle='rgba(24,95,165,.55)';ctx.fillStyle='rgba(24,95,165,.8)';ctx.lineWidth=1;ctx.font=`${Math.round(K*0.16)}px system-ui`;
  for(let i=0;i<=5;i++){let a=f2c(i,0),b=f2c(i,5);ctx.beginPath();ctx.moveTo(...a);ctx.lineTo(...b);ctx.stroke();a=f2c(0,i);b=f2c(5,i);ctx.beginPath();ctx.moveTo(...a);ctx.lineTo(...b);ctx.stroke()}
  for(let i=1;i<=5;i++)for(let j=1;j<=5;j++){const p=f2c(i-0.95,j-0.08);ctx.fillText('Z'+i+j,...p)}
  ctx.fillStyle='rgba(204,51,51,.18)';ctx.fillRect(...f2c(2,2),K,K);   // C_Z32 (red zone)
  const zxy=z=>[+z[3],+z[4]];const rb=(S&&S.refbox)||{};
  for(const z of (rb.route||[])){if(!/^C_Z\d\d$/.test(z))continue;const [i,j]=zxy(z),done=!(rb.remaining||[]).includes(z),p=f2c(i-1,j);
    ctx.fillStyle=done?'rgba(136,135,128,.22)':'rgba(29,158,117,.28)';ctx.fillRect(p[0]+2,p[1]+2,K-4,K-4);
    if(done){ctx.fillStyle='#5f5e5a';ctx.font=`${Math.round(K*0.35)}px system-ui`;ctx.fillText('✓',p[0]+K*0.38,p[1]+K*0.62)}}
  const box=(fx,fy,rot,label,dashed)=>{const h=0.2,c=Math.cos(rot*Math.PI/180),s=Math.sin(rot*Math.PI/180);
    const P=(a,b)=>f2c(fx+a*c-b*s,fy+a*s+b*c);const q=[P(h,h),P(-h,h),P(-h,-h),P(h,-h)];
    ctx.setLineDash(dashed?[5,4]:[]);ctx.lineWidth=2;ctx.strokeStyle='#534AB7';ctx.fillStyle=dashed?'rgba(83,74,183,.08)':'rgba(83,74,183,.25)';
    ctx.beginPath();ctx.moveTo(...q[0]);for(const v of q.slice(1))ctx.lineTo(...v);ctx.closePath();ctx.fill();ctx.stroke();ctx.setLineDash([]);
    ctx.lineWidth=5;ctx.strokeStyle='#378ADD';ctx.beginPath();ctx.moveTo(...q[3]);ctx.lineTo(...q[0]);ctx.stroke();
    ctx.strokeStyle='#EF9F27';ctx.beginPath();ctx.moveTo(...q[1]);ctx.lineTo(...q[2]);ctx.stroke();
    ctx.fillStyle='#3C3489';ctx.font=`500 ${Math.round(K*0.19)}px system-ui`;const t=f2c(fx-0.45,fy-0.3);ctx.fillText(label,...t)};
  const truth=(rb.phase==='PRODUCTION'&&(rb.machines||[]).length)?rb.machines:((S&&S.layout)||[]);
  for(const m of truth){if(!/^C_Z\d\d$/.test(m.zone))continue;const [i,j]=zxy(m.zone);box(i-0.5,j-0.5,m.rotation,m.name.replace('C-','')+' '+m.rotation+'°',false)}
  for(const m of ((S&&S.found)||[]))box(m.field[0],m.field[1],m.rotation,'robot: '+m.name.replace('C-','')+' '+m.rotation+'°',true);
  if(L&&L.scan){ctx.fillStyle='#d33';for(const [x,y] of L.scan){const p=f2c(...m2f(x,y));ctx.fillRect(p[0]-2,p[1]-2,4,4)}}
  const robot=(x,y,yaw,col)=>{const p=f2c(x,y),R=0.25*K;ctx.strokeStyle=col;ctx.lineWidth=3;ctx.beginPath();ctx.arc(p[0],p[1],R,0,7);ctx.stroke();
    ctx.beginPath();ctx.moveTo(...p);ctx.lineTo(p[0]+Math.cos(yaw)*R*1.6,p[1]-Math.sin(yaw)*R*1.6);ctx.stroke()};
  if(L&&L.pose){const p=m2f(L.pose[0],L.pose[1]);robot(p[0],p[1],L.pose[2]-F().th,'#1d9e75')}
  if(drag){robot(drag.x,drag.y,drag.yaw,'#ba7517')}}
async function live(){try{L=await (await fetch('/api/live')).json();}catch(e){L=null}
  const P=document.getElementById('pos');if(!L||L.error){P.innerHTML='<span class="mut">live</span><span>'+(L&&L.error||'no connection')+'</span>';return}
  const mt=L.match==null?'-':L.match+'%';const col=L.match==null?'':L.match>=60?'var(--ok)':'var(--bad)';
  P.innerHTML=`<span class="mut">Zone</span><span>${L.zone||'not localized'}${L.field?` · field (${L.field[0]}, ${L.field[1]}) · facing ${L.field[2]}°`:''}</span>`+
   `<span class="mut">Wall match</span><span style="color:${col}">${mt} ${L.match!=null&&L.match<60?'(not localized: set pose, then Refine)':''}</span>`;
  document.getElementById('teleNote').textContent=L.teleop||'';document.getElementById('camNote').textContent=L.cam||'';draw()}
setInterval(live,300);addEventListener('resize',draw);
function toggleZoom(){whole=!whole;document.getElementById('zoomBtn').textContent=whole?'Field only':'Whole map';draw()}
function toggleSetPose(){setPose=!setPose;document.getElementById('setposeBtn').className=setPose?'go':'';
  document.getElementById('msg').textContent=setPose?'Click where the robot stands, drag toward its front, release.':''}
const evp=e=>{const b=cv.getBoundingClientRect();return c2f((e.clientX-b.left)*devicePixelRatio,(e.clientY-b.top)*devicePixelRatio)};
cv.addEventListener('pointerdown',e=>{if(!setPose)return;const [x,y]=evp(e);drag={x,y,yaw:L&&L.pose?L.pose[2]-F().th:0,moved:false};cv.setPointerCapture(e.pointerId);draw()});
cv.addEventListener('pointermove',e=>{if(!drag)return;const [x,y]=evp(e);if(Math.hypot(x-drag.x,y-drag.y)>0.1){drag.yaw=Math.atan2(y-drag.y,x-drag.x);drag.moved=true}draw()});
cv.addEventListener('pointerup',async e=>{if(!drag)return;const d=drag;drag=null;setPose=false;document.getElementById('setposeBtn').className='';
  const [mx,my]=f2m(d.x,d.y),yaw=d.yaw+F().th;
  const r=await fetch('/api/setpose',{method:'POST',headers:{'X-Pin':pin()},body:JSON.stringify({x:mx,y:my,yaw})});
  document.getElementById('msg').textContent=(await r.json()).msg;});
// ---- camera
let camOn=false;const camEl=document.getElementById('cam');
function camNext(){if(camOn)setTimeout(()=>{camEl.src='/api/cam.jpg?t='+Date.now()},150)}
camEl.onload=camNext;camEl.onerror=()=>{if(camOn)setTimeout(()=>{camEl.src='/api/cam.jpg?t='+Date.now()},800)};
function toggleCam(){camOn=!camOn;document.getElementById('camBtn').textContent=camOn?'Camera off':'Camera on';camEl.style.display=camOn?'block':'none';if(camOn)camEl.src='/api/cam.jpg?t='+Date.now()}
// ---- teleop
let tele=false,held=null,keys=new Set(),teleTimer=null;const spd=document.getElementById('spd');spd.oninput=()=>document.getElementById('spdv').textContent=spd.value;
function teleToggle(cb){if(cb.checked&&!confirm('Teleop MOVES THE ROBOT. Field clear and someone at the robot?')){cb.checked=false;return}tele=cb.checked;if(!tele)sendTele(0,0,0)}
function vec(){if(!tele)return [0,0,0];let v=[0,0,0];if(held)v=held.slice();const k={w:[1,0,0],s:[-1,0,0],a:[0,1,0],d:[0,-1,0],q:[0,0,1],e:[0,0,-1]};
  for(const c of keys)if(k[c])for(let i=0;i<3;i++)v[i]+=k[c][i];const s=+spd.value;return [Math.sign(v[0])*s,Math.sign(v[1])*s,Math.sign(v[2])*Math.min(0.8,s*4)]}
async function sendTele(vx,vy,wz){try{const r=await fetch('/api/teleop',{method:'POST',headers:{'X-Pin':pin()},body:JSON.stringify({vx,vy,wz})});
  const j=await r.json();if(!j.ok){document.getElementById('teleNote').textContent=j.msg}}catch(e){}}
function teleLoop(){const v=vec();if(v.some(x=>x)){sendTele(...v);teleTimer=setTimeout(teleLoop,100)}else{teleTimer=null;sendTele(0,0,0)}}
const kick=()=>{if(!teleTimer)teleLoop()};
document.querySelectorAll('#pad button[data-m]').forEach(b=>{const m=b.dataset.m.split(',').map(Number);
  b.addEventListener('pointerdown',e=>{e.preventDefault();held=m;kick()});['pointerup','pointerleave','pointercancel'].forEach(t=>b.addEventListener(t,()=>{held=null}))});
addEventListener('keydown',e=>{if(!tele||e.target.tagName==='INPUT'&&e.target.type!=='checkbox'&&e.target.type!=='range')return;const c=e.key.toLowerCase();if('wasdqe'.includes(c)&&c.length===1){keys.add(c);kick()}});
addEventListener('keyup',e=>keys.delete(e.key.toLowerCase()));addEventListener('blur',()=>{keys.clear();held=null});
</script></body></html>'''


def make_handler(mgr, pin):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _json(self, code, obj):
            b = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def _bytes(self, b, ctype):
            self.send_response(200)
            self.send_header('Content-Type', ctype)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            if self.path == '/api/status':
                return self._json(200, mgr.status())
            path = self.path.split('?')[0]
            if path == '/api/live':
                if not mgr.ros:
                    return self._json(200, {'error': 'live view off: ROS not available to the panel'})
                d = mgr.ros.live()
                if mgr.cam and mgr.cam.error:
                    d['cam'] = mgr.cam.error
                return self._json(200, d)
            if path in ('/api/map.json', '/api/map.png'):
                if not mgr.ros:
                    return self._json(404, {'error': 'no map'})
                if path == '/api/map.json':
                    return self._json(200, mgr.ros.map_meta())
                return self._bytes(mgr.ros.map_png, 'image/png')
            if path == '/api/cam.jpg':
                img = mgr.ros.topic_image() if mgr.ros else None
                if img is None and mgr.cam:
                    mgr.cam.allowed = not mgr.busy()
                    if mgr.cam.allowed:
                        mgr.cam.request()
                        for _ in range(35):
                            img = mgr.cam.latest()
                            if img:
                                break
                            time.sleep(0.1)
                if img is None:
                    return self._json(503, {'error': 'no camera frame'})
                return self._bytes(img, 'image/jpeg')
            b = PAGE.encode()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_POST(self):
            if pin and self.headers.get('X-Pin', '') != pin:
                return self._json(403, {'ok': False, 'msg': 'PIN required'})
            n = int(self.headers.get('Content-Length', 0))
            body = json.loads(self.rfile.read(n) or b'{}')
            if self.path == '/api/config':
                cfg = {'broker': body.get('broker', ''), 'port': int(body.get('port', 1883)),
                       'topic_ip': body.get('topic_ip', 'auto') or 'auto'}
                json.dump(cfg, open(REFBOX_CFG, 'w'), indent=1)
                return self._json(200, {'ok': True, 'msg': f'saved broker {cfg["broker"]}; restart the link to apply'})
            if self.path == '/api/teleop':
                if not mgr.ros:
                    return self._json(200, {'ok': False, 'msg': 'teleop off: ROS not available to the panel'})
                if mgr.busy():
                    mgr.ros.halt()
                    return self._json(200, {'ok': False, 'msg': f'teleop refused: {mgr.task["name"]} is running'})
                mgr.ros.command(body.get('vx', 0), body.get('vy', 0), body.get('wz', 0))
                return self._json(200, {'ok': True, 'msg': ''})
            if self.path == '/api/layout':
                try:
                    lay = parse_layout(body.get('text', ''))
                except ValueError as e:
                    return self._json(200, {'ok': False, 'msg': f'layout not saved: {e}'})
                if lay:
                    json.dump(lay, open(LAYOUT, 'w'), indent=1)
                elif os.path.exists(LAYOUT):
                    os.remove(LAYOUT)
                return self._json(200, {'ok': True, 'msg': f'test layout: {len(lay)} box(es) shown on the map' if lay else 'test layout cleared'})
            if self.path == '/api/setpose':
                if not mgr.ros:
                    return self._json(200, {'ok': False, 'msg': 'ROS not available to the panel'})
                x, y, yaw = float(body['x']), float(body['y']), float(body['yaw'])
                mgr.ros.set_pose(x, y, yaw)
                return self._json(200, {'ok': True, 'msg': f'pose set to map ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg). '
                                                           'Now press Refine pose.'})
            name = body.get('name', '')
            if name == 'stop':
                ok, msg = mgr.stop()
            elif name in ('link_on', 'link_off'):
                ok, msg = mgr.daemon('link', name == 'link_on')
            else:
                ok, msg = mgr.run(name)
            return self._json(200, {'ok': ok, 'msg': msg})
    return H


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--port', type=int, default=8000)
    a = p.parse_args()
    pin = (json.load(open(PANEL_CFG)).get('pin') if os.path.exists(PANEL_CFG) else None) or None
    mgr = Manager()
    try:
        from panel_ros import Camera, PanelRos
        try:
            from zone_runner import load_frame
            frame = load_frame()[0]
        except BaseException:
            frame = None
        mgr.ros = PanelRos(MAP, frame)
        mgr.cam = Camera(0)
        print('live view, camera and teleop on', flush=True)
    except Exception as e:
        print(f'live view off ({e})', flush=True)
    srv = ThreadingHTTPServer(('0.0.0.0', a.port), make_handler(mgr, pin))
    print(f'iRED panel on http://0.0.0.0:{a.port}  (PIN {"on" if pin else "off"})', flush=True)

    def bye(*_):
        if mgr.ros:
            mgr.ros.halt()
        mgr.stop()
        for d in mgr.daemons.values():
            if d['proc'].poll() is None:
                os.killpg(d['proc'].pid, signal.SIGINT)
        os._exit(0)
    signal.signal(signal.SIGTERM, bye)
    signal.signal(signal.SIGINT, bye)
    srv.serve_forever()


if __name__ == '__main__':
    main()
