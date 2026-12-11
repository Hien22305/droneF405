#!/usr/bin/env python3
"""FUSION68 GPS Home map: stdlib UDP 8080 -> Serial Studio 8081 + local map.
No flight commands or firmware changes. Home is reconstructed from the onboard
NavigationMonitor origin, NOT latched from the first live drone position.
"""
import argparse
import collections
import json
import math
import re
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


def scales(lat):
    rad = math.pi / 180
    s = math.sin(lat * rad)
    d = 1 - 0.00669437999014 * s * s
    return (rad * 6378137 * (1 - 0.00669437999014) / (d * math.sqrt(d)),
            rad * 6378137 * math.cos(lat * rad) / math.sqrt(d))


def wrap_lon(lon):
    return (lon + 180) % 360 - 180


def recover_home(lat, lon, north, east):
    # Invert exactly the WGS84 metres/degree model in NavigationMonitor.cpp.
    home_lat = lat
    for _ in range(8):
        ns, _ = scales(home_lat)
        home_lat = lat - north / ns
    _, es = scales(home_lat)
    return [home_lat, wrap_lon(lon - east / es)]


class Tracker:
    def __init__(self):
        self.lock = threading.Lock()
        self.home = None
        self.drone = None
        self.trace = collections.deque(maxlen=2400)
        self.key = None
        self.updated = None
        self.origin_changed = False
        self.packets = 0

    def ingest(self, packet, now=None):
        now = time.monotonic() if now is None else now
        try:
            text = packet.decode('ascii').strip()
            if not (text.startswith('/*') and text.endswith('*/')):
                return False
            parts = text[2:-2].split(',')
            v = [float(x) for x in parts]
            # Debug telemetry appends fields after the original 68 columns.
            if len(v) not in (68,120) or not all(re.fullmatch(r'-?\d+\.\d{7}', parts[i]) for i in (56, 57)):
                return False
            # Coordinate rows are already validated/coherent by the new receiver.
            values = [v[i] for i in (0, 1, 2, 32, 50, 52, 56, 57, 58, 59, 60, 61)]
            if not all(math.isfinite(x) for x in values):
                return False
            lat, lon, north, east = v[56:60]
            if not (-85 <= lat <= 85 and -180 <= lon <= 180 and
                    abs(north) < 100000 and abs(east) < 100000 and
                    v[32] >= 3 and 0 <= v[52] < 1600):
                return False
            key = (int(v[1]), int(v[2]))  # GPS sample timestamp and epoch ID
            candidate = recover_home(lat, lon, north, east)
        except (ValueError, UnicodeError, OverflowError):
            return False
        with self.lock:
            self.packets += 1
            if key == self.key:
                return True  # repeated fast telemetry must not refresh GPS age
            if self.key is not None:
                delta = (key[0] - self.key[0]) & 0xffffffff
                if delta >= 0x80000000:
                    return False  # old UDP row, or reboot: use explicit Reset Home
            self.key = key
            if self.home is None:
                self.home = candidate
            ns, es = scales(self.home[0])
            shift = math.hypot((candidate[0]-self.home[0])*ns,
                               wrap_lon(candidate[1]-self.home[1])*es)
            self.origin_changed = shift > .5
            self.drone = {'lat': lat, 'lon': lon, 'north': north, 'east': east,
                          'distance': math.hypot(north, east), 'hacc': v[30] if math.isfinite(v[30]) else None,
                          'sampleMs': key[0], 'sequence': key[1], 'session': int(v[50])}
            # Account for source age rather than labelling a repeated old fix live.
            self.updated = now - v[52] / 1000
            self.trace.append([lat, lon])
        return True

    def reset(self):
        with self.lock:
            self.home = self.drone = self.key = self.updated = None
            self.trace.clear()
            self.origin_changed = False

    def state(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            age = None if self.updated is None else max(0, now-self.updated)
            return {'home': self.home, 'drone': self.drone, 'trace': list(self.trace),
                    'age': age, 'fresh': age is not None and age < 1.6,
                    'originChanged': self.origin_changed, 'packets': self.packets}


HTML = r'''<!doctype html><html lang="vi"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Drone / Home GPS</title><style>
*{box-sizing:border-box}body{margin:0;background:#101924;color:#ecf3fa;font:14px system-ui,sans-serif}header{padding:12px 16px;border-bottom:1px solid #304357;display:flex;align-items:center;gap:10px;flex-wrap:wrap}h1{font-size:18px;margin:0 auto 0 0}button{border:1px solid #52677b;background:#223246;color:#fff;border-radius:6px;padding:7px 11px;cursor:pointer}.cards{display:flex;gap:8px;padding:10px 16px;flex-wrap:wrap}.card{background:#1c2b3c;padding:8px 12px;border-radius:6px;min-width:115px}.card small{display:block;color:#aebed0;margin-bottom:3px}.card strong{font-size:18px}.maps{position:relative;height:calc(100vh - 175px);min-height:260px}#map{width:100%;height:100%;display:block;cursor:grab}#local{position:absolute;right:12px;bottom:30px;width:240px;height:240px;background:#111f2fee;border:1px solid #60748a;border-radius:8px}.credit{position:absolute;left:8px;bottom:6px;background:#111c2bde;padding:3px 7px;font-size:11px}.credit a{color:#d6e9ff}footer{padding:8px 16px;color:#b7c8da;font-size:12px}#status{color:#ffc55b}#homeText{font-size:12px;color:#b7c8da}#warning{color:#ffb85b;font-size:12px}@media(max-width:620px){#local{width:170px;height:170px}.cards{gap:4px;padding:7px}.card{min-width:85px;padding:5px 8px}.card strong{font-size:15px}}
</style><header><h1>HOME <span style="color:#56ddb1">●</span> / DRONE <span style="color:#65b5ff">●</span></h1><span id="status">Chờ tọa độ GPS…</span><button id="fit">Home + drone</button><button id="plus">+</button><button id="minus">−</button><button id="reset">Lấy lại Home</button></header>
<div class="cards"><div class="card"><small>Cách Home (GPS)</small><strong id="distance">—</strong></div><div class="card"><small>Bắc (+) / Nam (−)</small><strong id="north">—</strong></div><div class="card"><small>Đông (+) / Tây (−)</small><strong id="east">—</strong></div><div class="card"><small>hAcc GPS tự báo</small><strong id="accuracy">—</strong></div><div><div id="homeText">Home: chưa có dữ liệu gốc onboard</div><div id="droneText">Drone: —</div><div id="warning"></div></div></div>
<div class="maps"><canvas id="map"></canvas><canvas id="local"></canvas><div class="credit">Nền: © <a href="https://www.openstreetmap.org/copyright" target="_blank">OpenStreetMap contributors</a> · Khung nhỏ: vị trí GPS so với Home, đơn vị mét</div></div>
<footer>Home suy từ gốc trung bình onboard và được ghim cố định. Khoảng cách là số đo GPS, không phải đo độc lập độ trôi thực tế. Nền bản đồ cần Internet; khung mét vẫn chạy khi mất nền.</footer>
<script>
'use strict';
const map=document.querySelector('#map'),local=document.querySelector('#local'),ctx=map.getContext('2d'),lc=local.getContext('2d');
let state={},center=null,zoom=21,auto=true,drag=null;const tiles=new Map();
const $=id=>document.getElementById(id);const R=Math.PI/180;
function world(lat,lon,z){const n=256*Math.pow(2,z),s=Math.sin(Math.max(-85,Math.min(85,lat))*R);return[(lon+180)/360*n,(.5-Math.log((1+s)/(1-s))/(4*Math.PI))*n]}
function resize(c){const w=c.clientWidth,h=c.clientHeight,d=devicePixelRatio||1;if(c.width!==Math.round(w*d)||c.height!==Math.round(h*d)){c.width=Math.round(w*d);c.height=Math.round(h*d)}const x=c.getContext('2d');x.setTransform(d,0,0,d,0,0);return[w,h]}
function dot(c,x,y,color,label){c.beginPath();c.arc(x,y,7,0,2*Math.PI);c.fillStyle=color;c.fill();c.lineWidth=2;c.strokeStyle='#fff';c.stroke();c.font='bold 13px system-ui';c.fillStyle='#fff';c.fillText(label,x+11,y-9)}
function render(){const [w,h]=resize(map);ctx.fillStyle='#142234';ctx.fillRect(0,0,w,h);ctx.strokeStyle='#273b50';for(let x=0;x<w;x+=64){ctx.beginPath();ctx.moveTo(x,0);ctx.lineTo(x,h);ctx.stroke()}for(let y=0;y<h;y+=64){ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(w,y);ctx.stroke()}
 const home=state.home,d=state.drone;if(!center&&home)center=world(home[0],home[1],zoom);if(center){const bz=Math.min(19,Math.floor(zoom)),factor=Math.pow(2,zoom-bz),sz=256*factor,cx=center[0]/factor,cy=center[1]/factor,ox=w/2-cx*factor,oy=h/2-cy*factor,n=Math.pow(2,bz);
 for(let x=Math.floor((cx-w/2/factor)/256);x<=Math.floor((cx+w/2/factor)/256);x++)for(let y=Math.floor((cy-h/2/factor)/256);y<=Math.floor((cy+h/2/factor)/256);y++){if(y<0||y>=n)continue;const tx=((x%n)+n)%n,key=`${bz}/${tx}/${y}`;let im=tiles.get(key);if(!im){im=new Image();im.onload=()=>requestAnimationFrame(render);im.onerror=()=>{};im.src=`https://tile.openstreetmap.org/${key}.png`;tiles.set(key,im);if(tiles.size>256)tiles.delete(tiles.keys().next().value)}if(im.complete&&im.naturalWidth)ctx.drawImage(im,ox+x*sz,oy+y*sz,sz+1,sz+1)}
 const project=(lat,lon)=>{const p=world(lat,lon,zoom),worldWidth=256*Math.pow(2,zoom);let dx=p[0]-center[0];dx-=Math.round(dx/worldWidth)*worldWidth;return[w/2+dx,h/2+p[1]-center[1]]};ctx.strokeStyle='#65b5ff';ctx.lineWidth=2;ctx.beginPath();(state.trace||[]).forEach((p,i)=>{const q=project(...p);i?ctx.lineTo(...q):ctx.moveTo(...q)});ctx.stroke();if(home&&d){const p=project(...home),q=project(d.lat,d.lon);ctx.setLineDash([5,5]);ctx.strokeStyle='#56ddb1';ctx.beginPath();ctx.moveTo(...p);ctx.lineTo(...q);ctx.stroke();ctx.setLineDash([])}if(home)dot(ctx,...project(...home),'#1cae80','HOME');if(d)dot(ctx,...project(d.lat,d.lon),state.fresh?'#268cec':'#8190a0','DRONE')}
 drawLocal();}
function drawLocal(){const[w,h]=resize(local);lc.fillStyle='#101e2e';lc.fillRect(0,0,w,h);const d=state.drone,span=d?Math.max(2,Math.ceil(Math.max(Math.abs(d.north),Math.abs(d.east))*1.3)):2;const scale=(Math.min(w,h)-48)/(2*span),x=w/2,y=h/2;lc.strokeStyle='#30465b';for(let i=-2;i<=2;i++){lc.beginPath();lc.moveTo(x+i*span/2*scale,20);lc.lineTo(x+i*span/2*scale,h-20);lc.moveTo(20,y+i*span/2*scale);lc.lineTo(w-20,y+i*span/2*scale);lc.stroke()}lc.fillStyle='#b5c8dd';lc.font='11px system-ui';lc.fillText('BẮC ↑ · ĐÔNG →',8,15);lc.fillText(`±${span} m`,8,h-8);if(state.home)dot(lc,x,y,'#1cae80','H');if(d)dot(lc,x+d.east*scale,y-d.north*scale,state.fresh?'#268cec':'#8190a0','D')}
function fit(){if(!state.home)return;const ps=[world(...state.home,zoom)];if(state.drone)ps.push(world(state.drone.lat,state.drone.lon,zoom));center=[ps.reduce((s,p)=>s+p[0],0)/ps.length,ps.reduce((s,p)=>s+p[1],0)/ps.length];auto=true;render()}
function changeZoom(v){const z=Math.max(3,Math.min(23,zoom+v)),f=Math.pow(2,z-zoom);if(center)center=center.map(x=>x*f);zoom=z;render()}
$('fit').onclick=fit;$('plus').onclick=()=>changeZoom(1);$('minus').onclick=()=>changeZoom(-1);$('reset').onclick=async()=>{if(confirm('Lấy lại ghim từ gốc onboard của mẫu GPS tiếp theo? Dùng khi đổi địa điểm/khởi động lại drone.')){await fetch('/reset',{method:'POST'});center=null;state={};auto=true;render()}};
map.onwheel=e=>{e.preventDefault();changeZoom(e.deltaY<0?.5:-.5)};map.onpointerdown=e=>{map.setPointerCapture(e.pointerId);drag=[e.clientX,e.clientY];auto=false};map.onpointermove=e=>{if(drag&&center){center[0]-=e.clientX-drag[0];center[1]-=e.clientY-drag[1];drag=[e.clientX,e.clientY];render()}};map.onpointerup=()=>drag=null;window.onresize=render;
async function poll(){try{const r=await fetch('/state',{cache:'no-store'});if(!r.ok)throw Error('HTTP');state=await r.json();const d=state.drone; $('status').textContent=state.fresh?'GPS trực tiếp':state.home?'GPS cũ / chờ mẫu mới':'Chờ tọa độ GPS hợp lệ…';$('status').style.color=state.fresh?'#56ddb1':'#ffc55b';if(d){$('distance').textContent=d.distance.toFixed(2)+' m';$('north').textContent=d.north.toFixed(2)+' m';$('east').textContent=d.east.toFixed(2)+' m';$('accuracy').textContent=d.hacc===null?'—':d.hacc.toFixed(2)+' m';$('droneText').textContent=`Drone: ${d.lat.toFixed(7)}, ${d.lon.toFixed(7)}`}if(state.home)$('homeText').textContent=`Home: ${state.home[0].toFixed(7)}, ${state.home[1].toFixed(7)}`;$('warning').textContent=state.originChanged?'Gốc onboard có vẻ đã đổi: kiểm tra rồi bấm Lấy lại Home.':'';if(auto&&state.home)fit();else render()}catch(e){$('status').textContent='Mất kết nối chương trình nhận UDP';$('status').style.color='#ffc55b'}setTimeout(poll,250)}render();poll();
</script></html>'''


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--udp-port', type=int, default=8080)
    p.add_argument('--serial-studio-port', type=int, default=8081)
    p.add_argument('--http-port', type=int, default=8765)
    args = p.parse_args()
    tracker = Tracker()
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        udp.bind(('0.0.0.0', args.udp_port))
    except OSError as e:
        raise SystemExit('Cannot bind UDP %s: %s. Close the OLD Serial Studio connection on 8080; use the new JSON on 8081.' % (args.udp_port, e))
    forward = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def receive():
        while True:
            data, _ = udp.recvfrom(65535)
            forward.sendto(data, ('127.0.0.1', args.serial_studio_port))
            tracker.ingest(data)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.path.split('?')[0] == '/state':
                body = json.dumps(tracker.state(), allow_nan=False).encode()
                mime = 'application/json'
            elif self.path.split('?')[0] == '/':
                body, mime = HTML.encode('utf-8'), 'text/html; charset=utf-8'
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            if self.path != '/reset':
                self.send_error(404)
                return
            tracker.reset()
            self.send_response(204)
            self.end_headers()

    server = ThreadingHTTPServer(('127.0.0.1', args.http_port), Handler)
    threading.Thread(target=receive, daemon=True).start()
    print('GPS Home map: http://127.0.0.1:%s/' % args.http_port, flush=True)
    print('UDP %s -> Serial Studio UDP %s (new JSON). Keep this window open.' % (args.udp_port, args.serial_studio_port), flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        udp.close()
        forward.close()


if __name__ == '__main__':
    main()
