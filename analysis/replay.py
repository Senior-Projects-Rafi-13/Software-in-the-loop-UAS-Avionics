"""Flight replay: an interactive, self-contained HTML player (replay.html) and an
optional animated GIF (replay.gif) of one run.

The player shows, at any instant you scrub to:
  * top view: field, area of interest, true path, the Pi's estimate, setpoints,
    camera footprint on the ground, marker fixes, marker truth vs reported
  * altitude / speed strips with the 2 m and 0.5 m/s limits and phase bands
  * live readouts: phase, FC mode, position, speed, Wi-Fi distance, sticks,
    last setpoint, last Wi-Fi message, marker fixes so far
  * the event log (phases, mode changes, pilot actions, injected failures,
    first sighting, report / ACK) - click any event to jump there
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

from components.camera.camera_model import CameraModel


def _r(x, n=3):
    return None if x is None or (isinstance(x, float) and not math.isfinite(x)) else round(float(x), n)


def build_replay(cfg: dict, res: dict, rows: list[dict], streams: dict, hz: float = 20.0) -> dict:
    cam = CameraModel(cfg)
    base = cfg["wifi"]["base_station_ned"]
    phases = [p for _, p in res.get("phases", [])]
    phase_names = list(dict.fromkeys(phases + [r["phase"] for r in rows]))
    mode_names = list(dict.fromkeys(r["mode"] for r in rows))

    frames, last_t = [], -1e9
    for r in rows:
        if r["t"] - last_t < 1.0 / hz:
            continue
        last_t = r["t"]
        fp = []
        if -r["d"] > 0.2:
            for cn, ce in cam.footprint_corners(r["n"], r["e"], -r["d"], math.radians(r.get("yaw", 0.0))):
                fp += [_r(cn, 2), _r(ce, 2)]
        frames.append([_r(r["t"], 2), _r(r["n"]), _r(r["e"]), _r(-r["d"]), _r(r["est_n"]), _r(r["est_e"]),
                       _r(-r["est_d"]), _r(r.get("yaw", 0.0), 1), _r(r.get("roll", 0.0), 1), _r(r.get("pitch", 0.0), 1),
                       _r(math.hypot(r["vn"], r["ve"]), 3), _r(math.hypot(r["n"] - base[0], r["e"] - base[1]), 1),
                       mode_names.index(r["mode"]), phase_names.index(r["phase"]), fp])

    def thin(rs, keys, every):
        out, lt = [], -1e9
        for x in rs:
            if x["t"] - lt >= every:
                lt = x["t"]
                out.append([_r(x["t"], 2)] + [x.get(k) if isinstance(x.get(k), (str, bool)) or x.get(k) is None
                                              else _r(x.get(k)) for k in keys])
        return out

    events = []
    for t, p in res.get("phases", []):
        events.append({"t": _r(t, 2), "kind": "phase", "text": f"Pi phase -> {p}"})
    for m in streams.get("fc.mode", []):
        events.append({"t": _r(m["t"], 2), "kind": "mode", "text": f"FC mode {m['from_mode'] or '-'} -> {m['to_mode']}"})
    for a in res.get("pilot_actions", []):
        txt = {"stick_override": f"PILOT stick override ({a.get('axis', '')})",
               "mode_switch": f"PILOT mode switch -> {a.get('mode', '')}",
               "link_loss": f"ELRS link LOST for {a.get('duration', '')} s",
               "link_restored": "ELRS link restored"}.get(a["action"], a["action"])
        events.append({"t": _r(a["t"], 2), "kind": "pilot", "text": txt})
    for e in res.get("events_fired", []):
        if e["action"] in ("companion_crash", "gps_failure", "wifi_outage"):
            events.append({"t": _r(e["t"], 2), "kind": "fault",
                           "text": {"companion_crash": "FAULT: Pi 5 software hangs",
                                    "gps_failure": "FAULT: GNSS lost",
                                    "wifi_outage": f"FAULT: Wi-Fi outage {e.get('duration', '')} s"}[e["action"]]})
    det = streams.get("pi.marker_fix", [])
    if det:
        events.append({"t": _r(det[0]["t"], 2), "kind": "vision",
                       "text": f"Marker enters camera view (fix N {det[0]['n']:.2f}, E {det[0]['e']:.2f})"})
    if res.get("report_sent_t"):
        events.append({"t": _r(res["report_sent_t"], 2), "kind": "wifi", "text": "Marker report sent to rover"})
    if res.get("report_acked_t"):
        events.append({"t": _r(res["report_acked_t"], 2), "kind": "wifi", "text": "Rover ACKed marker report"})
    if res.get("override_detected"):
        events.append({"t": _r(res["override_detected"][0], 2), "kind": "pi",
                       "text": f"Pi sees FC left OFFBOARD ({res['override_detected'][1]}) - stops commanding"})
    events.sort(key=lambda x: x["t"] or 0)

    s = cfg["site"]
    rep = res.get("report")
    return {
        "scenario": res["scenario"], "backend": res["backend"], "result": res["mission_result"],
        "program": res.get("companion_program"),
        "gps_sigma": res.get("gps_sigma_m"), "wifi_range": cfg["wifi"]["range_m"],
        "field": {"origin": s["field_origin_ned"], "size": s["field_size_m"]},
        "aoi": {"center": s["area_of_interest"]["center_ned"], "size": s["area_of_interest"]["size_m"]},
        "marker": res["marker_truth"],
        "report": None if not rep else {"n": rep["n"], "e": rep["e"], "t": res.get("report_acked_t") or res.get("report_sent_t")},
        "limits": {"alt": cfg["requirements"]["max_alt_agl_m"], "speed": cfg["requirements"]["max_speed_m_s"],
                   "acc": cfg["requirements"]["marker_accuracy_m"]},
        "modes": mode_names, "phases": phase_names,
        "phase_spans": [[_r(t, 2), p] for t, p in res.get("phases", [])],
        "frames": frames,
        "setpoints": thin(streams.get("pi_to_fc.setpoint", []), ["n", "e", "d"], 0.2),
        "detections": [[_r(x["t"], 2), _r(x["n"]), _r(x["e"])] for x in det],
        "sticks": thin(streams.get("elrs_to_fc.sticks", []), ["pitch", "roll", "throttle", "yaw", "latency_ms"], 0.1),
        "wifi": [[_r(x["t"], 2), x.get("from"), x.get("type"), bool(x.get("delivered")), x.get("bytes"), x.get("reason")]
                 for x in streams.get("wifi.link", [])],
        "events": events,
        "checks": [[c["status"], c["id"], c["requirement"], str(c["value"])] for c in res.get("checks", [])],
    }


# ---------------------------------------------------------------------------- HTML
def write_replay_html(rp: dict, out: Path) -> Path:
    data = json.dumps(rp, separators=(",", ":")).replace("</", "<\\/")
    page = _HTML.replace("__DATA__", data).replace("__TITLE__", rp["scenario"])
    p = out / "replay.html"
    p.write_text(page, encoding="utf-8")
    return p


_HTML = r"""<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Flight replay - __TITLE__</title>
<style>
:root{--bg:#fff;--fg:#1d2329;--mut:#667;--line:#dde3e8;--card:#f6f8fa;--acc:#17607F;--hi:#fff6d6}
@media (prefers-color-scheme:dark){:root{--bg:#15191d;--fg:#e4e8ec;--mut:#9aa5b1;--line:#2c343c;--card:#1d2328;--acc:#6fb7d6;--hi:#3a3420}}
*{box-sizing:border-box}body{margin:0;font:13px/1.4 system-ui,Segoe UI,Arial,sans-serif;background:var(--bg);color:var(--fg)}
main{max-width:1400px;margin:0 auto;padding:12px 16px}
h1{font-size:18px;margin:2px 0 4px}.mut{color:var(--mut)}
.bar{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin:8px 0}
button,select{font:inherit;padding:4px 10px;border:1px solid var(--line);background:var(--card);color:var(--fg);border-radius:6px;cursor:pointer}
input[type=range]{flex:1;min-width:200px}
.grid{display:grid;grid-template-columns:minmax(0,1.55fr) minmax(280px,1fr);gap:12px}
@media (max-width:900px){.grid{grid-template-columns:1fr}}
.card{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:8px}
canvas{width:100%;display:block;background:#fbfcfd;border-radius:6px}
@media (prefers-color-scheme:dark){canvas{background:#0f1316}}
table{width:100%;border-collapse:collapse}td{padding:2px 4px;border-bottom:1px solid var(--line);vertical-align:top}
td:first-child{color:var(--mut);white-space:nowrap;width:42%}
#ev{max-height:300px;overflow:auto}#ev div{padding:2px 4px;border-left:3px solid transparent;cursor:pointer}
#ev div.fut{opacity:.4}#ev div.now{background:var(--hi)}
.k-phase{border-color:#7aa6c2!important}.k-mode{border-color:#4682B4!important}.k-pilot{border-color:#C0282D!important}
.k-fault{border-color:#8b0000!important}.k-vision{border-color:#2E8B57!important}.k-wifi{border-color:#FF9900!important}.k-pi{border-color:#7B5EA7!important}
.big{font-size:15px;font-weight:600}.pill{display:inline-block;padding:1px 8px;border-radius:10px;color:#fff;font-weight:600}
label{white-space:nowrap}
</style></head><body><main>
<h1>Flight replay: <span id="scn"></span></h1>
<div class="mut" id="sub"></div>
<div class="bar">
 <button id="play">▶ Play</button><button id="back">⏮ -5 s</button><button id="fwd">+5 s ⏭</button>
 <label>speed <select id="spd"><option>1</option><option>2</option><option selected>5</option><option>10</option><option>20</option><option>50</option></select>×</label>
 <input type="range" id="slider" min="0" max="1000" value="0"><span id="tlabel" class="big"></span>
 <label><input type="checkbox" id="follow"> follow drone</label><label><input type="checkbox" id="trail" checked> full trail</label>
</div>
<div class="grid">
 <div>
  <div class="card"><canvas id="top" height="560"></canvas></div>
  <div class="card" style="margin-top:8px"><canvas id="strip" height="210"></canvas>
   <div class="mut">Click the strip to jump. Top: altitude (truth blue, Pi estimate orange) vs the 2 m limit. Bottom: horizontal speed vs 0.5 m/s. Background bands = Pi phase.</div></div>
 </div>
 <div>
  <div class="card"><table id="ro"></table></div>
  <div class="card" style="margin-top:8px"><b>Event log</b> <span class="mut">(click to jump)</span><div id="ev"></div></div>
  <div class="card" style="margin-top:8px"><b>Requirement checks</b><table id="chk"></table></div>
 </div>
</div>
</main>
<script>
const R=__DATA__;
const F=R.frames, T0=F[0][0], T1=F[F.length-1][0];
const WIFI=R.wifi.slice().sort((a,b)=>a[0]-b[0]);
const MODE_COL={OFFBOARD:'#4682B4',TAKEOFF:'#87C8E8',HOLD:'#888',POSCTL:'#C0282D',RETURN_TO_LAUNCH:'#FF9900',LAND:'#7B5EA7'};
const PH_COL={PREFLIGHT:'#eeeeee',TAKEOFF:'#dbe9f6',TRANSIT:'#e6f2e6',SEARCH:'#fff1d6',CONFIRM:'#fde0dd',REPORT:'#efe1f7',RETURN:'#e0f3f3',LAND:'#e8e8f8',PILOT_CONTROL:'#ffd6d6',COMPANION_CRASH:'#ffc0c0',DONE:'#f6f6f6'};
let t=T0, playing=false, last=null;
document.getElementById('scn').textContent=R.scenario;
document.getElementById('sub').textContent=`Pi program ${R.program} · backend ${R.backend} · GPS error 1-sigma ${R.gps_sigma[0]} m horiz / ${R.gps_sigma[1]} m vert · result ${R.result} · ${T1.toFixed(0)} s of flight data`;
const slider=document.getElementById('slider');
function idx(arr,tt){let lo=0,hi=arr.length-1;if(!arr.length||tt<arr[0][0])return -1;while(lo<hi){const m=(lo+hi+1)>>1;if(arr[m][0]<=tt)lo=m;else hi=m-1;}return lo;}
function dark(){return matchMedia('(prefers-color-scheme: dark)').matches}
function fit(c){const r=c.getBoundingClientRect(),d=devicePixelRatio||1;const h=+c.getAttribute('height');if(c.width!==Math.round(r.width*d)){c.width=Math.round(r.width*d);c.height=Math.round(h*d);}const x=c.getContext('2d');x.setTransform(d,0,0,d,0,0);return [x,r.width,h];}
// ---------------- top view
function drawTop(){
 const [x,W,H]=fit(document.getElementById('top'));x.clearRect(0,0,W,H);
 const i=Math.max(0,idx(F,t)),f=F[i];
 let n0,n1,e0,e1;
 if(document.getElementById('follow').checked){n0=f[1]-5;n1=f[1]+5;e0=f[2]-5;e1=f[2]+5;}
 else{const o=R.field.origin,s=R.field.size;n0=o[0]-2;n1=o[0]+s[0]+2;e0=o[1]-2;e1=o[1]+s[1]+2;}
 const sc=Math.min((W-20)/(e1-e0),(H-20)/(n1-n0));const ox=(W-sc*(e1-e0))/2,oy=(H-sc*(n1-n0))/2;
 const P=(n,e)=>[ox+(e-e0)*sc,H-oy-(n-n0)*sc];
 const fg=dark()?'#ccd':'#333';
 // grid
 x.strokeStyle=dark()?'#222a30':'#eef1f4';x.lineWidth=1;for(let g=Math.ceil(e0/5)*5;g<=e1;g+=5){const a=P(n0,g),b=P(n1,g);x.beginPath();x.moveTo(a[0],a[1]);x.lineTo(b[0],b[1]);x.stroke();}
 for(let g=Math.ceil(n0/5)*5;g<=n1;g+=5){const a=P(g,e0),b=P(g,e1);x.beginPath();x.moveTo(a[0],a[1]);x.lineTo(b[0],b[1]);x.stroke();}
 // field + AOI
 const o=R.field.origin,s=R.field.size;let a=P(o[0]+s[0],o[1]);x.setLineDash([6,4]);x.strokeStyle='#999';x.strokeRect(a[0],a[1],s[1]*sc,s[0]*sc);x.setLineDash([]);
 const c=R.aoi.center,z=R.aoi.size;a=P(c[0]+z[0]/2,c[1]-z[1]/2);x.fillStyle='rgba(255,153,0,.12)';x.strokeStyle='#FF9900';x.fillRect(a[0],a[1],z[1]*sc,z[0]*sc);x.strokeRect(a[0],a[1],z[1]*sc,z[0]*sc);
 // home
 a=P(0,0);x.fillStyle='#2E8B57';x.beginPath();x.moveTo(a[0],a[1]-7);x.lineTo(a[0]-6,a[1]+5);x.lineTo(a[0]+6,a[1]+5);x.fill();
 // setpoints so far
 const si=idx(R.setpoints,t);if(si>0){x.strokeStyle=dark()?'#777':'#444';x.setLineDash([2,3]);x.beginPath();for(let k=0;k<=si;k++){const p=P(R.setpoints[k][1],R.setpoints[k][2]);k?x.lineTo(p[0],p[1]):x.moveTo(p[0],p[1]);}x.stroke();x.setLineDash([]);}
 // trails
 const st=document.getElementById('trail').checked?0:Math.max(0,i-150);
 x.lineWidth=2;x.strokeStyle='#4682B4';x.beginPath();for(let k=st;k<=i;k++){const p=P(F[k][1],F[k][2]);k>st?x.lineTo(p[0],p[1]):x.moveTo(p[0],p[1]);}x.stroke();
 x.lineWidth=1;x.strokeStyle='#FF9900';x.setLineDash([4,3]);x.beginPath();for(let k=st;k<=i;k++){const p=P(F[k][4],F[k][5]);k>st?x.lineTo(p[0],p[1]):x.moveTo(p[0],p[1]);}x.stroke();x.setLineDash([]);
 // camera footprint
 if(f[14]&&f[14].length===8){x.fillStyle='rgba(46,139,87,.18)';x.strokeStyle='#2E8B57';x.beginPath();for(let k=0;k<4;k++){const p=P(f[14][2*k],f[14][2*k+1]);k?x.lineTo(p[0],p[1]):x.moveTo(p[0],p[1]);}x.closePath();x.fill();x.stroke();}
 // marker + accuracy circle
 a=P(R.marker[0],R.marker[1]);x.fillStyle=fg;x.fillRect(a[0]-5,a[1]-5,10,10);x.strokeStyle='#C0282D';x.setLineDash([3,3]);x.beginPath();x.arc(a[0],a[1],R.limits.acc*sc,0,7);x.stroke();x.setLineDash([]);
 // detections so far
 const di=idx(R.detections,t);x.fillStyle='rgba(192,40,45,.55)';for(let k=0;k<=di;k++){const p=P(R.detections[k][1],R.detections[k][2]);x.beginPath();x.arc(p[0],p[1],2.5,0,7);x.fill();}
 // reported marker
 if(R.report&&R.report.t&&t>=R.report.t){a=P(R.report.n,R.report.e);x.strokeStyle='#C0282D';x.lineWidth=3;x.beginPath();x.moveTo(a[0]-7,a[1]-7);x.lineTo(a[0]+7,a[1]+7);x.moveTo(a[0]+7,a[1]-7);x.lineTo(a[0]-7,a[1]+7);x.stroke();x.lineWidth=1;}
 // drone
 a=P(f[1],f[2]);const yaw=f[7]*Math.PI/180;const col=MODE_COL[R.modes[f[12]]]||'#555';
 x.save();x.translate(a[0],a[1]);x.rotate(yaw);x.fillStyle=col;x.strokeStyle='#fff';x.lineWidth=1.5;x.beginPath();x.moveTo(0,-12);x.lineTo(8,9);x.lineTo(0,4);x.lineTo(-8,9);x.closePath();x.fill();x.stroke();x.restore();
 // legend
 x.font='11px system-ui';const L=[['#4682B4','true path'],['#FF9900',"Pi's estimate"],['#777','setpoints'],['#2E8B57','camera footprint'],['#C0282D','marker fixes / reported ✕'],[fg,'marker (30 cm circle)']];
 L.forEach((l,k)=>{x.fillStyle=l[0];x.fillRect(10,10+k*15,10,10);x.fillStyle=fg;x.fillText(l[1],25,19+k*15);});
 x.fillStyle=fg;x.fillText('N ↑   grid 5 m',W-90,H-10);
}
// ---------------- strips
function drawStrip(){
 const [x,W,H]=fit(document.getElementById('strip'));x.clearRect(0,0,W,H);
 const L=40,Rr=10,h1=(H-30)*0.6,h2=(H-30)*0.4,y1=5,y2=y1+h1+15;
 const X=tt=>L+(tt-T0)/(T1-T0)*(W-L-Rr);
 R.phase_spans.forEach((p,k)=>{const a=p[0],b=k+1<R.phase_spans.length?R.phase_spans[k+1][0]:T1;x.fillStyle=PH_COL[p[1]]||'#f4f4f4';if(dark())x.globalAlpha=.25;x.fillRect(X(a),y1,X(b)-X(a),h1+h2+15);x.globalAlpha=1;});
 const amax=Math.max(R.limits.alt*1.15,...F.map(f=>f[3]));const smax=Math.max(R.limits.speed*1.4,...F.map(f=>f[10]));
 const Y1=v=>y1+h1-v/amax*h1,Y2=v=>y2+h2-v/smax*h2;
 const line=(sel,Y,col,dash)=>{x.strokeStyle=col;x.setLineDash(dash||[]);x.beginPath();F.forEach((f,k)=>{const p=[X(f[0]),Y(sel(f))];k?x.lineTo(...p):x.moveTo(...p);});x.stroke();x.setLineDash([]);};
 line(f=>f[3],Y1,'#4682B4');line(f=>f[6],Y1,'#FF9900',[3,2]);line(f=>f[10],Y2,'#d07000');
 x.strokeStyle='#C0282D';x.setLineDash([5,3]);x.beginPath();x.moveTo(L,Y1(R.limits.alt));x.lineTo(W-Rr,Y1(R.limits.alt));x.moveTo(L,Y2(R.limits.speed));x.lineTo(W-Rr,Y2(R.limits.speed));x.stroke();x.setLineDash([]);
 R.events.filter(e=>e.kind==='pilot'||e.kind==='fault').forEach(e=>{x.strokeStyle=e.kind==='fault'?'#8b0000':'#C0282D';x.beginPath();x.moveTo(X(e.t),y1);x.lineTo(X(e.t),y2+h2);x.stroke();});
 const fg=dark()?'#ccd':'#333';x.fillStyle=fg;x.font='10px system-ui';x.fillText('alt m',2,y1+10);x.fillText(amax.toFixed(1),2,y1+22);x.fillText('m/s',2,y2+10);
 x.strokeStyle=fg;x.lineWidth=2;x.beginPath();x.moveTo(X(t),0);x.lineTo(X(t),H);x.stroke();x.lineWidth=1;
}
document.getElementById('strip').addEventListener('click',ev=>{const r=ev.target.getBoundingClientRect();const L=40,Rr=10;seek(T0+(ev.clientX-r.left-L)/(r.width-L-Rr)*(T1-T0));});
// ---------------- readouts + events
const ev=document.getElementById('ev');
R.events.forEach((e,k)=>{const d=document.createElement('div');d.className='k-'+e.kind;d.dataset.t=e.t;d.innerHTML=`<b>${e.t.toFixed(1)} s</b> ${e.text}`;d.onclick=()=>seek(e.t-0.5);ev.appendChild(d);});
document.getElementById('chk').innerHTML=R.checks.map(c=>`<tr><td>${c[0]} ${c[1]}</td><td>${c[2]}<br><span class=mut>${c[3]}</span></td></tr>`).join('');
function ro(){
 const f=F[Math.max(0,idx(F,t))];const mode=R.modes[f[12]],ph=R.phases[f[13]];
 const sp=R.setpoints[idx(R.setpoints,t)];const sk=R.sticks[idx(R.sticks,t)];
 const wi=idx(WIFI,t);const w=wi>=0?WIFI[wi]:null;
 const nd=idx(R.detections,t)+1;const err=Math.hypot(f[4]-f[1],f[5]-f[2]);
 const rows=[['time',`<span class=big>${t.toFixed(1)} s</span>`],['Pi phase',`<span class=big>${ph}</span>`],
 ['FC mode',`<span class=pill style="background:${MODE_COL[mode]||'#555'}">${mode}</span>`],
 ['position N / E',`${f[1].toFixed(2)} / ${f[2].toFixed(2)} m`],['altitude (true / Pi est.)',`${f[3].toFixed(2)} / ${f[6].toFixed(2)} m ${f[3]>R.limits.alt?'⚠ over 2 m':''}`],
 ['horizontal speed',`${f[10].toFixed(2)} m/s ${f[10]>R.limits.speed?'⚠':''}`],['nav error (horiz.)',`${(err*100).toFixed(1)} cm`],
 ['roll / pitch / yaw',`${f[8].toFixed(1)}° / ${f[9].toFixed(1)}° / ${f[7].toFixed(0)}°`],['Wi-Fi distance to base',`${f[11].toFixed(1)} m (range ${R.wifi_range} m)`],
 ['last setpoint (Pi→FC)',sp?`N ${sp[1].toFixed(2)} E ${sp[2].toFixed(2)} alt ${(-sp[3]).toFixed(2)} <span class=mut>(${(t-sp[0]).toFixed(1)} s ago)</span>`:'—'],
 ['ELRS sticks',sk?`P ${sk[1]} R ${sk[2]} T ${sk[3]} Y ${sk[4]} <span class=mut>(${(t-sk[0]).toFixed(2)} s ago)</span>`:'—'],
 ['last Wi-Fi msg',w?`${w[1]==='pi'?'Pi→rover':'rover→Pi'} ${w[2]} ${w[4]} B ${w[3]?'delivered':'<b style=color:#C0282D>BLOCKED ('+w[5]+')</b>'} <span class=mut>(${(t-w[0]).toFixed(1)} s ago)</span>`:'—'],
 ['marker fixes so far',`${nd}`]];
 document.getElementById('ro').innerHTML=rows.map(r=>`<tr><td>${r[0]}</td><td>${r[1]}</td></tr>`).join('');
 let cur=null;ev.querySelectorAll('div').forEach(d=>{const et=+d.dataset.t;d.classList.toggle('fut',et>t);d.classList.remove('now');if(et<=t)cur=d;});
 if(cur){cur.classList.add('now');}
}
function render(){drawTop();drawStrip();ro();slider.value=Math.round((t-T0)/(T1-T0)*1000);document.getElementById('tlabel').textContent=t.toFixed(1)+' / '+T1.toFixed(0)+' s';}
function seek(v){t=Math.min(T1,Math.max(T0,v));render();const n=ev.querySelector('.now');if(n)n.scrollIntoView({block:'nearest'});}
slider.addEventListener('input',()=>seek(T0+slider.value/1000*(T1-T0)));
document.getElementById('back').onclick=()=>seek(t-5);document.getElementById('fwd').onclick=()=>seek(t+5);
['follow','trail'].forEach(id=>document.getElementById(id).onchange=render);
const pb=document.getElementById('play');pb.onclick=()=>{playing=!playing;if(playing&&t>=T1)t=T0;pb.textContent=playing?'⏸ Pause':'▶ Play';last=null;requestAnimationFrame(step);};
function step(ts){if(!playing)return;if(last!==null){t+=(ts-last)/1000*(+document.getElementById('spd').value);if(t>=T1){t=T1;playing=false;pb.textContent='▶ Play';}}last=ts;render();if(playing)requestAnimationFrame(step);}
addEventListener('resize',render);addEventListener('keydown',e=>{if(e.code==='Space'){e.preventDefault();pb.click();}if(e.code==='ArrowRight')seek(t+1);if(e.code==='ArrowLeft')seek(t-1);});
render();
</script></body></html>"""


# ---------------------------------------------------------------------------- GIF
def make_gif(rp: dict, path: Path, sim_seconds_per_frame: float = 1.0, fps: int = 12, max_frames: int = 400) -> Path:
    """Animated GIF of the replay (top view + altitude strip). Needs only matplotlib + Pillow."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    from matplotlib.patches import Polygon, Rectangle

    F = rp["frames"]
    t = np.array([f[0] for f in F])
    n, e, alt = np.array([f[1] for f in F]), np.array([f[2] for f in F]), np.array([f[3] for f in F])
    T0, T1 = float(t[0]), float(t[-1])
    step = max(sim_seconds_per_frame, (T1 - T0) / max_frames)
    times = np.arange(T0, T1 + step, step)
    mode_col = {"OFFBOARD": "#4682B4", "TAKEOFF": "#87C8E8", "HOLD": "#888888", "POSCTL": "#C0282D",
                "RETURN_TO_LAUNCH": "#FF9900", "LAND": "#7B5EA7"}

    fig = plt.figure(figsize=(9.6, 5.4), dpi=80)
    ax = fig.add_axes([0.06, 0.1, 0.5, 0.82])
    ax2 = fig.add_axes([0.63, 0.45, 0.34, 0.27])
    ax3 = fig.add_axes([0.63, 0.1, 0.34, 0.27])
    o, s = rp["field"]["origin"], rp["field"]["size"]
    ax.add_patch(Rectangle((o[1], o[0]), s[1], s[0], fill=False, ls="--", ec="0.6"))
    c, z = rp["aoi"]["center"], rp["aoi"]["size"]
    ax.add_patch(Rectangle((c[1] - z[1] / 2, c[0] - z[0] / 2), z[1], z[0], fc="#FF990022", ec="#FF9900"))
    ax.plot(rp["marker"][1], rp["marker"][0], "ks", ms=6)
    ax.plot(0, 0, "^", color="#2E8B57", ms=8)
    ax.set_xlim(o[1] - 1, o[1] + s[1] + 1); ax.set_ylim(o[0] - 1, o[0] + s[0] + 1); ax.set_aspect("equal")
    ax.set_xlabel("East [m]"); ax.set_ylabel("North [m]")
    trail, = ax.plot([], [], color="#4682B4", lw=1.5)
    det_sc = ax.scatter([], [], s=6, c="#C0282D")
    fp_patch = Polygon(np.zeros((4, 2)), closed=True, fc="#2E8B5730", ec="#2E8B57")
    ax.add_patch(fp_patch)
    drone, = ax.plot([], [], "o", ms=8, mec="w")
    title = ax.set_title("", fontsize=10, loc="left")
    ax2.plot(t, alt, color="#4682B4", lw=1); ax2.axhline(rp["limits"]["alt"], color="#C0282D", ls="--", lw=1)
    ax2.set_ylabel("alt [m]", fontsize=8); ax2.tick_params(labelsize=7)
    cur2 = ax2.axvline(T0, color="k", lw=1)
    spd = np.array([f[10] for f in F])
    ax3.plot(t, spd, color="#FF9900", lw=0.8); ax3.axhline(rp["limits"]["speed"], color="#C0282D", ls="--", lw=1)
    ax3.set_ylabel("speed [m/s]", fontsize=8); ax3.set_xlabel("time [s]", fontsize=8); ax3.tick_params(labelsize=7)
    cur3 = ax3.axvline(T0, color="k", lw=1)
    ev_txt = fig.text(0.63, 0.97, "", fontsize=7.5, va="top", family="monospace")
    dets = np.array([[d[0], d[1], d[2]] for d in rp["detections"]]) if rp["detections"] else np.zeros((0, 3))

    def upd(tt):
        i = max(0, int(np.searchsorted(t, tt, side="right")) - 1)
        f = F[i]
        trail.set_data(e[:i + 1], n[:i + 1])
        mode = rp["modes"][f[12]]
        drone.set_data([f[2]], [f[1]])
        drone.set_color(mode_col.get(mode, "#555"))
        if f[14] and len(f[14]) == 8:
            fp_patch.set_xy(np.array(f[14]).reshape(4, 2)[:, ::-1])
            fp_patch.set_visible(True)
        else:
            fp_patch.set_visible(False)
        d = dets[dets[:, 0] <= tt] if len(dets) else dets
        det_sc.set_offsets(d[:, [2, 1]] if len(d) else np.zeros((0, 2)))
        title.set_text(f"{rp['scenario']}  t={tt:5.1f}s  phase {rp['phases'][f[13]]}  FC {mode}")
        cur2.set_xdata([tt, tt]); cur3.set_xdata([tt, tt])
        past = [x for x in rp["events"] if x["t"] <= tt][-4:]
        ev_txt.set_text("\n".join(f"{x['t']:6.1f}s  {x['text']}" for x in past))
        return trail, drone, fp_patch, det_sc, title, cur2, cur3, ev_txt

    anim = FuncAnimation(fig, upd, frames=times, blit=False)
    anim.save(str(path), writer=PillowWriter(fps=fps))
    plt.close(fig)
    return path
