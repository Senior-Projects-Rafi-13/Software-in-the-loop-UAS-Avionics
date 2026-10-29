"""Self-contained HTML dashboard for one run (no internet needed - open it in any browser).

Contents: requirement checks, data-stream summary, every figure, and a
message inspector that lets you filter any stream by time / text.
"""
from __future__ import annotations

import base64
import html
import json
from pathlib import Path

INSPECT_MAX_ROWS = 4000   # per stream, evenly down-sampled (full data is in streams/*.csv)


def _thin(rows: list[dict], n: int) -> list[dict]:
    if len(rows) <= n:
        return rows
    step = len(rows) / n
    return [rows[int(i * step)] for i in range(n)]


def write_dashboard(cfg: dict, res: dict, streams: dict, figures: list[Path], out: Path) -> Path:
    from core.recorder import STREAMS

    def conv(o):
        try:
            return o.item()
        except Exception:
            return str(o)

    data = {k: _thin(v, INSPECT_MAX_ROWS) for k, v in streams.items()}
    data_json = json.dumps(data, default=conv).replace("</", "<\\/")
    catalog = dict(STREAMS)
    for k in streams:
        catalog.setdefault(k, ("Pi program", "-", "Recorded by the companion program (pi.record)"))
    meta_json = json.dumps({k: {"from": a, "to": b, "desc": c, "total": len(streams.get(k, []))}
                            for k, (a, b, c) in catalog.items()})

    n_fail = sum(c["status"] == "FAIL" for c in res["checks"])
    status = "PASS" if n_fail == 0 else f"FAIL ({n_fail})"
    chk_rows = "".join(
        f"<tr class='s-{c['status'].lower()}'><td>{c['status']}</td><td>{html.escape(str(c['id']))}</td>"
        f"<td>{html.escape(str(c['requirement']))}</td><td>{html.escape(str(c['value']))}</td>"
        f"<td>{html.escape(str(c['limit']))}</td><td>{html.escape(str(c['note']))}</td></tr>" for c in res["checks"])
    ss = res.get("stream_summary", [])
    st_rows = "".join(
        f"<tr><td><a href='#' onclick=\"pick('{s['stream']}');return false\">{s['stream']}</a></td>"
        f"<td>{html.escape(s['from'])}</td><td>{html.escape(s['to'])}</td><td>{s['messages']}</td>"
        f"<td>{s['rate_hz']}</td><td>{'' if s['max_gap_s'] is None else s['max_gap_s']}</td>"
        f"<td>{'' if s['blocked'] is None else s['blocked']}</td>"
        f"<td>{'' if not s['bytes'] else s['bytes']}</td>"
        f"<td><a href='streams/{s['stream']}.csv'>csv</a></td><td class='d'>{html.escape(s['description'])}</td></tr>"
        for s in ss)
    figs = ""
    for f in figures:
        b64 = base64.b64encode(f.read_bytes()).decode()
        figs += (f"<figure><figcaption>{html.escape(f.stem.split('_', 1)[-1].replace('_', ' '))}</figcaption>"
                 f"<img loading='lazy' src='data:image/png;base64,{b64}'></figure>")
    phases = " → ".join(f"{p} ({t:.0f}s)" for t, p in res.get("phases", []))
    rep = res.get("report")
    rep_txt = (f"N {rep['n']:.3f} m, E {rep['e']:.3f} m (lat {rep['lat']:.7f}, lon {rep['lon']:.7f}), "
               f"{rep['samples']} fixes") if rep else "none"

    page = f"""<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>SIL run - {html.escape(res['scenario'])}</title>
<style>
:root{{--bg:#fff;--fg:#1d2329;--mut:#667;--line:#dde3e8;--card:#f6f8fa;--pass:#e6f4ea;--fail:#fde7e7;--info:#eef3fb;--acc:#17607F}}
@media (prefers-color-scheme:dark){{:root{{--bg:#15191d;--fg:#e4e8ec;--mut:#9aa5b1;--line:#2c343c;--card:#1d2328;--pass:#16301f;--fail:#3a1d1d;--info:#1c2636;--acc:#6fb7d6}}
 figure img{{background:#fff}}}}
body{{margin:0;font:14px/1.45 system-ui,Segoe UI,Arial,sans-serif;background:var(--bg);color:var(--fg)}}
main{{max-width:1300px;margin:0 auto;padding:16px}}
h1{{font-size:20px;margin:4px 0}} h2{{font-size:16px;margin:24px 0 8px;color:var(--acc)}}
.meta{{color:var(--mut);font-size:13px}} .badge{{display:inline-block;padding:2px 10px;border-radius:12px;font-weight:600}}
.ok{{background:var(--pass)}} .bad{{background:var(--fail)}}
table{{border-collapse:collapse;width:100%;font-size:12.5px}} th,td{{border-bottom:1px solid var(--line);padding:4px 6px;text-align:left;vertical-align:top}}
th{{background:var(--card);position:sticky;top:0}} .s-pass td:first-child{{background:var(--pass)}} .s-fail td:first-child{{background:var(--fail)}}
.s-info td:first-child,.s-xfail td:first-child{{background:var(--info)}} td.d{{color:var(--mut)}}
.scroll{{overflow-x:auto}} figure{{margin:12px 0;background:var(--card);padding:8px;border-radius:8px}}
figcaption{{font-weight:600;margin-bottom:4px;text-transform:capitalize}} figure img{{max-width:100%;height:auto;display:block}}
.ctl{{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin:6px 0}} select,input{{font:inherit;padding:3px 6px;background:var(--bg);color:var(--fg);border:1px solid var(--line);border-radius:4px}}
#insp{{max-height:520px;overflow:auto;border:1px solid var(--line);border-radius:6px}} #insp td{{font-family:ui-monospace,Consolas,monospace;font-size:12px;white-space:nowrap}}
</style></head><body><main>
<h1>SIL run: {html.escape(res['scenario'])} <span class="badge {'ok' if n_fail == 0 else 'bad'}">{status}</span></h1>
<div class="meta">Pi program <b>{res.get('companion_program')}</b> · backend <b>{res['backend']}</b> · GPS error 1-sigma {res['gps_sigma_m'][0]} m horiz / {res['gps_sigma_m'][1]} m vert
 · seed {res.get('seed')} · result <b>{res['mission_result']}</b> · marker truth N {res['marker_truth'][0]:.2f} / E {res['marker_truth'][1]:.2f} m · reported: {rep_txt}</div>
<div class="meta">{html.escape(res.get('description') or '')}</div>
<div class="meta">phases: {html.escape(phases)}</div>
<p><a class="badge ok" style="text-decoration:none" href="replay.html">▶ Open the interactive flight replay</a>
 <span class="meta">(time slider, camera footprint, live readouts, event log)</span></p>

<h2>Requirement checks</h2><div class="scroll"><table><tr><th>Status</th><th>ID</th><th>Requirement</th><th>Value</th><th>Limit</th><th>Note</th></tr>{chk_rows}</table></div>

<h2>Data streams between components</h2>
<div class="meta">Click a stream to open it in the inspector below. Full data: <code>streams/*.csv</code> next to this file.</div>
<div class="scroll"><table><tr><th>Stream</th><th>From</th><th>To</th><th>Msgs</th><th>Rate Hz</th><th>Max gap s</th><th>Blocked</th><th>Bytes</th><th></th><th>What</th></tr>{st_rows}</table></div>

<h2>Message inspector</h2>
<div class="ctl"><label>Stream <select id="s"></select></label>
<label>t from <input id="t0" type="number" step="0.1" style="width:90px"></label><label>to <input id="t1" type="number" step="0.1" style="width:90px"></label>
<label>contains <input id="q" placeholder="e.g. RETURN, marker_report, true" style="width:200px"></label>
<span class="meta" id="cnt"></span></div>
<div id="insp"></div>

<h2>Figures</h2>{figs}
</main>
<script>
const DATA={data_json};
const META={meta_json};
const sel=document.getElementById('s');
Object.keys(META).forEach(k=>{{const o=document.createElement('option');o.value=k;o.textContent=k+'  ('+META[k].total+' msgs, '+META[k].from+' -> '+META[k].to+')';sel.appendChild(o);}});
function pick(k){{sel.value=k;render();document.getElementById('insp').scrollIntoView({{behavior:'smooth'}});}}
function render(){{
 const rows=DATA[sel.value]||[];const t0=parseFloat(document.getElementById('t0').value);const t1=parseFloat(document.getElementById('t1').value);
 const q=document.getElementById('q').value.toLowerCase();
 let f=rows.filter(r=>(isNaN(t0)||r.t>=t0)&&(isNaN(t1)||r.t<=t1)&&(!q||JSON.stringify(r).toLowerCase().includes(q)));
 const cols=[...new Set(f.slice(0,200).flatMap(r=>Object.keys(r)))];
 document.getElementById('cnt').textContent=f.length+' rows shown of '+rows.length+' in view ('+META[sel.value].total+' recorded; inspector keeps up to {INSPECT_MAX_ROWS}, CSV has all)';
 const lim=f.slice(0,1500);
 let h='<table><tr>'+cols.map(c=>'<th>'+c+'</th>').join('')+'</tr>';
 for(const r of lim){{h+='<tr>'+cols.map(c=>'<td>'+(r[c]===undefined||r[c]===null?'':String(r[c]))+'</td>').join('')+'</tr>';}}
 document.getElementById('insp').innerHTML=h+'</table>'+(f.length>1500?'<div class=meta>first 1500 rows - narrow the time range</div>':'');
}}
['s','t0','t1','q'].forEach(id=>document.getElementById(id).addEventListener('input',render));
sel.value='pi_to_fc.setpoint';render();
</script></body></html>"""
    p = out / "dashboard.html"
    p.write_text(page, encoding="utf-8")
    return p
