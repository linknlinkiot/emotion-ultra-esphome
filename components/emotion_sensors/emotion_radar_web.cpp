#include "emotion_radar_web.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <errno.h>
#include <string>
#include <sys/select.h>
#include <sys/socket.h>

#include "emotion_radar.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esphome/components/web_server_base/web_server_base.h"
#include "esphome/components/web_server_idf/web_server_idf.h"
#include "freertos/FreeRTOS.h"

using namespace esphome;
using namespace esphome::web_server_idf;

namespace {

constexpr char kTag[] = "emotion_radar_web";
constexpr uint16_t kGridRowMask = 0x03FFU;
constexpr uint16_t kMaxDurationSeconds = 64800U;

bool parse_uint16_exact(const std::string &token, uint16_t max_val, uint16_t *out)
{
    if (token.empty() || out == nullptr) {
        return false;
    }
    for (char ch : token) {
        if (!std::isdigit(static_cast<unsigned char>(ch))) {
            return false;
        }
    }
    char *end = nullptr;
    const unsigned long val = std::strtoul(token.c_str(), &end, 10);
    if (end == token.c_str() || *end != '\0' || val > max_val) {
        return false;
    }
    *out = static_cast<uint16_t>(val);
    return true;
}

bool parse_grid_row_csv(const std::string &csv, uint16_t out_rows[10])
{
    size_t start = 0;
    for (size_t row = 0; row < 10; ++row) {
        const size_t comma = csv.find(',', start);
        if (row < 9 && comma == std::string::npos) {
            return false;
        }
        if (row == 9 && comma != std::string::npos) {
            return false;
        }
        const std::string token = (comma == std::string::npos)
                                      ? csv.substr(start)
                                      : csv.substr(start, comma - start);
        if (!parse_uint16_exact(token, kGridRowMask, &out_rows[row])) {
            return false;
        }
        start = comma + 1;
    }
    return true;
}

std::string build_status_json()
{
    emotion_radar_state_t state = {};
    emotion_radar_config_t cfg = {};
    const bool has_state = (emotion_radar_get_state(&state) == ESP_OK);
    const bool has_cfg = (emotion_radar_get_config(&cfg) == ESP_OK);

    std::string j;
    j.reserve(1536);
    char buf[192];

    j += "{";
    snprintf(buf, sizeof(buf),
             "\"occupied\":%s,\"target_count\":%u,",
             (has_state && state.occupied) ? "true" : "false",
             has_state ? static_cast<unsigned>(state.target_count) : 0U);
    j += buf;

    j += "\"area_occupied\":[";
    for (size_t i = 0; i < 4; ++i) {
        if (i > 0) j += ",";
        j += (has_state && state.area_occupied[i]) ? "true" : "false";
    }
    j += "],\"area_target_count\":[";
    for (size_t i = 0; i < 4; ++i) {
        if (i > 0) j += ",";
        snprintf(buf, sizeof(buf), "%u",
                 has_state ? static_cast<unsigned>(state.area_target_count[i]) : 0U);
        j += buf;
    }

    j += "],\"targets\":[";
    const size_t n_targets = has_state
        ? std::min<size_t>(state.target_count, EMOTION_RADAR_MAX_TARGETS)
        : 0;
    for (size_t i = 0; i < n_targets; ++i) {
        if (i > 0) j += ",";
        const float x = std::isfinite(state.target_x[i]) ? state.target_x[i] : 0.0F;
        const float y = std::isfinite(state.target_y[i]) ? state.target_y[i] : 0.0F;
        const float z = std::isfinite(state.target_z[i]) ? state.target_z[i] : 0.0F;
        snprintf(buf, sizeof(buf), "{\"x\":%.2f,\"y\":%.2f,\"z\":%.2f}", x, y, z);
        j += buf;
    }

    j += "],\"grids\":[";
    for (size_t area = 0; area < 4; ++area) {
        if (area > 0) j += ",";
        j += "[";
        for (size_t row = 0; row < 10; ++row) {
            if (row > 0) j += ",";
            snprintf(buf, sizeof(buf), "%u",
                     has_cfg ? static_cast<unsigned>(cfg.detect_grids[area][row] & kGridRowMask) : 0U);
            j += buf;
        }
        j += "]";
    }

    j += "],\"duration\":[";
    for (size_t i = 0; i < 4; ++i) {
        if (i > 0) j += ",";
        snprintf(buf, sizeof(buf), "%u",
                 has_cfg ? static_cast<unsigned>(cfg.duration_seconds[i]) : 0U);
        j += buf;
    }
    j += "],\"active_duration\":[";
    for (size_t i = 0; i < 4; ++i) {
        if (i > 0) j += ",";
        snprintf(buf, sizeof(buf), "%u",
                 has_cfg ? static_cast<unsigned>(cfg.active_duration_seconds[i]) : 0U);
        j += buf;
    }
    snprintf(buf, sizeof(buf), "],\"delay_seconds\":%u}",
             has_cfg ? static_cast<unsigned>(cfg.delay_seconds) : 60U);
    j += buf;
    return j;
}

const char kRadarPageHtml[] = R"HTML(<!DOCTYPE html><html lang="en"><head><meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>60 GHz Radar Zone Grid</title>
<style>
:root{--p:#0284c7;--p-h:#0369a1;--bg:#f1f5f9;--card:#fff;--text:#1e293b;--muted:#64748b;--border:#cbd5e1;
--z0:#2563eb;--z1:#16a34a;--z2:#d97706;--z3:#9333ea;}
*{box-sizing:border-box;}
body{font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,sans-serif;background:var(--bg);color:var(--text);margin:0;padding:16px;display:flex;justify-content:center;}
.card{background:var(--card);border-radius:12px;box-shadow:0 4px 6px -1px rgba(0,0,0,.1);max-width:740px;width:100%;padding:22px;}
.hdr{display:flex;justify-content:space-between;align-items:flex-start;gap:12px;flex-wrap:wrap;}
h2{margin:0 0 4px;font-size:21px;color:#0f172a;}
.sub{color:var(--muted);font-size:13px;margin:0 0 14px;}
.top-bar{display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:10px;background:#f8fafc;border:1px solid var(--border);border-radius:8px;padding:10px 14px;margin-bottom:14px;font-size:13px;}
.dot{width:10px;height:10px;border-radius:50%;display:inline-block;margin-right:6px;}
.dot-on{background:#16a34a;box-shadow:0 0 0 3px rgba(22,163,74,.25);}
.dot-off{background:#94a3b8;}
.tabs{display:grid;grid-template-columns:repeat(4,1fr);gap:8px;margin-bottom:12px;}
.tab{border:2px solid var(--border);border-radius:8px;padding:8px 6px;background:#fff;cursor:pointer;text-align:center;font-size:13px;font-weight:600;transition:all .15s;}
.tab .meta{display:block;font-size:11px;font-weight:500;color:var(--muted);margin-top:2px;}
.tab.active[data-z="0"]{border-color:var(--z0);background:#eff6ff;color:#1d4ed8;}
.tab.active[data-z="1"]{border-color:var(--z1);background:#f0fdf4;color:#15803d;}
.tab.active[data-z="2"]{border-color:var(--z2);background:#fffbeb;color:#b45309;}
.tab.active[data-z="3"]{border-color:var(--z3);background:#faf5ff;color:#7e22ce;}
.tools{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin-bottom:12px;}
.btn{padding:8px 14px;border-radius:6px;font-size:13px;font-weight:600;cursor:pointer;border:none;text-decoration:none;display:inline-flex;align-items:center;justify-content:center;}
.btn-p{background:var(--p);color:#fff;}.btn-p:hover{background:var(--p-h);}
.btn-sec{background:#e2e8f0;color:#334155;}.btn-sec:hover{background:#cbd5e1;}
.btn-sm{padding:6px 10px;font-size:12px;}
.grid-shell{display:flex;gap:8px;align-items:stretch;margin-bottom:6px;user-select:none;-webkit-user-select:none;}
.y-axis{display:flex;flex-direction:column;justify-content:space-between;font-size:11px;color:var(--muted);text-align:right;padding:2px 0;min-width:34px;}
.grid-wrap{position:relative;flex:1;aspect-ratio:1/1;max-width:540px;border:2px solid #94a3b8;border-radius:6px;overflow:hidden;background:#f8fafc;touch-action:none;}
.grid{display:grid;grid-template-columns:repeat(10,1fr);grid-template-rows:repeat(10,1fr);width:100%;height:100%;}
.cell{border-right:1px solid #e2e8f0;border-bottom:1px solid #e2e8f0;position:relative;cursor:crosshair;}
.cell:nth-child(10n){border-right:none;}
.cell.mid-x{border-right:1px dashed #94a3b8;}
.cell-dots{position:absolute;bottom:2px;right:2px;display:flex;gap:2px;pointer-events:none;}
.zdot{width:6px;height:6px;border-radius:50%;opacity:.85;}
.live-layer{position:absolute;inset:0;pointer-events:none;}
.target-dot{position:absolute;width:12px;height:12px;border-radius:50%;background:#ef4444;border:2px solid #fff;box-shadow:0 0 6px rgba(239,68,68,.8);transform:translate(-50%,-50%);}
.target-lbl{position:absolute;transform:translate(-50%,-135%);background:rgba(15,23,42,.82);color:#fff;font-size:10px;padding:1px 4px;border-radius:3px;white-space:nowrap;}
.x-axis{display:flex;justify-content:space-between;margin-left:42px;max-width:540px;font-size:11px;color:var(--muted);margin-bottom:6px;}
.radar-origin{margin-left:42px;max-width:540px;text-align:center;font-size:11px;color:var(--p);font-weight:700;margin-bottom:14px;}
.params{display:grid;grid-template-columns:repeat(2,1fr);gap:10px;background:#f8fafc;border:1px solid var(--border);border-radius:8px;padding:12px;margin-bottom:14px;}
.params label{display:block;font-size:12px;font-weight:600;margin-bottom:4px;}
.params input{width:100%;padding:7px 10px;border:1px solid var(--border);border-radius:6px;font-size:13px;}
.actions{display:flex;gap:10px;flex-wrap:wrap;}
.actions .btn-p{flex:2;}.actions .btn-sec{flex:1;}
.msg{margin-top:10px;font-size:13px;font-weight:600;min-height:18px;}
.msg.ok{color:#15803d;}.msg.err{color:#b91c1c;}
@media(max-width:560px){.tabs{grid-template-columns:repeat(2,1fr);}.params{grid-template-columns:1fr;}}
</style></head><body>
<div class="card">
  <div class="hdr">
    <div>
      <h2 id="t_title">60 GHz Radar Zone Grid</h2>
      <p id="t_sub" class="sub">Each cell is 0.6 m × 0.6 m (X: -3.0..+3.0 m, Y: 0.0..6.0 m). Click or drag to paint zones 1–4.</p>
    </div>
  </div>

  <div class="top-bar">
    <div><span id="occ_dot" class="dot dot-off"></span><strong id="occ_text">--</strong> · <span id="t_tgt">Targets</span>: <strong id="tgt_cnt">0</strong></div>
    <label style="display:flex;align-items:center;gap:6px;cursor:pointer;font-size:12px;">
      <input type="checkbox" id="show_live" checked> <span id="t_live">Show Live Targets</span>
    </label>
  </div>

  <div class="tabs" id="tabs">
    <button type="button" class="tab active" data-z="0" onclick="selectZone(0)"><span class="zname">Zone 1</span><span class="meta" id="zmeta0">--</span></button>
    <button type="button" class="tab" data-z="1" onclick="selectZone(1)"><span class="zname">Zone 2</span><span class="meta" id="zmeta1">--</span></button>
    <button type="button" class="tab" data-z="2" onclick="selectZone(2)"><span class="zname">Zone 3</span><span class="meta" id="zmeta2">--</span></button>
    <button type="button" class="tab" data-z="3" onclick="selectZone(3)"><span class="zname">Zone 4</span><span class="meta" id="zmeta3">--</span></button>
  </div>

  <div class="tools">
    <button type="button" class="btn btn-sec btn-sm" id="t_fill" onclick="fillZone(true)">Select All</button>
    <button type="button" class="btn btn-sec btn-sm" id="t_clear" onclick="fillZone(false)">Clear Zone</button>
    <button type="button" class="btn btn-sec btn-sm" id="t_clear_all" onclick="clearAllZones()">Clear All Zones</button>
    <button type="button" class="btn btn-sec btn-sm" id="t_reload" onclick="loadConfig()">Reload Saved</button>
  </div>

  <div class="grid-shell">
    <div class="y-axis"><span>6.0m</span><span>4.8m</span><span>3.6m</span><span>2.4m</span><span>1.2m</span><span>0.0m</span></div>
    <div class="grid-wrap" id="grid_wrap">
      <div class="grid" id="grid"></div>
      <div class="live-layer" id="live_layer"></div>
    </div>
  </div>
  <div class="x-axis"><span>-3.0m</span><span>-1.8m</span><span>-0.6m</span><span>0.0m</span><span>+0.6m</span><span>+1.8m</span><span>+3.0m</span></div>
  <div class="radar-origin" id="t_origin">▲ Radar Sensor (0.0m, 0.0m) ▲</div>

  <div class="params">
    <div>
      <label id="t_act_lbl" for="inp_act">Trigger Delay (s) — active_duration</label>
      <input type="number" id="inp_act" min="0" max="64800" value="0" onchange="onParamInput()">
    </div>
    <div>
      <label id="t_dur_lbl" for="inp_dur">Absence Hold (s, 0 = global delay)</label>
      <input type="number" id="inp_dur" min="0" max="64800" value="60" onchange="onParamInput()">
    </div>
  </div>

  <div class="actions">
    <button type="button" class="btn btn-p" id="t_save" onclick="saveConfig()">Save &amp; Apply Zones</button>
    <a href="/" class="btn btn-sec" id="t_back">Back to Home</a>
  </div>
  <div class="msg" id="msg"></div>
</div>

<script>
const ZCOLORS=['rgba(37,99,235,0.42)','rgba(22,163,74,0.42)','rgba(217,119,6,0.42)','rgba(147,51,234,0.42)'];
const ZDOTS=['#2563eb','#16a34a','#d97706','#9333ea'];
let grids=[[0,0,0,0,0,0,0,0,0,0],[0,0,0,0,0,0,0,0,0,0],[0,0,0,0,0,0,0,0,0,0],[0,0,0,0,0,0,0,0,0,0]];
let dur=[60,60,60,60], act=[0,0,0,0], globalDelay=60;
let curZone=0, painting=false, paintVal=true, loaded=false;
const T={cells:'cells',occ:'Occupied',unocc:'Clear',
         saving:'Saving...',saved:'Saved to NVS and applied.',err:'Save failed: '};

function cellBit(z,r,c){return ((grids[z][r]>>c)&1)===1;}
function setCellBit(z,r,c,v){if(v)grids[z][r]|=(1<<c);else grids[z][r]&=~(1<<c);}
function zoneCellCount(z){let n=0;for(let r=0;r<10;r++)for(let c=0;c<10;c++)if(cellBit(z,r,c))n++;return n;}

function buildGrid(){
  const g=document.getElementById('grid');
  g.innerHTML='';
  for(let vy=9;vy>=0;vy--){
    for(let cx=0;cx<10;cx++){
      const el=document.createElement('div');
      el.className='cell'+(cx===4?' mid-x':'');
      el.dataset.r=vy; el.dataset.c=cx;
      el.title='X:['+(-3+cx*0.6).toFixed(1)+','+(-2.4+cx*0.6).toFixed(1)+')m Y:['+(vy*0.6).toFixed(1)+','+((vy+1)*0.6).toFixed(1)+')m';
      const dots=document.createElement('div');
      dots.className='cell-dots';
      el.appendChild(dots);
      g.appendChild(el);
    }
  }
  const gw=document.getElementById('grid_wrap');
  gw.addEventListener('pointerdown',e=>{
    const c=e.target.closest('.cell');if(!c)return;
    e.preventDefault();
    const r=+c.dataset.r, col=+c.dataset.c;
    painting=true;
    paintVal=!cellBit(curZone,r,col);
    setCellBit(curZone,r,col,paintVal);
    renderGrid();
  });
  window.addEventListener('pointerup',()=>{painting=false;});
  gw.addEventListener('pointermove',e=>{
    if(!painting)return;
    const el=document.elementFromPoint(e.clientX,e.clientY);
    const c=el&&el.closest?el.closest('.cell'):null;
    if(!c)return;
    const r=+c.dataset.r, col=+c.dataset.c;
    if(cellBit(curZone,r,col)!==paintVal){
      setCellBit(curZone,r,col,paintVal);
      renderGrid();
    }
  });
}

function renderGrid(){
  const t=T;
  document.querySelectorAll('#grid .cell').forEach(el=>{
    const r=+el.dataset.r, c=+el.dataset.c;
    el.style.background=cellBit(curZone,r,c)?ZCOLORS[curZone]:'';
    const dots=el.querySelector('.cell-dots');
    dots.innerHTML='';
    for(let z=0;z<4;z++){
      if(z!==curZone&&cellBit(z,r,c)){
        const d=document.createElement('span');
        d.className='zdot'; d.style.background=ZDOTS[z];
        dots.appendChild(d);
      }
    }
  });
  for(let z=0;z<4;z++){
    const m=document.getElementById('zmeta'+z);
    if(!m.dataset.live)m.textContent=zoneCellCount(z)+' '+t.cells;
  }
}

function selectZone(z){
  curZone=z;
  document.querySelectorAll('.tab').forEach((b,i)=>b.classList.toggle('active',i===z));
  document.getElementById('inp_act').value=act[z];
  document.getElementById('inp_dur').value=dur[z];
  renderGrid();
}

function onParamInput(){
  const a=parseInt(document.getElementById('inp_act').value,10);
  const d=parseInt(document.getElementById('inp_dur').value,10);
  act[curZone]=(isNaN(a)||a<0)?0:Math.min(64800,a);
  dur[curZone]=(isNaN(d)||d<0)?0:Math.min(64800,d);
}

function fillZone(v){
  for(let r=0;r<10;r++)grids[curZone][r]=v?1023:0;
  renderGrid();
}

function clearAllZones(){
  for(let z=0;z<4;z++)for(let r=0;r<10;r++)grids[z][r]=0;
  renderGrid();
}

function updateLive(st){
  const t=T;
  document.getElementById('occ_dot').className='dot '+(st.occupied?'dot-on':'dot-off');
  document.getElementById('occ_text').textContent=st.occupied?t.occ:t.unocc;
  document.getElementById('tgt_cnt').textContent=st.target_count;
  for(let z=0;z<4;z++){
    const m=document.getElementById('zmeta'+z);
    m.dataset.live='1';
    const occ=st.area_occupied[z]?t.occ:t.unocc;
    m.textContent=zoneCellCount(z)+' '+t.cells+' · '+occ+' ('+st.area_target_count[z]+')';
  }
  const layer=document.getElementById('live_layer');
  layer.innerHTML='';
  if(!document.getElementById('show_live').checked)return;
  (st.targets||[]).forEach((tg,idx)=>{
    const px=Math.max(0,Math.min(100,((tg.x+3.0)/6.0)*100));
    const py=Math.max(0,Math.min(100,(1.0-(tg.y/6.0))*100));
    const dot=document.createElement('div');
    dot.className='target-dot'; dot.style.left=px+'%'; dot.style.top=py+'%';
    const lbl=document.createElement('div');
    lbl.className='target-lbl'; lbl.style.left=px+'%'; lbl.style.top=py+'%';
    lbl.textContent='#'+(idx+1)+' ('+tg.x.toFixed(1)+','+tg.y.toFixed(1)+')';
    layer.appendChild(dot); layer.appendChild(lbl);
  });
}

async function pollStatus(applyCfg){
  try{
    const r=await fetch('/radar/status',{cache:'no-store'});
    if(!r.ok)return;
    const st=await r.json();
    if(applyCfg||!loaded){
      grids=st.grids.map(row=>row.slice());
      dur=st.duration.slice();
      act=st.active_duration.slice();
      globalDelay=st.delay_seconds||60;
      loaded=true;
      selectZone(curZone);
    }
    updateLive(st);
  }catch(e){}
}

function loadConfig(){
  document.getElementById('msg').textContent='';
  pollStatus(true);
}

async function saveConfig(){
  onParamInput();
  const t=T, m=document.getElementById('msg');
  m.className='msg'; m.textContent=t.saving;
  const body=new URLSearchParams();
  for(let z=0;z<4;z++){
    body.set('z'+z,grids[z].join(','));
    body.set('dur'+z,String(dur[z]));
    body.set('act'+z,String(act[z]));
  }
  try{
    const r=await fetch('/radar/save',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:body.toString()});
    const res=await r.json();
    if(r.ok&&res.ok){m.className='msg ok';m.textContent=t.saved;}
    else{m.className='msg err';m.textContent=t.err+(res.error||r.status);}
  }catch(e){m.className='msg err';m.textContent=t.err+e;}
}

buildGrid();
pollStatus(true);
setInterval(()=>pollStatus(false),600);
</script></body></html>)HTML";

void handle_stream_connect(AsyncWebServerRequest *request);

class RadarWebHandler final : public AsyncWebHandler {
 public:
    bool canHandle(AsyncWebServerRequest *request) const override
    {
        char url_buf[AsyncWebServerRequest::URL_BUF_SIZE];
        const StringRef url = request->url_to(url_buf);
        return url == "/radar" || url == "/radar/status" || url == "/radar/save" ||
               url == "/radar/stream";
    }

    void handleRequest(AsyncWebServerRequest *request) override
    {
        char url_buf[AsyncWebServerRequest::URL_BUF_SIZE];
        const StringRef url = request->url_to(url_buf);

        if (request->method() == HTTP_OPTIONS &&
            (url == "/radar/status" || url == "/radar/stream")) {
            httpd_req_t *req = *request;
            httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
            httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, OPTIONS");
            httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");
            request->send(204, "text/plain", "");
            return;
        }

        if (url == "/radar/status" && request->method() == HTTP_GET) {
            const std::string json = build_status_json();
            httpd_resp_set_hdr(*request, "Access-Control-Allow-Origin", "*");
            request->send(200, "application/json", json.c_str());
            return;
        }

        if (url == "/radar/stream" && request->method() == HTTP_GET) {
            handle_stream_connect(request);
            return;
        }

        if (url == "/radar" && request->method() == HTTP_GET) {
            request->send(200, "text/html", kRadarPageHtml);
            return;
        }

        if (url == "/radar/save" && request->method() == HTTP_POST) {
            emotion_radar_config_t cfg = {};
            if (emotion_radar_get_config(&cfg) != ESP_OK) {
                request->send(500, "application/json", "{\"ok\":false,\"error\":\"config unavailable\"}");
                return;
            }
            for (size_t z = 0; z < 4; ++z) {
                char key_z[8];
                char key_dur[8];
                char key_act[8];
                snprintf(key_z, sizeof(key_z), "z%u", static_cast<unsigned>(z));
                snprintf(key_dur, sizeof(key_dur), "dur%u", static_cast<unsigned>(z));
                snprintf(key_act, sizeof(key_act), "act%u", static_cast<unsigned>(z));

                if (!request->hasArg(key_z) ||
                    !parse_grid_row_csv(request->arg(key_z), cfg.detect_grids[z])) {
                    request->send(400, "application/json", "{\"ok\":false,\"error\":\"invalid grid\"}");
                    return;
                }
                if (request->hasArg(key_dur) &&
                    !parse_uint16_exact(request->arg(key_dur), kMaxDurationSeconds,
                                        &cfg.duration_seconds[z])) {
                    request->send(400, "application/json", "{\"ok\":false,\"error\":\"invalid duration\"}");
                    return;
                }
                if (request->hasArg(key_act) &&
                    !parse_uint16_exact(request->arg(key_act), kMaxDurationSeconds,
                                        &cfg.active_duration_seconds[z])) {
                    request->send(400, "application/json", "{\"ok\":false,\"error\":\"invalid active_duration\"}");
                    return;
                }
            }

            const esp_err_t err = emotion_radar_apply_config(&cfg);
            if (err != ESP_OK) {
                char err_json[96];
                snprintf(err_json, sizeof(err_json),
                         "{\"ok\":false,\"error\":\"%s\"}", esp_err_to_name(err));
                request->send(500, "application/json", err_json);
                return;
            }
            request->send(200, "application/json", "{\"ok\":true}");
            return;
        }

        request->send(405, "text/plain", "Method Not Allowed");
    }
};

bool s_registered = false;

constexpr size_t kMaxStreamClients = 2;
constexpr int64_t kStreamMinIntervalUs = 40000;  // 25 FPS max

struct StreamClient {
    httpd_handle_t hd;
    int fd;
    bool active;
};

StreamClient *s_stream_clients[kMaxStreamClients] = {};
portMUX_TYPE s_stream_lock = portMUX_INITIALIZER_UNLOCKED;
std::atomic<int> s_stream_client_count{0};
std::atomic<bool> s_flush_queued{false};
httpd_handle_t s_stream_hd = nullptr;
int64_t s_last_push_us = 0;
emotion_radar_live_frame_t *s_stream_frame = nullptr;

float clean_float(float v)
{
    return std::isfinite(v) ? v : 0.0F;
}

void stream_client_free(void *ctx)
{
    auto *client = static_cast<StreamClient *>(ctx);
    if (client == nullptr) {
        return;
    }
    bool removed = false;
    portENTER_CRITICAL(&s_stream_lock);
    for (size_t i = 0; i < kMaxStreamClients; ++i) {
        if (s_stream_clients[i] == client) {
            s_stream_clients[i] = nullptr;
            removed = true;
            break;
        }
    }
    portEXIT_CRITICAL(&s_stream_lock);
    if (removed) {
        s_stream_client_count.fetch_sub(1, std::memory_order_acq_rel);
    }
    delete client;
}

int send_chunk_nonblocking(int fd, const char *data, size_t len)
{
    ssize_t ret = send(fd, data, len, MSG_DONTWAIT);
    if (ret == static_cast<ssize_t>(len)) {
        return 1;
    }
    if (ret < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return 0;  // Nothing written; skip this frame cleanly
        }
        return -1;
    }
    if (ret == 0) {
        return -1;
    }

    size_t sent = static_cast<size_t>(ret);
    const int64_t deadline_us = esp_timer_get_time() + 50000;
    while (sent < len) {
        const int64_t now_us = esp_timer_get_time();
        if (now_us >= deadline_us) {
            return -1;
        }
        const int64_t rem_us = deadline_us - now_us;
        fd_set wfds;
        FD_ZERO(&wfds);
        FD_SET(fd, &wfds);
        struct timeval tv = {
            .tv_sec = 0,
            .tv_usec = static_cast<suseconds_t>(rem_us),
        };
        const int sel = ::select(fd + 1, nullptr, &wfds, nullptr, &tv);
        if (sel <= 0) {
            return -1;
        }
        ret = send(fd, data + sent, len - sent, MSG_DONTWAIT);
        if (ret > 0) {
            sent += static_cast<size_t>(ret);
        } else if (ret < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            continue;
        } else {
            return -1;
        }
    }
    return 1;
}

void build_stream_chunk(const emotion_radar_live_frame_t &frame,
                        const emotion_radar_state_t &state,
                        const emotion_radar_counter_state_t &cnt,
                        const emotion_radar_counter_config_t &cnt_cfg,
                        std::string &out)
{
    static std::string payload;
    payload.clear();
    if (payload.capacity() < 6144) {
        payload.reserve(6144);
    }

    char buf[192];
    snprintf(buf, sizeof(buf),
             "data: {\"ts\":%lld,\"seq\":%lu,\"occ\":%s,\"fn\":%u,"
             "\"in\":%lu,\"out\":%lu,\"net\":%ld,\"dx\":%.2f,\"dl\":%.2f,\"rt\":[",
             static_cast<long long>(frame.timestamp_ms),
             static_cast<unsigned long>(frame.seq),
             state.occupied ? "true" : "false",
             static_cast<unsigned>(state.target_count),
             static_cast<unsigned long>(cnt.enter_count),
             static_cast<unsigned long>(cnt.exit_count),
             static_cast<long>(cnt.net_count),
             clean_float(cnt_cfg.door_x_center_m),
             clean_float(cnt_cfg.hysteresis_half_m));
    payload += buf;

    const size_t rt_count = std::min<size_t>(frame.raw_target_count, EMOTION_RADAR_MAX_TARGETS);
    for (size_t i = 0; i < rt_count; ++i) {
        const auto &rt = frame.raw_targets[i];
        if (i > 0) payload += ",";
        snprintf(buf, sizeof(buf), "[%.2f,%.2f,%.2f,%ld,%.2f]",
                 clean_float(rt.x), clean_float(rt.y), clean_float(rt.z),
                 static_cast<long>(rt.track_id), clean_float(rt.velocity));
        payload += buf;
    }

    payload += "],\"t\":[";
    const size_t f_count = std::min<size_t>(state.target_count, EMOTION_RADAR_MAX_TARGETS);
    for (size_t i = 0; i < f_count; ++i) {
        if (i > 0) payload += ",";
        snprintf(buf, sizeof(buf), "[%.2f,%.2f,%.2f]",
                 clean_float(state.target_x[i]),
                 clean_float(state.target_y[i]),
                 clean_float(state.target_z[i]));
        payload += buf;
    }

    payload += "],\"p\":[";
    const size_t p_count = std::min<size_t>(frame.point_count, EMOTION_RADAR_MAX_POINTS);
    for (size_t i = 0; i < p_count; ++i) {
        const auto &pt = frame.points[i];
        if (i > 0) payload += ",";
        snprintf(buf, sizeof(buf), "[%.2f,%.2f,%.2f,%ld,%.2f]",
                 clean_float(pt.x), clean_float(pt.y), clean_float(pt.z),
                 static_cast<long>(pt.cluster_id), clean_float(pt.velocity));
        payload += buf;
    }
    payload += "],\"f\":[";
    const size_t fft_count = std::min<size_t>(frame.fft_bin_count, EMOTION_RADAR_RANGE_FFT_BINS);
    for (size_t i = 0; i < fft_count; ++i) {
        if (i > 0) payload += ",";
        snprintf(buf, sizeof(buf), "%.1f", clean_float(frame.fft_mag_db[i]));
        payload += buf;
    }
    payload += "]}\n\n";

    char chunk_hdr[24];
    const int hdr_len = snprintf(chunk_hdr, sizeof(chunk_hdr), "%zx\r\n", payload.size());
    out.clear();
    out.reserve(static_cast<size_t>(hdr_len) + payload.size() + 2);
    out.append(chunk_hdr, static_cast<size_t>(hdr_len));
    out.append(payload);
    out.append("\r\n", 2);
}

void flush_stream_work(void *)
{
    s_flush_queued.store(false, std::memory_order_release);
    if (s_stream_client_count.load(std::memory_order_acquire) <= 0) {
        return;
    }
    if (s_stream_frame == nullptr) {
        s_stream_frame = static_cast<emotion_radar_live_frame_t *>(heap_caps_calloc(
            1, sizeof(emotion_radar_live_frame_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (s_stream_frame == nullptr) {
            s_stream_frame = static_cast<emotion_radar_live_frame_t *>(heap_caps_calloc(
                1, sizeof(emotion_radar_live_frame_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        }
        if (s_stream_frame == nullptr) {
            return;
        }
    }

    emotion_radar_state_t state = {};
    emotion_radar_counter_state_t cnt = {};
    emotion_radar_counter_config_t cnt_cfg = {};
    if (emotion_radar_get_live_frame(s_stream_frame) != ESP_OK) {
        std::memset(s_stream_frame, 0, sizeof(*s_stream_frame));
    }
    (void)emotion_radar_get_state(&state);
    (void)emotion_radar_counter_get_state(&cnt);
    (void)emotion_radar_counter_get_config(&cnt_cfg);

    static std::string s_chunk_buf;
    if (s_chunk_buf.capacity() < 6144) {
        s_chunk_buf.reserve(6144);
    }
    build_stream_chunk(*s_stream_frame, state, cnt, cnt_cfg, s_chunk_buf);

    struct ClientSnap {
        httpd_handle_t hd;
        int fd;
        StreamClient *ptr;
    } snap[kMaxStreamClients] = {};
    size_t snap_count = 0;

    portENTER_CRITICAL(&s_stream_lock);
    for (size_t i = 0; i < kMaxStreamClients; ++i) {
        if (s_stream_clients[i] != nullptr && s_stream_clients[i]->active) {
            snap[snap_count++] = {
                s_stream_clients[i]->hd,
                s_stream_clients[i]->fd,
                s_stream_clients[i],
            };
        }
    }
    portEXIT_CRITICAL(&s_stream_lock);

    for (size_t i = 0; i < snap_count; ++i) {
        if (httpd_sess_get_ctx(snap[i].hd, snap[i].fd) != snap[i].ptr) {
            portENTER_CRITICAL(&s_stream_lock);
            for (size_t j = 0; j < kMaxStreamClients; ++j) {
                if (s_stream_clients[j] == snap[i].ptr) {
                    s_stream_clients[j] = nullptr;
                    s_stream_client_count.fetch_sub(1, std::memory_order_acq_rel);
                    break;
                }
            }
            portEXIT_CRITICAL(&s_stream_lock);
            continue;
        }
        httpd_sess_update_lru_counter(snap[i].hd, snap[i].fd);
        const int rc = send_chunk_nonblocking(snap[i].fd, s_chunk_buf.data(), s_chunk_buf.size());
        if (rc < 0) {
            httpd_sess_trigger_close(snap[i].hd, snap[i].fd);
        }
    }
}

void on_radar_frame(void *)
{
    if (s_stream_client_count.load(std::memory_order_acquire) <= 0) {
        return;
    }
    const int64_t now_us = esp_timer_get_time();
    if (s_last_push_us != 0 && (now_us - s_last_push_us) < kStreamMinIntervalUs) {
        return;
    }
    s_last_push_us = now_us;

    httpd_handle_t hd = nullptr;
    portENTER_CRITICAL(&s_stream_lock);
    hd = s_stream_hd;
    portEXIT_CRITICAL(&s_stream_lock);
    if (hd == nullptr) {
        return;
    }
    if (!s_flush_queued.exchange(true, std::memory_order_acq_rel)) {
        if (httpd_queue_work(hd, flush_stream_work, nullptr) != ESP_OK) {
            s_flush_queued.store(false, std::memory_order_release);
        }
    }
}

void handle_stream_connect(AsyncWebServerRequest *request)
{
    httpd_req_t *req = *request;
    if (req->sess_ctx != nullptr) {
        httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
        request->send(503, "text/plain", "session already active");
        return;
    }

    auto *client = new StreamClient{req->handle, httpd_req_to_sockfd(req), true};
    int slot = -1;
    portENTER_CRITICAL(&s_stream_lock);
    for (size_t i = 0; i < kMaxStreamClients; ++i) {
        if (s_stream_clients[i] == nullptr) {
            s_stream_clients[i] = client;
            slot = static_cast<int>(i);
            break;
        }
    }
    portEXIT_CRITICAL(&s_stream_lock);

    if (slot < 0) {
        delete client;
        httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
        request->send(503, "text/plain", "too many radar stream clients");
        return;
    }

    httpd_resp_set_status(req, HTTPD_200);
    httpd_resp_set_type(req, "text/event-stream");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    httpd_resp_set_hdr(req, "Connection", "keep-alive");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    if (httpd_resp_send_chunk(req, ": ok\n\n", 6) != ESP_OK) {
        portENTER_CRITICAL(&s_stream_lock);
        if (s_stream_clients[slot] == client) {
            s_stream_clients[slot] = nullptr;
        }
        portEXIT_CRITICAL(&s_stream_lock);
        delete client;
        return;
    }

    req->sess_ctx = client;
    req->free_ctx = stream_client_free;
    portENTER_CRITICAL(&s_stream_lock);
    s_stream_hd = req->handle;
    portEXIT_CRITICAL(&s_stream_lock);
    s_stream_client_count.fetch_add(1, std::memory_order_acq_rel);

    if (!s_flush_queued.exchange(true, std::memory_order_acq_rel)) {
        if (httpd_queue_work(req->handle, flush_stream_work, nullptr) != ESP_OK) {
            s_flush_queued.store(false, std::memory_order_release);
        }
    }
}

}  // namespace

extern "C" void emotion_radar_web_init(void)
{
    if (s_registered) {
        return;
    }
    if (esphome::web_server_base::global_web_server_base == nullptr) {
        ESP_LOGW(kTag, "global_web_server_base is null; /radar endpoint not registered");
        return;
    }
    emotion_radar_register_frame_callback(on_radar_frame, nullptr);
    esphome::web_server_base::global_web_server_base->add_handler(new RadarWebHandler());
    s_registered = true;
    ESP_LOGI(kTag, "Registered /radar web grid configuration and /radar/stream SSE endpoints");
}
