#include "web_server.h"
#include "settings.h"
#include "wifi_manager.h"
#include "usb8dev.h"
#include "usb_net.h"
#include "can_filter.h"
#include "channel_engine.h"
#include "profiles.h"
#include "ble_racechrono.h"
#include "profile_seed.h"
#include <float.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <ArduinoJson.h>

// External globals wired up in main.cpp
extern CANFilter canFilter;
extern BLERaceChrono bleRaceChrono;
// Drains the CAN rx queue through the full ingress pipeline. Normally called
// from loop(); /api/debug/inject pumps it directly so a burst larger than the
// 128-deep queue still lands, and so the decoded values are visible the moment
// the inject response returns. Not reentrant-unsafe: HTTP handlers run ON the
// loop task, so loop() is parked inside handle() while this runs.
extern void processCanFrames();

// Global instance
DebugWebServer webServer;

// -----------------------------------------------------------------------------
// Shared helpers
// -----------------------------------------------------------------------------
static String jsonEscape(const String& s) {
    String o;
    o.reserve(s.length() + 2);
    for (size_t i = 0; i < s.length(); i++) {
        char c = s[i];
        if (c == '"' || c == '\\') { o += '\\'; o += c; }
        else if (c == '\n')        { o += "\\n"; }
        else if ((uint8_t)c < 0x20) { /* drop control chars */ }
        else                        { o += c; }
    }
    return o;
}

// %.9g -- the precision at which a float round-trips exactly, matching the
// profile codec's writer so the API and the file never disagree about a value.
static String jsonFloat(float v) {
    char b[32];
    double d = (double)v;
    if (!(d == d) || d > (double)FLT_MAX || d < -(double)FLT_MAX) return String("0");
    snprintf(b, sizeof(b), "%.9g", d);
    return String(b);
}

static void sendJson(WebServer& s, int code, const String& body) {
    s.send(code, "application/json", body);
}

static void sendErr(WebServer& s, int code, const char* err) {
    sendJson(s, code, String("{\"ok\":false,\"err\":\"") + jsonEscape(err) + "\"}");
}

// -----------------------------------------------------------------------------
// Argument parsing
// -----------------------------------------------------------------------------
// House rule for every numeric argument below: a malformed value FAILS the
// request. Silently substituting a default is how /api/can used to wipe the
// whitelist -- a typo must be visible, not applied.

// Accepts "514" or "0x202" (strtoull base 0), whole-string, no trailing junk.
static bool parseU32Arg(const String& s, uint32_t& out) {
    if (s.length() == 0) return false;
    const char* p = s.c_str();
    char* end = 0;
    unsigned long long v = strtoull(p, &end, 0);
    if (end == p || v > 0xFFFFFFFFULL) return false;
    while (*end == ' ' || *end == '\t') end++;
    if (*end != '\0') return false;
    out = (uint32_t)v;
    return true;
}

static bool parseFloatArg(const String& s, float& out) {
    if (s.length() == 0) return false;
    const char* p = s.c_str();
    char* end = 0;
    double v = strtod(p, &end);
    if (end == p) return false;
    while (*end == ' ' || *end == '\t') end++;
    if (*end != '\0') return false;
    // NaN fails the self-compare; +/-Inf fail the bounds. Anything the engine
    // would refuse as a formula is refused here, with a 400 to say so.
    if (!(v == v) || v > (double)FLT_MAX || v < -(double)FLT_MAX) return false;
    out = (float)v;
    return true;
}

// Bools are the one exception to the house rule above, for the same reason the
// codec's readBool is: an unreadable bool cannot corrupt a formula, so refusing
// the whole request would be unkind. What it must never do is INVERT one --
// toInt() is atol(), and atol("true") is 0, so "true"/"on"/"yes" would all be
// applied as FALSE with a 200 and a write to the profile file. Accepts 1/0,
// true/false, on/off, yes/no in any case; anything else leaves the field at the
// value it already had (the codec default on add, the live value on update).
static bool parseBoolArg(const String& s, bool cur) {
    char lower[8];                          // longest token is "false"
    size_t i = 0;
    for (; i < s.length() && i + 1 < sizeof(lower); i++) {
        char c = s[i];
        lower[i] = (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c;
    }
    if (i < s.length()) return cur;         // too long to be any of them
    lower[i] = '\0';

    if (!strcmp(lower, "1") || !strcmp(lower, "true") ||
        !strcmp(lower, "on") || !strcmp(lower, "yes")) return true;
    if (!strcmp(lower, "0") || !strcmp(lower, "false") ||
        !strcmp(lower, "off") || !strcmp(lower, "no")) return false;
    return cur;                             // not a boolean: leave it alone
}

static int hexVal(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

// "0FA008CA96" -> 5 bytes. Even length, 0..16 chars, hex only.
static bool parseHexData(const String& s, uint8_t* out, uint8_t& dlc) {
    size_t n = s.length();
    if ((n & 1) || n > 16) return false;
    for (size_t i = 0; i < n; i += 2) {
        int hi = hexVal(s[i]), lo = hexVal(s[i + 1]);
        if (hi < 0 || lo < 0) return false;
        out[i / 2] = (uint8_t)((hi << 4) | lo);
    }
    dlc = (uint8_t)(n / 2);
    return true;
}

// Apply the SUBSET of channel fields present in the request onto d. Absent args
// are left alone, which is what makes `update` a patch: a scale edit cannot
// disturb the output encoding, because outMul/outBytes simply are not in the
// request (CAMPAIGN decision 8 -- tuning must not move the RaceChrono mapping).
// outPid is never accepted from a client: it is machine-assigned identity.
static bool applyChannelArgs(WebServer& s, ChannelDef& d, const char*& err) {
    uint32_t u = 0;
    float    f = 0.0f;

    if (s.hasArg("sourceId")) {
        if (!parseU32Arg(s.arg("sourceId"), u)) { err = "bad sourceId"; return false; }
        d.sourceId = u;
    }
    if (s.hasArg("startBit")) {
        if (!parseU32Arg(s.arg("startBit"), u) || u > 63) { err = "bad startBit"; return false; }
        d.startBit = (uint8_t)u;
    }
    if (s.hasArg("bitLength")) {
        if (!parseU32Arg(s.arg("bitLength"), u) || u < 1 || u > 32) { err = "bad bitLength"; return false; }
        d.bitLength = (uint8_t)u;
    }
    if (s.hasArg("outBytes")) {
        if (!parseU32Arg(s.arg("outBytes"), u) || u < 1 || u > 4) { err = "bad outBytes"; return false; }
        d.outBytes = (uint8_t)u;
    }
    if (s.hasArg("scale")) {
        if (!parseFloatArg(s.arg("scale"), f)) { err = "bad scale"; return false; }
        d.scale = f;
    }
    if (s.hasArg("offset")) {
        if (!parseFloatArg(s.arg("offset"), f)) { err = "bad offset"; return false; }
        d.offset = f;
    }
    if (s.hasArg("clampLo")) {
        if (!parseFloatArg(s.arg("clampLo"), f)) { err = "bad clampLo"; return false; }
        d.clampLo = f;
    }
    if (s.hasArg("clampHi")) {
        if (!parseFloatArg(s.arg("clampHi"), f)) { err = "bad clampHi"; return false; }
        d.clampHi = f;
    }
    if (s.hasArg("outMul")) {
        if (!parseFloatArg(s.arg("outMul"), f)) { err = "bad outMul"; return false; }
        d.outMul = f;
    }
    // Bools stay tolerant, exactly as the codec is -- but tolerant means the
    // field keeps its current value, never the opposite of what was asked. See
    // parseBoolArg: "on"/"1"/"true" really do all reach the same place.
    if (s.hasArg("enabled"))   d.enabled   = parseBoolArg(s.arg("enabled"),   d.enabled);
    if (s.hasArg("bigEndian")) d.bigEndian = parseBoolArg(s.arg("bigEndian"), d.bigEndian);
    if (s.hasArg("signed"))    d.isSigned  = parseBoolArg(s.arg("signed"),    d.isSigned);
    if (s.hasArg("outSigned")) d.outSigned = parseBoolArg(s.arg("outSigned"), d.outSigned);

    if (s.hasArg("name")) strlcpy(d.name, s.arg("name").c_str(), sizeof(d.name));
    if (s.hasArg("unit")) strlcpy(d.unit, s.arg("unit").c_str(), sizeof(d.unit));

    // A backwards rail means "no clamp" to the engine (channel_engine.cpp's
    // lo<hi test), which is the right tolerance for a hand-edited FILE but a
    // trap at the API door: swapping the two fields would silently remove a
    // safety rail with a 200. Police it here only, and only when the request
    // actually touched a clamp -- a pre-existing backwards rail in a file stays
    // editable. Equal is the documented "no clamp" spelling and stays legal.
    if ((s.hasArg("clampLo") || s.hasArg("clampHi")) && d.clampLo > d.clampHi) {
        err = "clampLo must be <= clampHi (equal = no clamp)";
        return false;
    }
    return true;
}

// =============================================================================
// HTML pages (served straight from flash via send_P)
// =============================================================================
static const char PAGE_STYLE[] PROGMEM =
    "<meta name=viewport content='width=device-width,initial-scale=1'><style>"
    "body{font-family:monospace;background:#1a1a1a;color:#0f0;padding:20px;max-width:820px;margin:auto}"
    "h1,h2{color:#0f0}a{color:#0f0}"
    ".nav{margin:0 0 16px}.nav a{margin-right:14px;text-decoration:none;border-bottom:1px solid #0f0}"
    ".card,.status{background:#2a2a2a;padding:14px;border-radius:5px;margin:10px 0}"
    ".label{color:#888}.connected{color:#0f0}.disconnected{color:#f44}"
    ".id{background:#333;padding:4px 8px;border-radius:3px;display:inline-block;margin:3px}"
    "button{background:#0f0;color:#000;border:none;padding:8px 14px;margin:4px;cursor:pointer;font-family:monospace}"
    "button:hover{background:#0c0}button.sec{background:#555;color:#fff}"
    "input,select{background:#111;color:#0f0;border:1px solid #0f0;padding:6px;font-family:monospace;margin:3px}"
    "table{border-collapse:collapse;width:100%}td,th{border:1px solid #444;padding:6px;text-align:left}"
    ".row{display:flex;flex-wrap:wrap;align-items:center;gap:8px}</style>";

static const char NAV[] PROGMEM =
    "<div class=nav><a href='/'>Home</a><a href='/wifi'>WiFi</a>"
    "<a href='/can'>CAN</a><a href='/channels'>Channels</a><a href='/update'>Update</a></div>";

static const char PAGE_ROOT[] PROGMEM = R"raw(<!DOCTYPE html><html><head><title>Miata CAN Bridge</title>
__STYLE__</head><body>
<h1>Miata CAN Bridge</h1>__NAV__
<div id=warn class=card style='display:none;color:#fa0'>The hotspot still uses the default password. <a href='/wifi'>Set your own</a>.</div>
<div class=status>
<div><span class=label>WiFi:</span> <span id=wifi>--</span></div>
<div><span class=label>IP:</span> <span id=ip>--</span></div>
<div><span class=label>USB (KORLAN):</span> <span id=usb>--</span></div>
<div><span class=label>CAN channel:</span> <span id=can>--</span></div>
<div><span class=label>BLE (RaceChrono):</span> <span id=ble>--</span></div>
<div><span class=label>Mode:</span> <span id=mode>--</span></div>
<div><span class=label>Bitrate:</span> <span id=bitrate>--</span></div>
<div><span class=label>Frames:</span> <span id=frames>--</span></div>
<div><span class=label>Unique IDs:</span> <span id=idcount>--</span></div>
<div><span class=label>Uptime:</span> <span id=uptime>--</span> s</div>
<div><span class=label>Free heap:</span> <span id=heap>--</span> B</div>
<div><span class=label>Firmware:</span> <span id=fw>--</span></div>
</div>
<h2>Discovered CAN IDs</h2><div id=ids>Loading...</div>
<h2>Device</h2>
<button onclick="if(confirm('Reboot the bridge?'))fetch('/reboot',{method:'POST'})">Reboot</button>
<script>
function g(i){return document.getElementById(i);}
function upd(){fetch('/status').then(r=>r.json()).then(d=>{
g('wifi').innerHTML=d.apMode?'<span class=disconnected>AP mode ('+d.ssid+')</span>':'<span class=connected>'+d.ssid+'</span> ('+d.rssi+' dBm)';
g('ip').textContent=d.ip;
g('usb').innerHTML=d.usb?'<span class=connected>Connected</span>':'<span class=disconnected>Waiting</span>';
g('can').innerHTML=d.canOpen?'<span class=connected>Open</span>':'<span class=disconnected>Closed</span>';
g('ble').innerHTML=d.ble?'<span class=connected>Connected</span>':'<span class=disconnected>Advertising</span>';
g('mode').textContent=d.mode;
g('bitrate').textContent=d.bitrate+' kbps'+(d.listenOnly?' (listen-only)':'');
g('frames').textContent=d.frames;g('idcount').textContent=d.idcount;
g('uptime').textContent=d.uptimeSec;g('heap').textContent=d.freeHeap;
g('fw').textContent=d.fw+' ('+d.fwDate+')';g('warn').style.display=d.apPwDefault?'':'none';});}
function upi(){fetch('/ids').then(r=>r.json()).then(d=>{var c=g('ids');
if(!d.ids.length){c.innerHTML='<span class=label>No CAN IDs captured yet</span>';}
else{c.innerHTML=d.ids.map(function(i){return '<span class=id>0x'+i.toString(16).toUpperCase().padStart(3,'0')+'</span>';}).join('');}});}
upd();upi();setInterval(upd,1000);setInterval(upi,2000);
</script></body></html>)raw";

static const char PAGE_WIFI[] PROGMEM = R"raw(<!DOCTYPE html><html><head><title>WiFi - Miata CAN Bridge</title>
__STYLE__</head><body>
<h1>WiFi</h1>__NAV__
<div id=warn class=card style='display:none;color:#fa0'>The hotspot still uses the default password. Set your own below.</div>
<div class=card>
<div><span class=label>Status:</span> <span id=cur>--</span></div>
<div><span class=label>IP:</span> <span id=ip>--</span></div>
<button onclick="reconnect()">Reconnect now</button>
</div>
<h2>Saved networks (rank order)</h2>
<table id=nets><thead><tr><th>#</th><th>SSID</th><th>Actions</th></tr></thead><tbody></tbody></table>
<h2>Add network</h2>
<div class=card><div class=row>
<input id=ssid placeholder=SSID maxlength=32>
<input id=pass type=password placeholder=password maxlength=64>
<button onclick="addNet()">Add</button></div></div>
<h2>Device passwords</h2>
<div class=card>
<div class=row><input id=appw type=password placeholder='new hotspot password' maxlength=63>
<button onclick="setPw('apPassword','appw')">Set hotspot password</button></div>
<div class=label>8-63 characters. Applies the next time the hotspot starts (e.g. after a reboot).</div>
<div class=row><input id=otapw type=password placeholder='new OTA password' maxlength=63>
<button onclick="setPw('otaPassword','otapw')">Set OTA password</button></div>
<div class=label id=otast>--</div>
</div>
<script>
function g(i){return document.getElementById(i);}
function esc(s){return s.replace(/[&<>"]/g,function(c){return{'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c];});}
function post(b){return fetch('/api/wifi',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:b});}
function btn(txt,cls,fn){var b=document.createElement('button');b.textContent=txt;if(cls)b.className=cls;b.onclick=fn;return b;}
function load(){fetch('/api/wifi').then(r=>r.json()).then(d=>{
g('cur').textContent=d.apMode?('AP mode ('+d.ssid+')'):(d.staConnected?(d.ssid+' ('+d.rssi+' dBm)'):'disconnected');
g('ip').textContent=d.ip;
g('warn').style.display=d.apPwDefault?'':'none';
g('otast').textContent=d.otaPwSet?'OTA password is set (wireless flashing). 8-63 characters; a change applies after reboot.':'No OTA password: set an OTA password to enable wireless flashing (applies after reboot).';
var tb=document.querySelector('#nets tbody');tb.innerHTML='';
if(!d.networks.length){tb.innerHTML='<tr><td colspan=3 class=label>none</td></tr>';return;}
d.networks.forEach(function(n,i){var tr=document.createElement('tr');
tr.innerHTML='<td>'+n.rank+'</td><td>'+esc(n.ssid)+'</td>';
var td=document.createElement('td');
td.appendChild(btn('Up','sec',function(){mv(i,'up');}));
td.appendChild(btn('Down','sec',function(){mv(i,'down');}));
td.appendChild(btn('Delete','',function(){del(i);}));
tr.appendChild(td);tb.appendChild(tr);});});}
function addNet(){var s=g('ssid').value,p=g('pass').value;if(!s)return;
post('action=add&ssid='+encodeURIComponent(s)+'&password='+encodeURIComponent(p)).then(function(){g('ssid').value='';g('pass').value='';load();});}
function del(i){if(confirm('Delete network?'))post('action=delete&index='+i).then(load);}
function mv(i,d){post('action=move&index='+i+'&dir='+d).then(load);}
function setPw(a,id){var v=g(id).value;if(!v)return;
post('action='+a+'&password='+encodeURIComponent(v)).then(r=>r.json()).then(function(j){g(id).value='';
alert(j.ok?'Saved. Applies after reboot.':('Not saved: '+(j.err||'')));load();});}
function reconnect(){post('action=reconnect').then(function(){alert('Reconnecting - the AP may drop if a network connects.');});}
load();setInterval(load,4000);
</script></body></html>)raw";

static const char PAGE_UPDATE[] PROGMEM = R"raw(<!DOCTYPE html><html><head><title>Update - Miata CAN Bridge</title>
__STYLE__</head><body>
<h1>Firmware update</h1>__NAV__
<div class=card>
<div><span class=label>Running:</span> <span id=fw>--</span></div>
<div><span class=label>Latest release:</span> <span id=latest>--</span></div>
<div id=msg>--</div>
<button onclick="check()">Check again</button>
<button id=inst onclick="inst()" disabled>Install latest</button>
</div>
<p class=label>Installs the official GitHub release. The bridge must be on a WiFi network with internet (not hotspot-only).
It takes about a minute, then the bridge reboots. A failed download leaves the current firmware running.</p>
<script>
function g(i){return document.getElementById(i);}
function show(t){g('msg').textContent=t;}
function fw(){return fetch('/status').then(r=>r.json()).then(function(s){g('fw').textContent=s.fw+' ('+s.fwDate+')';return s;});}
function check(){show('checking...');g('inst').disabled=true;
fetch('/api/update/check').then(r=>r.json()).then(function(d){
if(!d.ok){show('check failed: '+d.err);return;}
g('latest').textContent=d.latest+' ('+d.latestDate+', '+d.size+' B)';
show(d.updateAvailable?'Update available.':'Up to date.');g('inst').disabled=false;
}).catch(function(e){show('check failed: '+e);});}
function inst(){if(!confirm('Download and install the latest firmware? The bridge reboots when done.'))return;
g('inst').disabled=true;show('downloading and flashing - about a minute, keep the bridge powered...');
fetch('/api/update/install',{method:'POST'}).then(r=>r.json()).then(function(d){
if(!d.ok){show('install failed: '+d.err+' (current firmware still running)');g('inst').disabled=false;return;}
show('installed, rebooting...');
setTimeout(function wait(){fw().then(function(s){show('back up, running '+s.fw);}).catch(function(){setTimeout(wait,3000);});},8000);
}).catch(function(e){show('install request failed: '+e);});}
fw();check();
</script></body></html>)raw";

static const char PAGE_CAN[] PROGMEM = R"raw(<!DOCTYPE html><html><head><title>CAN - Miata CAN Bridge</title>
__STYLE__</head><body>
<h1>CAN</h1>__NAV__
<div class=card>
<div class=row><span class=label>Bitrate:</span>
<select id=bitrate><option value=0>125 kbps</option><option value=1>250 kbps</option>
<option value=2>500 kbps</option><option value=3>800 kbps</option><option value=4>1000 kbps</option></select></div>
<div class=row><label><input type=checkbox id=listenOnly> Listen-only (never ACK/transmit)</label></div>
<div><span class=label>CAN channel:</span> <span id=canstate>--</span></div>
</div>
<h2>Whitelist (raw frames forwarded to BLE)</h2>
<div class=card>
<div class=row><input id=newid placeholder="0x201"><button onclick="addId()">Add ID</button></div>
<div id=wl></div>
</div>
<button onclick="apply()">Apply</button>
<script>
function g(i){return document.getElementById(i);}
var wl=[];
function render(){g('wl').innerHTML=wl.length?wl.map(function(id,i){
return '<span class=id>0x'+id.toString(16).toUpperCase()+' <a href="#" onclick="rm('+i+');return false">x</a></span>';}).join(''):'<span class=label>empty</span>';}
function load(){fetch('/api/can').then(r=>r.json()).then(d=>{
g('bitrate').value=d.bitrate;g('listenOnly').checked=d.listenOnly;
g('canstate').textContent=d.canOpen?('open @ '+d.bitrateKbps+' kbps'):'closed';
wl=d.whitelist.slice();render();});}
function addId(){var v=g('newid').value.trim();if(!v)return;
var id=parseInt(v.replace(/^0x/i,''),16);if(isNaN(id)){alert('bad id');return;}
if(wl.indexOf(id)<0)wl.push(id);g('newid').value='';render();}
function rm(i){wl.splice(i,1);render();}
function apply(){var b=g('bitrate').value,lo=g('listenOnly').checked?1:0;
var w=wl.map(function(x){return x.toString(16);}).join(',');
fetch('/api/can',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},
body:'bitrate='+b+'&listenOnly='+lo+'&whitelist='+encodeURIComponent(w)}).then(function(){
alert('Applied. CAN channel reopening with new timing.');setTimeout(load,1800);});}
load();
</script></body></html>)raw";

static const char PAGE_CHANNELS[] PROGMEM = R"raw(<!DOCTYPE html><html><head><title>Channels - Miata CAN Bridge</title>
__STYLE__<style>#cht td,#cht th{padding:3px;font-size:12px}#cht input[type=text]{margin:1px;padding:2px}
.warn{background:#5a2a2a;color:#fdd;padding:10px;border-radius:5px;margin:10px 0}</style></head><body>
<h1>Channels</h1>__NAV__
<div id=warn class=warn style=display:none></div>
<div class=card>
<div class=row><span class=label>Profile:</span><select id=psel></select>
<button onclick="pact('activate','&name='+encodeURIComponent(sel()))">Activate</button>
<button class=sec onclick="pnew()">New</button>
<button class=sec onclick="pdup()">Duplicate</button>
<button class=sec onclick="pren()">Rename</button>
<button class=sec onclick="pdel()">Delete</button>
<button class=sec onclick="pexp()">Export</button></div>
<div class=row><input type=file id=pfile accept=".json,application/json"><button class=sec onclick="imp()">Import</button></div>
<div><span class=label>Active:</span> <span id=pinfo>--</span></div>
<div><span class=label>CAN:</span> <span id=lomode>--</span></div>
</div>
<div class=row><span class=label>Steering zero:</span> <span id=szst>--</span>
<button class=sec onclick="post('/api/steerzero/reset','').then(live)">Re-learn</button>
<button class=sec id=sztg onclick="act('action=steerzero&on='+(SZOFF?1:0)).then(live)">Disable</button></div>
<h2>Channel table <span id=note class=label></span></h2>
<table id=cht><thead><tr><th>name</th><th>src id</th><th>bit/len</th><th>fmt</th><th>scale</th><th>offset</th>
<th>clamp lo/hi</th><th>unit</th><th>out mul/bytes</th><th>PID</th><th>on</th><th>RAW</th><th>VALUE</th><th>actions</th></tr></thead><tbody></tbody></table>
<div class=row><button class=sec onclick="copyAll()">Copy all RaceChrono setup text</button>
<span class=label>Edits apply to the running engine immediately and persist to the profile - no reboot.</span></div>
<div class=warn style="background:#2a2a2a;color:#0f0">RaceChrono gotcha: DEFINING a channel is not enough. After adding it you must also MAP it to a gauge / lap-timer field in RaceChrono's settings, or it will never show a value.
Deleting a channel frees its PID: the next added channel takes the lowest free PID, which may be one you deleted - a RaceChrono channel still defined on that CAN ID would then show the NEW signal. After deleting, re-check your RaceChrono channels.</div>
<h2>Add channel</h2>
<div class=card><div class=row>
<input type=text id=aname placeholder=name size=8><input type=text id=aid placeholder="0x202" size=6>
<input type=text id=asb placeholder=startBit size=4><input type=text id=abl placeholder=bitLength size=4>
<label><input type=checkbox id=abe checked> BE</label><label><input type=checkbox id=asg> signed</label>
<input type=text id=asc placeholder=scale size=6><input type=text id=aof placeholder=offset size=6>
<input type=text id=aun placeholder=unit size=4><input type=text id=aom placeholder=outMul size=5>
<input type=text id=aob placeholder=outBytes size=4><label><input type=checkbox id=aos> outSigned</label>
<button onclick="addCh()">Add</button></div>
<div class=label>sourceId and bitLength are required; everything else defaults. The synthetic PID is assigned automatically.</div></div>
<h2>Debug</h2>
<div class=card>
<div class=label>DEBUG: feeds frames into the CAN ingress exactly where the adapter does, so the decoder sees them. Nothing is transmitted - this firmware has no CAN send path.</div>
<div class=row><input type=text id=iid placeholder="0x202" size=8><input type=text id=idata placeholder="0FA008CA96" size=20>
<input type=text id=inum value=1 size=4><button onclick="inject()">Inject</button><span id=ires class=label></span></div>
</div>
<script>
function g(i){return document.getElementById(i);}
function esc(s){return String(s).replace(/[&<>"]/g,function(c){return{'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c];});}
function btn(t,c,f){var b=document.createElement('button');b.textContent=t;if(c)b.className=c;b.onclick=f;return b;}
var CH=[],FORCE=0,ACTIVE='',noteT=0,SZOFF=false;
function note(t){g('note').textContent=t;clearTimeout(noteT);noteT=setTimeout(function(){g('note').textContent='';},4000);}
function post(u,b){return fetch(u,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:b})
.then(function(r){return r.text().then(function(t){var j={};try{j=JSON.parse(t);}catch(e){}return{s:r.status,j:j};});});}
function act(b){var body=b+(FORCE?'&force=1':'')+(ACTIVE?'&prof='+encodeURIComponent(ACTIVE):'');
return post('/api/channels',body).then(function(r){
if(r.s===409&&r.j.stale){note(r.j.err||'the table changed; reloading');loadCh();return r;}
if(r.s===409){if(confirm((r.j.err||'file has unparsed channels')+'\n\nTake over the file (the unparsed channels will be lost)?')){FORCE=1;return act(b);}return r;}
if(!r.j.ok)alert('failed ('+r.s+'): '+(r.j.err||''));else if(r.j.saved===false)note('applied to the engine, but the profile file could NOT be written');
loadCh();return r;});}
function rcText(c){var fn=c.outSigned?'bytesToInt':'bytesToUInt';var eq=fn+'(raw,0,'+c.outBytes+')';
if(c.outMul&&c.outMul!=1)eq+='/'+c.outMul;
return (c.name||'channel')+': RaceChrono -> Add channel -> CAN-Bus, CAN ID '+c.outPid+' (decimal), equation '+eq+(c.unit?', unit '+c.unit:'');}
function fallbackCopy(t){var a=document.createElement('textarea');a.value=t;a.style.position='fixed';a.style.opacity=0;
document.body.appendChild(a);a.select();try{document.execCommand('copy');note('copied');}catch(e){prompt('Copy this:',t);}document.body.removeChild(a);}
function copy(t){if(navigator.clipboard&&window.isSecureContext){navigator.clipboard.writeText(t).then(function(){note('copied');},function(){fallbackCopy(t);});}else fallbackCopy(t);}
function copyAll(){copy(CH.map(rcText).join('\n'));}
function render(){var tb=document.querySelector('#cht tbody');tb.innerHTML='';
CH.forEach(function(c,i){var tr=document.createElement('tr');var p='f'+i+'_';
tr.innerHTML='<td><input type=text id='+p+'name value="'+esc(c.name)+'" size=8></td>'
+'<td><input type=text id='+p+'sourceId value="0x'+c.sourceId.toString(16).toUpperCase()+'" size=5></td>'
+'<td><input type=text id='+p+'startBit value="'+c.startBit+'" size=2><input type=text id='+p+'bitLength value="'+c.bitLength+'" size=2></td>'
+'<td><label><input type=checkbox id='+p+'bigEndian '+(c.bigEndian?'checked':'')+'>BE</label><label><input type=checkbox id='+p+'signed '+(c.signed?'checked':'')+'>S</label></td>'
+'<td><input type=text id='+p+'scale value="'+c.scale+'" size=8></td>'
+'<td><input type=text id='+p+'offset value="'+c.offset+'" size=8></td>'
+'<td><input type=text id='+p+'clampLo value="'+c.clampLo+'" size=5><input type=text id='+p+'clampHi value="'+c.clampHi+'" size=5></td>'
+'<td><input type=text id='+p+'unit value="'+esc(c.unit)+'" size=4></td>'
+'<td><input type=text id='+p+'outMul value="'+c.outMul+'" size=5><input type=text id='+p+'outBytes value="'+c.outBytes+'" size=2><label><input type=checkbox id='+p+'outSigned '+(c.outSigned?'checked':'')+'>S</label></td>'
+'<td class=label>'+c.outPid+'</td>'
+'<td><input type=checkbox id='+p+'enabled '+(c.enabled?'checked':'')+'></td>'
+'<td id=raw'+i+' class=label>-</td><td id=val'+i+'>-</td>';
var td=document.createElement('td');
td.appendChild(btn('Apply','',function(){apply(i);}));
td.appendChild(btn('RC','sec',function(){copy(rcText(CH[i]));}));
if(c.seed)td.appendChild(btn('Reset','sec',function(){if(confirm('Reset '+c.name+' to the verified default? (the PID is kept)\n\nIf you changed outMul/outBytes/outSigned on this channel, the verified default also restores the output encoding - the RaceChrono SETUP TEXT reverts and RaceChrono must be updated to match.'))act('action=reset&idx='+i+'&pid='+CH[i].outPid);}));
td.appendChild(btn('Del','sec',function(){if(confirm('Delete '+(c.name||('#'+i))+'?'))act('action=delete&idx='+i+'&pid='+CH[i].outPid);}));
tr.appendChild(td);tb.appendChild(tr);});}
function apply(i){var c=CH[i],b='action=update&idx='+i+'&pid='+c.outPid,ch=[];
function add(k,v){b+='&'+k+'='+encodeURIComponent(v);ch.push(k);}
var nm=g('f'+i+'_name').value;if(nm!==c.name)add('name',nm);
var sid=parseInt(g('f'+i+'_sourceId').value.trim().replace(/^0[xX]/,''),16);
if(!isNaN(sid)&&sid!==c.sourceId)add('sourceId',sid);
['startBit','bitLength','outBytes'].forEach(function(k){var v=parseInt(g('f'+i+'_'+k).value,10);if(!isNaN(v)&&v!==c[k])add(k,v);});
['scale','offset','clampLo','clampHi','outMul'].forEach(function(k){var t=g('f'+i+'_'+k).value.trim();
if(t!==''&&parseFloat(t)!==c[k])add(k,t);});
var u=g('f'+i+'_unit').value;if(u!==c.unit)add('unit',u);
['bigEndian','signed','outSigned','enabled'].forEach(function(k){var v=g('f'+i+'_'+k).checked;if(v!==c[k])add(k,v?1:0);});
if(!ch.length){note('no changes');return;}
if(ch.indexOf('outMul')>=0||ch.indexOf('outBytes')>=0||ch.indexOf('outSigned')>=0){
if(!confirm('outMul / outBytes / outSigned change this channel\'s RaceChrono SETUP TEXT.\nYou will have to update the channel definition in RaceChrono too.\n\nContinue?'))return;}
act(b);}
function addCh(){var id=g('aid').value.trim(),bl=g('abl').value.trim();
if(!id||!bl){alert('sourceId and bitLength are required');return;}
var sid=parseInt(id.replace(/^0[xX]/,''),16);if(isNaN(sid)){alert('bad sourceId (hex)');return;}
var b='action=add&sourceId='+sid+'&bitLength='+encodeURIComponent(bl)
+'&bigEndian='+(g('abe').checked?1:0)+'&signed='+(g('asg').checked?1:0)+'&outSigned='+(g('aos').checked?1:0);
[['aname','name'],['asb','startBit'],['asc','scale'],['aof','offset'],['aun','unit'],['aom','outMul'],['aob','outBytes']]
.forEach(function(p){var v=g(p[0]).value.trim();if(v!=='')b+='&'+p[1]+'='+encodeURIComponent(v);});
act(b).then(function(r){if(r.j.ok){note('added idx '+r.j.idx+' as PID '+r.j.outPid);['aname','aid','asb','abl','asc','aof','aun','aom','aob'].forEach(function(i){g(i).value='';});}});}
function loadCh(){fetch('/api/channels').then(function(r){return r.json();}).then(function(d){
CH=d.channels;ACTIVE=d.profile;
g('lomode').textContent=d.bitrateKbps+' kbps, '+(d.listenOnly?'listen-only':'NORMAL MODE (ACKs on the bus)')
+(d.profileListenOnly===false&&d.listenOnly===true?' - profile requests NORMAL mode (clamped; consent via allowNormal or /can)':'');
if(d.skippedOnLoad>0){g('warn').style.display='';
g('warn').textContent='WARNING: '+d.skippedOnLoad+' channel(s) in '+d.profile+'.json failed to parse and are NOT running. Saving from this page rewrites the file from the live table, which would DELETE them (and any unknown keys). Edits ask for confirmation first.';}
else if(d.scratchHeld){g('warn').style.display='';
g('warn').textContent='WARNING: '+d.profile+'.json is MISSING and a copy recovered from an interrupted write is being held - the channels below are the built-in seed. REBOOT first: that retries the recovery. Saving from this page instead REPLACES the held copy with the seed table.';}
else if(d.fileUnparsed){g('warn').style.display='';
g('warn').textContent='WARNING: '+d.profile+'.json could not be parsed at all - the channels below are the built-in seed, not that file. Saving from this page will REPLACE the unparsed file. Export it first if you want to keep it.';}
else{g('warn').style.display='none';FORCE=0;}
render();});}
function live(){fetch('/api/channels/live').then(function(r){return r.json();}).then(function(d){
d.channels.forEach(function(c){var r=g('raw'+c.idx),v=g('val'+c.idx);if(!r||!v)return;
if(!c.has){r.textContent='-';v.textContent='-';}else{r.textContent=c.raw;v.textContent=c.phys;}});
var z=d.steerZero;if(z){SZOFF=z.optedOut;g('sztg').textContent=SZOFF?'Enable':'Disable';}
if(z)g('szst').textContent=z.optedOut?'off (disabled)':!z.enabled?'off (needs channels named Steering, WheelFL, WheelFR)':z.learned?('learned, offset '+z.offsetDeg.toFixed(1)+'\u00b0'):('learning\u2026 ('+(z.qualifiedMs/1000).toFixed(1)+' / 3 s straight)');}).catch(function(){});}
function loadProf(){fetch('/api/profiles').then(function(r){return r.json();}).then(function(d){
var s=g('psel'),cur=s.value;s.innerHTML='';
d.profiles.forEach(function(p){var o=document.createElement('option');o.value=p.name;
o.textContent=p.name+(p.bytes?' ('+p.bytes+' B)':'');if(p.name===(cur||d.active))o.selected=true;s.appendChild(o);});
g('pinfo').textContent=d.active+(d.fileLoaded?' (from file)':(d.scratchHeld?' (built-in seed; file MISSING, recovered copy held)':(d.fileUnparsed?' (built-in seed; file UNPARSED)':' (built-in seed)')))+' - '+d.freeBytes+' B free';});}
function pact(a,extra){return post('/api/profiles','action='+a+(extra||'')).then(function(r){
if(r.s===409&&r.j.need==='allowNormal'){if(confirm((r.j.err||'this profile leaves listen-only')+'\n\nContinue?'))return pact(a,(extra||'')+'&allowNormal=1');return r;}
if(!r.j.ok)alert(a+' failed ('+r.s+'): '+(r.j.err||''));loadProf();loadCh();return r;});}
function sel(){return g('psel').value;}
function pnew(){var n=prompt('New profile name (letters, digits, _ and - only):');if(n)pact('create','&name='+encodeURIComponent(n));}
function pdup(){var n=prompt('Duplicate "'+sel()+'" as:');if(n)pact('duplicate','&name='+encodeURIComponent(sel())+'&newName='+encodeURIComponent(n));}
function pren(){var n=prompt('Rename "'+sel()+'" to:');if(n)pact('rename','&name='+encodeURIComponent(sel())+'&newName='+encodeURIComponent(n));}
function pdel(){if(confirm('Delete profile "'+sel()+'"? This cannot be undone.'))pact('delete','&name='+encodeURIComponent(sel()));}
function pexp(){location.href='/api/profiles/export?name='+encodeURIComponent(sel());}
function imp(){var f=g('pfile').files[0];if(!f){alert('choose a .json file first');return;}
if(f.size>16384){alert('profile too large (16 KB max)');return;}
var n=prompt('Import as profile name:',f.name.replace(/\.json$/i,''));if(!n)return;
var rd=new FileReader();rd.onload=function(){impSend(n,rd.result,0,0);};rd.readAsText(f);}
function impSend(n,body,force,allowNormal){
return fetch('/api/profiles/import?name='+encodeURIComponent(n)+(force?'&force=1':'')+(allowNormal?'&allowNormal=1':''),
{method:'POST',headers:{'Content-Type':'application/json'},body:body})
.then(function(r){return r.text().then(function(t){var j={};try{j=JSON.parse(t);}catch(e){}
if(r.status===409){var q=(j.err||'that profile already exists')+'\n\n'+(j.need==='allowNormal'?'Continue?':'Overwrite it?');
if(confirm(q))return j.need==='allowNormal'?impSend(n,body,force,1):impSend(n,body,1,allowNormal);return;}
if(!j.ok)alert('import failed ('+r.status+'): '+(j.err||''));
else if(j.warning)alert(j.warning);
else note('imported: '+j.channels+' channels, '+j.skipped+' skipped');
loadProf();loadCh();});});}
function inject(){var id=g('iid').value.trim();if(!id){alert('id required');return;}
post('/api/debug/inject','id='+encodeURIComponent(id)+'&data='+encodeURIComponent(g('idata').value.trim())+'&n='+encodeURIComponent(g('inum').value.trim()||'1'))
.then(function(r){g('ires').textContent=r.j.ok?('queued '+r.j.queued+', failed '+r.j.failed):('error '+r.s+' '+(r.j.err||''));live();});}
loadProf();loadCh();setInterval(live,500);setInterval(loadProf,10000);
</script></body></html>)raw";

// Serve a page literal, substituting the shared style + nav placeholders.
static void sendPage(WebServer& server, const char* page) {
    String html(page);
    html.replace("__STYLE__", FPSTR(PAGE_STYLE));
    html.replace("__NAV__", FPSTR(NAV));
    server.send(200, "text/html", html);
}

// -----------------------------------------------------------------------------
// Lifecycle
// -----------------------------------------------------------------------------
DebugWebServer::DebugWebServer()
    : server(80)
    , _usbConnected(false)
    , _bleConnected(false)
    , _frameCount(0)
    , _uniqueIdCount(0)
    , _uniqueIds(nullptr) {
}

bool DebugWebServer::begin() {
    // Pages
    server.on("/",         [this]() { handleRoot(); });
    server.on("/wifi",     [this]() { handleWifiPage(); });
    server.on("/can",      [this]() { handleCanPage(); });
    server.on("/channels", [this]() { handleChannelsPage(); });
    server.on("/update",   [this]() { handleUpdatePage(); });

    // Status / discovery
    server.on("/status", [this]() { handleStatus(); });
    server.on("/ids",    [this]() { handleIds(); });
    server.on("/reboot", HTTP_POST, [this]() { handleReboot(); });

    // WiFi API
    server.on("/api/wifi", HTTP_GET,  [this]() { server.send(200, "application/json", generateWifiJSON()); });
    server.on("/api/wifi", HTTP_POST, [this]() { handleApiWifiPost(); });

    // CAN API
    server.on("/api/can", HTTP_GET,  [this]() { server.send(200, "application/json", generateCanJSON()); });
    server.on("/api/can", HTTP_POST, [this]() { handleApiCanPost(); });

    // Channels / profiles API (all additive; nothing above changes shape)
    server.on("/api/channels",        HTTP_GET,  [this]() { handleApiChannelsGet(); });
    server.on("/api/channels",        HTTP_POST, [this]() { handleApiChannelsPost(); });
    server.on("/api/channels/live",   HTTP_GET,  [this]() { handleApiChannelsLive(); });
    server.on("/api/steerzero/reset", HTTP_POST, [this]() {
        channelEngine.steerZero.reset();          // RAM only; relearns on the next straight
        sendJson(server, 200, "{\"ok\":true}");
    });
    server.on("/api/profiles",        HTTP_GET,  [this]() { handleApiProfilesGet(); });
    server.on("/api/profiles",        HTTP_POST, [this]() { handleApiProfilesPost(); });
    server.on("/api/profiles/export", HTTP_GET,  [this]() { handleApiProfileExport(); });
    server.on("/api/profiles/import", HTTP_POST, [this]() { handleApiProfileImport(); });

    // Debug frame injection (see handleApiDebugInject for why this cannot
    // reach the bus)
    server.on("/api/debug/inject",    HTTP_POST, [this]() { handleApiDebugInject(); });

    // Firmware update from the official GitHub release
    server.on("/api/update/check",   HTTP_GET,  [this]() { handleApiUpdateCheck(); });
    server.on("/api/update/install", HTTP_POST, [this]() { handleApiUpdateInstall(); });

    // USB host diagnostics (plain text)
    server.on("/usb", [this]() {
        String body = usbNetActive() ? "USB network mode active (" USBNET_IP ")\n" : "";
        server.send(200, "text/plain", body + usb8dev.getDiagString());
    });

    // BLE diagnostics (plain text)
    server.on("/ble", [this]() {
        server.send(200, "text/plain", bleRaceChrono.getStatusString());
    });

    // Removed features (CAN logging, SD storage, file browser): 410, not a
    // silent 404, so an old client or bookmark learns why.
    static const char* const GONE[] = {
        "/log", "/log/download", "/api/log/start", "/api/log/stop",
        "/api/log/status", "/api/log/delete", "/api/log/config",
        "/storage", "/api/storage", "/api/storage/probe", "/api/storage/format",
        "/api/fs/list", "/fs/raw",
    };
    for (const char* path : GONE) {
        server.on(path, [this]() { sendErr(server, 410, "feature removed"); });
    }

    server.onNotFound([this]() { handleNotFound(); });

    server.begin();
    Serial.println("[WEB] server started on port 80");
    return true;
}

void DebugWebServer::handle() {
    server.handleClient();

    // Deferred so the /reboot HTTP response can flush first
    if (rebootPending && millis() - rebootRequestedAt > 250) {
        ESP.restart();
    }
}

void DebugWebServer::updateStatus(
    bool usbConnected,
    bool bleConnected,
    uint32_t frameCount,
    size_t uniqueIdCount,
    uint32_t* uniqueIds
) {
    _usbConnected = usbConnected;
    _bleConnected = bleConnected;
    _frameCount = frameCount;
    _uniqueIdCount = uniqueIdCount;
    _uniqueIds = uniqueIds;
}

// -----------------------------------------------------------------------------
// Page handlers
// -----------------------------------------------------------------------------
void DebugWebServer::handleRoot()    { sendPage(server, PAGE_ROOT); }
void DebugWebServer::handleWifiPage(){ sendPage(server, PAGE_WIFI); }
void DebugWebServer::handleCanPage() { sendPage(server, PAGE_CAN); }
void DebugWebServer::handleChannelsPage() { sendPage(server, PAGE_CHANNELS); }
void DebugWebServer::handleUpdatePage() { sendPage(server, PAGE_UPDATE); }

void DebugWebServer::handleStatus() {
    server.send(200, "application/json", generateStatusJSON());
}

void DebugWebServer::handleIds() {
    server.send(200, "application/json", generateIdsJSON());
}

void DebugWebServer::handleReboot() {
    server.send(200, "text/plain", "Rebooting...");
    rebootPending = true;
    rebootRequestedAt = millis();
}

void DebugWebServer::handleNotFound() {
    server.send(404, "text/plain", "Not found");
}

// -----------------------------------------------------------------------------
// WiFi API
// -----------------------------------------------------------------------------
void DebugWebServer::handleApiWifiPost() {
    String action = server.arg("action");
    bool ok = false;

    // index picks WHICH network is deleted or moved, so it obeys the house rule
    // (see parseU32Arg): toInt() answered 0 for "abc" and for an absent arg, so
    // a typo silently acted on entry 0 -- the network the device prefers -- and
    // reported success. The page always sends a real index.
    if (action == "delete" || action == "move") {
        uint32_t wIdx = 0;
        if (!server.hasArg("index") || !parseU32Arg(server.arg("index"), wIdx)) {
            sendErr(server, 400, "bad or missing index");
            return;
        }
        if (action == "delete") {
            ok = settings.deleteWifi((size_t)wIdx);
        } else {
            ok = (server.arg("dir") == "up") ? settings.moveWifiUp((size_t)wIdx)
                                             : settings.moveWifiDown((size_t)wIdx);
        }
    } else if (action == "add") {
        ok = settings.addWifi(server.arg("ssid").c_str(), server.arg("password").c_str());
    } else if (action == "reconnect") {
        wifiManager.requestReconnect();
        ok = true;
    } else if (action == "apPassword" || action == "otaPassword") {
        // Write-only secrets: validated, stored, never echoed back.
        String pw = server.arg("password");
        ok = (action == "apPassword") ? settings.setApPassword(pw.c_str())
                                      : settings.setOtaPassword(pw.c_str());
        if (!ok) {
            sendErr(server, 400, "password must be 8-63 printable ASCII characters");
            return;
        }
    }

    server.send(ok ? 200 : 400, "application/json",
                String("{\"ok\":") + (ok ? "true" : "false") + "}");
}

// -----------------------------------------------------------------------------
// Firmware update from the official GitHub release
// -----------------------------------------------------------------------------
// HTTPS verified against the core's built-in Mozilla CA bundle (the one ESP-IDF
// links into libmbedtls). Only the fixed FW_RELEASE_URL assets are ever
// fetched. github.com answers with a 302 to its asset CDN, hence the redirects.
extern const uint8_t caBundleStart[] asm("_binary_x509_crt_bundle_start");
extern const uint8_t caBundleEnd[]   asm("_binary_x509_crt_bundle_end");

static void useCaBundle(WiFiClientSecure& c) {
    c.setCACertBundle(caBundleStart, caBundleEnd - caBundleStart);
}

void DebugWebServer::handleApiUpdateCheck() {
    if (!wifiManager.isSTAConnected()) {
        sendErr(server, 409, "offline: join a WiFi network with internet first (hotspot-only cannot reach GitHub)");
        return;
    }
    WiFiClientSecure client;
    useCaBundle(client);
    HTTPClient http;
    http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
    http.begin(client, FW_RELEASE_URL "version.json");
    int code = http.GET();
    if (code != HTTP_CODE_OK || http.getSize() > 1024) {
        String e = "version.json: " + (code < 0 ? http.errorToString(code) : "HTTP " + String(code));
        http.end();
        sendErr(server, 502, e.c_str());
        return;
    }
    String body = http.getString();
    http.end();

    JsonDocument doc;
    if (deserializeJson(doc, body) || !doc["sha"].is<const char*>() || !*doc["sha"].as<const char*>()) {
        sendErr(server, 502, "version.json: unreadable");
        return;
    }
    String latest = doc["sha"].as<const char*>();
    String j = "{\"ok\":true,\"fw\":\"" FW_SHA "\",\"fwDate\":\"" FW_DATE "\"";
    j += ",\"latest\":\"" + jsonEscape(latest) + "\"";
    j += ",\"latestDate\":\"" + jsonEscape(doc["date"] | "") + "\"";
    j += ",\"size\":" + String(doc["size"] | 0);
    j += ",\"updateAvailable\":" + String(latest != FW_SHA ? "true" : "false") + "}";
    sendJson(server, 200, j);
}

void DebugWebServer::handleApiUpdateInstall() {
    if (!wifiManager.isSTAConnected()) {
        sendErr(server, 409, "offline: join a WiFi network with internet first (hotspot-only cannot reach GitHub)");
        return;
    }
    // ponytail: blocking download inside the request (~1 min). The loop is
    // parked meanwhile, so CAN frames overflow the bounded rx queue and drop,
    // and the result (not live progress) comes back in this one JSON reply.
    // Move it to its own task if live progress is ever needed.
    // HTTPUpdate writes the inactive OTA slot and only switches the boot slot
    // after the image verifies; on any failure the running firmware stays.
    // Same as OTA (main.cpp): KORLAN USB traffic breaks long downloads, so stop
    // the USB host first; on failure reboot to bring CAN back.
    bool usbStopped = usb8dev.deviceCount() >= 0;
    if (usbStopped) usb8dev.end();
    uint32_t heap = ESP.getFreeHeap();
    WiFiClientSecure client;
    useCaBundle(client);
    httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
    httpUpdate.rebootOnUpdate(false);   // reply first, then reboot via handle()
    Serial.printf("[UPDATE] installing %sfirmware.bin (free heap %lu)\n",
                  FW_RELEASE_URL, (unsigned long)heap);
    t_httpUpdate_return r = httpUpdate.update(client, FW_RELEASE_URL "firmware.bin");
    if (r != HTTP_UPDATE_OK) {
        String e = httpUpdate.getLastErrorString() + " (code " +
                   String(httpUpdate.getLastError()) + ", free heap at start " + String(heap) + ")";
        Serial.printf("[UPDATE] failed: %s\n", e.c_str());
        if (usbStopped) e += "; rebooting to restart CAN";
        sendErr(server, 502, e.c_str());
        if (usbStopped) { rebootPending = true; rebootRequestedAt = millis(); }
        return;
    }
    sendJson(server, 200, "{\"ok\":true,\"rebooting\":true}");
    rebootPending = true;
    rebootRequestedAt = millis();
}

// -----------------------------------------------------------------------------
// CAN API - persist to settings AND apply live (filter + reopen)
// -----------------------------------------------------------------------------
void DebugWebServer::handleApiCanPost() {
    // EVERY field is present-preserving. The v1.0.0 handler defaulted each
    // missing arg instead, so a partial POST silently forced listen-only OFF
    // (a frozen invariant), wiped the whitelist and forced discovery mode --
    // into BOTH stores, NVS and the profile file. That actually fired during
    // I2 validation. A partial POST is now merely a no-op for the fields it
    // omits, which is what I3's Channels UI needs to be safe.
    //
    // Present-preserving was only half of it: the three parses below were raw.
    // toInt() is atol(), so "abc" read as 0 -- and 0 is BITRATE_125K, the one
    // value a range check cannot catch -- while atol("true") read as 0 and
    // INVERTED listen-only, a frozen invariant, into NVS and the profile file
    // (where it wins at every boot). Every refusal below returns before any
    // store write, so a malformed request is a whole-request no-op.
    BitratePreset preset = usb8dev.getBitratePreset();
    if (server.hasArg("bitrate")) {
        uint32_t br = 0;
        if (!parseU32Arg(server.arg("bitrate"), br) || br >= (uint32_t)BITRATE_COUNT) {
            sendErr(server, 400, "bad bitrate");
            return;
        }
        preset = (BitratePreset)br;
    }

    bool listenOnly = usb8dev.isListenOnly();
    if (server.hasArg("listenOnly")) {
        // parseBoolArg exists for exactly this bug class; an unreadable value
        // PRESERVES the live setting -- it must never invert listen-only.
        listenOnly = parseBoolArg(server.arg("listenOnly"), listenOnly);
    }

    bool canChanged = (preset != usb8dev.getBitratePreset()) ||
                      (listenOnly != usb8dev.isListenOnly());

    // Persist the two scalars (idempotent when nothing changed). A legacy
    // "mode" arg is ignored: discovery mode is gone.
    settings.setCan(preset, listenOnly);
    settings.saveCan();

    // The whitelist is only touched when the caller actually sent one.
    if (server.hasArg("whitelist")) {
        // Parse whitelist: comma-separated hex IDs, "0x201" or "201"
        uint32_t ids[Settings::MAX_WHITELIST];
        size_t count = 0;
        String wl = server.arg("whitelist");
        int start = 0;
        while (start < (int)wl.length() && count < Settings::MAX_WHITELIST) {
            int comma = wl.indexOf(',', start);
            if (comma < 0) comma = wl.length();
            String tok = wl.substring(start, comma);
            tok.trim();
            if (tok.length()) {
                if (tok.startsWith("0x") || tok.startsWith("0X")) tok = tok.substring(2);
                ids[count++] = (uint32_t)strtoul(tok.c_str(), nullptr, 16);
            }
            start = comma + 1;
        }
        settings.setWhitelist(ids, count);
        settings.saveCan();

        canFilter.clearWhitelist();
        for (size_t i = 0; i < count; i++) canFilter.addToWhitelist(ids[i]);
    }

    // Apply live to the CAN driver, reopening only on a real timing change --
    // a needless reopen costs ~1 s of dropped frames.
    usb8dev.setCanParams(preset, listenOnly);
    if (canChanged) usb8dev.requestReopen();

    // Keep the active profile's copy of the CAN params converged with this
    // edit. Without it the profile (which wins at boot) would silently revert
    // the owner's bitrate change on the next reboot. No-op unless a profile
    // file is actually loaded.
    profiles.setCanParams(preset, listenOnly);

    server.send(200, "application/json", "{\"ok\":true}");
}

// -----------------------------------------------------------------------------
// Channels API
// -----------------------------------------------------------------------------
// Every handler below mutates the engine and/or the profile file directly, with
// no locking. That is safe by construction, not by luck: the ESP32 WebServer is
// polled from webServer.handle() inside loop(), so handlers execute ON the
// Arduino loop task -- the same task, and the only task, that calls
// channelEngine.process(). A decode and a table edit can never interleave.
// -----------------------------------------------------------------------------
// The channels running are NOT the active profile's file. Two on-disk shapes say
// so: a file that is there and did not load, and a file that is MISSING while an
// interrupted write's scratch still holds it (scratchHeld). Both are unread
// owner data, both raise the page's banner, and a save through either is a
// take-over that needs consent. Both accessors are read-only, which is why this
// is safe on a GET path.
// `held` is scratchHeld(), passed in because both GET builders also emit it as
// its own key and one filesystem walk per request is enough.
static bool profileFileUnparsed(bool held) {
    return !profiles.fileLoaded() &&
           (held || profiles.profileExists(profiles.activeName()));
}

void DebugWebServer::handleApiChannelsGet() {
    server.send(200, "application/json", generateChannelsJSON());
}

// Guard for anything that would re-serialize the live table over the profile
// file. THREE states destroy owner data if a save goes through unasked, and the
// counter alone only catches the first: a file with unparsed channels (the live
// table is a strict subset of it); a file that did not load AT ALL, where the
// live table is the built-in seed and saving replaces the owner's only copy with
// it; and a file that is MISSING because an interrupted write's rename did not
// take, where the scratch copy is what a save would delete.
//
// That third state is why the file's own existence is not the whole question:
// profileExists() cannot see a copy parked under the scratch name, so this reads
// scratchHeld() too and hands the predicate the honest "owner data is on disk"
// answer. profileSaveNeedsConsent itself is unchanged -- its !fileLoaded &&
// fileExists arm already means exactly that. The wording is per state.
bool DebugWebServer::channelsWriteBlocked() {
    bool exists = profiles.profileExists(profiles.activeName());
    bool held   = !exists && profiles.scratchHeld();
    if (!profileSaveNeedsConsent(profiles.fileLoaded(), profiles.skippedOnLoad(),
                                 exists || held,
                                 parseBoolArg(server.arg("force"), false))) {
        return false;
    }

    String m;
    if (profiles.skippedOnLoad() > 0) {
        // Byte-identical wording: the page keys this banner off the counter, and
        // stage-4 validation asserts this exact message.
        m = String("{\"ok\":false,\"err\":\"profile file has ")
          + String((int)profiles.skippedOnLoad())
          + String(" unparsed channels; pass force=1 to take over the file\"}");
    } else if (held) {
        m = "{\"ok\":false,\"err\":\"the profile file is missing and a copy recovered "
            "from an interrupted write is being held; reboot to retry the recovery, or "
            "force=1 REPLACES it with the live table\"}";
    } else {
        m = "{\"ok\":false,\"err\":\"profile file exists but could not be parsed; "
            "force=1 REPLACES it with the live table (Export it first to keep a copy)\"}";
    }
    sendJson(server, 409, m);
    return true;
}

void DebugWebServer::handleApiChannelsPost() {
    String action = server.arg("action");

    // outPid alone cannot fence a PROFILE switch: two profiles routinely both
    // assign BASE+0 at index 0, so the pid fence passes while every row on screen
    // describes another car. The page pins the profile its table came from.
    // Optional arg, so curl keeps today's behaviour. Checked BEFORE the
    // force-consent gate: a stale page's force must not take over the file it
    // never showed.
    if (server.hasArg("prof") && server.arg("prof") != String(profiles.activeName())) {
        sendJson(server, 409, "{\"ok\":false,\"stale\":true,\"err\":\"the active "
                 "profile changed since this page loaded; reloading\"}");
        return;
    }
    if (channelsWriteBlocked()) return;

    size_t count = channelEngine.channelCount();
    const char* err = 0;
    // idx picks WHICH channel gets edited or destroyed, so it obeys the house
    // rule above like every other numeric arg. String::toInt() is atol: it
    // answers 0 for "abc", which would delete channel 0 and report success.
    uint32_t idxVal = 0;
    bool idxOk = server.hasArg("idx") && parseU32Arg(server.arg("idx"), idxVal);
    size_t idx = (size_t)idxVal;

    if (action == "add") {
        if (!server.hasArg("sourceId") || !server.hasArg("bitLength")) {
            sendErr(server, 400, "sourceId and bitLength are required");
            return;
        }
        // The documented codec defaults, so the API and a hand-written profile
        // agree about what an omitted field means.
        ChannelDef d;
        memset(&d, 0, sizeof(d));
        d.enabled   = true;
        d.bigEndian = true;
        d.isSigned  = false;
        d.scale     = 1.0f;
        d.offset    = 0.0f;
        d.clampLo   = 0.0f;
        d.clampHi   = 0.0f;
        d.outMul    = 1.0f;
        d.outBytes  = 2;
        d.outSigned = false;
        d.outPid    = 0;            // always auto-assigned; never client-supplied

        if (!applyChannelArgs(server, d, err)) { sendErr(server, 400, err); return; }
        if (!channelEngine.addChannel(d)) {
            sendErr(server, 400, "invalid channel definition, or the table is full");
            return;
        }
        size_t newIdx = channelEngine.channelCount() - 1;
        const ChannelDef* nd = channelEngine.channel(newIdx);
        bool saved = profiles.saveActive();
        String m = String("{\"ok\":true,\"idx\":") + String((uint32_t)newIdx)
                 + ",\"outPid\":" + String(nd ? (uint32_t)nd->outPid : 0)
                 + ",\"saved\":" + (saved ? "true" : "false") + "}";
        sendJson(server, 200, m);
        return;
    }

    if (action == "update" || action == "delete" || action == "reset") {
        if (!idxOk || idx >= count) { sendErr(server, 400, "bad idx"); return; }

        // idx is POSITIONAL and positions shift on delete, so a second tab (or a
        // stale render) can address a different channel than the one on screen
        // and get a 200 for editing it. `pid` is an optional fencing token: the
        // synthetic PID is stable identity -- decision 8 keeps it fixed on a
        // surviving channel -- so a mismatch means the table moved under the
        // page. Additive: absent pid is exactly today's behaviour (curl compat).
        if (server.hasArg("pid")) {
            uint32_t want = 0;
            if (!parseU32Arg(server.arg("pid"), want)) { sendErr(server, 400, "bad pid"); return; }
            const ChannelDef* at = channelEngine.channel(idx);
            if (!at || at->outPid != want) {
                sendJson(server, 409, "{\"ok\":false,\"stale\":true,\"err\":\"the channel "
                         "table changed since this page loaded; reloading\"}");
                return;
            }
        }
    }

    if (action == "update") {
        ChannelDef d = *channelEngine.channel(idx);
        if (!applyChannelArgs(server, d, err)) { sendErr(server, 400, err); return; }
        if (!channelEngine.updateChannel(idx, d)) {
            sendErr(server, 400, "invalid channel definition");
            return;
        }
    } else if (action == "delete") {
        if (!channelEngine.removeChannel(idx)) { sendErr(server, 400, "bad idx"); return; }
    } else if (action == "reset") {
        // Name-matched, so renaming a channel deliberately drops the link back
        // to the verified table -- a renamed channel is no longer that channel.
        int si = nd2SeedIndexForName(channelEngine.channel(idx)->name);
        if (si < 0) {
            sendErr(server, 400, "not a seeded channel (a rename removes the reset link)");
            return;
        }
        // updateChannel keeps the CURRENT pid: restoring the verified formula
        // must not move a channel the owner already mapped in RaceChrono.
        if (!channelEngine.updateChannel(idx, nd2SeedChannel((size_t)si))) {
            sendErr(server, 400, "seed channel rejected");
            return;
        }
    } else if (action == "steerzero") {
        profiles.setSteerZeroOn(parseBoolArg(server.arg("on"), true));
    } else {
        sendErr(server, 400, "unknown action");
        return;
    }

    bool saved = profiles.saveActive();
    sendJson(server, 200, String("{\"ok\":true,\"saved\":") + (saved ? "true" : "false") + "}");
}

void DebugWebServer::handleApiChannelsLive() {
    String j = "{\"channels\":[";
    j.reserve(1536);
    for (size_t i = 0; i < channelEngine.channelCount(); i++) {
        const ChannelDef* d = channelEngine.channel(i);
        if (!d) break;

        int64_t raw  = 0;
        float   phys = 0.0f;
        bool    has  = channelEngine.lastValue(i, raw, phys);

        double pv = (double)phys;
        if (!(pv == pv) || pv > (double)FLT_MAX || pv < -(double)FLT_MAX) pv = 0.0;

        // %lld, not %ld: raw is the full field width, so a 32-bit unsigned
        // field reads 4294967295 rather than -1.
        char b[112];
        snprintf(b, sizeof(b),
                 "%s{\"idx\":%u,\"pid\":%lu,\"raw\":%lld,\"phys\":%.6g,\"has\":%s}",
                 i ? "," : "", (unsigned)i, (unsigned long)d->outPid,
                 (long long)raw, pv, has ? "true" : "false");
        j += b;
    }
    // Additive: steering auto-zero status (steer_zero.h).
    SteerZero& sz = channelEngine.steerZero;
    sz.poll(millis());
    char b[128];
    snprintf(b, sizeof(b),
             "],\"steerZero\":{\"enabled\":%s,\"optedOut\":%s,\"learned\":%s,\"offsetDeg\":%.2f,\"qualifiedMs\":%lu}}",
             channelEngine.steerZeroEnabled() ? "true" : "false",
             profiles.steerZeroOff() ? "true" : "false",
             sz.learned() ? "true" : "false", (double)sz.offsetDeg(),
             (unsigned long)sz.qualifiedMs());
    j += b;
    server.send(200, "application/json", j);
}

// -----------------------------------------------------------------------------
// Profiles API
// -----------------------------------------------------------------------------
void DebugWebServer::handleApiProfilesGet() {
    static ProfileEntry entries[16];
    size_t n = profiles.listProfiles(entries, 16);

    bool held = profiles.scratchHeld();

    String j = "{\"active\":\"" + jsonEscape(profiles.activeName()) + "\",";
    j += "\"fileLoaded\":" + String(profiles.fileLoaded() ? "true" : "false") + ",";
    j += "\"fileUnparsed\":" + String(profileFileUnparsed(held) ? "true" : "false") + ",";
    // Additive, and the one thing fileUnparsed cannot tell apart: the file is
    // MISSING and a recovered copy is being held, which a reboot may still fix.
    j += "\"scratchHeld\":" + String(held ? "true" : "false") + ",";
    j += "\"skippedOnLoad\":" + String((int)profiles.skippedOnLoad()) + ",";
    j += "\"freeBytes\":" + String((uint32_t)Profiles::freeBytes()) + ",";
    j += "\"profiles\":[";
    for (size_t i = 0; i < n; i++) {
        if (i) j += ",";
        j += "{\"name\":\"" + jsonEscape(entries[i].name) + "\",\"bytes\":"
           + String(entries[i].bytes) + "}";
    }
    j += "]}";
    server.send(200, "application/json", j);
}

// Every by-name refusal over a held scratch points at the same two doors, but
// "reboot" is only one of them for the ACTIVE profile: begin() rescues that name
// and no other (it renames onto pathFor(..., _active)), so telling the owner to
// power-cycle the bridge -- in a car -- does nothing for any other name. What
// retries that rename for a non-active name is another activate(), which runs
// rescueTarget() before it reads.
//
// Which door that is has to be decided on the SANITIZED name, like the writers
// and the import 409 already do. profileNameFits() only bounds how many kept
// characters a name has -- it never rejects one carrying dropped ones -- so
// "mazda_nd2 " passes the API door, addresses the active profile, and compares
// unequal to it: the raw comparison would answer "activate", the one door that
// provably cannot rescue the legacy global scratch.
//
// afterActivate is set at the one site where the caller just tried the door the
// non-active wording names, so the message says "retry" instead of prescribing
// what the owner did a moment ago.
static const char* heldProfileErr(const char* name, bool afterActivate = false) {
    char clean[24];
    if (!sanitizeProfileName(clean, sizeof(clean), name)) clean[0] = '\0';

    if (strcmp(clean, profiles.activeName()) == 0) {
        return "a copy of that profile recovered from an interrupted write is being "
               "held; reboot to retry the recovery (import&force=1 replaces it)";
    }
    if (afterActivate) {
        // rescueTarget() ran at the top of activate() and its rename did not
        // take. FatFs rename failures are transient, so retrying is legitimate
        // advice -- it just must not read as "do the thing you just did".
        return "a copy of that profile recovered from an interrupted write is being "
               "held; the recovery rename did not take -- retry, or import&force=1 "
               "replaces it";
    }
    return "a copy of that profile recovered from an interrupted write is being "
           "held; activate it to retry the recovery (import&force=1 replaces it)";
}

void DebugWebServer::handleApiProfilesPost() {
    String action  = server.arg("action");
    String name    = server.arg("name");
    String newName = server.arg("newName");

    // Names are enforced at the API door, because the sanitizer TRUNCATES
    // rather than refusing -- right on the boot path, where hostile NVS must
    // still yield a usable name, but here two long names would land silently on
    // the same file.
    if ((server.hasArg("name")    && !profileNameFits(name.c_str())) ||
        (server.hasArg("newName") && !profileNameFits(newName.c_str()))) {
        sendErr(server, 400, "profile name must be 1-23 chars of [A-Za-z0-9_-]");
        return;
    }

    bool ok = false;
    const char* err = "failed";

    if (action == "activate") {
        // Same listen-only consent as import (a profile carries CAN params, and
        // activate() pushes them onto the adapter): peek the candidate's meta
        // before applying anything. A read or parse failure skips this DOOR --
        // and that is fine, because the door is not the guarantee: the clamp
        // inside applyCanParams() is (rescueTarget() inside activate() can supply
        // a file this gate never read). This 409 exists so the owner gets an
        // explanation and a way through instead of a silent clamp. One bounded
        // read+parse on a loop-task path, off the frame path.
        bool allowNormal = parseBoolArg(server.arg("allowNormal"), false);
        if (!allowNormal && usb8dev.isListenOnly()) {
            char*  pbuf = 0;
            size_t plen = 0;
            if (profiles.readProfile(name.c_str(), pbuf, plen)) {
                ProfileMeta pm;
                ProfileParseResult pr = profiles.validate(pbuf, plen, &pm);
                free(pbuf);
                if (pr.ok && !pm.listenOnly) {
                    sendJson(server, 409,
                             "{\"ok\":false,\"need\":\"allowNormal\",\"err\":\"this "
                             "profile sets listenOnly:false - the adapter would ACK on "
                             "the car's bus; repeat with allowNormal=1 to apply it\"}");
                    return;
                }
            }
        }
        ok = profiles.activate(name.c_str(), allowNormal);
        // activate() refuses to materialize the built-in table over a held
        // scratch. Say so rather than reporting a missing profile: the owner
        // cannot guess this state, and the generic text names none of its doors.
        if (!ok && profiles.profileScratchHeld(name.c_str())) {
            err = heldProfileErr(name.c_str(), true);
        } else if (!ok) {
            err = "no such profile, or it did not parse (the current one is unchanged)";
        }
    } else if (action == "create") {
        ok = profiles.createProfile(name.c_str());
        // A held scratch makes the name look FREE in the selector -- its file is
        // gone -- so the generic text would send the owner hunting for a name
        // collision that is not there while their only copy sits in the scratch.
        if (!ok) {
            err = profiles.profileScratchHeld(name.c_str())
                      ? heldProfileErr(name.c_str())
                      : "bad name, already exists, or the write failed";
        }
    } else if (action == "duplicate") {
        ok = profiles.duplicateProfile(name.c_str(), newName.c_str());
        if (!ok) {
            err = profiles.profileScratchHeld(newName.c_str())
                      ? heldProfileErr(newName.c_str())
                      : "source missing, target exists, or the write failed";
        }
    } else if (action == "rename") {
        ok = profiles.renameProfile(name.c_str(), newName.c_str());
        if (!ok) {
            err = profiles.profileScratchHeld(newName.c_str())
                      ? heldProfileErr(newName.c_str())
                      : "source missing, target exists, or the rename failed";
        }
    } else if (action == "delete") {
        ok = profiles.deleteProfile(name.c_str());
        if (!ok) err = "cannot delete the active profile, or it does not exist";
    } else {
        err = "unknown action";
    }

    // "nvs" reports whether the active-profile NVS write took, so a client (and
    // stage-4 validation) can tell an applied-but-not-persisted switch from a
    // real one without waiting for a reboot to find out. Additive: old clients
    // ignore it. It is meaningful for "activate" (and for a rename that follows
    // the active pointer) -- create/duplicate/delete never write NVS, so there it
    // is simply the last such write's result. Read it on activate.
    if (ok) sendJson(server, 200, String("{\"ok\":true,\"nvs\":")
                                + (profiles.lastNvsOk() ? "true" : "false") + "}");
    else    sendErr(server, 400, err);
}

// readProfile() sanitizes its argument, so "?name=mazda_nd2%0d%0a" opens the
// real file -- and then the RAW bytes decided the fallback comparison and went
// verbatim into a response header, where a CR/LF ends the head early and the
// rest of the headers land in the body. Same rule as heldProfileErr() and the
// import: sanitize ONCE, decide everything after on the result. Export stays
// refusal-free otherwise -- it is read-only, and a name with nothing usable left
// is simply a profile that does not exist -- with one door: an OVER-LONG name
// cannot name a profile, because the sanitizer truncates, so it would serve some
// OTHER profile's bytes under the name the caller asked for. 404 is the honest
// answer, and it keeps the endpoint's single failure shape.
void DebugWebServer::handleApiProfileExport() {
    String rawName = server.hasArg("name") ? server.arg("name")
                                           : String(profiles.activeName());
    char clean[24];
    if ((server.hasArg("name") && !profileNameFits(rawName.c_str())) ||
        !sanitizeProfileName(clean, sizeof(clean), rawName.c_str())) {
        server.send(404, "text/plain", "No such profile");
        return;
    }

    char*  buf = 0;
    size_t len = 0;
    bool   have = profiles.readProfile(clean, buf, len);

    // No file yet (built-in seed running, nothing materialized): export what is
    // actually LIVE rather than a 404 the owner cannot act on.
    if (!have && strcmp(clean, profiles.activeName()) == 0) {
        have = profiles.serializeActive(buf, len);
    }
    if (!have) {
        server.send(404, "text/plain", "No such profile");
        return;
    }

    server.sendHeader("Content-Disposition",
                      String("attachment; filename=") + clean + ".json");
    server.send(200, "application/json", String(buf));
    free(buf);
}

// Accepted limit, documented rather than hidden: the ESP32 WebServer reads the
// whole Content-Length body into the "plain" arg BEFORE dispatching here, so the
// 413 below bounds what gets WRITTEN, not what gets allocated. A hostile
// oversize POST therefore fails after a failed malloc instead of at the header.
// Every allocation on this path is null-checked and the failure mode is a clean
// error response (the same shape as v1.0.0's pre-existing /api/wifi behaviour),
// so on a LAN-only bench device this stays a known limit rather than a reason to
// rewrite the endpoint as streaming multipart. The page size-checks the file
// client-side before it ever sends.
void DebugWebServer::handleApiProfileImport() {
    String rawName = server.hasArg("name") ? server.arg("name")
                                           : String(profiles.activeName());
    if (!profileNameFits(rawName.c_str())) {
        sendErr(server, 400, "profile name must be 1-23 chars of [A-Za-z0-9_-]");
        return;
    }
    // Everything past this line uses the SANITIZED name. Mixing the two is how
    // "?name=mazda_nd2%20" wrote mazda_nd2.json but compared unequal to the
    // active name, leaving the engine running the file it had just replaced.
    char clean[24];
    if (!sanitizeProfileName(clean, sizeof(clean), rawName.c_str())) {
        sendErr(server, 400, "bad profile name");
        return;
    }
    // Decided once, on the sanitized name, and BEFORE activate() can move the
    // active pointer: this import auto-applies iff it lands on the running
    // profile. Both the listen-only gate and the "imported but not applied"
    // warning below hang off it.
    const bool isActiveName = (strcmp(clean, profiles.activeName()) == 0);

    String body = server.arg("plain");

    if (body.length() == 0)                { sendErr(server, 400, "empty body"); return; }
    if (body.length() > Profiles::MAX_JSON) { sendErr(server, 413, "profile too large"); return; }

    // Validate BEFORE writing: a file that would not load must never replace a
    // file that does. This is a parse into scratch only -- nothing is applied.
    ProfileMeta pm;
    ProfileParseResult r = profiles.validate(body.c_str(), body.length(), &pm);
    if (!r.ok) { sendErr(server, 400, "not a valid profile document"); return; }
    if (r.nChannels == 0 && r.nSkipped > 0) {
        sendErr(server, 400, "every channel in the document was rejected");
        return;
    }
    if (Profiles::freeBytes() < body.length() + Profiles::WRITE_HEADROOM) {
        sendErr(server, 507, "not enough space on the filesystem");
        return;
    }

    // A profile carries the CAN params it gets applied with, and listen-only is
    // a FROZEN default for a reason: leaving it means the adapter starts ACKing
    // on the car's powertrain bus. An imported file must not be able to do that
    // silently. Gated only on the dangerous direction (live listen-only ->
    // profile says false) and only when this import will auto-apply, i.e. it
    // lands on the ACTIVE name; importing to another name applies nothing, and
    // the gate fires again when that profile is activated. Before the write, so
    // a refusal leaves the filesystem untouched. Parsed once and threaded into
    // activate() below, so the door and the clamp read the same consent.
    bool allowNormal = parseBoolArg(server.arg("allowNormal"), false);
    if (isActiveName && usb8dev.isListenOnly() && !pm.listenOnly && !allowNormal) {
        sendJson(server, 409,
                 "{\"ok\":false,\"need\":\"allowNormal\",\"err\":\"this profile sets "
                 "listenOnly:false - the adapter would ACK on the car's bus; repeat "
                 "with allowNormal=1 to apply it\"}");
        return;
    }

    // Import is the one write that may legitimately land on an existing profile
    // -- re-importing an edited file is its normal use -- so it asks for consent
    // instead of refusing outright the way create/duplicate/rename do. A held
    // scratch counts as existing: the file is only missing because an interrupted
    // write's rename did not take, and this write would delete the copy that a
    // reboot could still restore. Same door, same force=1, its own wording.
    if (!parseBoolArg(server.arg("force"), false)) {
        if (profiles.profileExists(clean)) {
            sendJson(server, 409,
                     "{\"ok\":false,\"err\":\"profile exists; pass force=1 to overwrite\"}");
            return;
        }
        if (profiles.profileScratchHeld(clean)) {
            // Reboot only rescues the ACTIVE name (see heldProfileErr); for any
            // other name the recovery retry is an activate, not a power cycle.
            bool isActive = strcmp(clean, profiles.activeName()) == 0;
            sendJson(server, 409,
                     String("{\"ok\":false,\"err\":\"a copy of this profile recovered "
                            "from an interrupted write is being held; ")
                         + (isActive ? "reboot to retry the recovery, or "
                                     : "activate it to retry the recovery, or ")
                         + "pass force=1 to overwrite it\"}");
            return;
        }
    }

    // The owner's EXACT bytes, not a re-serialization: unknown keys and hand
    // formatting are theirs to keep (the codec's forward-compat promise).
    if (!profiles.writeProfileBytes(clean, body.c_str(), body.length())) {
        sendErr(server, 500, "write failed");
        return;
    }

    // Importing over the profile that is running should take effect now -- and
    // the answer says whether it did. activate() re-reads and re-parses the file,
    // so a transient read/malloc failure between two parses of identical bytes
    // can leave the engine on the PREVIOUS table with a flat ok:true: the owner
    // would see stale channels and no reason why. "activated" is additive and
    // false for a non-active profile, which never applies to the engine at all.
    bool activated = isActiveName && profiles.activate(clean, allowNormal);

    String m = String("{\"ok\":true,\"channels\":") + String((int)r.nChannels)
             + ",\"skipped\":" + String((int)r.nSkipped)
             + ",\"activated\":" + (activated ? "true" : "false");
    // Written-but-not-applied is the one 200 an owner must not read as success:
    // the file on disk is the new import while the engine still runs the old
    // table. writeProfileBytes() cleared _fileLoaded for exactly this case, so
    // channel edits now 409 until an activate succeeds -- say so, additively,
    // rather than leaving the page to infer it from "activated":false.
    if (isActiveName && !activated) {
        m += ",\"warning\":\"imported but NOT applied - the running table is "
             "unchanged; edits are blocked until Activate succeeds\"";
    }
    m += "}";
    sendJson(server, 200, m);
}

// -----------------------------------------------------------------------------
// Debug frame injection
// -----------------------------------------------------------------------------
// Feeds frames in at the CAN INGRESS -- the same queue the KORLAN's USB callback
// writes to -- so seen-ID tracking, the BLE filter and the decode engine all
// see them exactly as they would a real frame. That is the point: with the
// car off the bus is silent, and this is the only way to prove the decode path
// end to end on the device.
//
// It cannot reach the car. This driver implements no CAN transmit command at
// all (there is no data-OUT frame path in usb8dev.cpp), so an injected frame
// exists only in the local rx queue. The listen-only invariant is untouched.
void DebugWebServer::handleApiDebugInject() {
    uint32_t id = 0;
    if (!server.hasArg("id") || !parseU32Arg(server.arg("id"), id)) {
        sendErr(server, 400, "bad or missing id");
        return;
    }
    if (id > 0x1FFFFFFFUL) { sendErr(server, 400, "id exceeds 29 bits"); return; }

    uint8_t data[8] = {0};
    uint8_t dlc = 0;
    if (server.hasArg("data") && !parseHexData(server.arg("data"), data, dlc)) {
        sendErr(server, 400, "data must be an even number of hex digits, <= 16");
        return;
    }

    // Same house rule as every other numeric arg: garbage FAILS rather than
    // quietly becoming 1. The clamp stays -- it is documented behaviour, and a
    // bounded runaway inject must stay harmless -- but a typo is now loud.
    uint32_t n = 1;
    if (server.hasArg("n") && !parseU32Arg(server.arg("n"), n)) {
        sendErr(server, 400, "bad n");
        return;
    }
    if (n < 1)    n = 1;
    if (n > 1000) n = 1000;

    CANFrame f;
    memset(&f, 0, sizeof(f));
    f.id        = id;
    f.dlc       = dlc;
    memcpy(f.data, data, sizeof(f.data));
    f.extended  = id > 0x7FF;
    f.rtr       = false;
    f.timestamp = millis();
    f.valid     = true;

    uint32_t queued = 0, failed = 0;
    for (uint32_t i = 0; i < n; i++) {
        if (!usb8dev.injectFrame(f)) {
            // The rx queue holds 128 frames and is drained by processCanFrames()
            // on this very task -- which is parked in this handler. Pump it here
            // so a burst larger than the queue still gets through.
            processCanFrames();
            if (!usb8dev.injectFrame(f)) { failed++; continue; }
        }
        queued++;
    }
    // Drain before answering, so a client that polls /api/channels/live right
    // after this response sees the decoded values deterministically.
    processCanFrames();

    String m = String("{\"ok\":true,\"queued\":") + String(queued)
             + ",\"failed\":" + String(failed) + "}";
    sendJson(server, 200, m);
}

// -----------------------------------------------------------------------------
// JSON builders
// -----------------------------------------------------------------------------
String DebugWebServer::generateChannelsJSON() {
    bool held = profiles.scratchHeld();

    String j = "{\"profile\":\"" + jsonEscape(profiles.activeName()) + "\",";
    j.reserve(4096);
    j += "\"fileLoaded\":" + String(profiles.fileLoaded() ? "true" : "false") + ",";
    j += "\"fileUnparsed\":" + String(profileFileUnparsed(held) ? "true" : "false") + ",";
    j += "\"scratchHeld\":" + String(held ? "true" : "false") + ",";
    j += "\"skippedOnLoad\":" + String((int)profiles.skippedOnLoad()) + ",";
    j += "\"maxChannels\":" + String((uint32_t)ChannelEngine::MAX_CHANNELS) + ",";
    // LIVE adapter state, not the profile's or NVS's copy: the page that edits
    // formulas is where the owner needs to see whether this bridge is silently
    // listening or ACKing on the car's bus. Additive keys; /api/can reports the
    // same two values the same way.
    j += "\"listenOnly\":" + String(usb8dev.isListenOnly() ? "true" : "false") + ",";
    // ...and the FILE's request next to it, additively, so the clamp is visible on
    // the exact page that edits profiles with no stored state to go stale:
    // profileListenOnly false while listenOnly true IS the clamp having fired.
    j += "\"profileListenOnly\":" +
         String(profiles.listenOnly() ? "true" : "false") + ",";
    j += "\"bitrateKbps\":" +
         String((uint32_t)bitratePresetToKbps(usb8dev.getBitratePreset())) + ",";
    j += "\"channels\":[";
    for (size_t i = 0; i < channelEngine.channelCount(); i++) {
        const ChannelDef* d = channelEngine.channel(i);
        if (!d) break;
        if (i) j += ",";
        j += "{\"idx\":" + String((uint32_t)i);
        j += ",\"name\":\"" + jsonEscape(d->name) + "\"";
        j += ",\"enabled\":" + String(d->enabled ? "true" : "false");
        j += ",\"sourceId\":" + String((uint32_t)d->sourceId);
        j += ",\"startBit\":" + String((int)d->startBit);
        j += ",\"bitLength\":" + String((int)d->bitLength);
        j += ",\"bigEndian\":" + String(d->bigEndian ? "true" : "false");
        j += ",\"signed\":" + String(d->isSigned ? "true" : "false");
        j += ",\"scale\":" + jsonFloat(d->scale);
        j += ",\"offset\":" + jsonFloat(d->offset);
        j += ",\"clampLo\":" + jsonFloat(d->clampLo);
        j += ",\"clampHi\":" + jsonFloat(d->clampHi);
        j += ",\"outMul\":" + jsonFloat(d->outMul);
        j += ",\"outBytes\":" + String((int)d->outBytes);
        j += ",\"outSigned\":" + String(d->outSigned ? "true" : "false");
        j += ",\"outPid\":" + String((uint32_t)d->outPid);
        j += ",\"unit\":\"" + jsonEscape(d->unit) + "\"";
        // Drives the "reset to verified default" button; name-matched, so no
        // extra key has to enter the (additive-frozen) profile schema.
        j += ",\"seed\":" + String(nd2SeedIndexForName(d->name) >= 0 ? "true" : "false");
        j += "}";
    }
    j += "]}";
    return j;
}

String DebugWebServer::generateStatusJSON() {
    String j = "{";
    j += "\"usb\":" + String(_usbConnected ? "true" : "false") + ",";
    j += "\"ble\":" + String(_bleConnected ? "true" : "false") + ",";
    j += "\"mode\":\"Filtered\",";   // v1.0.0 field; discovery mode is gone
    j += "\"frames\":" + String(_frameCount) + ",";
    j += "\"idcount\":" + String((uint32_t)_uniqueIdCount) + ",";
    j += "\"ssid\":\"" + jsonEscape(wifiManager.currentSSID()) + "\",";
    j += "\"ip\":\"" + wifiManager.ipAddress() + "\",";
    j += "\"rssi\":" + String(wifiManager.rssi()) + ",";
    j += "\"apMode\":" + String(wifiManager.isAPMode() ? "true" : "false") + ",";
    j += "\"canOpen\":" + String(usb8dev.isOpened() ? "true" : "false") + ",";
    j += "\"bitrate\":" + String(bitratePresetToKbps(usb8dev.getBitratePreset())) + ",";
    j += "\"listenOnly\":" + String(usb8dev.isListenOnly() ? "true" : "false") + ",";
    j += "\"uptimeSec\":" + String(millis() / 1000) + ",";
    j += "\"freeHeap\":" + String(ESP.getFreeHeap()) + ",";
    // Appended, never reordered: old dashboards read fields by name and ignore
    // extras. profileSrc "fs" means the JSON file parsed, "builtin" means the
    // compiled-in seed is running.
    j += "\"profile\":\"" + jsonEscape(profiles.activeName()) + "\",";
    j += "\"profileSrc\":\"" + String(profiles.fileLoaded() ? "fs" : "builtin") + "\",";
    j += "\"channels\":" + String((uint32_t)channelEngine.channelCount()) + ",";
    // heapMinFree is the low-water mark since boot (ESP.getFreeHeap() only
    // shows right now), which makes a transient RAM spike visible after the fact.
    j += "\"heapMinFree\":" + String(ESP.getMinFreeHeap()) + ",";
    j += "\"usbNet\":" + String(usbNetActive() ? "true" : "false") + ",";
    j += "\"fw\":\"" FW_SHA "\",\"fwDate\":\"" FW_DATE "\",";
    j += "\"apPwDefault\":" + String(settings.apPasswordIsDefault() ? "true" : "false") + ",";
    j += "\"otaPwSet\":" + String(settings.otaPasswordSet() ? "true" : "false");
    j += "}";
    return j;
}

String DebugWebServer::generateIdsJSON() {
    String json = "{\"ids\":[";
    if (_uniqueIds != nullptr) {
        for (size_t i = 0; i < _uniqueIdCount; i++) {
            if (i > 0) json += ",";
            json += String(_uniqueIds[i]);
        }
    }
    json += "]}";
    return json;
}

String DebugWebServer::generateWifiJSON() {
    String j = "{";
    j += "\"staConnected\":" + String(wifiManager.isSTAConnected() ? "true" : "false") + ",";
    j += "\"apMode\":" + String(wifiManager.isAPMode() ? "true" : "false") + ",";
    j += "\"ssid\":\"" + jsonEscape(wifiManager.currentSSID()) + "\",";
    j += "\"ip\":\"" + wifiManager.ipAddress() + "\",";
    j += "\"rssi\":" + String(wifiManager.rssi()) + ",";
    j += "\"apPwDefault\":" + String(settings.apPasswordIsDefault() ? "true" : "false") + ",";
    j += "\"otaPwSet\":" + String(settings.otaPasswordSet() ? "true" : "false") + ",";
    j += "\"networks\":[";
    for (size_t i = 0; i < settings.wifiCount(); i++) {
        WifiNetwork n;
        if (!settings.getWifi(i, n)) continue;
        if (i > 0) j += ",";
        j += "{\"rank\":" + String(n.rank) + ",\"ssid\":\"" + jsonEscape(n.ssid) + "\"}";
    }
    j += "]}";
    return j;
}

String DebugWebServer::generateCanJSON() {
    BitratePreset p = usb8dev.getBitratePreset();
    String j = "{";
    j += "\"bitrate\":" + String((int)p) + ",";
    j += "\"bitrateKbps\":" + String(bitratePresetToKbps(p)) + ",";
    j += "\"listenOnly\":" + String(usb8dev.isListenOnly() ? "true" : "false") + ",";
    j += "\"discovery\":false,";   // v1.0.0 field; discovery mode is gone
    j += "\"canOpen\":" + String(usb8dev.isOpened() ? "true" : "false") + ",";
    j += "\"whitelist\":[";
    for (size_t i = 0; i < canFilter.getWhitelistSize(); i++) {
        if (i > 0) j += ",";
        j += String(canFilter.getWhitelistId(i));
    }
    j += "]}";
    return j;
}
