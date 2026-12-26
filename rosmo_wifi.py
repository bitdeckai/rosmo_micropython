"""Boot-only provisioning. No motor or command service runs in this module."""
import binascii
import json
import os
import select
import socket
import sys
import time

AP_KEY = "rosmo123"


def valid(pair):
    return (isinstance(pair, list) and len(pair) == 2
            and all(isinstance(s, str) and "\0" not in s for s in pair)
            and 1 <= len(pair[0].encode()) <= 32
            and (not pair[1] or 8 <= len(pair[1].encode()) <= 63))


def profiles():
    files = os.listdir()
    if "wifi.json" in files:
        try:
            with open("wifi.json") as f:
                rows = json.load(f)
            if isinstance(rows, list) and len(rows) <= 5 and all(valid(r) for r in rows):
                return rows
        except ValueError:
            print("Wi-Fi: invalid JSON")
        print("Wi-Fi: invalid profiles, provisioning required")
        return []
    if "secrets.py" in files:
        from secrets import WIFI_NAME, WIFI_PASS
        pair = [WIFI_NAME, WIFI_PASS]
        if valid(pair):
            return [pair]
        print("Wi-Fi: invalid legacy settings")
    return []


def join(wlan, pair):
    wlan.disconnect()
    wlan.connect(*pair)
    start = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), start) < 12000:
        if wlan.isconnected() and wlan.config("ssid") == pair[0]:
            return wlan.ifconfig()[0]
        time.sleep_ms(100)
    wlan.disconnect()
    return None


def provision(wlan, pair, known):
    if not valid(pair):
        raise ValueError("invalid network")
    ip = join(wlan, pair)
    if not ip:
        raise ValueError("connection failed")
    rows = [pair] + [r for r in known if r[0] != pair[0]][:4]
    with open("wifi.json.tmp", "w") as f:
        json.dump(rows, f)
    replace = getattr(os, "replace", os.rename)
    replace("wifi.json.tmp", "wifi.json")
    return ip


PAGE = """<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>RosMo 配网</title><style>
body{background:#101d2c;color:white;font:16px sans-serif;max-width:400px;margin:6vh auto;padding:20px}
input,button,select{box-sizing:border-box;width:100%;padding:12px;margin:8px 0;border:0;border-radius:8px;font-size:16px}
button{background:#53e1bc;color:#102030}small{color:#aaceea}</style>
<button id="lang" style="float:right;width:auto;margin:0">English</button>
<h2 id="title"></h2><p>DEVICE</p><small id="hint"></small>
<select id="nets"></select><button id="refresh"></button>
<form><input required id="ssid" placeholder="Wi-Fi 名称" maxlength="32">
<input id="pw" type="password" autocomplete="off" placeholder="密码（开放网络留空）">
<button id="save">保存并连接</button></form><p id="msg"></p><script>
const $=id=>document.getElementById(id);
let en=false,state='',ip='';
try{en=localStorage.getItem('rosmo.lang')==='en'}catch{}
const strings={title:['RosMo · Wi-Fi 配网','RosMo · Wi-Fi'],hint:['选择或输入 2.4 GHz 网络','Select or enter a 2.4 GHz network'],
 refresh:['刷新附近网络','Scan networks'],save:['保存并连接','Save and connect'],pick:['选择网络','Select network'],
 ssid:['Wi-Fi 名称','Network name'],pw:['密码（开放网络留空）','Password (blank for open Wi-Fi)'],
 scan:['扫描中…','Scanning…'],fail:['扫描失败，请重试或手动输入','Scan failed. Retry or type a name.'],
 wait:['连接中，成功后热点会关闭…','Connecting. The hotspot will close on success.'],
 ok:['已保存，IP：','Saved. IP: '],error:['连接或保存失败，请检查网络和密码再试','Could not connect or save. Check network and password.'],
 lost:['热点连接中断，请检查路由器或重新连接热点','Disconnected. Check the router or rejoin the hotspot.']};
const t=k=>strings[k][Number(en)];
function report(k){state=k;$('msg').textContent=k?t(k)+(k==='ok'?ip:''):''}
function render(){
 document.documentElement.lang=en?'en':'zh';document.title=t('title');$('lang').textContent=en?'中文':'English';
 for(let k of ['title','hint','refresh','save'])$(k).textContent=t(k);
 for(let k of ['ssid','pw'])$(k).placeholder=t(k);
 if($('nets').length)$('nets').options[0].text=t('pick');report(state)}
$('lang').onclick=()=>{en=!en;render();try{localStorage.setItem('rosmo.lang',en?'en':'zh')}catch{}};
render();
$('nets').onchange=()=>{$('ssid').value=$('nets').value};
$('refresh').onclick=async()=>{
 report('scan');$('refresh').disabled=$('save').disabled=true;
 try{let data=await (await fetch('/scan')).json();
 $('nets').replaceChildren(new Option(t('pick'),''));
 for(let [s,r] of data)$('nets').add(new Option(s+'  '+r+' dBm',s));
 report('')}catch{report('fail')}finally{$('refresh').disabled=$('save').disabled=false}};
document.querySelector('form').onsubmit=async e=>{
 e.preventDefault();$('refresh').disabled=$('save').disabled=true;report('wait');
 try{let r=await fetch('/join',{method:'POST',headers:{'Content-Type':'application/json'},
 body:JSON.stringify([$('ssid').value,$('pw').value])});
 if(r.ok)ip=await r.text();report(r.ok?'ok':'error');
 $('refresh').disabled=$('save').disabled=r.ok}catch{report('lost');$('refresh').disabled=$('save').disabled=false}};
$('refresh').click()</script></html>"""


def request(conn):
    data = b""
    while b"\r\n\r\n" not in data:
        chunk = conn.recv(512)
        if not chunk or len(data) >= 3072:
            raise ValueError("bad headers")
        data += chunk
    header, body = data.split(b"\r\n\r\n", 1)
    lines = header.split(b"\r\n")
    method, path, _ = lines[0].split()
    if method == b"GET" and path in (b"/", b"/scan"):
        return path, None
    if method != b"POST" or path != b"/join":
        raise ValueError("bad route")
    fields = {}
    for line in lines[1:]:
        key, value = line.split(b":", 1)
        fields[key.lower()] = value.strip()
    size = int(fields.get(b"content-length", b"0"))
    if fields.get(b"content-type") != b"application/json" or not 1 <= size <= 640:
        raise ValueError("bad body")
    while len(body) < size:
        chunk = conn.recv(size - len(body))
        if not chunk:
            raise ValueError("short body")
        body += chunk
    return path, json.loads(body[:size].decode())


def web(server, wlan, known, device):
    conn, _ = server.accept()
    ip = None
    try:
        conn.settimeout(2)
        status, mime = "200 OK", "text/plain"
        try:
            path, pair = request(conn)
            if path == b"/":
                mime, result = "text/html", PAGE.replace("DEVICE", device)
            elif path == b"/scan":
                found = {}
                for raw, _, _, rssi, _, _ in wlan.scan():
                    try:
                        name = raw.decode()
                    except UnicodeError:
                        continue
                    if name:
                        found[name] = max(rssi, found.get(name, -200))
                mime, result = "application/json", json.dumps(sorted(found.items(), key=lambda r: -r[1]))
            else:
                ip = provision(wlan, pair, known)
                result = ip
        except (ValueError, OSError) as exc:
            print("Wi-Fi request failed:", type(exc).__name__)
            status, result = "400 Bad Request", "Failed"
        conn.write(("HTTP/1.0 %s\r\nContent-Type: %s; charset=utf-8\r\n"
                    "Cache-Control: no-store\r\nConnection: close\r\n\r\n%s" %
                    (status, mime, result)).encode())
    except OSError as exc:
        print("Wi-Fi client disconnected", exc.errno)
    finally:
        conn.close()
    return ip


def usb_line(poll, timeout):
    start = time.ticks_ms()
    line = ""
    while len(line) < 640 and time.ticks_diff(time.ticks_ms(), start) < timeout:
        if not poll.poll(20):
            continue
        c = sys.stdin.read(1)
        if c == "\n":
            return line.strip()
        if c:
            line += c
    return None


def usb_setup(poll, wlan, hostname, known, seconds):
    for _ in range(seconds * 2):
        print("ROSMO READY", hostname)
        if usb_line(poll, 500) != "ROSMO SETUP":
            continue
        print("ROSMO INPUT")
        payload = usb_line(poll, 3000)
        if payload == "AP":
            return "AP"
        try:
            pair = json.loads(binascii.unhexlify(payload or "").decode())
            ip = provision(wlan, pair, known)
        except (ValueError, OSError):
            print("ROSMO ERROR")
            return "AP"
        print("ROSMO OK", ip)
        return "OK"
    return None


def setup(wlan, hostname, mac):
    import network
    known = profiles()
    poll = select.poll()
    poll.register(sys.stdin, select.POLLIN)
    ap = network.WLAN(network.WLAN.IF_AP)
    ap.active(False)
    if known:
        action = usb_setup(poll, wlan, hostname, known, 3)
        if action == "OK":
            return
        if not action:
            for pair in known:
                if join(wlan, pair):
                    return
    server = None
    try:
        ap.active(True)
        ap.config(ssid=hostname, security=network.WLAN.SEC_WPA2, key=AP_KEY, max_clients=1)
        server = socket.socket()
        server.bind((ap.ifconfig()[0], 80))
        server.listen(2)
        print("ROSMO AP", hostname, ap.ifconfig()[0])
        retry = time.ticks_ms()
        while True:
            if select.select([server], [], [], 0)[0]:
                if web(server, wlan, known, hostname + " · " + mac):
                    time.sleep_ms(800)
                    return
            action = usb_setup(poll, wlan, hostname, known, 1)
            if action == "OK":
                return
            if action == "AP":
                print("ROSMO AP", hostname, ap.ifconfig()[0])
            if known and time.ticks_diff(time.ticks_ms(), retry) >= 60000 and not ap.isconnected():
                for pair in known:
                    if join(wlan, pair):
                        return
                retry = time.ticks_ms()
    finally:
        if server:
            server.close()
        ap.active(False)
