from micropyserver import MicroPyServer
import network
from secrets import WIFI_NAME, WIFI_PASS
from RosMo import RosMo
from machine import UART
from RosMo_Navigation import Navigation
import RosMo_WebInterface

lastCtrlCmd = "/STP"
def webpage():
    dist = "?"#str(int(rosmo.getDistanceCm()))
    #Template HTML
    html = RosMo_WebInterface.webpage(dist)
    return str(html)

def connect():
    #Connect to WLAN
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    wlan.connect(WIFI_NAME, WIFI_PASS)
    print("Waiting for Wi-Fi; Radio navigation available")
    return wlan

def tick():
    global ip, lastCtrlCmd
    nav.tick(uart)
    if nav.state != "Manual":
        lastCtrlCmd = "/STP"
    if wlan.isconnected():
        if not ip:
            ip = wlan.ifconfig()[0]
            print("Connected on", ip)
    elif ip:
        ip = None
        if nav.target and nav.source == "Wi-Fi":
            nav.stop("Stopped: Wi-Fi disconnected")

def status(request):
    server.send("HTTP/1.0 200 OK\r\nContent-Type: text/plain\r\nCache-Control: no-store\r\n\r\n" + nav.status())

def goto(request):
    global lastCtrlCmd
    lastCtrlCmd = "/STP"
    try:
        path = request.split("\r\n", 1)[0].split(" ")[1]
        args = dict(pair.split("=") for pair in path.split("?", 1)[1].split("&"))
        x, y = float(args["x"]), float(args["y"])
    except (ValueError, IndexError, KeyError):
        nav.stop("Rejected: expected numeric X and Y")
    else:
        nav.goto("Wi-Fi", x, y)
    status(request)

def show_index(request):
    ''' main request handler '''
    html = webpage()
    server.send("HTTP/1.0 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n\r\n" + html)

def control_action(request):
    global lastCtrlCmd
    lastCtrlCmd = request
    parts = request.split('/')
    cmd = parts[1].split('?')[0].split(" ")[0]
    nav.stop("Stopped" if cmd == "STP" else "Manual")
    if cmd == "STP":
        rosmo.car.stop()
    elif cmd == "FW":
        rosmo.car.forward(RosMo_WebInterface.speed)
    elif cmd == "L":
        rosmo.car.turn_left(RosMo_WebInterface.speed)
    elif cmd == "R":
        rosmo.car.turn_right(RosMo_WebInterface.speed)
    elif cmd == "CL":
        rosmo.car.curve_left(RosMo_WebInterface.speed,65)
    elif cmd == "CR":
        rosmo.car.curve_right(RosMo_WebInterface.speed,65)
    elif cmd == "BK":
        rosmo.car.backward(RosMo_WebInterface.speed)
    else:
        rosmo.car.stop()
        
    show_index(request)

def setSpeed(request):
    global lastCtrlCmd
    parts = request.split('/')
    cmd = parts[1].split('?')[0].split(" ")[0]
    if cmd == "SS":
        RosMo_WebInterface.speed = 0.2
    elif cmd == "SF":
        RosMo_WebInterface.speed = 1
    else:
        RosMo_WebInterface.speed = 0.5
    if nav.state == "Manual":
        control_action(lastCtrlCmd)
    else:
        show_index(request)
    
def setPhone(request):
    RosMo_WebInterface.interface = "phone"
    show_index(request)
    
def setPC(request):
    RosMo_WebInterface.interface = "PC"
    show_index(request)

#------------------CODE--------------------


rosmo = RosMo()
rosmo.car.stop()
nav = Navigation(rosmo.car)
wlan = connect()
ip = None
uart = UART(1, baudrate=115200, rx=18, tx=17, rxbuf=4096, timeout=0)
server = MicroPyServer()
''' add routes '''
server.add_route("/", show_index)
server.add_route("/status", status)
server.add_route("/goto", goto, method="POST")
server.add_route("/UPD", show_index)
server.add_route("/STP", control_action)
server.add_route("/FW", control_action)
server.add_route("/BK", control_action)
server.add_route("/L", control_action)
server.add_route("/R", control_action)
server.add_route("/CL", control_action)
server.add_route("/CR", control_action)
server.add_route("/SS", setSpeed)
server.add_route("/SM", setSpeed)
server.add_route("/SF", setSpeed)
server.add_route("/PH", setPhone)
server.add_route("/PC", setPC)

''' start server '''
try:
    server.start(tick)
finally:
    rosmo.car.stop()
    uart.deinit()
