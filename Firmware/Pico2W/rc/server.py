# -*- coding: utf-8 -*-
"""Non-blocking HTTP + WebSocket server with safety integration."""
import socket
import select
import time
import hashlib
import ubinascii
import errno
import gc

from rc.config import *
from rc.safety import *
from rc.protocol import parse_ws_payload, parse_http_query
from rc.web_ui import HTML

_EAGAIN = errno.EAGAIN
try:
    _EWOULDBLOCK = errno.EWOULDBLOCK
except AttributeError:
    _EWOULDBLOCK = _EAGAIN

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def _send_all(sock, data):
    view = memoryview(data)
    while len(view):
        try:
            n = sock.send(view)
        except OSError as e:
            if e.args and e.args[0] in (_EAGAIN, _EWOULDBLOCK):
                time.sleep_ms(1)
                continue
            return False
        if not n:
            time.sleep_ms(1)
        else:
            view = view[n:]
    return True


def parse_ws(buf):
    if len(buf) < 2:
        return None
    opcode = buf[0] & 0x0F
    length = buf[1] & 0x7F
    masked = (buf[1] & 0x80) != 0
    idx = 2
    if length == 126:
        if len(buf) < 4:
            return None
        length = (buf[2] << 8) | buf[3]
        idx = 4
    elif length == 127:
        if len(buf) < 10:
            return None
        length = int.from_bytes(buf[2:10], "big")
        idx = 10
    if masked:
        if len(buf) < idx + 4:
            return None
        mask = buf[idx:idx + 4]
        idx += 4
    if len(buf) < idx + length:
        return None
    payload = bytearray(buf[idx:idx + length])
    if masked:
        for i in range(length):
            payload[i] ^= mask[i % 4]
    return (idx + length, bytes(payload), opcode)


def handle_ws(sock, buf):
    while True:
        r = parse_ws(buf)
        if r is None:
            break
        consumed, payload, opcode = r
        buf = buf[consumed:]
        if opcode == 0x8:           # close
            return None
        elif opcode == 0x9:         # ping
            try:
                _send_all(sock, b"\x8a" + bytes([len(payload)]) + payload)
            except OSError:
                pass
        elif opcode == 0x1 or opcode == 0x0:  # text / continuation
            try:
                if len(payload) > MAX_CMD_LEN:
                    return None
                cmd = parse_ws_payload(payload)
                if cmd is not None:
                    vx, vy, om, spd = cmd
                    from rc.safety import apply_command
                    apply_command(vx, vy, om, spd)
            except Exception:
                pass
    return buf


def handle_http(sock, buf):
    while b"\r\n\r\n" in buf:
        head, buf = buf.split(b"\r\n\r\n", 1)
        lines = head.split(b"\r\n")
        if not lines:
            continue
        req = lines[0].decode("utf-8", "ignore")
        parts = req.split(" ")
        if len(parts) < 2:
            return None
        method, path = parts[0], parts[1]
        headers = {}
        for ln in lines[1:]:
            if b":" in ln:
                k, v = ln.split(b":", 1)
                headers[k.strip().lower()] = v.strip()

        if method == "GET" and path.startswith("/ws"):
            key = headers.get(b"sec-websocket-key", b"")
            if not key:
                return None
            accept = ubinascii.b2a_base64(hashlib.sha1(key + WS_GUID.encode()).digest()).strip()
            _send_all(sock, ("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
                             "Connection: Upgrade\r\nSec-WebSocket-Accept: " + accept.decode() + "\r\n\r\n").encode())
            return (buf, "ws")

        elif method == "GET":
            keep_close = headers.get(b"connection", b"").lower() == b"close"
            if path.startswith("/cmd"):
                qs = path.split("?", 1)[1] if "?" in path else ""
                try:
                    vx, vy, om, spd = parse_http_query(qs)
                    from rc.safety import apply_command
                    apply_command(vx, vy, om, spd)
                except Exception:
                    pass
                _send_all(sock, b"HTTP/1.1 200 OK\r\nContent-Length: 0\r\n\r\n")
            elif path.startswith("/stop"):
                from rc.safety import stop
                stop()
                _send_all(sock, b"HTTP/1.1 200 OK\r\nContent-Length: 0\r\n\r\n")
            elif path.startswith("/reset_estop"):
                from rc.safety import estop_reset
                estop_reset()
                _send_all(sock, b"HTTP/1.1 200 OK\r\nContent-Length: 0\r\n\r\n")
            elif path.startswith("/reset_heading"):
                from rc.safety import reset_heading
                reset_heading()
                _send_all(sock, b"HTTP/1.1 200 OK\r\nContent-Length: 0\r\n\r\n")
            elif path.startswith("/face_initial"):
                from rc.safety import face_initial
                face_initial()
                _send_all(sock, b"HTTP/1.1 200 OK\r\nContent-Length: 0\r\n\r\n")
            elif path in ("/", "/index.html"):
                body = HTML.encode("utf-8")
                _send_all(sock, b"HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n"
                               b"Content-Length: " + str(len(body)).encode() + b"\r\n\r\n" + body)
            else:
                _send_all(sock, b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n\r\n")
            if keep_close:
                return None
        else:
            return None
    return (buf, "http")


def run_server():
    # register motor backend into safety
    from rc.motor_backend import get_backend
    from rc.safety import register_backend
    try:
        register_backend(get_backend())
    except Exception as e:
        print("server: backend init failed:", e)

    # AP
    import network
    ap = network.WLAN(network.AP_IF)
    ap.active(True)
    ap.config(essid=SSID, password=PASSWORD)
    # wait for ip
    for _ in range(20):
        ip = ap.ifconfig()[0]
        if ip and ip != "0.0.0.0":
            break
        time.sleep_ms(200)
    ip = ap.ifconfig()[0]
    print("====================================")
    print("AP mode ready")
    print("SSID :", SSID)
    print("IP   :", ip)
    print("====================================")

    addr = socket.getaddrinfo("0.0.0.0", PORT)[0][-1]
    server = socket.socket()
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(addr)
    server.listen(5)
    server.setblocking(False)

    poll = select.poll()
    poll.register(server, select.POLLIN)
    clients = {}

    def close_client(sock):
        try:
            poll.unregister(sock)
        except Exception:
            pass
        try:
            sock.close()
        except Exception:
            pass
        clients.pop(sock, None)

    last_sweep = time.ticks_ms()

    print("Web server waiting on port", PORT)

    while True:
        try:
            events = poll.poll(POLL_TIMEOUT_MS)
        except OSError:
            continue

        try:
            for sock, ev in events:
                if sock is server:
                    try:
                        conn, addr = server.accept()
                        conn.setblocking(False)
                        clients[conn] = {"buf": b"", "mode": "http", "last": time.ticks_ms()}
                        poll.register(conn, select.POLLIN)
                    except OSError:
                        pass
                    continue

                info = clients.get(sock)
                if info is None:
                    continue

                try:
                    data = sock.recv(512)
                except OSError as e:
                    if e.args and e.args[0] in (_EAGAIN, _EWOULDBLOCK):
                        continue
                    data = b""

                if data:
                    info["last"] = time.ticks_ms()
                    buf = info["buf"] + data
                    if info["mode"] == "ws":
                        if len(buf) > RX_BUF_LIMIT_WS:
                            close_client(sock)
                            continue
                        buf = handle_ws(sock, buf)
                        if buf is None:
                            close_client(sock)
                            continue
                    else:
                        if len(buf) > RX_BUF_LIMIT_HTTP and b"\r\n\r\n" not in buf:
                            close_client(sock)
                            continue
                        res = handle_http(sock, buf)
                        if res is None:
                            close_client(sock)
                            continue
                        buf, info["mode"] = res
                    info["buf"] = buf
                else:
                    close_client(sock)

            now = time.ticks_ms()
            # watchdog
            try:
                watchdog_tick()
            except Exception as e:
                print("watchdog err:", e)
            # fault cooldown
            try:
                fault_tick()
            except Exception:
                pass

            if now - last_sweep > CLIENT_SWEEP_MS:
                last_sweep = now
                for s in list(clients):
                    if now - clients[s]["last"] > CLIENT_TIMEOUT_MS:
                        close_client(s)

            # periodic gc to avoid memory pressure
            # (lightweight; only every sweep)
        except Exception as e:
            from rc.safety import stop
            try:
                stop()
            except Exception:
                pass
            print("comm error:", e)
            time.sleep_ms(50)
            gc.collect()