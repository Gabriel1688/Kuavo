#!/usr/bin/env python3
"""Stand-in MQTT broker for a hardware-free Kuavo rehearsal on a box without mosquitto or root
(doc/installation.md section 7.3).  MQTT 3.1.1 over plain TCP, stdlib only: CONNECT/CONNACK,
SUBSCRIBE/SUBACK, UNSUBSCRIBE/UNSUBACK, PUBLISH fan-out (delivered at QoS 0, PUBACK for QoS 1 inbound),
PINGREQ/PINGRESP, DISCONNECT.  No retain, no sessions, no credentials check: the Robot connects with the
user name and password from config.yaml and they are accepted as they are.  Not for the robot.

    tools/mqtt_stub_broker.py [PORT]        default 1883"""
import asyncio, sys

def varint(n):
    out = bytearray()
    while True:
        b = n % 128; n //= 128
        if n: b |= 0x80
        out.append(b)
        if not n: return bytes(out)

def match(filt, topic):
    f = filt.split('/'); t = topic.split('/')
    for i, p in enumerate(f):
        if p == '#': return True
        if i >= len(t): return False
        if p != '+' and p != t[i]: return False
    return len(f) == len(t)

clients = {}   # writer -> (name, set(filters))

async def read_packet(r):
    h = await r.readexactly(1)
    mult = 1; rem = 0
    while True:
        b = (await r.readexactly(1))[0]; rem += (b & 127) * mult; mult *= 128
        if not (b & 128): break
    return h[0], (await r.readexactly(rem)) if rem else b''

def str_at(buf, i):
    n = int.from_bytes(buf[i:i+2], 'big'); return buf[i+2:i+2+n].decode('utf-8', 'replace'), i + 2 + n

async def handle(r, w):
    peer = w.get_extra_info('peername'); name = str(peer); filters = set()
    clients[w] = (name, filters)
    try:
        while True:
            typ, body = await read_packet(r)
            t = typ >> 4
            if t == 1:
                _, i = str_at(body, 0); i += 1  # protocol name, level
                flags = body[i]; i += 3           # flags, keepalive
                cid, i = str_at(body, i); name = cid or name; clients[w] = (name, filters)
                print(f"[broker] CONNECT {name} flags 0x{flags:02x}", flush=True)
                w.write(b'\x20\x02\x00\x00')
            elif t == 3:
                qos = (typ >> 1) & 3
                topic, i = str_at(body, 0)
                if qos:
                    pid = body[i:i+2]; i += 2
                    if qos == 1: w.write(b'\x40\x02' + pid)
                payload = body[i:]
                n = 0
                for cw, (cn, cf) in list(clients.items()):
                    if cw is w: continue
                    if any(match(f, topic) for f in cf):
                        pkt = bytes([0x30]) + varint(2 + len(topic.encode()) + len(payload)) + len(topic.encode()).to_bytes(2, 'big') + topic.encode() + payload
                        cw.write(pkt); n += 1
                print(f"[broker] PUBLISH {topic} {len(payload)} B from {name} -> {n} subscriber(s)", flush=True)
            elif t == 8:
                pid = body[0:2]; i = 2; granted = bytearray()
                while i < len(body):
                    f, i = str_at(body, i); q = body[i]; i += 1; filters.add(f); granted.append(min(q, 1))
                print(f"[broker] SUBSCRIBE {name}: {sorted(filters)}", flush=True)
                w.write(b'\x90' + varint(2 + len(granted)) + pid + bytes(granted))
            elif t == 10:
                pid = body[0:2]; i = 2
                while i < len(body):
                    f, i = str_at(body, i); filters.discard(f)
                w.write(b'\xb0\x02' + pid)
            elif t == 12:
                w.write(b'\xd0\x00')
            elif t == 14:
                break
            elif t in (4, 5, 6, 7):
                pass
            else:
                print(f"[broker] unknown packet type {t} from {name}", flush=True)
            await w.drain()
    except (asyncio.IncompleteReadError, ConnectionResetError):
        pass
    finally:
        print(f"[broker] {name} disconnected", flush=True)
        clients.pop(w, None); w.close()

async def main():
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 1883
    srv = await asyncio.start_server(handle, '0.0.0.0', port)
    print(f"[broker] listening on {port}", flush=True)
    async with srv: await srv.serve_forever()

asyncio.run(main())
