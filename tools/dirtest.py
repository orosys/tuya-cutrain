# Zigbee2MQTT reverse_direction test (needs ctl2 + ST-LINK for firmware state).
# usage: DS82_DEVICE=<name> Z2M_WS=ws://<host>:<port>/api python dirtest.py   (run from repo root)
import websocket, json, time, subprocess, re
import os
DEV = os.environ['DS82_DEVICE']            # Zigbee2MQTT friendly name or IEEE of the test device
WS = os.environ.get('Z2M_WS', 'ws://localhost:8080/api')   # Zigbee2MQTT frontend websocket
ws = websocket.create_connection(WS, timeout=0.2)
z = {}
def drain(d):
    t = time.time()
    while time.time() - t < d:
        try: m = json.loads(ws.recv())
        except Exception: continue
        if m.get('topic') == DEV: z.update(m['payload'])
def st():
    o = subprocess.run(['./firmware/build/ctl2', 'status'], capture_output=True, text=True).stdout
    l = next((x for x in o.splitlines() if re.match(r'(IDLE|RUN|SETTLE|COAST)', x)), '')
    g = lambda k: (re.search(k + r'=(\S+)', l) or [0, '?'])[1]
    return dict(state=l.split()[0] if l else '?', why=g('why'), pos=g('pos'), pct=g('pct'), dir='CW' if 'OPEN=CW' in l else 'CCW', travel=g('travel'))
def send(p): ws.send(json.dumps({'topic': DEV + '/set', 'payload': p}))
def wait():
    drain(1.0)
    for _ in range(40):
        s = st()
        if s['state'] == 'IDLE': drain(1.5); return st()
        drain(0.3)
    return st()
def show(tag):
    s = st(); tr = int(s['travel']); p = int(s['pos'])
    phys = p if s['dir'] == 'CCW' else tr - p          # 0 = physically closed (original orientation)
    print('%-26s fw: why=%-9s pos=%-4s pct=%-4s open=%-3s | physical=%3d%% | z2m: position=%s state=%s reverse=%s' % (
        tag, s['why'], s['pos'], s['pct'], s['dir'], round(phys * 100 / tr), z.get('position'), z.get('state'), z.get('reverse_direction')), flush=True)
drain(1.5); show('start')
send({'reverse_direction': True}); drain(3); show('reverse_direction=true')
send({'state': 'CLOSE'}); wait(); show('reversed: CLOSE')
send({'position': 30}); wait(); show('reversed: position 30')
send({'state': 'OPEN'}); wait(); show('reversed: OPEN')
send({'reverse_direction': False}); drain(3); show('reverse_direction=false')
send({'position': 50}); wait(); show('normal: position 50')
send({'state': 'CLOSE'}); wait(); show('normal: CLOSE')
