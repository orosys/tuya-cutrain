# Real-use scenario test on a curtain rail (Zigbee2MQTT + ctl2 over SWIM).
# usage: DS82_DEVICE=<name> Z2M_WS=ws://<host>:<port>/api python railtest.py [cycles]   (run from repo root)
import websocket, json, time, subprocess, re, random, sys
import os
DEV = os.environ['DS82_DEVICE']            # Zigbee2MQTT friendly name or IEEE of the test device
WS = os.environ.get('Z2M_WS', 'ws://localhost:8080/api')   # Zigbee2MQTT frontend websocket
ws = websocket.create_connection(WS, timeout=0.2)
z2m = {}
def drain(dur):
    t = time.time()
    while time.time() - t < dur:
        try: m = json.loads(ws.recv())
        except Exception: continue
        if m.get('topic') == DEV: z2m.update({k: m['payload'].get(k) for k in ('position', 'running', 'state')})
def st():
    o = subprocess.run(['./firmware/build/ctl2', 'status'], capture_output=True, text=True).stdout
    g = lambda k: (re.search(r'\b' + k + r'=(\S+)', o) or [None, None])[1]
    l = o.splitlines(); first = next((x for x in l if re.match(r'(IDLE|RUN|SETTLE|COAST)', x)), '')
    return dict(state=first.split()[0] if first else '?', why=g('why'), pos=g('pos'), pct=g('pct'), travel=g('travel'),
                adc_max=g('adc_max'), run=g('run'), moves=g('moves'), err=g('err'), bad=g('bad_hall'), drop=g('tx_drop'),
                fault='FAULT' in o or 'fault' in o.lower() and 'fault=0' not in o.lower(), gen=g('ee_gen'), eerr=g('ee_err'),
                blocked='BLOCK' in o)
def send(p): ws.send(json.dumps({'topic': DEV + '/set', 'payload': p}))
def settle(maxs=12):
    t = time.time(); drain(1.0)
    while time.time() - t < maxs:
        s = st()
        if s['state'] == 'IDLE': drain(1.5); return st()
        drain(0.3)
    return st()
def line(tag, s): print('%-22s why=%-9s pos=%-4s pct=%-4s adc_max=%-3s run=%-6s | z2m pos=%s state=%s running=%s' % (tag, s['why'], s['pos'], s['pct'], s['adc_max'], s['run'], z2m.get('position'), z2m.get('state'), z2m.get('running')), flush=True)
fails = []
def check(c, msg):
    if not c: fails.append(msg); print('  !! ' + msg, flush=True)
drain(1)
s0 = st(); print('start', s0)
# A. open/close cycles
for i in range(int(sys.argv[1]) if len(sys.argv) > 1 else 8):
    for c, want in (('OPEN', '100'), ('CLOSE', '0')):
        send({'state': c}); s = settle(); line('cycle%d %s' % (i, c), s)
        check(s['why'] == 'SOFT_END' and s['pct'] == want and int(s['adc_max']) <= 12, 'cycle %d %s: %s' % (i, c, s))
        check(z2m.get('position') == int(want) and z2m.get('running') is False, 'z2m mismatch after %s: %s' % (c, z2m))
# B. random positions
random.seed(7)
for p in random.sample(range(5, 96), 8):
    send({'position': p}); s = settle(); line('goto %d' % p, s)
    check(abs(int(s['pct']) - p) <= 2 and z2m.get('position') is not None and abs(z2m['position'] - p) <= 2, 'goto %d -> %s / %s' % (p, s['pct'], z2m))
# C. stop mid-move
send({'state': 'CLOSE'}); settle()
send({'state': 'OPEN'}); drain(1.3); send({'state': 'STOP'}); s = settle(); line('stop mid', s)
check(s['why'] == 'USER' and 15 < int(s['pct']) < 85 and z2m.get('running') is False and abs(z2m.get('position', -9) - int(s['pct'])) <= 1, 'stop mid: %s %s' % (s, z2m))
# D. reverse mid-move
send({'state': 'OPEN'}); drain(1.0); send({'state': 'CLOSE'}); s = settle(); line('reverse', s)
check(s['pct'] == '0' and s['why'] == 'SOFT_END', 'reverse -> %s' % s)
# E. duplicate/rapid commands
m0 = int(st()['moves'])
for _ in range(3): send({'position': 50}); time.sleep(0.15)
s = settle(); line('3x goto 50', s)
check(abs(int(s['pct']) - 50) <= 2, 'rapid goto: %s' % s)
# F. close while closed: no motion
send({'state': 'CLOSE'}); settle(); m1 = int(st()['moves'])
for _ in range(2): send({'state': 'CLOSE'}); s = settle()
line('close x2 at closed', s); check(int(s['moves']) == m1 and s['pct'] == '0' and z2m.get('position') == 0, 'repeat close moved: %s' % s)
s1 = st(); print('end', s1)
check(s1['err'] == s0['err'] and s1['bad'] == '0' and s1['drop'] == '0' and s1['eerr'] == '0' and not s1['blocked'], 'counters %s -> %s' % (s0, s1))
print('EEPROM writes this run: %d' % ((int(s1['gen']) - int(s0['gen'])) % 256))
print('RESULT:', 'ALL PASS' if not fails else '%d FAIL' % len(fails))
