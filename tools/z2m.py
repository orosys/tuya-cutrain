# Send Zigbee2MQTT commands to ONE test device and print its state.
# usage: DS82_DEVICE=<name> Z2M_WS=ws://<host>:<port>/api python z2m.py open 50 close
import websocket, json, time, sys
import os
DEV = os.environ['DS82_DEVICE']            # Zigbee2MQTT friendly name or IEEE of the test device
WS = os.environ.get('Z2M_WS', 'ws://localhost:8080/api')   # Zigbee2MQTT frontend websocket
ws = websocket.create_connection(WS, timeout=1)
t = time.time()
while time.time() - t < 1.5:
    try: ws.recv()
    except Exception: break
def go(p, dur):
    ws.send(json.dumps({'topic': DEV + '/set', 'payload': p})); print('sent', p, flush=True)
    t = time.time(); last = None
    while time.time() - t < dur:
        try: m = json.loads(ws.recv())
        except Exception: continue
        if m.get('topic') == DEV:
            last = {k: m['payload'].get(k) for k in ('position', 'running', 'state')}
            print('  %4.1fs %s' % (time.time() - t, last), flush=True)
    print('  final', last, flush=True)
for a in sys.argv[1:]:
    p = {'position': int(a)} if a.isdigit() else {'state': a.upper()}
    go(p, 6)
