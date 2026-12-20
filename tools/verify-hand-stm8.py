"""Run the built STM8 image in uCsim. No USB, GPIO or motor access."""
import os
import re
import subprocess
import tempfile
from pathlib import Path

build = Path(__file__).resolve().parents[1] / "firmware" / "build"
sim = Path(os.getenv("SDCC_BIN", "")) / "ucsim_stm8"
listing = (build / "curtain.rst").read_text()


def symbol(name):
    return int(re.search(rf"^\s+([0-9A-F]{{6}})\s+\d+ _{name}:$", listing, re.M)[1], 16)


def write(address, *data):
    return "set memory rom %d %s" % (address, " ".join(map(str, data)))


def word(name, value):
    return write(symbol(name), (value >> 8) & 255, value & 255)


def tick():
    return [write(0x5344, 1), write(0x5400, 132), "run"]


def stroke(n):
    # Inject the signed increments delivered by the Hall ISR, one per tick.
    steps = []
    for edge in range(1, n + 1):
        steps += [word("q_delta", 1), word("q_edges", edge)] + tick()
    return steps


def emulate(steps, marker=0, back=0, response=None):
    loop = symbol("loop_once")
    cmds = ["set memory cpu_0_cfg 0 0xff 0", "set memory regs16 2 0x03ff",
            "set memory option_chip 3 1 254", "set memory io_chip 0xb 0",
            "set memory io_chip 0xb3 1", write(0x5001, 0), write(0x5006, 0),
            write(0x5010, 2), f"set memory eeprom_chip 0x40 {marker} {back}", f"break {loop}", "run",
            write(0x5340, 0), *steps, "dump /h rom 0x280 0x2cf",
            "dump /h rom 0x530a 0x530a", "dump /h rom 0x4040 0x4041",
            f"dump /h rom {symbol('txb')} {symbol('txb')+25}", "quit"]
    with tempfile.TemporaryDirectory() as d:
        cmd = Path(d) / "case.cmd"
        cmd.write_text("\n".join(cmds) + "\n")
        out = subprocess.run([str(sim), "-t", "STM8S003", "-X", "16M", "-c", "-", "curtain.ihx"],
                             input=f'exec "{cmd}"\nquit\n', cwd=build, text=True,
                             timeout=15, capture_output=True, check=True).stdout
    assert out.count(f"Stop at 0x{loop:06x}") == 1 + steps.count("run"), out[-1000:]

    def row(address):
        hits = re.findall(rf"^0x{address:05x} ((?:[0-9a-f]{{2}} )+)", out, re.M)
        return bytes.fromhex(hits[-1])

    st = b"".join(row(a) for a in range(0x280, 0x2d0, 8))
    assert st[:3] == b"C2\x07" and len(st) == 80 and st[73] == 1, st.hex()
    if response is not None:
        response["eeprom"] = row(0x4040)[1]
        response["tx"] = b"".join(row(symbol("txb")+i) for i in range(0,26,8))
        response["cycles"] = [int(c) for c in re.findall(r"Simulated (\d+) ticks", out)][1:]
    return st, row(0x530a)[0] & 1


# Status ABI 7, open=CCW. Position 341/346, release already stopped after 320 ms.
release = [write(0x288, 4, 9, 11, 0, 1, 85, 1, 87, 1, 90), write(0x2cd, 0),
           word("state_t", 330), word("since_edge", 90)]
st, gate = emulate(release + [write(0x2c1, 30)] + stroke(36) + [word("since_edge", 299)] + tick())
assert st[8] == 0 and st[12:14] == b"\x01\x31" and not gate and not st[62], st.hex()
print("PASS STM8 341 - 36 = 305 after clutch release, idle, PWM off")
st, gate = emulate(release + stroke(12))
assert st[8] == 1 and st[54:56] == b"\0\1" and not (st[10] & 8) and not gate, st.hex()
print("PASS STM8 12-count hand close enters relay settle once")

# Simulate a release of PD1 during an active first leg. The very next sample
# must clear TIM2 output, block motion and invalidate the partial position.
active = [write(0x288, 2, 0, 24, 50), write(0x2be, 1), write(0x2c0, 4), write(0x2cd, 2),
          word("init_travel", 346), write(0x530a, 1)]
st, gate = emulate(active + tick())
assert st[8] == 3 and not st[11] and not gate and st[62] and not st[77], st.hex()
assert not (st[10] & 2) and st[16:18] == b"\x01\x5a", st.hex()
print("PASS STM8 releasing PD1 stops PWM and preserves 346-count span")
st, gate = emulate([])
assert not st[8] and not gate and not st[62] and st[77] == 1, st.hex()
for direction in (0, 8):
    st, gate = emulate([], marker=0xa0 | direction)
    assert not st[8] and not gate and st[62] and not st[77] and (st[10] & 8) == direction, st.hex()
print("PASS STM8 pending recovery on power-up inhibits automatic learning, both directions")


def frame(command, payload):
    data = bytes([0x55, 0xaa, 2, 0, 23, command, 0, len(payload)]) + payload
    return data + bytes([sum(data) & 255])


def dp(ms):
    return bytes([106, 2, 0, 4, 0, 0, 0, ms])


def inject(payload):
    data = frame(4, payload)
    return [write(symbol("rxb"), *data), write(symbol("rx_h"), len(data))]


# uCsim 0.9.9 starts in wait_mode. Re-apply the reset byte-programming
# mode (CR2/NCR2) before the write. DUKR, EOP, data and lock are MCU code.
idle = [write(0x2cd, 0), write(0x505b, 0, 255)]
start_back = [write(0x288, 4, 9, 11, 0, 1, 85, 1, 87, 1, 90),
              write(0x2cd, 0), word("state_t", 79), word("since_edge", 310),
              write(0x5404, 0, 0)]
for ms in range(0, 201, 8):
    log = {}
    st, gate = emulate(idle + inject(dp(ms)) + tick(), response=log)
    assert not gate and not st[8] and not st[72] and st[78]*8 == ms, st.hex()
    assert log["tx"] == frame(4, b"") + frame(5, dp(ms)), log["tx"].hex()
    assert log["eeprom"] == (0xf0 if ms < 128 else 0xc0) ^ (((ms//8) & 15)*17)
    st, gate = emulate([], back=log["eeprom"])
    assert not gate and st[78]*8 == ms
    if ms:
        for ticks in (ms, ms+1):
            st, gate = emulate(start_back + tick()*ticks, back=log["eeprom"])
            assert gate == (ticks == ms) and st[11] == gate*100 and not st[61], (ms, ticks, st.hex())
print("PASS STM8 DP106 UART ACK/echo, EEPROM readback + reboot for all 26 settings, 8..200 tick cutoffs")
for case, value in [(idle + inject(dp(208)), 200), (start_back + inject(dp(96)), 200)]:
    log = {}
    st, gate = emulate(case + tick(), response=log)
    assert log["tx"] == frame(4, b"") + frame(5, dp(value)) and not log["eeprom"]
    assert st[78] == 25
st, gate = emulate(start_back + tick() + [write(0x5404, 0, 80)] + tick())
assert not gate and not st[11] and st[61] == 7, st.hex()
st, gate = emulate(start_back + tick() + inject(bytes([1,4,0,1,1])) + tick())
assert not gate and not st[11] and st[9] == 5, st.hex()
print("PASS STM8 invalid/busy requests echo default 200 ms, overcurrent and STOP both cut PWM")

# Exercise scaled travel, slow-zone and ramp math in the same main loop.
# The input pin is asserted for sampling the on-phase of the PWM.
drive = [write(0x288, 2, 0, 43, 30, 1, 9, 2, 14, 2, 19), write(0x2cd, 0),
         write(0x530a, 1), write(0x500b, 0x20), write(0x5404, 0, 3),
         write(symbol("slow_on"), 1), word("start_pos", 0), word("run_t", 146)]
log = {}
st, gate = emulate(drive + tick(), response=log)
assert gate and st[18] == 50 and st[11] == 64, st.hex()
assert 0 < log["cycles"][-1] < 16000
print("PASS STM8 265/531 rounds to 50%, ramp at 147 ms = 64%, test tick below 16000 cycles")

# 538-count CW-open rail. Seed the pre-release state just before the
# original pulse, then inject one edge and a return across the boundary.
# EEPROM 0x3c is 12 counts / 96 ms. No time skips while output is active.
for opening in (0, 1):
    pos = 533 if opening else 5
    direction = -1 if opening else 1

    def edge(delta, count):
        return [word("q_delta", delta), word("q_edges", count)] + tick()

    settle = [write(0x288, 4, 9, 7 | opening*8, 0, pos>>8, pos&255,
                    pos>>8, pos&255, 2, 26), write(0x2cd, 0),
              word("state_t", 79), word("since_edge", 379), write(0x5404, 0, 0)]
    one = settle + edge(direction, 1)
    rebound = one + edge(-direction, 2)
    for elapsed in (378, 379, 379+95, 379+96):
        st, gate = emulate(rebound + tick()*elapsed, back=0x3c)
        assert gate == (379 <= elapsed < 475) and st[11] == 100*gate, (elapsed, st.hex())
        assert st[12:14] == pos.to_bytes(2, "big") and st[78] == 12
        if gate:
            assert st[26:28] == bytes(2)
    for cancel in (edge(direction, 2), inject(bytes([1, 4, 0, 1, 1]))):
        st, gate = emulate(one + cancel + tick()*400, back=0x3c)
        assert not gate and not st[8] and not st[11], st.hex()
print("PASS STM8 538 counts both ends: rebound waits for quiet, 96 ms pulse, two counts or STOP cancels")
