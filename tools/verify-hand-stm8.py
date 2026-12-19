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


def emulate(steps, marker=0):
    loop = symbol("loop_once")
    cmds = ["set memory cpu_0_cfg 0 0xff 0", "set memory regs16 2 0x03ff",
            "set memory option_chip 3 1 254", "set memory io_chip 0xb 0",
            "set memory io_chip 0xb3 1", write(0x5001, 0), write(0x5006, 0),
            write(0x5010, 2), f"set memory eeprom_chip 0x40 {marker}", f"break {loop}", "run",
            write(0x5340, 0), *steps, "dump /h rom 0x280 0x2cf",
            "dump /h rom 0x530a 0x530a", "quit"]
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
    assert st[:3] == b"C2\x05" and len(st) == 80 and st[73] == 1, st.hex()
    return st, row(0x530a)[0] & 1


# Status ABI 5, open=CCW. Position 341/346, release already stopped at 240 ms.
release = [write(0x288, 4, 9, 11, 0, 1, 85, 1, 87, 1, 90), write(0x2cd, 0),
           word("state_t", 240), word("since_edge", 90)]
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
