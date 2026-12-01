"""Turn mx2208a's MX2208A_TRACE output ("fd=value" per GPIO write) back into
the 10-bit words the MX2208A latches: latch low starts a word, each rising
clock edge samples data, latch high ends it."""
import sys

CLK, DATA, LATCH = sys.argv[2:5]
state, words, bits = {}, [], None
for line in open(sys.argv[1]):
    if "=" not in line:
        continue
    fd, v = line.strip().split("=")
    v = int(v)
    prev = state.get(fd)
    state[fd] = v
    if fd == LATCH:
        if v == 0:
            bits = []
        elif bits is not None:
            words.append(sum(b << i for i, b in enumerate(bits)))
            bits = None
    elif fd == CLK and v == 1 and prev == 0 and bits is not None:
        bits.append(state.get(DATA, 0))
print(" ".join("%03x" % w for w in words))
