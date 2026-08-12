"""Step 0: is the 373.4 us streaming term real, or inflated by cache maintenance?

The btt20 breakdown timed a 65,536-Sample Burst against a 1-Sample Burst using
ONE 262 KB receive buffer for both. If PYNQ's transfer() does cache maintenance
proportional to the buffer (not to nbytes), it cancels. If proportional to
nbytes, it does NOT cancel and inflates the difference -- making the in-transfer
rate look slower than it is.

Discriminator: hold nbytes fixed and vary the BUFFER, then hold the buffer fixed
and vary nbytes. Whichever the cost tracks is the one that matters.
"""
import sys, time, numpy as np
sys.path.insert(0,'sim'); sys.path.insert(0,'sw')
from pynq import Overlay, MMIO, allocate
from ggx_command import Command, _tkeep_view

ol = Overlay("deploy/ggx_2clk_150_200_btt20.bit")
dma = ol.axi_dma_0
m = MMIO(ol.ip_dict['axi_dma_0']['phys_addr'], 0x100)
MM2S, S2MM, IOC = 0x04, 0x34, 1<<12
view = _tkeep_view()
cbuf = allocate(shape=(24,), dtype=np.uint8)

def busy():
    while not (m.read(MM2S) & IOC): pass
    while not (m.read(S2MM) & IOC): pass

def run(n, bufwords, iters=30):
    ob = allocate(shape=(bufwords,), dtype=np.uint32)
    cmd = Command(n-1, 0xB0A5, view, 0.37)
    cbuf[:] = np.frombuffer(np.array(cmd.beats(), dtype='<u8').tobytes(), dtype=np.uint8)
    ts=[]
    for _ in range(iters+5):
        m.write(MM2S, IOC); m.write(S2MM, IOC)
        t0=time.perf_counter_ns()
        dma.recvchannel.transfer(ob, nbytes=n*4)
        dma.sendchannel.transfer(cbuf, nbytes=24)
        busy()
        ts.append(time.perf_counter_ns()-t0)
    ob.freebuffer()
    ts=sorted(ts[5:])
    return ts[0]/1000

BIG = 65536
print("A. nbytes FIXED at 1 Sample, buffer varies:")
a_small = run(1, 16)
a_big   = run(1, BIG+4)
print(f"   buffer     16 words ({64/1024:.2f} KB): {a_small:8.1f} us")
print(f"   buffer {BIG+4} words ({(BIG+4)*4/1024:.0f} KB): {a_big:8.1f} us")
print(f"   -> buffer-proportional cost: {a_big - a_small:+.1f} us")

print("\nB. buffer FIXED at 262 KB, nbytes varies:")
b_one = a_big
b_big = run(BIG, BIG+4)
print(f"   nbytes      4 B: {b_one:8.1f} us")
print(f"   nbytes {BIG*4} B: {b_big:8.1f} us")
print(f"   -> difference (what breakdown.py calls streaming): {b_big - b_one:+.1f} us")

print("\nC. buffer sized to nbytes (the honest configuration):")
c_one = a_small
c_big = run(BIG, BIG+4)   # can't shrink below nbytes; same as B for the big case
print(f"   1 Sample,  16-word buffer: {c_one:8.1f} us")
print(f"   {BIG} Samples, {BIG+4}-word: {c_big:8.1f} us")

theory = BIG/200.0
print(f"\nVERDICT")
print(f"   theoretical streaming at 200 MSample/s: {theory:.1f} us")
print(f"   B (shared big buffer)        : {b_big-b_one:8.1f} us -> {(BIG-1)/(b_big-b_one):6.1f} MSample/s")
print(f"   C (buffer sized to transfer) : {c_big-c_one:8.1f} us -> {(BIG-1)/(c_big-c_one):6.1f} MSample/s")
if abs(a_big - a_small) > 20:
    print(f"   Cache cost tracks the BUFFER ({a_big-a_small:+.0f} us), so it CANCELS in B.")
    print(f"   => the 175 MSample/s figure stands.")
else:
    print(f"   Cost does NOT track the buffer ({a_big-a_small:+.0f} us).")
    print(f"   => nothing to subtract; the difference is genuinely streaming.")
