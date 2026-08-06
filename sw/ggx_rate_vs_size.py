"""Is ~733 MB/s a steady-state bandwidth limit, or a fixed cost inside the transfer?

If it is a bandwidth limit, the implied rate is CONSTANT as the transfer grows.
If there is a fixed latency inside the DMA (SF fill, first-burst setup), the
implied rate RISES with transfer size and the asymptote is the real bandwidth.

Implied rate is computed against the 1-Sample baseline, so host cost cancels.
"""
import sys, time, numpy as np
sys.path.insert(0,'sim'); sys.path.insert(0,'sw')
from pynq import Overlay, MMIO, allocate
from ggx_command import Command, _tkeep_view

BIT = sys.argv[1]
ol = Overlay(BIT)
dma = ol.axi_dma_0
m = MMIO(ol.ip_dict['axi_dma_0']['phys_addr'], 0x100)
MM2S, S2MM, IOC = 0x04, 0x34, 1<<12
view = _tkeep_view()
cbuf = allocate(shape=(24,), dtype=np.uint8)
MAX = 65536
ob = allocate(shape=(MAX+4,), dtype=np.uint32)

def busy():
    while not (m.read(MM2S) & IOC): pass
    while not (m.read(S2MM) & IOC): pass

def t_min(n, iters=25):
    cmd = Command(n-1, 0xD00D, view, 0.37)
    cbuf[:] = np.frombuffer(np.array(cmd.beats(), dtype='<u8').tobytes(), dtype=np.uint8)
    ts=[]
    for _ in range(iters+5):
        m.write(MM2S, IOC); m.write(S2MM, IOC)
        t0=time.perf_counter_ns()
        dma.recvchannel.transfer(ob, nbytes=n*4)
        dma.sendchannel.transfer(cbuf, nbytes=24)
        busy()
        ts.append(time.perf_counter_ns()-t0)
    return sorted(ts[5:])[0]/1000

base = t_min(1)
print(f"baseline (1 Sample): {base:.1f} us\n")
print(f"{'Samples':>8} {'wall us':>9} {'stream us':>10} {'MSample/s':>10} {'MB/s':>8}")
prev=None
for n in (1024, 4096, 8192, 16384, 32768, 65536):
    w = t_min(n)
    s = w - base
    rate = (n-1)/s
    print(f"{n:>8} {w:>9.1f} {s:>10.1f} {rate:>10.1f} {rate*4:>8.0f}")
