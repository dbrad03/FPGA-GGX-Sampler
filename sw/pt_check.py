#!/usr/bin/env python3
"""The tracer on the board against its simulation: whole frames, every pixel, to the bit.

On the PC, after `python sim/test_pt_frame.py --full --axi --frames 4 --out DIR`:
    python sw/pt_check.py make DIR pt/out/check.npz
On the board:
    sudo python3 sw/pt_check.py run deploy/pt_166.bit check.npz [ROUNDS [MHZ]]

The simulation was compared with the model, so this compares the board with the model.
The file holds the scene: it stays out of git.
"""
import sys
from pathlib import Path

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parent.parent / "pt")]


def words(path):
    out = []
    for line in open(path):
        select, address, value = line.split()
        out.append([int(value, 16) >> 32 * i & 0xffffffff for i in range(7)] + [int(select) << 16 | int(address)])
    return np.array(out, "<u4")


def make(folder, out):
    folder, data, n = Path(folder), {}, 0
    data["host"] = words(folder / "host.txt")
    while (folder / f"got_{n}.txt").exists() and (folder / f"frame_{n}.txt").exists():
        v = np.loadtxt(folder / f"got_{n}.txt", dtype=np.uint64).T
        # {mean zyx 28 bits each, part 6, n 12, paths ever 16}
        low = v[0] | v[1] << np.uint64(16) | v[2] << np.uint64(28) | v[3] << np.uint64(34) | v[4] << np.uint64(62)
        data[f"state_{n}"] = np.stack([low, v[4] >> np.uint64(2) | v[5] << np.uint64(26)], 1).ravel()
        data[f"picture_{n}"] = (v[6] | v[7] << np.uint64(8) | v[8] << np.uint64(16)).astype("<u4")
        data[f"frame_{n}"] = words(folder / f"frame_{n}.txt")
        n += 1
    np.savez_compressed(out, frames=n, **data)
    print(f"{out}: {n} frames of {data['state_0'].size // 2} pixels")


def compare(board, path, rounds):
    from pt_server import CYCLES, PATHS, PIC_AT, PIXELS, START, STATE_AT, Tracer
    data = np.load(path)
    tracer, pixels, bad = Tracer(board), data["state_0"].size // 2, 0
    state, picture = board.buffer(pixels * 2, np.uint64), board.buffer(pixels * 4, np.uint8)
    tracer.write(data["host"])
    expect = [(data[f"frame_{n}"], data[f"state_{n}"].reshape(-1, 2), data[f"picture_{n}"]) for n in range(int(data["frames"]))]
    for r in range(rounds):
        state[0][:] = 0
        state[0].flush()
        for n, (setting, want, colors) in enumerate(expect):
            picture[0][:] = 255
            picture[0].flush()
            tracer.write(setting)
            tracer.regs[STATE_AT], tracer.regs[PIC_AT], tracer.regs[PIXELS] = state[1], picture[1], pixels
            tracer.regs[START] = 1
            tracer.wait()
            state[0].invalidate()
            picture[0].invalidate()
            wrong = (np.asarray(state[0]).reshape(-1, 2) != want).any(1) | (np.asarray(picture[0]).view("<u4") != colors)
            bad += int(wrong.sum())
            cycles = int(tracer.regs[CYCLES])
            print(f"round {r}, frame {n}: {int(tracer.regs[PATHS])} paths, {cycles} cycles, {cycles / board.mhz / 1e3:.2f} ms, {int(wrong.sum())} pixels wrong"
                  + (f", first at {np.flatnonzero(wrong)[:5].tolist()}" if wrong.any() else ""), flush=True)
    print("the board and the simulation agree on every pixel" if not bad else f"{bad} PIXELS WRONG")
    return bad


if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "make": make(*sys.argv[2:])
    elif len(sys.argv) in (4, 5, 6) and sys.argv[1] == "run":
        from pt_server import Board
        raise SystemExit(bool(compare(Board(sys.argv[2], *map(float, sys.argv[5:])), sys.argv[3], int(sys.argv[4]) if len(sys.argv) > 4 else 3)))
    else: raise SystemExit(__doc__)
