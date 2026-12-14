#!/usr/bin/env python3
"""Micro-benchmarks for the release binaries (Nim vs Rust oracle).

Usage: python3 tools/bench.py <binary> [runs]

Workloads (all via stdin scripts / the shipped example):
- version:         `--version`
- residence-glb:   eval --scene GLB of examples/residencia_pequena.dbadger
- residence-render: eval --render 900px iso PNG of the same example
- kernel-eval:     boolean-heavy script (sphere/torus cut+union chain)
- kernel-render:   same script rendered at 900px iso

Prints median milliseconds per workload. The Rust oracle binary rejects
`bim(...)` scripts, so the residence workloads are Nim-only comparable
when the oracle predates the BIM ops; kernel-eval uses only core ops.
"""

import statistics
import subprocess
import sys
import time

KERNEL_SCRIPT = """a = box(4, 3, 2)
b = sphere(1.6, segs=32, rings=24) | translate(1.2, 0.4, 0)
c = a | cut(b)
d = torus(1.1, 0.45, segs=36, rings=18) | translate(-0.8, 2.2, 0.3) | rot(20, 10, 0)
e = c | union(d)
f = box(1, 1, 3) | translate(2.5, -1.5, 0.5) | rot(0, 0, 30)
g = e | cut(f)
h = cylinder(0.7, 2.5, 28) | translate(0, 0, 2.8)
i = g | union(h)
"""


def bench(binary, runs, name, args, inp):
    times = []
    for _ in range(runs):
        t0 = time.perf_counter()
        r = subprocess.run([binary] + args, input=inp, capture_output=True)
        dt = time.perf_counter() - t0
        assert r.returncode == 0, (name, r.returncode, r.stderr[-400:])
        times.append(dt)
    med = statistics.median(times)
    print(f"{name}: median={med * 1000:.1f}ms runs={[round(t * 1000) for t in times]}")
    return med


def main():
    binary = sys.argv[1]
    runs = int(sys.argv[2]) if len(sys.argv) > 2 else 5
    residence = open("examples/residencia_pequena.dbadger", "rb").read()
    bench(binary, runs, "version", ["--version"], b"")
    bench(binary, runs, "residence-eval",
          ["eval", "--scene", "--out", "/tmp/opencode/bench_scene.glb", "-"],
          residence)
    bench(binary, runs, "residence-render-900",
          ["eval", "--render", "/tmp/opencode/bench.png",
           "--size", "900", "--view", "iso", "-"],
          residence)
    kernel = KERNEL_SCRIPT.encode()
    bench(binary, runs, "kernel-eval", ["eval", "-"], kernel)
    bench(binary, runs, "kernel-render-900",
          ["eval", "--render", "/tmp/opencode/bench_kernel.png",
           "--size", "900", "--view", "iso", "-"],
          kernel)


if __name__ == "__main__":
    main()
