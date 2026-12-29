#!/usr/bin/env python3
"""Exercise cbNextSimTime with the Icarus toolchain on PATH."""

import subprocess
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
TIMING = HERE.parents[2] / "cosim-bridge/src/iverilog_timing.c"


def run_case(build, case, batches):
    print(f"\n{case}", flush=True)
    command = [
        "timeout",
        "10s",
        "vvp",
        "-M.",
        "-miverilog_timing",
        "-mnext_time",
        "probe.vvp",
        "+" + case,
    ]
    with subprocess.Popen(
        command, cwd=build, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True
    ) as sim:
        for tick, bit in batches:
            batch = f"A {tick} {bit}"
            print(batch)
            sim.stdin.write(batch + "\n")
            sim.stdin.flush()
            for line in sim.stdout:
                print(line, end="")
                if line == f"R {tick}\n":
                    break
            else:
                raise RuntimeError(f"simulator stopped before replying to {batch}")
        # Only let the last $fgets return once we have its settled reply.
        sim.stdin.write("release\n")
        sim.stdin.close()
        for line in sim.stdout:
            print(line, end="")
        if sim.wait():
            raise subprocess.CalledProcessError(sim.returncode, command)


def main():
    with tempfile.TemporaryDirectory() as build:
        for module in (TIMING, HERE / "next_time.c"):
            subprocess.run(["iverilog-vpi", module], cwd=build, check=True)
        subprocess.run(
            [
                "iverilog",
                "-g2012",
                "-s",
                "cosim_top",
                "-o",
                "probe.vvp",
                HERE / "probe.v",
            ],
            cwd=build,
            check=True,
        )
        for case in ("delay", "zero", "nba", "later_nba", "empty"):
            run_case(build, case, [(0, 0)])
        run_case(build, "input", [(0, 0), (3, 1)])


if __name__ == "__main__":
    main()
