#!/usr/bin/env python3
"""Run the SKY130 example through `cosim-bridge run` and check it.

Opt-in: it needs a local SKY130 PDK and is not part of CI. See README.md in
this directory. Exit status: 0 passed, or skipped because there is no PDK;
1 a run or a check failed.
"""

import argparse
import bisect
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import time
import tomllib
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[2]
LIBRARY = Path("libs.tech/ngspice/sky130.lib.spice")
BUNDLE = ("trace.vcd", "trace.raw", "summary.json")
TOP = "window_controller"
# Largest transient step of the co-simulation and of the standalone run. The
# standalone run is the finer one, so that reading it between two of its
# points costs far less than the tolerance.
MAX_STEP_FS = 50_000
BATCH_STEP_FS = 10_000
# Largest difference of v(out) at a committed tick.
TOLERANCE_V = 1.0e-3


class Failure(Exception):
    pass


def require(condition, message):
    if not condition:
        raise Failure(message)


def command(arguments, **options):
    """Run a program to its end and return its standard output."""
    result = subprocess.run(
        [str(a) for a in arguments], capture_output=True, text=True, timeout=600, **options
    )
    require(
        result.returncode == 0,
        f"{arguments[0]} exited {result.returncode}\n{result.stdout[-2000:]}\n{result.stderr[-4000:]}",
    )
    return result.stdout


def read_raw(path):
    """The variables of a one-plot real binary rawfile, each a list."""
    header, marker, data = Path(path).read_bytes().partition(b"Binary:\n")
    require(marker, f"{path} is not a binary rawfile")
    lines = header.decode().splitlines()
    fields = dict(line.split(":", 1) for line in lines if ":" in line and line[0] != "\t")
    count, points = int(fields["No. Variables"]), int(fields["No. Points"])
    names = [line.split()[1].lower() for line in lines[lines.index("Variables:") + 1 :][:count]]
    require(len(data) == 8 * count * points, f"{path} is truncated")
    values = struct.unpack(f"<{count * points}d", data)
    return {name: list(values[i::count]) for i, name in enumerate(names)}


def read_vcd(path):
    """The changes of each signal of a 1 fs dump as (tick, value)."""
    tokens = iter(Path(path).read_text().split())
    names, changes, tick = {}, {}, 0
    for token in tokens:
        if token == "$timescale":
            require(next(tokens) == "1fs", "the dump is not in femtoseconds")
        elif token == "$var":
            _, _, code, name = (next(tokens) for _ in range(4))
            names[code] = name
            changes[name] = []
        elif token.startswith("#"):
            tick = int(token[1:])
        elif token[0] in "01xz" and token[1:] in names:
            changes[names[token[1:]]].append((tick, token[0]))
    return changes


def drive_source(changes, profile):
    """The PWL points of the driver the recorded controller outputs make.

    A value recorded at tick t leaves the source at its old voltage at t and
    brings it to the new one `t_rise` or `t_fall` later.
    """
    levels = {"0": profile["v_low"], "1": profile["v_high"]}
    ramps = {"0": profile["t_fall"], "1": profile["t_rise"]}
    settled = dict(changes)  # the last value of each tick
    require(0 in settled, "no controller output at tick zero")
    require(all(v in levels for v in settled.values()), "the controller drove x or z")
    value = settled[0]
    points, end_fs, edges = [(0, levels[value])], 0, 0
    for tick, new in sorted(settled.items()):
        if new == value:
            continue
        require(tick > end_fs, f"a ramp is interrupted at {tick} fs, which this replay cannot write")
        end_fs = tick + round(ramps[new] * 1_000_000)  # the manifest is in ns
        points += [(tick, levels[value]), (end_fs, levels[new])]
        value, edges = new, edges + 1
    return points, edges


def standalone(out, deck, manifest, changes, environment):
    """Run the same deck in batch ngspice with the recorded drive."""
    profile = manifest["profiles"]["driver"]
    require(manifest["timescale"] == "1ns", "the replay reads ramp times in ns")
    require(
        profile["r_out_low"] == profile["r_out_high"] and profile["c_load"] == 0,
        "the replay needs equal output resistances and no load capacitance",
    )
    points, edges = drive_source(changes, profile)
    pwl = "\n".join(f"+ {tick}f {volts!r}" for tick, volts in points)
    stop_fs = round(manifest["stop_time"] * 1_000_000)
    body = deck.rstrip().removesuffix(".end")
    (out / "batch.cir").write_text(
        f"{body}Vreplay replay 0 PWL(\n{pwl}\n+ )\n"
        f"Rreplay replay gate {profile['r_out_low']!r}\n"
        f".tran {BATCH_STEP_FS}f {stop_fs}f 0 {BATCH_STEP_FS}f\n.end\n"
    )
    command(
        ["ngspice", "-n", "-b", "-r", "batch.raw", "-o", "batch.log", "batch.cir"],
        cwd=out,
        env=environment,
    )
    return read_raw(out / "batch.raw"), edges


def compare(live, batch, commits, stop_fs):
    """The number of committed ticks and the largest error of v(out)."""
    ticks = [round(t * 1.0e15) for t in live["time"]]
    require(
        len(ticks) == commits + 1
        and ticks[0] == 0
        and ticks[-1] == stop_fs
        and all(a < b for a, b in zip(ticks, ticks[1:])),
        f"the trace does not hold tick zero and each of the {commits} commits",
    )
    times, volts = batch["time"], batch["v(out)"]
    require(all(map(math.isfinite, times + volts)), "a standalone value is not finite")
    slack = 1.0e-18
    require(
        times[0] <= slack and times[-1] >= stop_fs / 1.0e15 - slack,
        "the standalone run does not cover every committed tick",
    )
    worst = 0.0
    # The trace holds the incoming value at a jump, and the replayed source
    # still has its old voltage at the tick of a change.
    for tick, value in zip(ticks, live["v(out)"]):
        at = tick / 1.0e15
        after = min(max(bisect.bisect_left(times, at), 1), len(times) - 1)
        before = after - 1
        fraction = (at - times[before]) / (times[after] - times[before])
        expected = volts[before] + fraction * (volts[after] - volts[before])
        require(math.isfinite(value), f"v(out) is not finite at {tick} fs")
        worst = max(worst, abs(value - expected))
    require(worst <= TOLERANCE_V, f"v(out) differs by {worst:g} V, above {TOLERANCE_V:g} V")
    return len(ticks), worst


def count_replays(out, run, environment):
    """Run the case once more and count the replays in what ngspice was sent.

    A replay is the only time the engine sends `destroy all`
    (`cosim-bridge/src/ngspice.rs`, `replay`). A wrapper ahead of ngspice on
    PATH keeps a copy of the commands.
    """
    wrapper = out / "wrapper"
    wrapper.mkdir(exist_ok=True)
    log = wrapper / "commands.log"
    real = shutil.which("ngspice", path=environment["PATH"])
    (wrapper / "ngspice").write_text(
        "#!/bin/sh\nsed -u '/^quit$/q' | tee \"$REPLAY_LOG\" | \"$REAL_NGSPICE\" \"$@\"\n"
    )
    (wrapper / "ngspice").chmod(0o755)
    environment = environment | {
        "PATH": f"{wrapper}{os.pathsep}{environment['PATH']}",
        "REAL_NGSPICE": real,
        "REPLAY_LOG": str(log),
    }
    run("run-counted", environment)
    return log.read_text().splitlines().count("destroy all")


def revision(pdk):
    sources = pdk / "SOURCES"
    return "; ".join(sources.read_text().split("\n")).strip("; ") if sources.is_file() else "unknown"


def check(arguments, pdk):
    for program in ("ngspice", "iverilog", "vvp"):
        require(shutil.which(program), f"{program} is not on PATH")
    binary = arguments.cosim_bridge
    if binary is None:
        command(["cargo", "build", "--bin", "cosim-bridge"], cwd=REPOSITORY)
        target = Path(os.environ.get("CARGO_TARGET_DIR", "target"))
        binary = REPOSITORY / target / "debug" / "cosim-bridge"
    require(Path(binary).is_file(), f"no cosim-bridge at {binary}")

    out = Path(arguments.out or REPOSITORY / "target" / "sky130_relaxation").resolve()
    out.mkdir(parents=True, exist_ok=True)
    deck = (HERE / "circuit.cir.in").read_text()
    deck = deck.replace("@LIBRARY@", str(pdk / LIBRARY)).replace("@CORNER@", arguments.corner)
    (out / "circuit.cir").write_text(deck)
    manifest = tomllib.loads((HERE / "manifest.toml").read_text())
    environment = dict(os.environ, SPICE_SCRIPTS=str(HERE))

    def run(name, environment=environment):
        bundle = out / name
        shutil.rmtree(bundle, ignore_errors=True)
        started = time.monotonic()
        stdout = command(
            [
                Path(binary).resolve(), "run", HERE / "manifest.toml",
                "--inventory", HERE / "inventory.json", "--top", TOP,
                "--verilog", HERE / "controller.v", "--spice", out / "circuit.cir",
                "--out", bundle, "--max-step-fs", MAX_STEP_FS,
            ],
            env=environment,
        )  # fmt: skip
        elapsed = time.monotonic() - started
        return json.loads(stdout), [(bundle / f).read_bytes() for f in BUNDLE], elapsed

    report, first, elapsed = run("run-a")
    again, second, elapsed_again = run("run-b")
    require(report == again, "the two runs report differently")
    for name, a, b in zip(BUNDLE, first, second):
        require(a == b, f"{name} differs between two identical runs")

    changes = read_vcd(out / "run-a" / "trace.vcd")
    batch, edges = standalone(out, deck, manifest, changes["discharge"], environment)
    ticks, worst = compare(
        read_raw(out / "run-a" / "trace.raw"),
        batch,
        report["commits"],
        round(manifest["stop_time"] * 1_000_000),
    )
    # The loop is closed: the controller changed its output, and after that
    # change it read a new level of the analog response.
    changed = [tick for tick, _ in changes["discharge"] if tick > 0]
    require(changed, "the controller output never changed")
    observed = [tick for tick, _ in changes["sense"] if tick > changed[0]]
    require(observed, "the controller never observed a response to its output")

    def counted(name, environment):
        result = run(name, environment)
        require(result[1] == first, "the counted run is not the same case")
        return result

    replays = count_replays(out, counted, environment)
    require(replays > 0, "no replay was counted")

    version = command(["ngspice", "-v"], env=environment)
    summary = {
        "pdk_revision": revision(pdk),
        "corner": arguments.corner,
        "ngspice": next(w for w in version.split() if w.startswith("ngspice-")),
        "cpus": os.cpu_count(),
        "elapsed_s": [round(elapsed, 2), round(elapsed_again, 2)],
        "commits": report["commits"],
        "crossings": report["crossings"],
        "replays": replays,
        "controller_output_changes": edges,
        "ticks_checked": ticks,
        "max_abs_error_v": worst,
        "tolerance_v": TOLERANCE_V,
    }
    (out / "report.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    print(f"PASS: identical bundles, {ticks} ticks, max |error| {worst:.3g} V; output in {out}")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--pdk",
        default=os.environ.get("SKY130_PDK"),
        help="SKY130 PDK directory holding libs.tech/ (default: $SKY130_PDK)",
    )
    parser.add_argument("--corner", default="tt", help="library section (default: tt)")
    parser.add_argument("--out", help="output directory (default: target/sky130_relaxation)")
    parser.add_argument("--cosim-bridge", help="binary to run (default: build it with cargo)")
    arguments = parser.parse_args()
    if not arguments.pdk or not (Path(arguments.pdk) / LIBRARY).is_file():
        where = Path(arguments.pdk) / LIBRARY if arguments.pdk else "no --pdk or SKY130_PDK"
        print(f"SKIP: no SKY130 model library ({where}); nothing was run or verified")
        return 0
    try:
        check(arguments, Path(arguments.pdk).resolve())
    except (Failure, OSError, KeyError, ValueError, subprocess.TimeoutExpired) as error:
        print(f"FAIL: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
