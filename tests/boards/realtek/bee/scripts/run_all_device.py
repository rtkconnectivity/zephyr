#!/usr/bin/env python3
# Copyright (c) 2026 Realtek Semiconductor Corp.
# SPDX-License-Identifier: Apache-2.0
"""Run the driver tests that need no hands on a board and judge PASS/FAIL.

Phases (all by default, pick with --phases):
  twister  twister device testing of counter/dma/pwm/can/adc/spi/gpio/i2c target
           and spi controller-peripheral
  uart     tests/drivers/uart/uart_basic_api, Enter is sent on each prompt
  pm       tests/boards/realtek/bee/bee_pm_device pm_test items, gpio/qdec/ir need
           a peer board running the same test (--peer-board, --peer-port). Only
           run when the board has the bee_pm_device fixture in its hardware map.
           --pm-test builds another copy of the test, like the sample in
           realtek-zephyr-project

Each twister scenario and uart_basic_api runs --repeat times on the image that
was flashed, as an intermittent failure may not show up in a single run. The
twister build is flashed again after twister and reset for runs 2 and up, its
console goes to repeat_console.log. The pm phase runs once.

The board is described by a twister hardware map, generated from --board and
--port into --outdir, --pm adds the bee_pm_device fixture to it. A map given
with --hardware-map is used instead, --port overrides its port.

The i2s_rx item records the board microphone and dumps it on the console at a
higher baud, the dump is saved as i2s_rx.raw in --outdir and only its size is
checked. Listen to it in Audacity: File > Import > Raw Data, signed 16-bit PCM,
little-endian, 1 channel (mono), 16000 Hz.

The board under test is flashed with rtkprog over the console port. rtkprog
drives RST with RTS and BOOT with DTR, so the port is opened with both released,
the same as 'rtkprog terminal', and the board is reset into the application
before each run. The peer is flashed with rtkprog and reset the same way, or
with mpcli (west flash without -r) when rtkprog fails. A peer flashed by mpcli,
or kept as it is with --no-flash, is not reset, its shell is used directly.
"""

import argparse
import difflib
import json
import re
import subprocess
import sys
import time
from pathlib import Path

import serial
import yaml

PM_TEST = "zephyr/tests/boards/realtek/bee/bee_pm_device"
# CONFIG_UART_BEE_KEEP_ACTIVE_TIMEOUT_MSEC plus a margin
KEEP_ACTIVE_S = 1.5
# Printable, so the shell echoes it once the UART is awake
PROBE = "~"
CTRL_U = "\x15"
ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
RESULT = re.compile(r"(\w+) test (PASS|FAIL): ([^\n]*)")
WAKEUP = re.compile(r"wakeup_count=(\d+)")
I2S_RX_S = 3
# Longest twister scenario on the console, counter basic_api, plus a margin
REPEAT_TIMEOUT_S = 120

# No wiring first, then the loopback wires
TWISTER_SCENARIOS = [
    "drivers.counter.basic_api",
    "drivers.dma.loop_transfer",
    "drivers.pwm",
    "drivers.can.api",
    "drivers.adc",
    "drivers.spi.loopback",
    "drivers.spi.loopback.bee.async_irq",
    "drivers.spi.loopback.bee.async_polling",
    "drivers.spi.loopback.bee.sync_dma",
    "drivers.spi.loopback.bee.sync_irq",
    "drivers.spi.loopback.bee.sync_polling",
    # Controller / peripheral: DMA / DMA (interrupts on RTL8752H), IRQ / IRQ,
    # DMA / IRQ, IRQ / DMA
    "drivers.spi.spi_mode1",
    "drivers.spi.bee.irq",
    "drivers.spi.bee.controller_dma",
    "drivers.spi.bee.peripheral_dma",
    "drivers.gpio.2pin",
    "drivers.i2c.target_api.single_role",
]

# Flash and console share the port, the same map as the test plan with the port filled in
HW_MAP = """- connected: true
  id: "0"
  platform: {board}
  product: rtkprog
  runner: rtkprog
  runner_params:
    - --port
    - {port}
  flash_before: true
  fixtures:
    - gpio_loopback
    - spi_loopback
    - gpio_spi_loopback
    - i2c_bus_short
  serial_pty: rtkprog,--port,{port},-b,{baud},terminal
"""
# Hardware map fixture of the boards that run the pm phase
PM_FIXTURE = "bee_pm_device"


class Board:
    """Console of one board, every byte read goes to its log file."""

    def __init__(self, name, port, baud, log_path):
        self.name = name
        self.buf = ""
        # Closed in close()
        self.log = open(log_path, "a", buffering=1)  # noqa: SIM115
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 0.05
        # Keep RST and BOOT released while the port opens
        self.ser.rts = False
        self.ser.dtr = False
        self.ser.open()

    def close(self):
        self.ser.close()
        self.log.close()

    def note(self, text):
        self.log.write(f"\n### {text}\n")

    def reset(self):
        """Reset into the application, as rtkprog reset_into_run does."""
        self.note("reset")
        self.ser.rts = False
        self.ser.dtr = False
        time.sleep(0.1)
        self.ser.rts = True
        time.sleep(0.6)
        self.ser.reset_input_buffer()
        self.ser.rts = False
        time.sleep(0.2)
        self.buf = ""

    def read(self, t):
        end = time.time() + t
        new = ""
        while time.time() < end:
            data = self.ser.read(4096)
            if data:
                text = ANSI.sub("", data.decode(errors="replace")).replace("\r", "")
                self.log.write(text)
                new += text
        self.buf += new
        return new

    def wait_for(self, pattern, timeout, start=0):
        """Read until pattern shows up in buf[start:], return the match or None."""
        end = time.time() + timeout
        while True:
            m = re.search(pattern, self.buf[start:])
            if m or time.time() >= end:
                return m
            self.read(0.05)

    def idle(self, quiet=0.3, timeout=5):
        """Read until the console has been quiet for 'quiet' seconds."""
        end = time.time() + timeout
        while time.time() < end and self.read(quiet):
            pass

    def send(self, text):
        for ch in text:
            self.ser.write(ch.encode())
            time.sleep(0.002)


def run(cmd, cwd, log_path):
    with open(log_path, "a") as log:
        log.write(f"\n$ {' '.join(map(str, cmd))}\n")
        log.flush()
        return subprocess.call(list(map(str, cmd)), cwd=cwd, stdout=log, stderr=subprocess.STDOUT)


def west_build(top, build_dir, board, src, log_path):
    return (
        run(["west", "build", "-p", "auto", "-d", build_dir, "-b", board, src], top, log_path) == 0
    )


def west_flash(top, build_dir, port, log_path, runner="rtkprog"):
    """runner None is the board's default runner, mpcli."""
    cmd = ["west", "flash", "-d", build_dir, "--port", port]
    if runner:
        cmd += ["-r", runner]
    return run(cmd, top, log_path) == 0


def board_targets(top):
    """Board names and board/qualifiers targets west knows."""
    out = subprocess.check_output(
        ["west", "boards", "-f", "{name} {qualifiers}"], cwd=top, text=True
    )
    targets = set()
    for line in out.splitlines():
        name, _, quals = line.partition(" ")
        targets.add(name)
        targets.update(f"{name}/{q}" for q in quals.split(",") if q)
    return targets


class Report:
    def __init__(self):
        self.items = []

    def add(self, name, ok, detail=""):
        """Items are numbered 0, 1, 2... in the order they run."""
        self.items.append((len(self.items), name, ok, detail))
        print(f"{self.items[-1][0]:>2} {name:<26} {'PASS' if ok else 'FAIL'}  {detail}", flush=True)

    def failed(self):
        return [i for i in self.items if not i[2]]


def phase_twister(args, rep):
    """twister with the hardware map, check twister.json."""
    zephyr = args.topdir / "zephyr"
    outdir = args.outdir / "twister-out"
    hw_map = args.outdir / "hardware_map.yml"
    hw_map.write_text(yaml.safe_dump([args.dut], sort_keys=False))
    cmd = [
        "west",
        "twister",
        "--device-testing",
        "--hardware-map",
        hw_map,
        "-T",
        "tests/drivers/",
        "--no-detailed-test-id",
        "--short-build-path",
        "-O",
        outdir,
        "-c",
        "--report-filtered",
    ]
    for s in TWISTER_SCENARIOS:
        cmd += ["-s", s]
    run(cmd, zephyr, args.outdir / "twister.log")

    try:
        suites = json.loads((outdir / "twister.json").read_text())["testsuites"]
    except (OSError, ValueError, KeyError) as e:
        rep.add("twister", False, f"no twister.json ({e})")
        return

    for s in TWISTER_SCENARIOS:
        ts = [
            t
            for t in suites
            if Path(t.get("name", "")).name == s and t.get("platform") == args.board
        ]
        st = [t.get("status") for t in ts]
        # The scenario does not apply to the board, e.g. no CAN on the SoC
        if st == ["filtered"]:
            print(f"   {s:<26} SKIP  {ts[0].get('reason', 'filtered')}", flush=True)
            continue
        ok = st == ["passed"]
        detail = ",".join(map(str, st)) or "not run"
        # Run 1 is the twister run, one item for all the runs
        if args.repeat > 1 and st in (["passed"], ["failed"]):
            fails = ([] if ok else [f"run 1: twister {st[0]}"]) + repeat_twister(
                args, outdir, ts[0]
            )
            ok = not fails
            detail = "; ".join(fails) or f"{args.repeat} runs passed"
            s = f"{s} x{args.repeat}"
        rep.add(s, ok, detail)


def repeat_twister(args, outdir, suite):
    """Flash the twister build again and rerun it by reset, return the failed runs."""
    s = Path(suite["name"]).name
    builds = [d for d in outdir.glob(f"*/*/{suite['path']}/{s}") if (d / "zephyr").is_dir()]
    log = args.outdir / "repeat.log"
    if len(builds) != 1:
        return [f"{len(builds)} build dirs in {outdir}"]
    if not west_flash(args.topdir, builds[0], args.port, log):
        return [f"flash failed, see {log}"]

    b = Board("dut", args.port, args.baud, args.outdir / "repeat_console.log")
    b.note(s)
    fails = []
    try:
        for i in range(2, args.repeat + 1):
            b.reset()
            m = b.wait_for(r"PROJECT EXECUTION (SUCCESSFUL|FAILED)", REPEAT_TIMEOUT_S)
            if not m:
                fails.append(f"run {i}: no summary")
            elif m.group(1) != "SUCCESSFUL":
                cases = sorted(set(re.findall(r" FAIL - (\w+)", b.buf)))
                fails.append(f"run {i}: {' '.join(cases) or 'FAILED'}")
    finally:
        b.close()
    return fails


def phase_uart(args, rep):
    """uart_basic_api, Enter answers each 'Please send characters'."""
    build = args.outdir / "uart_basic_api"
    src = args.topdir / "zephyr/tests/drivers/uart/uart_basic_api"
    log = args.outdir / "build.log"
    if not west_build(args.topdir, build, args.board, src, log) or not west_flash(
        args.topdir, build, args.port, log
    ):
        rep.add("uart_basic_api", False, f"build/flash failed, see {log}")
        return

    b = Board("dut", args.port, args.baud, args.outdir / "uart_basic_api.log")
    fails = []
    try:
        for i in range(1, args.repeat + 1):
            b.reset()
            pos = 0
            prompts = 0
            while prompts < 3:
                m = b.wait_for(r"Please send characters to serial console", 30, pos)
                if not m:
                    break
                pos += m.end()
                prompts += 1
                time.sleep(0.2)
                b.send("\r")
            m = b.wait_for(r"PROJECT EXECUTION (SUCCESSFUL|FAILED)", 60)
            suites = re.findall(r"SUITE (\w+) - [\d.]+% \[(\w+)\]", b.buf)
            ok = (
                bool(m)
                and m.group(1) == "SUCCESSFUL"
                and {n for r, n in suites if r == "PASS"}
                >= {"uart_basic_api", "uart_basic_api_pending"}
            )
            if not ok:
                detail = m.group(0) if m else f"no summary, {prompts} prompts answered"
                fails.append(f"run {i}: {detail}" if args.repeat > 1 else detail)
    finally:
        b.close()
    name = f"uart_basic_api x{args.repeat}" if args.repeat > 1 else "uart_basic_api"
    rep.add(name, not fails, "; ".join(fails) or "PROJECT EXECUTION SUCCESSFUL")


class DutShell:
    """pm_test shell on the board under test.

    Once the shell UART reference is handed back, the UART sleeps after the
    keep active timeout and the frame that wakes it is lost. Each command goes
    out the same way: wait for the timeout, send a probe that must not be echoed,
    then type the command inside the keep active window. What goes wrong on the
    way is kept in errors and fails the item of that command.
    """

    def __init__(self, board):
        self.b = board
        self.uart_pm = False
        self.wakeups = []
        self.errors = []

    def start(self, name, cmd):
        """Type cmd, return where its output starts in the console buffer."""
        b = self.b
        b.note(name)
        self.errors = []
        b.idle(KEEP_ACTIVE_S if self.uart_pm else 0.3, timeout=120)
        start = len(b.buf)
        if self.uart_pm:
            b.send(PROBE)
            b.read(0.3)
            if PROBE in b.buf[start:]:
                self.errors.append("wakeup frame echoed")
        # CTRL+U drops whatever is left on the line
        b.send(CTRL_U + cmd + "\r")
        if not b.wait_for(re.escape(cmd), 2, start):
            self.errors.append("command not echoed")
        return start

    def finish(self, start, done, timeout):
        self.b.wait_for(done, timeout, start)
        self.b.idle()
        return self.b.buf[start:]

    def cmd(self, name, cmd, done, timeout):
        """Run cmd, return its output once regex 'done' shows up (or timeout)."""
        return self.finish(self.start(name, cmd), done, timeout)

    def check(self, out, rule):
        """Errors of the last command, the uart ones and the wakeup counts.

        Every test must start above the last count of the previous one. 'same'
        means the test must not sleep, 'rising' means each callback woke up.
        """
        err = list(self.errors)
        counts = [int(c) for c in WAKEUP.findall(out)]
        if not counts:
            return [*err, "no wakeup_count"]
        if self.wakeups and counts[0] <= self.wakeups[-1]:
            err.append(f"wakeup_count {counts[0]} not above {self.wakeups[-1]}")
        if rule == "same" and len(set(counts)) != 1:
            err.append(f"wakeup_count changed {counts}")
        if rule == "rising" and any(b <= a for a, b in zip(counts, counts[1:], strict=False)):
            err.append(f"wakeup_count not rising {counts}")
        self.wakeups += counts
        return err


def result_of(out, test):
    m = re.search(rf"{test} test (PASS|FAIL): ([^\n]*)", out)
    return (m.group(1) == "PASS", m.group(2)) if m else (False, "no result line")


def judge(rep, sh, item, test, out, rule="any"):
    ok, detail = result_of(out, test)
    err = sh.check(out, rule)
    if err:
        ok, detail = False, "; ".join([detail, *err])
    rep.add(item, ok, detail)


class Peer:
    """Peer board running the same test, its shell must stay awake (no PM)."""

    def __init__(self, board):
        self.b = board

    def send(self, cmd):
        start = len(self.b.buf)
        self.b.note(cmd)
        self.b.send(CTRL_U + cmd + "\r")
        self.b.wait_for(re.escape(cmd), 2, start)


def pwm_check(rep, sh, item, out, waves):
    """pwm/lppwm only check the API calls, the waveform needs an LA."""
    got = [(int(p), int(q)) for p, q in re.findall(r"\[period\]: (\d+), \[pulse\]: (\d+)", out)]
    err = sh.check(out, "any")
    rep.add(item, got == waves and not err, "; ".join([str(got), *err]))


def uart_wakeup(rep, sh):
    """Wake the sleeping UART up with the probe, then send an empty line."""
    start = sh.start("uart wakeup", "")
    err = sh.errors
    if not sh.b.wait_for(r"uart:~\$", 1, start):
        err.append("no prompt after the wakeup frame")
    sh.b.idle()
    rep.add("uart wakeup", not err, "; ".join(err) or "probe dropped, prompt answered")


def gaps_check(rep, item, out, pattern, lo, hi):
    ts = [int(t) for t in re.findall(rf"\[(\d+)\] {pattern}", out)]
    gaps = [b - a for a, b in zip(ts, ts[1:], strict=False)]
    if not all(lo <= g <= hi for g in gaps):
        rep.add(item + " interval", False, f"{gaps} ms, {lo}..{hi} expected")


def i2s_dump(rep, sh, path):
    """Follow the console to the dump baud, save the dump and check its size."""
    b = sh.b
    start = sh.start("i2s_rx", f"pm_test i2s_rx {I2S_RX_S}")
    m = b.wait_for(r"i2s_rx dump start: (\d+) baud, (\d+) s, (\d+) bytes per s", 3, start)
    if not m:
        b.idle()
        rep.add("i2s_rx", False, "; ".join(["no dump start", *sh.errors]))
        return

    # The board waits 200 ms before it switches
    baud = b.ser.baudrate
    b.ser.baudrate = int(m.group(1))
    expected = int(m.group(2)) * int(m.group(3))
    data = bytearray()
    end = time.time() + int(m.group(2)) + 5
    last = time.time()
    # The board waits 500 ms after the dump before it switches back
    while time.time() < end and not (data and time.time() - last > 0.3):
        chunk = b.ser.read(4096)
        if chunk:
            data += chunk
            last = time.time()
    b.ser.baudrate = baud
    path.write_bytes(data)
    b.note(f"{len(data)} bytes of i2s_rx dump in {path}")

    out = sh.finish(start, r"i2s_rx test (PASS|FAIL)", 5)
    ok, detail = result_of(out, "i2s_rx")
    err = sh.check(out, "any")
    if abs(len(data) - expected) > expected // 20:
        err.append(f"{len(data)} bytes received")
    if err:
        ok, detail = False, "; ".join([detail, *err])
    rep.add("i2s_rx", ok, f"{detail}; {len(data)} bytes in {path.name}")


def phase_pm(args, rep):
    if PM_FIXTURE not in args.dut.get("fixtures", []):
        print(f"   {'bee_pm_device':<26} SKIP  no {PM_FIXTURE} fixture, see --pm")
        return
    log = args.outdir / "build.log"
    src = args.pm_test
    build = args.outdir / "bee_pm_device"
    peer_build = args.outdir / "peer_build"
    if not west_build(args.topdir, build, args.board, src, log) or not west_flash(
        args.topdir, build, args.port, log
    ):
        rep.add("bee_pm_device", False, f"{args.board} build/flash failed, see {log}")
        return
    # Only a peer flashed by rtkprog is reset by the script
    peer_reset = False
    if args.peer_port and not args.no_flash:
        if not west_build(args.topdir, peer_build, args.peer_board, src, log):
            rep.add("bee_pm_device", False, f"{args.peer_board} build failed, see {log}")
            return
        peer_reset = west_flash(args.topdir, peer_build, args.peer_port, log)
        if not peer_reset and not west_flash(
            args.topdir, peer_build, args.peer_port, log, runner=None
        ):
            rep.add("bee_pm_device", False, f"{args.peer_board} flash failed, see {log}")
            return

    b = Board("dut", args.port, args.baud, args.outdir / "dut.log")
    peer = None
    if args.peer_port:
        peer = Peer(Board("peer", args.peer_port, args.peer_baud, args.outdir / "peer.log"))
    sh = DutShell(b)
    try:
        if peer_reset:
            peer.b.reset()
        b.reset()
        if not b.wait_for(r"uart:~\$", 5):
            rep.add("bee_pm_device", False, f"no shell prompt on {args.port}")
            return
        sh.check(b.buf, "any")

        out = sh.cmd("shell_uart_put", "pm_test shell_uart_put", r"handed back", 3)
        m = re.search(r"[^\n]*handed back[^\n]*", out)
        rep.add(
            "shell_uart_put",
            "handed back, type on shell to wake up" in out,
            m.group(0).strip() if m else "no reply",
        )
        sh.uart_pm = True
        # Every command below goes through this wakeup
        uart_wakeup(rep, sh)

        # No wiring
        out = sh.cmd("counter", "pm_test counter 2000", r"counter test (PASS|FAIL)", 5)
        judge(rep, sh, "counter", "counter", out, "same")
        out = sh.cmd("rtc", "pm_test rtc", r"rtc test (PASS|FAIL)", 5)
        judge(rep, sh, "rtc", "rtc", out, "rising")
        out = sh.cmd("pwm", "pm_test pwm", r"(?s)(\[PWM\].*?){4}\n", 5)
        pwm_check(rep, sh, "pwm (log only)", out, [(50000, 10000), (0, 0), (50000, 40000), (0, 0)])
        out = sh.cmd("lppwm", "pm_test lppwm", r"(?s)(\[PWM\].*?){4}\n", 5)
        pwm_check(rep, sh, "lppwm (log only)", out, [(160, 32), (0, 0), (160, 128), (0, 0)])
        out = sh.cmd("can", "pm_test can", r"can test (PASS|FAIL)", 5)
        judge(rep, sh, "can", "can", out)
        # Board microphone
        i2s_dump(rep, sh, args.outdir / "i2s_rx.raw")

        # Loopback wires on the board under test, the second adc sample and
        # i2c byte come after a DLPS round
        out = sh.cmd("adc", "pm_test adc", r"adc test (PASS|FAIL)", 5)
        judge(rep, sh, "adc", "adc", out, "rising")
        out = sh.cmd("spi", "pm_test spi", r"spi test (PASS|FAIL)", 5)
        judge(rep, sh, "spi", "spi", out)
        out = sh.cmd("latch", "pm_test counter latch", r"latch test (PASS|FAIL)", 10)
        judge(rep, sh, "latch", "latch", out)
        out = sh.cmd("i2c", "pm_test i2c", r"i2c test (PASS|FAIL)", 5)
        judge(rep, sh, "i2c", "i2c", out, "rising")

        # Wired to the peer board
        if peer:
            # 3s per round, so 4 rounds without edges end before the 20s wait
            start = sh.start("gpio", "pm_test gpio 10 3000")
            time.sleep(KEEP_ACTIVE_S)
            peer.send("pm_test waveform_gpio 10")
            out = sh.finish(start, r"gpio test (PASS|FAIL)", 20)
            judge(rep, sh, "gpio", "gpio", out, "rising")
            gaps_check(rep, "gpio", out, r"enter gpio callback", 700, 1300)
            peer.b.idle(timeout=10)

            start = sh.start("qdec", "pm_test qdec")
            time.sleep(KEEP_ACTIVE_S)
            peer.send("pm_test waveform_qdec")
            out = sh.finish(start, r"qdec test (PASS|FAIL)", 15)
            judge(rep, sh, "qdec", "qdec", out, "rising")
            peer.b.idle(timeout=10)

            # The peer sends a frame every 2s
            start = sh.start("ir_rx", "pm_test ir_rx")
            time.sleep(KEEP_ACTIVE_S)
            peer.send("pm_test ir_tx")
            out = sh.finish(start, r"ir_rx test (PASS|FAIL)", 20)
            judge(rep, sh, "ir_rx", "ir_rx", out)
            peer.b.idle(timeout=10)

            # The peer checks the frames, the board sleeps between them
            pstart = len(peer.b.buf)
            peer.send("pm_test ir_rx")
            out = sh.cmd("ir_tx", "pm_test ir_tx", r"ir_tx test (PASS|FAIL)", 15)
            peer.b.wait_for(r"ir_rx test (PASS|FAIL)", 10, pstart)
            ok, detail = result_of(peer.b.buf[pstart:], "ir_rx")
            tx_ok, tx_detail = result_of(out, "ir_tx")
            err = sh.check(out, "rising")
            if not tx_ok:
                err.append(tx_detail)
            ok = ok and not err
            rep.add("ir_tx", ok, "; ".join([f"peer {detail}", *err]))
    finally:
        b.close()
        if peer:
            peer.b.close()


def main():
    top = Path(subprocess.check_output(["west", "topdir"], text=True).strip())
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
        allow_abbrev=False,
    )
    ap.add_argument("-b", "--board", required=True, help="board under test")
    ap.add_argument(
        "--hardware-map",
        type=Path,
        help="twister hardware map of the board instead of the generated one",
    )
    ap.add_argument("--port", help="flash/console port of the board, default /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200, help="console baud of the board")
    ap.add_argument(
        "--pm", action="store_true", help=f"add the {PM_FIXTURE} fixture, runs the pm phase"
    )
    ap.add_argument(
        "--peer-board",
        help="board that drives the gpio/qdec waveforms and sends/receives the ir frames",
    )
    ap.add_argument("--peer-port", help="flash/console port of the peer, gpio/qdec/ir need it")
    ap.add_argument("--peer-baud", type=int, default=115200, help="console baud of the peer")
    ap.add_argument("--phases", default="twister,uart,pm")
    ap.add_argument(
        "--repeat",
        type=int,
        default=3,
        help="twister/uart: runs of each flashed image, 1 runs it once, default 3",
    )
    ap.add_argument(
        "--pm-test",
        type=Path,
        default=top / PM_TEST,
        help=f"bee_pm_device source the pm phase builds, default {PM_TEST}",
    )
    ap.add_argument(
        "--no-flash",
        action="store_true",
        help="pm phase: keep the image on the peer, the board under test is still flashed",
    )
    ap.add_argument(
        "--outdir",
        type=Path,
        help="logs, twister-out, the builds and the i2s_rx dump, default bee_auto_test/<board>",
    )
    args = ap.parse_args()
    if bool(args.peer_board) != bool(args.peer_port):
        ap.error("--peer-board and --peer-port go together")
    targets = board_targets(top)
    for opt, board in (("--board", args.board), ("--peer-board", args.peer_board)):
        if board and board not in targets:
            close = difflib.get_close_matches(board, targets, n=3)
            ap.error(f"{opt}: unknown board {board}, close: {' '.join(close) or '-'}")
    args.pm_test = args.pm_test.expanduser().resolve()
    if not (args.pm_test / "CMakeLists.txt").is_file():
        ap.error(f"--pm-test: no CMakeLists.txt in {args.pm_test}")
    args.topdir = top
    args.outdir = args.outdir or top / "bee_auto_test" / args.board.replace("/", "_")
    args.outdir.mkdir(parents=True, exist_ok=True)
    if args.hardware_map:
        duts = [
            d for d in yaml.safe_load(args.hardware_map.read_text()) if d["platform"] == args.board
        ]
        if len(duts) != 1:
            sys.exit(f"{args.hardware_map}: need one {args.board} entry, got {len(duts)}")
        args.dut = duts[0]
        params = args.dut["runner_params"]
        port = params[params.index("--port") + 1]
        if args.port:
            params[params.index("--port") + 1] = args.port
            args.dut["serial_pty"] = args.dut["serial_pty"].replace(port, args.port)
        else:
            args.port = port
    else:
        args.port = args.port or "/dev/ttyUSB0"
        hw_map = HW_MAP.format(board=args.board, port=args.port, baud=args.baud)
        args.dut = yaml.safe_load(hw_map)[0]
    fixtures = args.dut.setdefault("fixtures", [])
    if args.pm and PM_FIXTURE not in fixtures:
        fixtures.append(PM_FIXTURE)

    rep = Report()
    phases = {"twister": phase_twister, "uart": phase_uart, "pm": phase_pm}
    for name in args.phases.split(","):
        phases[name](args, rep)

    failed = rep.failed()
    print(f"\n{len(rep.items)} items, {len(failed)} failed, logs in {args.outdir}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
