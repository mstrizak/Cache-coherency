"""cocotb tests for main_mem (docs/mas/main_mem.md, section 9).

These run inside the simulator. Build and run them with pytest through
test_main_mem.py (the runner), not directly.
"""
import os
import random
import sys
from collections import deque
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ReadOnly, RisingEdge

LINE_BYTES = 16
MEM_BYTES = 4096
LINES = MEM_BYTES // LINE_BYTES
MAX_WAIT = 100          # cycles; any wait longer than this is a hang

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "sw" / "tools"))


# -----------------------------------------------------------------------------
# Environment: clock, cycle counter, per-port driver and monitor
# -----------------------------------------------------------------------------
class Env:
    """Drivers, monitors and coverage for both ports.

    Every accepted request and every response is logged with its cycle
    number. check() then replays all accesses in access-cycle order
    against a reference memory (reads before writes in the same cycle,
    which is the read-first rule).
    """

    def __init__(self, dut):
        self.dut = dut
        self.lat_min = int(os.environ.get("LAT_MIN", "1"))
        self.lat_max = int(os.environ.get("LAT_MAX", "1"))
        self.cycle = 0
        self.ports = {"a": self._port("a"), "b": self._port("b")}
        self.accesses = []   # (access_cycle, port, we, idx, wdata, rdata)
        self.cov = Coverage.get()

    def _port(self, name):
        d = self.dut
        return {
            "valid": getattr(d, f"{name}_valid"),
            "we": getattr(d, f"{name}_we"),
            "addr": getattr(d, f"{name}_addr"),
            "wdata": getattr(d, f"{name}_wdata"),
            "ready": getattr(d, f"{name}_ready"),
            "rsp_valid": getattr(d, f"{name}_rsp_valid"),
            "rsp_rdata": getattr(d, f"{name}_rsp_rdata"),
            "pending": deque(),   # accepted, waiting for a response
            "last_accept": None,
        }

    async def start(self, reset_cycles=3):
        d = self.dut
        cocotb.start_soon(Clock(d.clk, 10, units="ns").start())
        for p in self.ports.values():
            p["valid"].value = 0
            p["we"].value = 0
            p["addr"].value = 0
            p["wdata"].value = 0
        d.rst_n.value = 0
        for _ in range(reset_cycles):
            await RisingEdge(d.clk)
        d.rst_n.value = 1
        cocotb.start_soon(self._counter())
        for name in self.ports:
            cocotb.start_soon(self._monitor(name))

    async def _counter(self):
        while True:
            await RisingEdge(self.dut.clk)
            self.cycle += 1

    async def _monitor(self, name):
        p = self.ports[name]
        while True:
            await ReadOnly()
            self._sample(name, p)
            await RisingEdge(self.dut.clk)

    def _sample(self, name, p):
        """Log accepts and responses of one port in the current cycle."""
        if int(self.dut.rst_n.value) == 0:
            p["pending"].clear()
            return
        c = self.cycle
        if int(p["rsp_valid"].value):
            assert p["pending"], f"port {name}: response without a request at cycle {c}"
            acc_c, we, idx, wdata = p["pending"].popleft()
            lat = c - acc_c
            assert self.lat_min <= lat <= self.lat_max, \
                f"port {name}: latency {lat} outside {self.lat_min}..{self.lat_max}"
            self.cov.hit(f"lat_{lat}")
            rdata = None if we else int(p["rsp_rdata"].value)
            self.accesses.append((c - 1, name, we, idx, wdata, rdata))
        if int(p["valid"].value):
            if int(p["ready"].value):
                we = int(p["we"].value)
                addr = int(p["addr"].value)
                p["pending"].append((c, we, addr // LINE_BYTES,
                                     int(p["wdata"].value) if we else None))
                self.cov.hit(f"{name}_{'write' if we else 'read'}")
                if p["last_accept"] == c - 1:
                    self.cov.hit("back_to_back")
                p["last_accept"] = c
            else:
                self.cov.hit("backpressure")

    async def request(self, name, we, idx, wdata=0):
        """Drive one request on a port and return once it is accepted."""
        p = self.ports[name]
        p["valid"].value = 1
        p["we"].value = we
        p["addr"].value = idx * LINE_BYTES
        p["wdata"].value = wdata
        for _ in range(MAX_WAIT):
            await ReadOnly()
            accepted = int(p["ready"].value) == 1
            await RisingEdge(self.dut.clk)
            if accepted:
                break
        else:
            raise AssertionError(f"port {name}: request not accepted within {MAX_WAIT} cycles")
        p["valid"].value = 0

    async def idle(self, n=1):
        for _ in range(n):
            await RisingEdge(self.dut.clk)

    async def drain(self):
        for _ in range(MAX_WAIT):
            if not any(p["pending"] for p in self.ports.values()):
                break
            await RisingEdge(self.dut.clk)
        else:
            raise AssertionError(f"responses missing after {MAX_WAIT} cycles")
        await RisingEdge(self.dut.clk)

    def check(self, model):
        """Replay all accesses in access-cycle order against `model` (dict idx->line)."""
        by_cycle = {}
        for acc in self.accesses:
            by_cycle.setdefault(acc[0], []).append(acc)
        for c in sorted(by_cycle):
            accs = by_cycle[c]
            for (_, name, we, idx, _, rdata) in accs:      # reads first (read-first)
                if not we:
                    assert idx in model, f"cycle {c}: read of uninitialised line {idx}"
                    assert rdata == model[idx], (
                        f"cycle {c} port {name} line {idx}: got {rdata:032x}, "
                        f"expected {model[idx]:032x}")
            writes = [a for a in accs if a[2]]
            if len(writes) == 2 and writes[0][3] == writes[1][3]:
                raise AssertionError(f"cycle {c}: both ports wrote line {writes[0][3]}")
            for (_, _, _, idx, wdata, _) in writes:
                model[idx] = wdata
            reads = {(a[1], a[3]) for a in accs if not a[2]}
            if any(("b", w[3]) in reads for w in writes if w[1] == "a"):
                self.cov.hit("cross_port_same_line")
        self.accesses.clear()


class Coverage:
    """Tiny functional coverage collector (one per simulation)."""
    _inst = None

    def __init__(self):
        self.bins = {}

    @classmethod
    def get(cls):
        if cls._inst is None:
            cls._inst = Coverage()
        return cls._inst

    def hit(self, name):
        self.bins[name] = self.bins.get(name, 0) + 1


def rand_line(rng):
    return rng.getrandbits(128)


async def init_lines(env, model, rng, idxs):
    for i in idxs:
        v = rand_line(rng)
        await env.request("a", 1, i, v)
        model[i] = v
    await env.drain()
    env.check(dict(model))


def image_model():
    path = os.environ.get("INIT_IMAGE")
    if not path:
        return {}
    with open(path) as f:
        return {i: int(line, 16) for i, line in enumerate(f) if line.strip()}


# -----------------------------------------------------------------------------
# Tests
# -----------------------------------------------------------------------------
@cocotb.test(timeout_time=1, timeout_unit="ms")
async def test_reset(dut):
    """After reset: both ports ready, no response."""
    env = Env(dut)
    await env.start()
    await ReadOnly()
    assert int(dut.a_ready.value) == 1 and int(dut.b_ready.value) == 1
    assert int(dut.a_rsp_valid.value) == 0 and int(dut.b_rsp_valid.value) == 0


@cocotb.test(timeout_time=1, timeout_unit="ms")
async def test_init_file(dut):
    """F6: every line matches the image the runner generated."""
    model = image_model()
    if not model:
        cocotb.log.info("no INIT_FILE in this build, skipping")
        return
    env = Env(dut)
    await env.start()
    for i in range(LINES):
        await env.request("a" if i % 2 else "b", 0, i)
    await env.drain()
    env.check(model)


@cocotb.test(timeout_time=1, timeout_unit="ms")
async def test_directed_rw(dut):
    """F2, F3: write then read back on each port, including the first and last line."""
    rng = random.Random(1)
    env = Env(dut)
    await env.start()
    model = image_model()
    for port in ("a", "b"):
        for idx in (0, 1, LINES // 2, LINES - 1):
            v = rand_line(rng)
            await env.request(port, 1, idx, v)
            await env.request(port, 0, idx)
    await env.drain()
    env.check(model)


@cocotb.test(timeout_time=1, timeout_unit="ms")
async def test_cross_port(dut):
    """F1, C1: write on A then read on B; same-cycle A write + B read returns old data."""
    rng = random.Random(2)
    env = Env(dut)
    await env.start()
    model = {}
    await init_lines(env, model, rng, [5, 6])
    # sequential: A writes, B reads the new value
    v = rand_line(rng)
    await env.request("a", 1, 5, v)
    await env.drain()
    await env.request("b", 0, 5)
    await env.drain()
    # same cycle (deterministic only when L = 1)
    if env.lat_max == 1:
        v2 = rand_line(rng)
        await cocotb.triggers.Combine(
            cocotb.start_soon(env.request("a", 1, 6, v2)),
            cocotb.start_soon(env.request("b", 0, 6)))
        await env.drain()
    env.check(model)


@cocotb.test(timeout_time=1, timeout_unit="ms")
async def test_back_to_back(dut):
    """F5: with L = 1 a port accepts a request every cycle."""
    env = Env(dut)
    await env.start()
    if env.lat_max != 1:
        cocotb.log.info("only meaningful with L = 1, skipping")
        return
    rng = random.Random(3)
    model = {}
    await init_lines(env, model, rng, range(8))
    start = env.cycle
    for i in range(8):
        await env.request("a", 0, i)
    assert env.cycle - start == 8, f"8 back-to-back reads took {env.cycle - start} cycles"
    await env.drain()
    env.check(model)


@cocotb.test(timeout_time=1, timeout_unit="ms")
async def test_random(dut):
    """F2, F3, F4, C1: random traffic on both ports against the reference model.

    Port A does random reads and writes, port B only reads (as in the
    system, where port B serves instruction refills). A small address
    range makes same-line collisions between the ports common.
    """
    seed = int(os.environ.get("TEST_SEED", "1"))
    rng = random.Random(seed)
    env = Env(dut)
    await env.start()
    model = {}
    lines = list(range(8))
    await init_lines(env, model, rng, lines)

    async def port_traffic(name, n):
        r = random.Random(rng.getrandbits(32))
        for _ in range(n):
            if r.random() < 0.3:
                await env.idle(r.randint(1, 3))
            we = 1 if (name == "a" and r.random() < 0.5) else 0
            await env.request(name, we, r.choice(lines), rand_line(r) if we else 0)

    await cocotb.triggers.Combine(
        cocotb.start_soon(port_traffic("a", 1500)),
        cocotb.start_soon(port_traffic("b", 1500)))
    await env.drain()
    env.check(model)


@cocotb.test(timeout_time=1, timeout_unit="ms")
async def test_reset_mid_request(dut):
    """C5: reset while a request waits drops it; the port works afterwards."""
    env = Env(dut)
    await env.start()
    if env.lat_min < 2:
        cocotb.log.info("needs L >= 2, skipping")
        return
    env.ports["a"]["valid"].value = 1
    env.ports["a"]["we"].value = 0
    env.ports["a"]["addr"].value = 0
    await RisingEdge(dut.clk)
    env.ports["a"]["valid"].value = 0
    dut.rst_n.value = 0
    for _ in range(2):
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert int(dut.a_rsp_valid.value) == 0
    await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    for _ in range(env.lat_max + 2):
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert int(dut.a_rsp_valid.value) == 0, "dropped request still answered"
    Coverage.get().hit("reset_mid_request")
    env.ports["a"]["pending"].clear()
    env.accesses.clear()


@cocotb.test(timeout_time=1, timeout_unit="ms")
async def test_zz_coverage(dut):
    """All coverage bins this build can hit were hit (runs last)."""
    lat_min = int(os.environ.get("LAT_MIN", "1"))
    lat_max = int(os.environ.get("LAT_MAX", "1"))
    need = {"a_read", "a_write", "b_read", "b_write"}
    need |= {f"lat_{l}" for l in range(lat_min, lat_max + 1)}
    if lat_max == 1:
        need |= {"back_to_back", "cross_port_same_line"}
    else:
        need |= {"backpressure"}
    if lat_min >= 2:
        need |= {"reset_mid_request"}
    bins = Coverage.get().bins
    cocotb.log.info("coverage: " + ", ".join(f"{k}={v}" for k, v in sorted(bins.items())))
    missing = sorted(need - set(bins))
    assert not missing, f"coverage holes: {missing}"
