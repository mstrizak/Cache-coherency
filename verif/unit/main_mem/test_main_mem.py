"""pytest runner for the main_mem unit tests.

Builds every configuration with Verilator and runs all cocotb tests in
main_mem_tests.py for each seed (default seeds 1,2,3, override with SEEDS=...):

    cd verif/unit/main_mem && python -m pytest -v test_main_mem.py

Builds:
    lat1     LAT_MIN = LAT_MAX = 1, with an INIT_FILE image (FPGA-like)
    lat1to5  random latency 1..5
    lat3to5  random latency 3..5 (always waits; reset-while-waiting test)
"""
import os
import random
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / "sw" / "tools"))

from bin2memh import bin_to_lines, write_memh  # noqa: E402

MEM_BYTES = 4096

BUILDS = {
    "lat1":    {"LAT_MIN": 1, "LAT_MAX": 1, "init": True},
    "lat1to5": {"LAT_MIN": 1, "LAT_MAX": 5, "init": False},
    "lat3to5": {"LAT_MIN": 3, "LAT_MAX": 5, "init": False},
}
SEEDS = [int(s) for s in os.environ.get("SEEDS", "1,2,3").split(",")]


@pytest.mark.parametrize("seed", SEEDS)
@pytest.mark.parametrize("build", list(BUILDS))
def test_main_mem(build, seed):
    from cocotb.runner import get_runner

    cfg = BUILDS[build]
    build_dir = HERE / "sim_build" / build
    build_dir.mkdir(parents=True, exist_ok=True)
    params = {"MEM_BYTES": MEM_BYTES, "LAT_MIN": cfg["LAT_MIN"], "LAT_MAX": cfg["LAT_MAX"]}
    env = {"LAT_MIN": str(cfg["LAT_MIN"]), "LAT_MAX": str(cfg["LAT_MAX"]),
           "TEST_SEED": str(seed)}
    if cfg["init"]:
        image = build_dir / "image.hex"
        write_memh(bin_to_lines(random.Random(1234).randbytes(MEM_BYTES)), str(image))
        params["INIT_FILE"] = f'"{image}"'
        env["INIT_IMAGE"] = str(image)

    runner = get_runner("verilator")
    runner.build(
        verilog_sources=[REPO / "rtl/pkg/dragon_pkg.sv",
                         REPO / "rtl/mem/main_mem.sv",
                         HERE / "tb_main_mem.sv"],
        hdl_toplevel="tb_main_mem",
        parameters=params,
        build_dir=build_dir,
        build_args=["--assert", "-Wno-fatal"],
        timescale=("1ns", "1ps"),
    )
    runner.test(
        hdl_toplevel="tb_main_mem",
        test_module="main_mem_tests",
        build_dir=build_dir,
        test_dir=HERE,
        extra_env=env,
        seed=seed,
        plusargs=[f"+verilator+seed+{seed}"],
    )
