# SPDX-License-Identifier: Apache-2.0
# cocotb testbench for tt_um_cordic_engine (works for RTL and gate-level sim)

import math
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

# ---------------------------------------------------------------------------
# Bit-accurate reference model (mirrors the RTL integer arithmetic exactly)
# ---------------------------------------------------------------------------
N = 14
A = 1 << 14
MASK = 0xFFFF
ATAN = [8192, 4836, 2555, 1297, 651, 326, 163, 81, 41, 20, 10, 5, 3, 1]
X0 = 9949
KGAIN = 1.6467602540312922


def s16(v):
    v &= MASK
    return v - 0x10000 if v & 0x8000 else v


def u16(v):
    return v & MASK


def iterate(x, y, z, vec):
    for i in range(N):
        xs, ys = x >> i, y >> i
        sigma_pos = (y < 0) if vec else (s16(z) >= 0)
        if sigma_pos:
            x, y, z = s16(x - ys), s16(y + xs), u16(z - ATAN[i])
        else:
            x, y, z = s16(x + ys), s16(y - xs), u16(z + ATAN[i])
    return x, y, z


def ref_rotate(angle):
    angle = u16(angle)
    q, r = (angle >> 14) & 3, angle & 0x3FFF
    x, y = [(X0, 0), (0, X0), (-X0, 0), (0, -X0)][q]
    return iterate(x, y, r, False)


def ref_vector(xi, yi):
    if xi < 0:
        x, y, z = s16(-xi), s16(-yi), 0x8000
    else:
        x, y, z = xi, yi, 0
    return iterate(x, y, z, True)


def ref_sample8(y):
    off = (y >> 5) + 512
    off = max(0, min(1023, off))
    return off >> 2


# ---------------------------------------------------------------------------
# Bus helpers
# ---------------------------------------------------------------------------
CMD_STOP, CMD_ROTATE, CMD_VECTOR, CMD_NCO, CMD_BIST = 0, 1, 2, 3, 4
ST_BUSY, ST_DONE, ST_BIST_DONE, ST_BIST_PASS, ST_NCO = 1, 2, 4, 8, 16


def uio_word(addr, stb=0):
    return ((stb & 1) << 4) | (addr & 0xF)


async def write_reg(dut, addr, data):
    dut.ui_in.value = data
    dut.uio_in.value = uio_word(addr, 0)
    await ClockCycles(dut.clk, 4)
    dut.uio_in.value = uio_word(addr, 1)
    await ClockCycles(dut.clk, 5)
    dut.uio_in.value = uio_word(addr, 0)
    await ClockCycles(dut.clk, 4)


async def read_reg(dut, addr):
    dut.uio_in.value = uio_word(addr, 0)
    await ClockCycles(dut.clk, 4)
    return int(dut.uo_out.value)


async def write16(dut, lo_addr, value):
    await write_reg(dut, lo_addr, value & 0xFF)
    await write_reg(dut, lo_addr + 1, (value >> 8) & 0xFF)


async def read16(dut, lo_addr, signed=False):
    lo = await read_reg(dut, lo_addr)
    hi = await read_reg(dut, lo_addr + 1)
    v = (hi << 8) | lo
    return s16(v) if signed else v


async def wait_done(dut, timeout=200):
    for _ in range(timeout):
        st = await read_reg(dut, 8)
        if (st & ST_DONE) and not (st & ST_BUSY):
            return
    raise AssertionError("CORDIC did not finish")


async def reset(dut):
    clock = Clock(dut.clk, 40, unit="ns")  # 25 MHz
    cocotb.start_soon(clock.start())
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)


def ang_err(a, b):
    d = (a - b) & MASK
    return min(d, 0x10000 - d)


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_reset_and_registers(dut):
    await reset(dut)
    assert await read_reg(dut, 8) == 0, "status must be 0 after reset"
    assert await read16(dut, 6) == 1024, "default NCO step"
    await write16(dut, 0, 0x1234)
    await write16(dut, 2, 0xA5C3)
    await write16(dut, 4, 0x0F0F)
    assert await read16(dut, 0) == 0x1234
    assert await read16(dut, 2) == 0xA5C3
    assert await read16(dut, 4) == 0x0F0F
    assert (int(dut.uio_oe.value) & 0xE0) == 0xE0


@cocotb.test()
async def test_rotate_sin_cos(dut):
    await reset(dut)
    angles = [0x0000, 0x2000, 0x3FFF, 0x4000, 0x6000, 0x8000, 0xA000,
              0xC000, 0xE000, 0xFFFF, 0x1234, 0x5678, 0x9ABC, 0xDEF0]
    rng = random.Random(2026)
    angles += [rng.randrange(65536) for _ in range(10)]
    for a in angles:
        await write16(dut, 4, a)
        await write_reg(dut, 8, CMD_ROTATE)
        await wait_done(dut)
        x = await read16(dut, 0, signed=True)
        y = await read16(dut, 2, signed=True)
        rx, ry, _ = ref_rotate(a)
        assert (x, y) == (rx, ry), f"angle {a:#06x}: HW {(x, y)} != model {(rx, ry)}"
        th = a / 65536 * 2 * math.pi
        assert abs(x - A * math.cos(th)) <= 12, f"cos error at {a:#06x}"
        assert abs(y - A * math.sin(th)) <= 12, f"sin error at {a:#06x}"


@cocotb.test()
async def test_vector_atan2_magnitude(dut):
    await reset(dut)
    pts = [(8000, 0), (0, 8000), (-8000, 0), (0, -8000),
           (5000, 5000), (-5000, 5000), (-5000, -5000), (5000, -5000),
           (12000, 3000), (-3000, -12000)]
    rng = random.Random(7)
    for _ in range(8):
        r = rng.uniform(4000, 15000)
        t = rng.uniform(-math.pi, math.pi)
        pts.append((round(r * math.cos(t)), round(r * math.sin(t))))
    for (xi, yi) in pts:
        await write16(dut, 0, xi & MASK)
        await write16(dut, 2, yi & MASK)
        await write_reg(dut, 8, CMD_VECTOR)
        await wait_done(dut)
        x = await read16(dut, 0, signed=True)
        z = await read16(dut, 4)
        rx, _, rz = ref_vector(xi, yi)
        assert (x, z) == (rx, rz), f"({xi},{yi}): HW {(x, z)} != model {(rx, rz)}"
        mag = math.hypot(xi, yi)
        assert abs(x / KGAIN - mag) <= 12, f"magnitude error at ({xi},{yi})"
        ang = round((math.atan2(yi, xi) % (2 * math.pi)) / (2 * math.pi) * 65536) & MASK
        assert ang_err(z, ang) <= 24, f"angle error at ({xi},{yi})"


@cocotb.test()
async def test_roundtrip(dut):
    """sin/cos of an angle fed back through VECTOR returns the same angle."""
    await reset(dut)
    for a in [0x0555, 0x2AAA, 0x5000, 0x7777, 0xB000, 0xF111]:
        await write16(dut, 4, a)
        await write_reg(dut, 8, CMD_ROTATE)
        await wait_done(dut)
        await write_reg(dut, 8, CMD_VECTOR)   # x,y are still loaded from ROTATE
        await wait_done(dut)
        z = await read16(dut, 4)
        assert ang_err(z, a) <= 30, f"roundtrip {a:#06x} -> {z:#06x}"


@cocotb.test()
async def test_bist(dut):
    await reset(dut)
    await write_reg(dut, 8, CMD_BIST)
    for _ in range(100):
        st = await read_reg(dut, 8)
        if st & ST_BIST_DONE:
            break
    assert st & ST_BIST_DONE, "BIST did not finish"
    assert st & ST_BIST_PASS, "BIST signature mismatch"
    assert (int(dut.uio_out.value) >> 6) & 1 == 1, "BIST_PASS pin"
    # STOP clears the verdict
    await write_reg(dut, 8, CMD_STOP)
    st = await read_reg(dut, 8)
    assert st & (ST_BIST_DONE | ST_BIST_PASS) == 0


@cocotb.test()
async def test_nco_sine_and_sigma_delta(dut):
    await reset(dut)
    await write16(dut, 6, 1024)
    await write_reg(dut, 8, CMD_NCO)

    vals, bits = [], []
    for _ in range(2600):
        await ClockCycles(dut.clk, 1)
        vals.append(int(dut.uo_out.value))
        bits.append((int(dut.uio_out.value) >> 7) & 1)

    assert max(vals) >= 250 and min(vals) <= 5, "sine should swing (almost) rail to rail"
    density = sum(bits) / len(bits)
    assert 0.4 < density < 0.6, f"sigma-delta mean density {density}"

    # exact sample-by-sample comparison against the bit-accurate model
    def dedupe(seq):
        out = [seq[0]]
        for v in seq[1:]:
            if v != out[-1]:
                out.append(v)
        return out

    seen = dedupe(vals)
    exp, ph = [128], 0
    for _ in range(300):
        exp.append(ref_sample8(ref_rotate(ph)[1]))
        ph = u16(ph + 1024)
    exp = dedupe(exp)
    n = min(len(seen), len(exp), 40)
    assert n >= 30
    assert seen[:n] == exp[:n], f"NCO samples differ:\nHW  {seen[:n]}\nREF {exp[:n]}"

    await write_reg(dut, 8, CMD_STOP)
    await ClockCycles(dut.clk, 40)
    st = await read_reg(dut, 8)
    assert not (st & ST_NCO), "NCO must stop"



@cocotb.test()
async def test_corner_cases(dut):
    await reset(dut)

    # Cardinal angles: 0, 90, 180, 270 deg and max 16-bit angle
    for ang in [0x0000, 0x4000, 0x8000, 0xC000, 0xFFFF]:
        await write16(dut, 4, ang)
        await write_reg(dut, 8, CMD_ROTATE)
        await wait_done(dut)
        x = await read16(dut, 0, signed=True)
        y = await read16(dut, 2, signed=True)
        rx, ry, _ = ref_rotate(ang)
        assert (x, y) == (rx, ry), f"Cardinal angle {ang:#06x}: {(x, y)} != {(rx, ry)}"

    # Verify BUSY is asserted right after ROTATE starts, then wait for completion
    await write16(dut, 4, 0x2000)
    await write_reg(dut, 8, CMD_ROTATE)
    st_busy = await read_reg(dut, 8)
    assert st_busy & ST_BUSY, "Expected BUSY immediately after ROTATE"
    await wait_done(dut)

    # NCO with FREQ=0, then FREQ=0xFFFF, then STOP
    await write16(dut, 6, 0x0000)
    await write_reg(dut, 8, CMD_NCO)
    await ClockCycles(dut.clk, 60)
    await write16(dut, 6, 0xFFFF)
    await ClockCycles(dut.clk, 120)
    await write_reg(dut, 8, CMD_STOP)
    await ClockCycles(dut.clk, 40)
    assert not ((await read_reg(dut, 8)) & ST_NCO)

    # Reset during active BIST clears BUSY and BIST flags
    await write_reg(dut, 8, CMD_BIST)
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 4)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 4)
    assert await read_reg(dut, 8) == 0
