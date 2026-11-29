import math
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

CMD_STOP   = 0
CMD_ROTATE = 1
CMD_VECTOR = 2
CMD_NCO    = 3
CMD_BIST   = 4

ST_BUSY      = 1 << 0
ST_DONE      = 1 << 1
ST_BIST_DONE = 1 << 2
ST_BIST_PASS = 1 << 3
ST_NCO       = 1 << 4

ATAN_LUT = [512, 302, 160, 81, 41, 20, 10, 5, 3, 1]
CORDIC_GAIN = 1.6467602581210656


def s12(v):
    v &= 0xFFF
    return v - 0x1000 if v & 0x800 else v


def s16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def iterate12(x, y, z, vec_mode):
    x, y, z = s12(x), s12(y), z & 0xFFF
    for i in range(10):
        rot_dir = (y >= 0) if vec_mode else bool(z & 0x800)
        xs = x >> i
        ys = y >> i
        da = ATAN_LUT[i]
        if rot_dir:
            x, y, z = s12(x + ys), s12(y - xs), (z + da) & 0xFFF
        else:
            x, y, z = s12(x - ys), s12(y + xs), (z - da) & 0xFFF
    return x, y, z


def ref_rotate(angle16):
    z = (angle16 >> 4) & 0xFFF
    q = (z >> 10) & 3
    if q == 0:
        x, y, zr = 1024, 0, z
    elif q == 1:
        x, y, zr = 0, 1024, (z - 0x400) & 0xFFF
    elif q == 2:
        x, y, zr = -1024, 0, (z - 0x800) & 0xFFF
    else:
        x, y, zr = 0, -1024, (z - 0xC00) & 0xFFF
    xo, yo, zo = iterate12(x, y, zr, False)
    return s16((xo << 4) & 0xFFFF), s16((yo << 4) & 0xFFFF), (zo << 4) & 0xFFFF


def ref_vector(x16, y16):
    x = s12(x16 >> 4)
    y = s12(y16 >> 4)
    if x < 0:
        vx, vy, vz = s12(-x), s12(-y), 0x800
    else:
        vx, vy, vz = x, y, 0x000
    xo, yo, zo = iterate12(vx, vy, vz, True)
    return s16((xo << 4) & 0xFFFF), s16((yo << 4) & 0xFFFF), (zo << 4) & 0xFFFF


async def write_reg(dut, addr, val):
    dut.uio_in.value = addr & 0x0F
    dut.ui_in.value = val & 0xFF
    await ClockCycles(dut.clk, 3)
    dut.uio_in.value = 0x10 | (addr & 0x0F)
    await ClockCycles(dut.clk, 3)
    dut.uio_in.value = addr & 0x0F
    await ClockCycles(dut.clk, 2)


async def read_reg(dut, addr):
    dut.uio_in.value = addr & 0x0F
    await ClockCycles(dut.clk, 3)
    return int(dut.uo_out.value)


async def write16(dut, base_addr, val):
    await write_reg(dut, base_addr, val & 0xFF)
    await write_reg(dut, base_addr + 1, (val >> 8) & 0xFF)


async def read16(dut, base_addr, signed=False):
    lo = await read_reg(dut, base_addr)
    hi = await read_reg(dut, base_addr + 1)
    v = (hi << 8) | lo
    return s16(v) if signed else v


async def wait_done(dut, max_cycles=40):
    for _ in range(max_cycles):
        st = await read_reg(dut, 8)
        if not (st & ST_BUSY):
            return st
    raise AssertionError("Timed out waiting for BUSY to clear")


async def reset(dut):
    clock = Clock(dut.clk, 40, unit="ns")
    cocotb.start_soon(clock.start())
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)


@cocotb.test()
async def test_reset_and_registers(dut):
    await reset(dut)
    assert await read16(dut, 6) == 1024
    await write16(dut, 0, 0x1230)
    await write16(dut, 2, 0x4560)
    await write16(dut, 4, 0x7890)
    await write16(dut, 6, 0x0400)
    assert await read16(dut, 0) == 0x1230
    assert await read16(dut, 2) == 0x4560
    assert await read16(dut, 4) == 0x7890
    assert await read16(dut, 6) == 0x0400


@cocotb.test()
async def test_rotate_sin_cos(dut):
    await reset(dut)
    for deg in [0, 30, 45, 60, 90, 135, 180, 225, 270, 315]:
        ang = int(round((deg / 360.0) * 65536)) & 0xFFFF
        await write16(dut, 4, ang)
        await write_reg(dut, 8, CMD_ROTATE)
        st = await wait_done(dut)
        assert st & ST_DONE
        x = await read16(dut, 0, signed=True)
        y = await read16(dut, 2, signed=True)
        rx, ry, _ = ref_rotate(ang)
        assert (x, y) == (rx, ry), f"deg={deg}: got {(x, y)}, ref {(rx, ry)}"
        rad = math.radians(deg)
        assert abs(x - 16384 * CORDIC_GAIN * math.cos(rad)) < 110
        assert abs(y - 16384 * CORDIC_GAIN * math.sin(rad)) < 110


@cocotb.test()
async def test_vector_atan2_magnitude(dut):
    await reset(dut)
    vectors = [
        (10000, 0),
        (10000, 10000),
        (0, 10000),
        (-10000, 10000),
        (-10000, 0),
        (-10000, -10000),
        (0, -10000),
        (10000, -10000),
    ]
    for vx, vy in vectors:
        await write16(dut, 0, vx)
        await write16(dut, 2, vy)
        await write_reg(dut, 8, CMD_VECTOR)
        st = await wait_done(dut)
        assert st & ST_DONE
        x = await read16(dut, 0, signed=True)
        z = await read16(dut, 4)
        rx, _, rz = ref_vector(vx, vy)
        assert (x, z) == (rx, rz), f"vec={(vx, vy)}: got {(x, z)}, ref {(rx, rz)}"


@cocotb.test()
async def test_roundtrip(dut):
    await reset(dut)
    for deg in [22, 68, 120, 210, 310]:
        ang = int(round((deg / 360.0) * 65536)) & 0xFFFF
        rx, ry, _ = ref_rotate(ang)
        _, _, rz = ref_vector(rx, ry)
        await write16(dut, 4, ang)
        await write_reg(dut, 8, CMD_ROTATE)
        await wait_done(dut)
        await write_reg(dut, 8, CMD_VECTOR)
        await wait_done(dut)
        z_back = await read16(dut, 4)
        assert z_back == rz, f"roundtrip deg={deg}: got {z_back:#06x}, ref {rz:#06x}"


@cocotb.test()
async def test_bist(dut):
    await reset(dut)
    await write_reg(dut, 8, CMD_BIST)
    st = await wait_done(dut, max_cycles=60)
    assert st & ST_BIST_DONE
    assert st & ST_BIST_PASS
    assert (int(dut.uio_out.value) >> 6) & 1 == 1


@cocotb.test()
async def test_nco_sine_and_sigma_delta(dut):
    await reset(dut)
    await write16(dut, 6, 2048)
    await write_reg(dut, 8, CMD_NCO)
    await ClockCycles(dut.clk, 20)
    samples = []
    sd_bits = []
    for _ in range(360):
        await ClockCycles(dut.clk, 1)
        samples.append(int(dut.uo_out.value))
        sd_bits.append((int(dut.uio_out.value) >> 7) & 1)
    assert max(samples) > 220 and min(samples) < 35
    assert 0.35 < (sum(sd_bits) / len(sd_bits)) < 0.65
    await write_reg(dut, 8, CMD_STOP)
    await ClockCycles(dut.clk, 10)
    assert not ((await read_reg(dut, 8)) & ST_NCO)


@cocotb.test()
async def test_corner_cases(dut):
    await reset(dut)
    for ang in [0x0000, 0x4000, 0x8000, 0xC000, 0xFFF0]:
        await write16(dut, 4, ang)
        await write_reg(dut, 8, CMD_ROTATE)
        await wait_done(dut)
        x = await read16(dut, 0, signed=True)
        y = await read16(dut, 2, signed=True)
        rx, ry, _ = ref_rotate(ang)
        assert (x, y) == (rx, ry)

    await write16(dut, 6, 0x0000)
    await write_reg(dut, 8, CMD_NCO)
    await ClockCycles(dut.clk, 40)
    await write16(dut, 6, 0xFFFF)
    await ClockCycles(dut.clk, 80)
    await write_reg(dut, 8, CMD_STOP)
    await ClockCycles(dut.clk, 20)
    assert not ((await read_reg(dut, 8)) & ST_NCO)

    await write_reg(dut, 8, CMD_BIST)
    await ClockCycles(dut.clk, 2)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 4)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 4)
    assert await read_reg(dut, 8) == 0
