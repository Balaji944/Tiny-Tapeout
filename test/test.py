import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

CMD_STOP   = 0
CMD_ROTATE = 1
CMD_VECTOR = 2
CMD_NCO    = 3

ST_BUSY = 1 << 0
ST_DONE = 1 << 1
ST_NCO  = 1 << 4

ATAN_LUT = [128, 76, 40, 20, 10, 5, 3, 1]


def s10(v):
    v &= 0x3FF
    return v - 0x400 if v & 0x200 else v


def s16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def iterate10(x, y, z, vec_mode):
    x, y, z = s10(x), s10(y), z & 0x3FF
    for i in range(8):
        rot_dir = (y >= 0) if vec_mode else bool(z & 0x200)
        xs = s10(x >> i)
        ys = s10(y >> i)
        da = ATAN_LUT[i]
        if rot_dir:
            x, y, z = s10(x + ys), s10(y - xs), (z + da) & 0x3FF
        else:
            x, y, z = s10(x - ys), s10(y + xs), (z - da) & 0x3FF
    return x, y, z


def ref_rotate(angle16):
    z = (angle16 >> 6) & 0x3FF
    q = (z >> 8) & 3
    if q == 0:
        x, y, zr = 256, 0, z
    elif q == 1:
        x, y, zr = 0, 256, (z - 256) & 0x3FF
    elif q == 2:
        x, y, zr = -256, 0, (z - 512) & 0x3FF
    else:
        x, y, zr = 0, -256, (z - 768) & 0x3FF
    xo, yo, zo = iterate10(x, y, zr, False)
    return s16((xo << 6) & 0xFFFF), s16((yo << 6) & 0xFFFF), (zo << 6) & 0xFFFF


def ref_vector(x16, y16):
    xo, yo, zo = iterate10(s10(x16 >> 6), s10(y16 >> 6), 0, True)
    return s16((xo << 6) & 0xFFFF), s16((yo << 6) & 0xFFFF), (zo << 6) & 0xFFFF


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


async def wait_done(dut, max_cycles=30):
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
    await write16(dut, 0, 0x1240)
    await write16(dut, 2, 0x4580)
    await write16(dut, 4, 0x78C0)
    await write16(dut, 6, 0x0400)
    assert await read16(dut, 0) == 0x1240
    assert await read16(dut, 2) == 0x4580
    assert await read16(dut, 4) == 0x78C0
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
        assert (x, y) == (rx, ry), f"deg={deg}: HW {(x, y)} != model {(rx, ry)}"


@cocotb.test()
async def test_vector_atan2_magnitude(dut):
    await reset(dut)
    for vx, vy in [(8192, 0), (8192, 8192), (0, 8192), (8192, -8192)]:
        await write16(dut, 0, vx)
        await write16(dut, 2, vy)
        await write_reg(dut, 8, CMD_VECTOR)
        st = await wait_done(dut)
        assert st & ST_DONE
        x = await read16(dut, 0, signed=True)
        z = await read16(dut, 4)
        rx, _, rz = ref_vector(vx, vy)
        assert x == rx and min((z - rz) & 0xFFFF, (rz - z) & 0xFFFF) <= 128, f"vec={(vx, vy)}: HW {(x, z)} != model {(rx, rz)}"


@cocotb.test()
async def test_roundtrip(dut):
    await reset(dut)
    for deg in [20, 45, 70]:
        ang = int(round((deg / 360.0) * 65536)) & 0xFFFF
        rx, ry, _ = ref_rotate(ang)
        _, _, rz = ref_vector(rx, ry)
        await write16(dut, 4, ang)
        await write_reg(dut, 8, CMD_ROTATE)
        await wait_done(dut)
        await write_reg(dut, 8, CMD_VECTOR)
        await wait_done(dut)
        z_back = await read16(dut, 4)
        assert min((z_back - rz) & 0xFFFF, (rz - z_back) & 0xFFFF) <= 128, f"roundtrip deg={deg}: HW {z_back:#06x} != model {rz:#06x}"


@cocotb.test()
async def test_nco_sine_and_sigma_delta(dut):
    await reset(dut)
    await write16(dut, 6, 0x1000)
    await write_reg(dut, 8, CMD_NCO)
    await ClockCycles(dut.clk, 20)
    samples = []
    sd_bits = []
    for _ in range(360):
        await ClockCycles(dut.clk, 1)
        samples.append(int(dut.uo_out.value))
        sd_bits.append((int(dut.uio_out.value) >> 7) & 1)
    assert max(samples) > 200 and min(samples) < 55
    assert 0.35 < (sum(sd_bits) / len(sd_bits)) < 0.65
    await write_reg(dut, 8, CMD_STOP)
    await ClockCycles(dut.clk, 10)
    assert not ((await read_reg(dut, 8)) & ST_NCO)


@cocotb.test()
async def test_corner_cases(dut):
    await reset(dut)
    for ang in [0x0000, 0x4000, 0x8000, 0xC000]:
        await write16(dut, 4, ang)
        await write_reg(dut, 8, CMD_ROTATE)
        await wait_done(dut)
        x = await read16(dut, 0, signed=True)
        y = await read16(dut, 2, signed=True)
        rx, ry, _ = ref_rotate(ang)
        assert (x, y) == (rx, ry)

    await write_reg(dut, 8, CMD_NCO)
    await ClockCycles(dut.clk, 20)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 4)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 4)
    assert await read_reg(dut, 8) == 0
