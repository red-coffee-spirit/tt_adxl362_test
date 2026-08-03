# Minimal test for tt_adxl362_test: a dummy ADXL362 answers the SPI
# traffic and the UART line is decoded back into text.
#
# The SPI dummy polls on the system clock rather than triggering on sclk
# edges: sclk is a bit of the uio_out vector, and cocotb cannot take an
# edge trigger on a bit slice without adding wires to tb.v. At 25 clocks
# per sclk half-period there is ample margin.

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

CLK_NS = 20          # 50 MHz, the Tiny Tapeout shuttle clock
CLKS_PER_BIT = 434   # must match the module's UART_CLKS_PER_BIT

# Bit positions in uio. Digilent Pmod Interface Type 2 order:
# CS, MOSI, MISO, SCK on pins 1-4.
CS, MOSI, MISO, SCLK = 0, 1, 2, 3
INS_READ = 0x0B

REGS = {
    0x00: 0xAD,               # DEVID_AD
    0x0E: 0xF5, 0x0F: 0x00,   # X = 0x0F5 -> +245
    0x10: 0xEE, 0x11: 0x0F,   # Y = 0xFEE -> -18
    0x12: 0xF1, 0x13: 0x03,   # Z = 0x3F1 -> +1009
}
EXPECTED = "X=00f5 Y=ffee Z=03f1\r\n"

def bit(sig, n):
    """One bit of a vector, tolerating x during reset."""
    s = str(sig.value)[::-1]            # str() is MSB first
    return 1 if n < len(s) and s[n] == "1" else 0

async def adxl362_dummy(dut):
    """SPI mode 0 slave: instruction, address, then auto-incrementing data.

    Mode 0 samples MOSI on the rising edge and wants MISO stable before
    it, so MISO shifts on the falling edge.
    """
    p_sclk = p_cs = 1
    rx = cnt = idx = 0
    ins = addr = 0
    shift_out, pending = 0x00, None

    while True:
        await RisingEdge(dut.clk)
        cs, sclk = bit(dut.uio_out, CS), bit(dut.uio_out, SCLK)

        if cs or (not cs and p_cs):     # idle, or a frame just started
            rx = cnt = idx = 0
            shift_out, pending = 0x00, None
        elif sclk and not p_sclk:       # rising: sample MOSI
            rx = ((rx << 1) | bit(dut.uio_out, MOSI)) & 0xFF
            cnt += 1
            if cnt == 8:
                if idx == 0:
                    ins = rx
                elif idx == 1:
                    addr = rx
                elif ins == INS_READ:
                    addr += 1           # the part auto-increments on reads
                idx += 1
                pending = (REGS.get(addr, 0x00)
                           if ins == INS_READ and idx >= 2 else 0x00)
                rx = cnt = 0
        elif p_sclk and not sclk:       # falling: present the next bit
            if pending is not None:
                shift_out, pending = pending, None
            else:
                shift_out = (shift_out << 1) & 0xFF

        dut.uio_in.value = ((shift_out >> 7) & 1) << MISO
        p_sclk, p_cs = sclk, cs

async def uart_capture(dut, n_chars):
    """Decode n_chars from uo_out[0], 8N1 at CLKS_PER_BIT."""
    out = []
    for _ in range(n_chars):
        while bit(dut.uo_out, 0):       # wait for a start bit
            await RisingEdge(dut.clk)
        await ClockCycles(dut.clk, CLKS_PER_BIT + CLKS_PER_BIT // 2)
        ch = 0
        for b in range(8):
            ch |= bit(dut.uo_out, 0) << b
            await ClockCycles(dut.clk, CLKS_PER_BIT)
        out.append(chr(ch))
    return "".join(out)

@cocotb.test()
async def test_adxl362(dut):
    dut._log.info("Start")
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())

    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1

    cocotb.start_soon(adxl362_dummy(dut))
    await ClockCycles(dut.clk, 10)

    assert int(dut.uio_oe.value) == 0b0000_1011, \
        f"uio_oe is {int(dut.uio_oe.value):#010b}, expected 0b00001011"

    line = await uart_capture(dut, len(EXPECTED))
    dut._log.info(f"UART: {line!r}")

    assert bit(dut.uo_out, 1) == 1, \
        "dev_ok low: the DEVID read did not return 0xAD"

    assert line == EXPECTED, f"got {line!r}, expected {EXPECTED!r}"