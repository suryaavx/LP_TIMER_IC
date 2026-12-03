import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, Timer

def crc8_smbus(payload32: int) -> int:
    crc = 0
    for i in range(31, -1, -1):
        bit = (payload32 >> i) & 1
        fb = ((crc >> 7) ^ bit) & 1
        crc = ((crc << 1) & 0xFF)
        if fb:
            crc ^= 0x07
    return crc

@cocotb.test()
async def test_lp_timer_reset_and_program(dut):
    """Verify reset, CRC-8 40-bit serial frame programming, and error detection."""
    clock = Clock(dut.clk, 30518, unit="ns")  # 32.768 kHz
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    assert int(dut.uio_oe.value) == 0, f"Expected uio_oe=0, got {dut.uio_oe.value}"

    # Shift a valid 40-bit frame (payload + CRC-8) with PROG_EN=1 (ui_in[0])
    payload = 0x00000010
    frame40 = (payload << 8) | crc8_smbus(payload)
    for i in range(39, -1, -1):
        bit = (frame40 >> i) & 1
        dut.ui_in.value = (bit << 2) | 0x01
        await Timer(50, unit="ns")
        dut.ui_in.value = (bit << 2) | 0x03
        await Timer(50, unit="ns")
    dut.ui_in.value = 0x00
    await ClockCycles(dut.clk, 8)

    uo = int(dut.uo_out.value)
    crc_err = (uo >> 2) & 1
    assert crc_err == 0, f"Unexpected crc_err on valid frame: uo_out={uo:#x}"

    # Shift a corrupted frame (invert LSB of CRC) and verify crc_err (uo_out[2]) asserts
    bad_frame40 = frame40 ^ 0x01
    for i in range(39, -1, -1):
        bit = (bad_frame40 >> i) & 1
        dut.ui_in.value = (bit << 2) | 0x01
        await Timer(50, unit="ns")
        dut.ui_in.value = (bit << 2) | 0x03
        await Timer(50, unit="ns")
    dut.ui_in.value = 0x00
    await ClockCycles(dut.clk, 6)

    uo_bad = int(dut.uo_out.value)
    crc_err_bad = (uo_bad >> 2) & 1
    assert crc_err_bad == 1, f"Expected crc_err=1 on corrupted frame, got uo_out={uo_bad:#x}"
