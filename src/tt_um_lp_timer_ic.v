`timescale 1ns/1ps
`default_nettype none

module tt_um_lp_timer_ic (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (1=output, 0=input)
    input  wire       ena,      // Always 1 when design is powered
    input  wire       clk,      // 32.768 kHz always-on clock
    input  wire       rst_n     // Active-low reset (direct to core, no comb gating)
);
    wire wake_out, wake_od_en, wake_src, crc_err, prog_busy, prog_ovf, failsafe_flag, lock_err;

    lp_timer_ic_top #(
        .RESET_POL (1'b1)
    ) u_core (
        .clk_in        (clk),
        .rst_n         (rst_n),
        .prog_en       (ui_in[0]),
        .sclk          (ui_in[1]),
        .sdata         (ui_in[2]),
        .done_in       (ui_in[3]),
        .ext_wake_in   (ui_in[4]),
        .test_mode     (ui_in[5]),
        .wake_out      (wake_out),
        .wake_od_en    (wake_od_en),
        .wake_src      (wake_src),
        .crc_err       (crc_err),
        .prog_busy     (prog_busy),
        .prog_ovf      (prog_ovf),
        .failsafe_flag (failsafe_flag),
        .lock_err      (lock_err)
    );

    assign uo_out  = {lock_err, wake_od_en, prog_ovf, prog_busy, failsafe_flag, crc_err, wake_src, wake_out};
    assign uio_out = 8'b0000_0000;
    assign uio_oe  = 8'b0000_0000;

    wire _unused = &{ena, ui_in[7:6], uio_in, 1'b0};
endmodule

`default_nettype wire
