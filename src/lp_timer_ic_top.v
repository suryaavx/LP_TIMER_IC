`timescale 1ns/1ps
`default_nettype none

// Glitch-free integrated clock-gating cell with DFT/scan bypass.
// Default binds sky130_fd_sc_hd__dlclkp_1 (Tiny Tapeout passes no defines).
// Define GENERIC_ICG only for behavioral latch+AND simulation.
/* verilator lint_off DECLFILENAME */
// Technology-mapped hold-delay buffer (closes short-path hold margins on
// back-to-back synchronizer / ICG paths in OSU018; direct wire in sim/Sky130A).
module hold_buf_cell (
    input  wire a,
    output wire y
);
`ifdef OSU018_ICG
    BUFX2 u_hbuf (.A(a), .Y(y));
`else
    assign y = a;
`endif
endmodule

module icg_cell_dft (
    input  wire clk_in,
    input  wire en,
    input  wire test_mode,
    output wire clk_out
);
`ifdef OSU018_ICG
    wire en_latched, en_d0, en_d1, en_d2, en_d3, en_d4, en_d5;
    wire gate_en = en | test_mode;
    wire clk_n   = ~clk_in;
    LATCH u_icg_latch (
        .CLK (clk_n),
        .D   (gate_en),
        .Q   (en_latched)
    );
    BUFX2 u_icg_h0 (.A(en_latched), .Y(en_d0));
    BUFX2 u_icg_h1 (.A(en_d0),      .Y(en_d1));
    BUFX2 u_icg_h2 (.A(en_d1),      .Y(en_d2));
    BUFX2 u_icg_h3 (.A(en_d2),      .Y(en_d3));
    BUFX2 u_icg_h4 (.A(en_d3),      .Y(en_d4));
    BUFX2 u_icg_h5 (.A(en_d4),      .Y(en_d5));
    AND2X2 u_icg_and (.A(clk_in), .B(en_d5), .Y(clk_out));
`elsif GENERIC_ICG
    reg en_latched;
    wire gate_en = en | test_mode;
    /* verilator lint_off LATCH */
    always @(*) begin
        if (!clk_in)
            en_latched = gate_en;
    end
    /* verilator lint_on LATCH */
    assign clk_out = clk_in & en_latched;
`else
    sky130_fd_sc_hd__dlclkp_1 u_icg (
        .CLK  (clk_in),
        .GATE (en | test_mode),
        .GCLK (clk_out)
    );
`endif
endmodule

// Asynchronous-assert, synchronous-deassert reset synchronizer with DFT bypass.
module rst_sync_bridge (
    input  wire clk,
    input  wire arst_n,
    input  wire test_mode,
    output wire srst_n
);
    reg [1:0] sync_ff;
    wire sync_ff0_d;
    hold_buf_cell u_rst_h0 (.a(sync_ff[0]), .y(sync_ff0_d));
    always @(posedge clk or negedge arst_n) begin
        if (!arst_n)
            sync_ff <= 2'b00;
        else
            sync_ff <= {sync_ff0_d, 1'b1};
    end
    assign srst_n = test_mode ? arst_n : sync_ff[1];
endmodule

/* verilator lint_on DECLFILENAME */
module lp_timer_ic_top #(
    parameter [0:0] RESET_POL = 1'b1  // 1 = active-high wake_out (resets to 0), 0 = active-low (resets to 1)
) (
    input  wire clk_in,        // Always-on low-frequency clock (32.768 kHz nominal)
    input  wire rst_n,         // Active-low async reset (internal POR in commercial die)
    input  wire prog_en,       // Active-high programming enable (gates SCLK when low)
    input  wire sclk,          // Async serial programming clock (up to 10 MHz)
    input  wire sdata,         // Serial programming data (MSB-first, 40-bit frame)
    input  wire done_in,       // Async MCU handshake (0->1 qualified in MODE=11, rising edge in MODE=10)
    input  wire ext_wake_in,   // Async external sensor/button early-wake trigger
    input  wire test_mode,     // DFT scan-enable (disabled automatically once cfg_lock=1)
    output reg  wake_out,      // Registered glitch-free wake-up / IRQ / load-switch output
    output wire wake_od_en,    // Active-high open-drain drive enable (always 0 at reset)
    output reg  wake_src,      // 0 = timer wake, 1 = external early-wake
    output reg  crc_err,       // High when last 40-bit frame failed CRC-8/SMBUS
    output wire prog_busy,     // High while CDC commit OR idle resync pulse is in flight
    output reg  prog_ovf,      // High if a frame arrived while prog_busy=1 or during resync clear
    output reg  failsafe_flag, // High when MODE=11 max-awake crash/stuck-DONE failsafe tripped
    output reg  lock_err       // High when a valid frame was rejected because cfg_lock=1
);
    // Forward declarations for lock-gated DFT (lock is cleared by rst_n).
    // rst_lock_q is reset directly by raw rst_n to break the async-reset loop
    // cfg_lock -> dft_en -> u_rst_sync -> clk_rst_n -> cfg_lock.
    reg  cfg_lock;
    reg  rst_lock_q;
    wire dft_en     = test_mode & ~cfg_lock;
    wire rst_dft_en = test_mode & ~rst_lock_q;

    // -------------------------------------------------------------------------
    // 1. Reset synchronization for always-on CLK_IN domain (shared glitch-free reset)
    // -------------------------------------------------------------------------
    wire clk_rst_n;
    rst_sync_bridge u_rst_sync (
        .clk       (clk_in),
        .arst_n    (rst_n),
        .test_mode (rst_dft_en),
        .srst_n    (clk_rst_n)
    );

    // -------------------------------------------------------------------------
    // 2. Gated async SCLK programming domain (40-bit frame: 32b payload + 8b CRC)
    //    CRC-8/SMBUS: poly=0x07 (x^8+x^2+x+1), init=0x00, refin=false, refout=false, xorout=0x00
    //    Standard check value: CRC("123456789") = 0xF4
    //    v1 security, RDC & resync:
    //      - dft_en = test_mode & ~cfg_lock blocks DFT bypass in locked mission mode.
    //      - clk_rst_n provides glitch-filtered async-assert / clk_in-sync-deassert reset.
    //      - After an aborted/partial frame, holding prog_en low for >= 4 clk_in edges
    //        (~122 us) completes a 1-cycle registered prog_resync_n clear pulse (edge 3->4).
    //        While active, prog_busy=1; clocking SCLK during that window sets prog_ovf=1.
    // -------------------------------------------------------------------------
    wire pclk_gated;
    icg_cell_dft u_prog_icg (
        .clk_in    (sclk),
        .en        (prog_en),
        .test_mode (dft_en),
        .clk_out   (pclk_gated)
    );

    function [7:0] calc_crc8_smbus;
        input [31:0] data;
        integer i;
        reg [7:0] crc;
        reg       fb;
        begin
            crc = 8'h00;
            for (i = 31; i >= 0; i = i - 1) begin
                fb  = data[i] ^ crc[7];
                crc = {crc[6:0], 1'b0} ^ (fb ? 8'h07 : 8'h00);
            end
            calc_crc8_smbus = crc;
        end
    endfunction

    reg [38:0] shift_reg;
    reg [5:0]  bit_cnt;
    reg [31:0] prog_buf;
    reg        commit_tog_sclk;
    reg [1:0]  ack_sync_sclk;
    wire       ack_sync_sclk0_d;
    hold_buf_cell u_ack_h0 (.a(ack_sync_sclk[0]), .y(ack_sync_sclk0_d));
    reg        ack_tog_clk;
    reg        prog_resync_n;
    reg        partial_frame_q; // Registered glitch-free CDC source (prevents combinational bit_cnt glitch)

    wire prog_clr_n = dft_en ? rst_n : (clk_rst_n & prog_resync_n);

    // Closed-loop async status indicator: high during CDC commit, active resync clear, or reset sync.
    // Note: commit_tog_sclk (sclk) and ack_tog_clk (clk_in) toggle mutually exclusively under host protocol.
    assign prog_busy = (commit_tog_sclk ^ ack_tog_clk) | ((~prog_resync_n | ~clk_rst_n) & ~dft_en);

    // 0..39->0 frame counter; cleared by clk_rst_n or glitch-free idle prog_resync_n pulse
    always @(posedge pclk_gated or negedge prog_clr_n) begin
        if (!prog_clr_n) begin
            shift_reg       <= 39'd0;
            bit_cnt         <= 6'd0;
            partial_frame_q <= 1'b0;
        end else if (bit_cnt == 6'd39) begin
            shift_reg       <= 39'd0;
            bit_cnt         <= 6'd0;
            partial_frame_q <= 1'b0;
        end else begin
            shift_reg       <= {shift_reg[37:0], sdata};
            bit_cnt         <= bit_cnt + 6'd1;
            partial_frame_q <= 1'b1;
        end
    end

    wire [31:0] rx_payload    = shift_reg[38:7];
    wire [7:0]  rx_crc        = {shift_reg[6:0], sdata};
    wire        crc_match     = (calc_crc8_smbus(rx_payload) == rx_crc);
    wire        cdc_busy_sclk = commit_tog_sclk ^ ack_sync_sclk[1];

    always @(posedge pclk_gated or negedge clk_rst_n) begin
        if (!clk_rst_n) begin
            prog_buf        <= 32'd0;
            commit_tog_sclk <= 1'b0;
            ack_sync_sclk   <= 2'b00;
            crc_err         <= 1'b0;
            prog_ovf        <= 1'b0;
        end else begin
            ack_sync_sclk <= {ack_sync_sclk0_d, ack_tog_clk};
            if (!prog_resync_n && !dft_en) begin
                // Host clocked SCLK while idle resync clear pulse was active -> flag loudly
                prog_ovf <= 1'b1;
            end else if (bit_cnt == 6'd39) begin
                if (cdc_busy_sclk) begin
                    // Reject premature back-to-back frame so prog_buf is never overwritten mid-CDC
                    prog_ovf <= 1'b1;
                end else if (crc_match) begin
                    prog_buf        <= rx_payload;
                    commit_tog_sclk <= ~commit_tog_sclk;
                    crc_err         <= 1'b0;
                    prog_ovf        <= 1'b0;
                end else begin
                    crc_err         <= 1'b1;
                    prog_ovf        <= 1'b0;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 4. Clock-domain crossing, idle-abort resync, & 2-tick EMI filter in CLK_IN
    // -------------------------------------------------------------------------
    reg [2:0] commit_sync;
    reg [2:0] done_sync;
    reg [2:0] ext_sync;
    reg       ext_filtered_d;
    reg [1:0] partial_sync;
    reg [2:0] prog_en_sync;
    reg       resync_armed;

    wire commit_s0_d, commit_s1_d, done_s0_d, done_s1_d;
    wire ext_s0_d, ext_s1_d, partial_s0_d, prog_en_s0_d, prog_en_s1_d;
    hold_buf_cell u_cm_h0 (.a(commit_sync[0]),  .y(commit_s0_d));
    hold_buf_cell u_cm_h1 (.a(commit_sync[1]),  .y(commit_s1_d));
    hold_buf_cell u_dn_h0 (.a(done_sync[0]),    .y(done_s0_d));
    hold_buf_cell u_dn_h1 (.a(done_sync[1]),    .y(done_s1_d));
    hold_buf_cell u_ex_h0 (.a(ext_sync[0]),     .y(ext_s0_d));
    hold_buf_cell u_ex_h1 (.a(ext_sync[1]),     .y(ext_s1_d));
    hold_buf_cell u_pt_h0 (.a(partial_sync[0]), .y(partial_s0_d));
    hold_buf_cell u_pe_h0 (.a(prog_en_sync[0]), .y(prog_en_s0_d));
    hold_buf_cell u_pe_h1 (.a(prog_en_sync[1]), .y(prog_en_s1_d));

    always @(posedge clk_in or negedge clk_rst_n) begin
        if (!clk_rst_n) begin
            commit_sync    <= 3'b000;
            done_sync      <= 3'b000;
            ext_sync       <= 3'b000;
            ext_filtered_d <= 1'b0;
            ack_tog_clk    <= 1'b0;
            partial_sync   <= 2'b00;
            prog_en_sync   <= 3'b000;
            prog_resync_n  <= 1'b1;
            resync_armed   <= 1'b1;
        end else begin
            commit_sync    <= {commit_s1_d, commit_s0_d, commit_tog_sclk};
            done_sync      <= {done_s1_d, done_s0_d, done_in};
            ext_sync       <= {ext_s1_d, ext_s0_d, ext_wake_in};
            ext_filtered_d <= ext_sync[1] & ext_sync[2];
            partial_sync   <= {partial_s0_d, partial_frame_q};
            prog_en_sync   <= {prog_en_s1_d, prog_en_s0_d, prog_en};

            if (commit_sync[2] ^ commit_sync[1])
                ack_tog_clk <= commit_sync[1];

            // Glitch-immune idle resync: asserts prog_resync_n=0 at edge 3 and
            // releases at edge 4 (hard host resync idle requirement: >= 4 clk_in edges).
            if (!prog_resync_n) begin
                prog_resync_n <= 1'b1;
                resync_armed  <= 1'b0;
            end else if (!partial_sync[1]) begin
                resync_armed  <= 1'b1;
            end else if (resync_armed && partial_sync[1] && !prog_en_sync[1] && !prog_en_sync[2]) begin
                prog_resync_n <= 1'b0;
            end
        end
    end

    wire commit_pulse  = commit_sync[2] ^ commit_sync[1];
    wire done_level    = done_sync[1];
    wire done_rise     = done_sync[1] & ~done_sync[2];
    wire ext_filtered  = ext_sync[1] & ext_sync[2];
    wire ext_wake_rise = ext_filtered & ~ext_filtered_d;

    // -------------------------------------------------------------------------
    // 5. Always-on retention configuration registers
    // -------------------------------------------------------------------------
    reg        cfg_en;
    reg [1:0]  cfg_mode;
    reg        cfg_pol;
    reg [2:0]  cfg_prescale;
    reg [15:0] cfg_period;
    reg [7:0]  cfg_pulse_w;

    localparam [1:0] MODE_PERIODIC  = 2'b00;
    localparam [1:0] MODE_ONESHOT   = 2'b01;
    localparam [1:0] MODE_WATCHDOG  = 2'b10;
    localparam [1:0] MODE_POWERGATE = 2'b11;

    wire cfg_update = commit_pulse & ~cfg_lock;

    // Reset directly by raw rst_n so u_rst_sync bypass has no feedback loop through clk_rst_n
    always @(posedge clk_in or negedge rst_n) begin
        if (!rst_n)
            rst_lock_q <= 1'b0;
        else if (cfg_update && prog_buf[24])
            rst_lock_q <= 1'b1;
    end

    always @(posedge clk_in or negedge clk_rst_n) begin
        if (!clk_rst_n) begin
            cfg_en       <= 1'b0;
            cfg_mode     <= MODE_PERIODIC;
            cfg_pol      <= RESET_POL;
            cfg_prescale <= 3'd0;
            cfg_lock     <= 1'b0;
            cfg_period   <= 16'd1;
            cfg_pulse_w  <= 8'd1;
            lock_err     <= 1'b0;
        end else if (commit_pulse) begin
            if (cfg_lock) begin
                // Flag write attempt rejected by soft LOCK (cleared only by hardware reset)
                lock_err <= 1'b1;
            end else begin
                cfg_en       <= prog_buf[31];
                cfg_mode     <= prog_buf[30:29];
                cfg_pol      <= prog_buf[28];
                cfg_prescale <= prog_buf[27:25];
                cfg_lock     <= prog_buf[24];
                cfg_period   <= prog_buf[23:8];
                cfg_pulse_w  <= prog_buf[7:0];
                lock_err     <= 1'b0;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 6. Always-on prescaler, timer core & registered wake_out
    // -------------------------------------------------------------------------
    reg [14:0] prescale_limit;
    always @(*) begin
        case (cfg_prescale)
            3'd0: prescale_limit = 15'd0;     // /1
            3'd1: prescale_limit = 15'd3;     // /4
            3'd2: prescale_limit = 15'd15;    // /16
            3'd3: prescale_limit = 15'd63;    // /64
            3'd4: prescale_limit = 15'd255;   // /256
            3'd5: prescale_limit = 15'd1023;  // /1024
            3'd6: prescale_limit = 15'd4095;  // /4096
            3'd7: prescale_limit = 15'd32767; // /32768 (1 Hz from 32.768 kHz)
            default: prescale_limit = 15'd0;
        endcase
    end

    wire [15:0] raw_period = (cfg_period  == 16'd0) ? 16'd1 : cfg_period;
    wire [7:0]  raw_pulse  = (cfg_pulse_w == 8'd0)  ? 8'd1  : cfg_pulse_w;

    // Duty-cycle clamp in MODE_PERIODIC: enforce eff_period >= 2 and
    // eff_pulse <= eff_period - 1 so periodic wake_out never latches DC high.
    wire [15:0] eff_period = (cfg_mode == MODE_PERIODIC && raw_period < 16'd2)
                             ? 16'd2 : raw_period;
    wire [7:0]  eff_pulse  = (cfg_mode == MODE_PERIODIC && {8'd0, raw_pulse} >= eff_period)
                             ? (eff_period[7:0] - 8'd1) : raw_pulse;

    localparam [1:0] ST_IDLE  = 2'd0;
    localparam [1:0] ST_COUNT = 2'd1;
    localparam [1:0] ST_WAKE  = 2'd2;
    localparam [1:0] ST_HALT  = 2'd3;

    reg [1:0]  state;
    reg [14:0] prescale_cnt;
    reg [15:0] main_cnt;
    reg [7:0]  pulse_cnt;
    reg        wake_active;
    reg        done_seen_low;   // Qualifies MODE_POWERGATE DONE so stuck-high done_in trips failsafe
    reg        ext_pulse_guard; // Prevents runt pulse on mid-prescaler ext_wake_rise

    wire tick = (prescale_cnt == prescale_limit);
    assign wake_od_en = wake_active;

    reg next_wake_active;
    always @(*) begin
        next_wake_active = wake_active;
        if (cfg_update || !cfg_en) begin
            next_wake_active = 1'b0;
        end else if (cfg_mode == MODE_PERIODIC) begin
            if (ext_wake_rise)
                next_wake_active = 1'b1;
            if (tick) begin
                if (main_cnt == (eff_period - 16'd1))
                    next_wake_active = 1'b1;
                else if (wake_active && !ext_wake_rise && !ext_pulse_guard && (pulse_cnt == (eff_pulse - 8'd1)))
                    next_wake_active = 1'b0;
            end
        end else begin
            case (state)
                ST_IDLE: next_wake_active = 1'b0;
                ST_COUNT: begin
                    if (ext_wake_rise && cfg_mode != MODE_WATCHDOG)
                        next_wake_active = 1'b1;
                    else if (tick && (main_cnt == (eff_period - 16'd1)) && !(cfg_mode == MODE_WATCHDOG && done_rise))
                        next_wake_active = 1'b1;
                end
                ST_WAKE: begin
                    if (cfg_mode == MODE_POWERGATE && done_seen_low && done_level)
                        next_wake_active = 1'b0;
                    else if (tick && (pulse_cnt == (eff_pulse - 8'd1)))
                        next_wake_active = 1'b0;
                end
                ST_HALT: next_wake_active = ext_wake_rise ? 1'b1 : 1'b0;
                default: next_wake_active = 1'b0;
            endcase
        end
    end

    always @(posedge clk_in or negedge clk_rst_n) begin
        if (!clk_rst_n) begin
            state         <= ST_IDLE;
            prescale_cnt  <= 15'd0;
            main_cnt      <= 16'd0;
            pulse_cnt     <= 8'd0;
            wake_active   <= 1'b0;
            wake_out      <= ~RESET_POL;
            wake_src      <= 1'b0;
            failsafe_flag <= 1'b0;
            done_seen_low <= 1'b0;
            ext_pulse_guard <= 1'b0;
        end else if (cfg_update) begin
            prescale_cnt  <= 15'd0;
            main_cnt      <= 16'd0;
            pulse_cnt     <= 8'd0;
            wake_active   <= 1'b0;
            wake_out      <= ~prog_buf[28];
            wake_src      <= 1'b0;
            failsafe_flag <= 1'b0;
            done_seen_low <= 1'b0;
            ext_pulse_guard <= 1'b0;
            state         <= prog_buf[31] ? ST_COUNT : ST_IDLE;
        end else if (!cfg_en) begin
            state         <= ST_IDLE;
            prescale_cnt  <= 15'd0;
            main_cnt      <= 16'd0;
            pulse_cnt     <= 8'd0;
            wake_active   <= 1'b0;
            wake_out      <= ~cfg_pol;
            wake_src      <= 1'b0;
            failsafe_flag <= 1'b0;
            done_seen_low <= 1'b0;
            ext_pulse_guard <= 1'b0;
        end else begin
            wake_active <= next_wake_active;
            wake_out    <= cfg_pol ? next_wake_active : ~next_wake_active;

            if (cfg_mode == MODE_PERIODIC) begin
                if (ext_wake_rise) begin
                    wake_src        <= 1'b1;
                    pulse_cnt       <= 8'd0;
                    ext_pulse_guard <= ~tick;
                end
                if (tick) begin
                    prescale_cnt <= 15'd0;
                    if (main_cnt == (eff_period - 16'd1)) begin
                        main_cnt        <= 16'd0;
                        wake_src        <= 1'b0;
                        pulse_cnt       <= 8'd0;
                        ext_pulse_guard <= 1'b0;
                    end else begin
                        main_cnt <= main_cnt + 16'd1;
                        if (wake_active && !ext_wake_rise) begin
                            if (ext_pulse_guard) begin
                                ext_pulse_guard <= 1'b0;
                            end else if (pulse_cnt == (eff_pulse - 8'd1)) begin
                                pulse_cnt <= 8'd0;
                            end else begin
                                pulse_cnt <= pulse_cnt + 8'd1;
                            end
                        end else if (!ext_wake_rise) begin
                            ext_pulse_guard <= 1'b0;
                        end
                    end
                end else begin
                    prescale_cnt <= prescale_cnt + 15'd1;
                end
            end else begin
                case (state)
                    ST_IDLE: begin
                        prescale_cnt  <= 15'd0;
                        main_cnt      <= 16'd0;
                        pulse_cnt     <= 8'd0;
                        done_seen_low <= 1'b0;
                        state         <= ST_COUNT;
                    end

                    ST_COUNT: begin
                        if (ext_wake_rise && cfg_mode != MODE_WATCHDOG) begin
                            prescale_cnt  <= 15'd0;
                            main_cnt      <= 16'd0;
                            pulse_cnt     <= 8'd0;
                            wake_src      <= 1'b1;
                            done_seen_low <= ~done_level;
                            state         <= ST_WAKE;
                        end else if (cfg_mode == MODE_WATCHDOG && done_rise) begin
                            prescale_cnt <= 15'd0;
                            main_cnt     <= 16'd0;
                        end else if (tick) begin
                            prescale_cnt <= 15'd0;
                            if (main_cnt == (eff_period - 16'd1)) begin
                                main_cnt      <= 16'd0;
                                pulse_cnt     <= 8'd0;
                                wake_src      <= 1'b0;
                                done_seen_low <= ~done_level;
                                state         <= ST_WAKE;
                            end else begin
                                main_cnt <= main_cnt + 16'd1;
                            end
                        end else begin
                            prescale_cnt <= prescale_cnt + 15'd1;
                        end
                    end

                    ST_WAKE: begin
                        if (!done_level)
                            done_seen_low <= 1'b1;

                        if (cfg_mode == MODE_POWERGATE && done_seen_low && done_level) begin
                            prescale_cnt  <= 15'd0;
                            main_cnt      <= 16'd0;
                            pulse_cnt     <= 8'd0;
                            failsafe_flag <= 1'b0;
                            done_seen_low <= 1'b0;
                            state         <= ST_COUNT;
                        end else if (tick) begin
                            prescale_cnt <= 15'd0;
                            if (pulse_cnt == (eff_pulse - 8'd1)) begin
                                pulse_cnt     <= 8'd0;
                                done_seen_low <= 1'b0;
                                if (cfg_mode == MODE_ONESHOT) begin
                                    state <= ST_HALT;
                                end else begin
                                    if (cfg_mode == MODE_POWERGATE)
                                        failsafe_flag <= 1'b1;
                                    state <= ST_COUNT;
                                end
                            end else begin
                                pulse_cnt <= pulse_cnt + 8'd1;
                            end
                        end else begin
                            prescale_cnt <= prescale_cnt + 15'd1;
                        end
                    end

                    ST_HALT: begin
                        if (ext_wake_rise) begin
                            prescale_cnt  <= 15'd0;
                            main_cnt      <= 16'd0;
                            pulse_cnt     <= 8'd0;
                            wake_src      <= 1'b1;
                            done_seen_low <= ~done_level;
                            state         <= ST_WAKE;
                        end
                    end

                    default: begin
                        state <= ST_IDLE;
                    end
                endcase
            end
        end
    end
`ifdef FORMAL
    // Formal safety invariants proved directly on lp_timer_ic_top RTL via Yosys SAT
    always @(*) begin
        if (cfg_mode == MODE_PERIODIC) begin
            assert(eff_period >= 16'd2);
            assert(eff_pulse >= 8'd1);
            assert({8'd0, eff_pulse} < eff_period);
        end
        if (cfg_lock)   assert(dft_en == 1'b0);
        if (rst_lock_q) assert(rst_dft_en == 1'b0);
        assert(wake_od_en == wake_active);
    end

    // Sequential safety invariants, proved by temporal induction over free clk_in/sclk
    // (clk2fflogic model: no assumed clock relationship). Reset state satisfies all of them.
    always @(*) begin
        assert(!(cfg_lock && !rst_lock_q));    // soft lock is always mirrored in the raw-rst_n lock flop
        assert(!(lock_err && !cfg_lock));      // lock_err is only ever raised while locked
        assert(!(wake_active && !cfg_en));     // wake output never active while the timer is disabled
        assert(!(failsafe_flag && !cfg_en));   // failsafe flag never set while the timer is disabled
    end
`endif
endmodule

`default_nettype wire
