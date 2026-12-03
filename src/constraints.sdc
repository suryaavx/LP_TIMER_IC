# Hardened Dual-Clock STA Constraints for Tiny Tapeout Top Wrapper tt_um_lp_timer_ic (v1, Sky130)

# 1. Always-on 32.768 kHz timer clock on Tiny Tapeout clk port
create_clock -name clk_in -period 30517.58 [get_ports clk]
set_clock_uncertainty -setup 2.0  [get_clocks clk_in]
set_clock_uncertainty -hold  0.25 [get_clocks clk_in]
set_clock_transition  0.5         [get_clocks clk_in]

# 2. Async 10 MHz serial programming clock on ui_in[1]
create_clock -name sclk -period 100.0 [get_ports {ui_in[1]}]
set_clock_uncertainty -setup 0.5  [get_clocks sclk]
set_clock_uncertainty -hold  0.25 [get_clocks sclk]
set_clock_transition  0.2         [get_clocks sclk]

set_clock_gating_check -setup 0.5 -hold 0.25 [get_clocks sclk]

# 3. Asynchronous CDC skew bounds (25 ns max)
set_max_delay -ignore_clock_latency -from [all_registers -clock sclk]   -to [all_registers -clock clk_in] 25.0
set_max_delay -ignore_clock_latency -from [all_registers -clock clk_in] -to [all_registers -clock sclk]   25.0
set_false_path -hold -from [get_clocks sclk]   -to [get_clocks clk_in]
set_false_path -hold -from [get_clocks clk_in] -to [get_clocks sclk]

# 4. I/O timing budgets mapped to Tiny Tapeout pinout
set_input_delay  -clock sclk   -max 20.0 [get_ports {ui_in[0] ui_in[2]}]
set_input_delay  -clock sclk   -min  2.0 [get_ports {ui_in[0] ui_in[2]}]
set_input_delay  -clock clk_in -max 50.0 [get_ports {rst_n ui_in[3] ui_in[4] ui_in[5]}]
set_input_delay  -clock clk_in -min  2.0 [get_ports {rst_n ui_in[3] ui_in[4] ui_in[5]}]

set_output_delay -clock clk_in -max 50.0 [get_ports {uo_out[0] uo_out[1] uo_out[3] uo_out[4] uo_out[6] uo_out[7]}]
set_output_delay -clock clk_in -min  0.0 [get_ports {uo_out[0] uo_out[1] uo_out[3] uo_out[4] uo_out[6] uo_out[7]}]
set_output_delay -clock sclk   -max 20.0 [get_ports {uo_out[2] uo_out[5]}]
set_output_delay -clock sclk   -min  0.0 [get_ports {uo_out[2] uo_out[5]}]

# 5. Async external inputs & status outputs
set_false_path -from [get_ports {rst_n ui_in[3] ui_in[4] ui_in[5]}]
set_false_path -from [get_ports {ui_in[0]}] -to [get_clocks clk_in]
set_false_path -from [get_clocks sclk]      -to [get_ports {uo_out[4]}]

# 6. Signoff DRC limits & output load
set_max_transition  0.75 [current_design]
set_max_capacitance 0.15 [current_design]
set_max_fanout      10   [current_design]
set_load 0.05 [all_outputs]

# 7. Unused inputs and tied-low bidirectional IOs (eliminates OpenSTA unconstrained-port warnings)
set_false_path -from [get_ports {ena ui_in[6] ui_in[7] uio_in[*]}]
set_false_path -to   [get_ports {uio_out[*] uio_oe[*]}]
