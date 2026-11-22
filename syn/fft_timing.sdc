# ==============================================================================
# Synopsys Design Constraints (SDC)
# Target: 2048-Point Radix-4 Floating-Point FFT Accelerator ASIC Core
# Process Technology: TSMC 65nm LP / SkyWater 130nm High-Density Standard Cells
# Operating Conditions: Fast-Fast (0.99V, 0C) / Slow-Slow (0.81V, 125C)
# Target Frequency: 250.00 MHz (Clock Period = 4.000 ns)
# ==============================================================================

create_clock -name clk -period 4.000 [get_ports clk]

# Clock Uncertainty, Jitter & Duty Cycle Distortion
set_clock_uncertainty -setup 0.150 [get_clocks clk]
set_clock_uncertainty -hold 0.040 [get_clocks clk]
set_clock_transition 0.080 [get_clocks clk]

# AXI4-Stream Interface Constraints
set_input_delay -clock clk -max 1.000 [get_ports {s_axis_tvalid s_axis_tdata s_axis_tlast cfg_start cfg_inverse cfg_size m_axis_tready}]
set_input_delay -clock clk -min 0.200 [get_ports {s_axis_tvalid s_axis_tdata s_axis_tlast cfg_start cfg_inverse cfg_size m_axis_tready}]

set_output_delay -clock clk -max 1.000 [get_ports {s_axis_tready m_axis_tvalid m_axis_tdata m_axis_tlast status_busy status_done}]
set_output_delay -clock clk -min 0.150 [get_ports {s_axis_tready m_axis_tvalid m_axis_tdata m_axis_tlast status_busy status_done}]

# Drive Strength & Capacitive Load Constraints
set_driving_cell -lib_cell INVX4 [all_inputs]
set_load -pin_load 0.030 [all_outputs]

# Timing Exceptions
set_false_path -from [get_ports rst_n]
