# ==============================================================================
# Synthesis Automation TCL Script
# Design: fft_controller_top
# ==============================================================================

set DESIGN_NAME "fft_controller_top"

set_app_var target_library "slow_leakage_1v08.db"
set_app_var link_library "* slow_leakage_1v08.db dw_foundation.sldb"

analyze -format verilog {
    ../rtl/fp_math/fp_adder.v
    ../rtl/fp_math/fp_multiplier.v
    ../rtl/fp_math/fp_complex_mult.v
    ../rtl/butterfly/radix4_butterfly.v
    ../rtl/memory/twiddle_rom.v
    ../rtl/memory/fft_sram_bank.v
    ../rtl/addressing/bit_reversal.v
    ../rtl/top/fft_controller_top.v
}

elaborate $DESIGN_NAME
current_design $DESIGN_NAME
link
check_design > reports/check_design.rpt

read_sdc fft_timing.sdc

compile_ultra -gate_clock

report_timing -delay_type max -max_paths 10 > reports/timing_report.txt
report_area -hierarchy > reports/area_report.txt
report_power -hierarchy > reports/power_report.txt
report_qor > reports/qor_report.txt

write -format verilog -hierarchy -output netlist/fft_controller_top_netlist.v
write_sdc netlist/fft_controller_top_synthesized.sdc
exit
