# SPDX-License-Identifier: MIT
derive_pll_clocks -create_base_clocks
create_clock -period 10 [get_ports clk_u59]
create_clock -period 10 [get_ports clk_pcie1]
create_clock -period 1.5515 [get_ports clk_y5]
set_false_path -to [get_ports {leds[*]}]
set_false_path -from [get_ports {pcie1_perstn modprsl sda_ch1 scl_ch1 sda_ch2 scl_ch2}]
set_false_path -to [get_ports {sda_ch1 scl_ch1 sda_ch2 scl_ch2}]
# single-group statements: each clock asynchronous to everything else
set_clock_groups -asynchronous -group [get_clocks clk_u59]
set_clock_groups -asynchronous -group [get_clocks clk_y5]
foreach p {phyq} { foreach i {0 1 2 3} { set_clock_groups -asynchronous -group [get_clocks "u_sys|$p|g_xcvr_native_insts\[$i\]|*"] } }
# every clock of the DDR4 interface (reference, VCO, PHY and user clocks) forms one group: the canvas crosses to the
# other domains in dual-clock FIFOs and with toggle synchronisers
set_clock_groups -asynchronous -group [get_clocks {u_sys|emif*}]
set_false_path -to [get_registers {*sync_*}]
set_false_path -to [get_registers {*pio_lstat*}]
set_false_path -from [get_registers {por_cnt[19]}]
# the soft TX PCS runs on tx_clkout of channel 0 and feeds all four channels' tx_coreclkin (same ATX PLL)
# received-PAUSE quanta cross from a lane's rx clock to the same channel's tx clock behind a toggle synchroniser;
# both clocks sit in one clock group (same channel), so cut the data path explicitly
set_false_path -from [get_registers {*rxpz_hold*}]
# fw_fifo: the aligned flag of the writing side (rx clock) goes through a 2-flop synchronizer in the read clock domain
set_false_path -to [get_registers {*fw_fifo:*|arst_rs[0]}]
# the FIFO clear (aligned of the writing side, or its read-clock copy) is asynchronous by design: it is asserted at once and
# released when both pointers are zero and no request can occur for many cycles (frames only come after alignment)
set_false_path -from [get_registers {*pcs_rx_align:*|aligned}] -to [get_registers {*fw_fifo:*}]
set_false_path -from [get_registers {*fw_fifo:*|arst_rs[1]}]
# the pixel and reply-request FIFOs written in the receive clock are cleared like fw_fifo (aligned is asynchronous to their read clocks)
set_false_path -from [get_registers {*pcs_rx_align:*|aligned}] -to [get_registers {*px_in:*}]
set_false_path -from [get_registers {*pcs_rx_align:*|aligned}] -to [get_registers {*pxtx:*}]
