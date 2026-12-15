# SPDX-License-Identifier: MIT
# Platform Designer system for pxgen (Pixelflut traffic generator): PCIe Gen3 x4 endpoint (1172:ca7a, subsystem 0021,
# BAR0 256 KB), one 4-channel Native PHY (phyq = QSFP lanes at 10.3125 Gb/s, ATX PLL on Y5), sensors as pixelflut.
# Register map (32-bit registers, 16-byte stride):
#   0x0000 leds  0x0010 magic  0x0020 uptime  0x0030 scratch  0x0040 sysid (0xCA7A0021)  0x0050 pcie status
#   0x0180 pio_temp (TSD)  0x0200 i2c1 (bus 1 retimer/QSFP)  0x0300 i2c (bus 2 sensors)
#   generator configuration (static while running; written by tools/pxgen.py):
#   0x0500 gctl  [0] run  [1] TCP text (0 = pixelflut-v6)  [2] column order  [3] continuous passes
#                [4] SYN for every connection (toggle, while not running)  [8] clear the generator counters (toggle)
#   0x0510 / 0x0520 destination MAC low 32 / high 16   0x0530 / 0x0540 source MAC low 32 / high 16
#   0x0550 source IPv4  0x0560 destination IPv4  0x0570 {source port of connection 0 [31:16], destination port [15:0]}
#   0x0580 / 0x0590 pixelflut-v6 prefix (upper 64 bits of the destination), most significant word first
#   0x05A0..0x05D0 source IPv6, most significant word first
#   0x05E0 region origin {y0, x0}  0x05F0 region size {h, w}  0x0600 origin in BCD {y0, x0} (four digits each)
#   0x0610 TCP connections (1..64)  0x0620 idle cycles after every frame  0x0630 colour seed [23:0]
#   0x0640 initial sequence number of connection 0 (connection c: + c << 24)
#   counters (TX clock, cleared with gctl[8]): 0x0700 frames  0x0710 pixels  0x0720 passes  0x0730 stall cycles
#   0x0740 cycles while running  0x0750 {busy [31], pass number [7:0]}
#   QSFP side at 0x800: the layout of pixelflut_sys (the TCP receive FIFO registers read 0)
package require -exact qsys 25.1
create_system pxgen_sys
set_project_property DEVICE_FAMILY "Arria 10"
set_project_property DEVICE 10AX115N2F40E2SG
set_project_property HIDE_FROM_IP_CATALOG true

add_instance hip altera_pcie_a10_hip
set_instance_parameter_value hip interface_type_hwtcl {Avalon-MM}
set_instance_parameter_value hip wrala_hwtcl 2
set_instance_parameter_value hip enable_hip_status_for_avmm_hwtcl 1
set_instance_parameter_value hip port_type_hwtcl {Native endpoint}
set_instance_parameter_value hip pcie_spec_version_hwtcl {3.0}
set_instance_parameter_value hip pll_refclk_freq_hwtcl {100 MHz}
set_instance_parameter_value hip vendor_id_hwtcl 4466
set_instance_parameter_value hip device_id_hwtcl 51834
set_instance_parameter_value hip revision_id_hwtcl 1
set_instance_parameter_value hip subsystem_vendor_id_hwtcl 4466
set_instance_parameter_value hip subsystem_device_id_hwtcl 33
set_instance_parameter_value hip class_code_hwtcl 16711680
set_instance_parameter_value hip bar0_type_hwtcl {32-bit non-prefetchable memory}
set_instance_parameter_value hip bar0_address_width_hwtcl 18
set_instance_parameter_value hip bar2_type_hwtcl {Disabled}
set_instance_parameter_value hip msi_multi_message_capable_hwtcl 1
set_instance_parameter_value hip cg_impl_cra_av_slave_port_hwtcl 0
set_instance_parameter_value hip avmm_addr_width_hwtcl 64
set_instance_parameter_value hip user_txs_addr_width_hwtcl 64
set_instance_parameter_value hip maximum_payload_size_hwtcl 256
set_instance_parameter_value hip enable_example_design_qii_hwtcl 0
set_instance_parameter_value hip enable_example_design_sim_hwtcl 0
set_instance_parameter_value hip enable_example_design_synth_hwtcl 0
set_instance_parameter_value hip enable_example_design_tb_hwtcl 0


add_instance front altera_avalon_mm_bridge
set_instance_parameter_value front DATA_WIDTH 128
set_instance_parameter_value front ADDRESS_WIDTH 18
set_instance_parameter_value front USE_AUTO_ADDRESS_WIDTH 0
set_instance_parameter_value front MAX_BURST_SIZE 1
set_instance_parameter_value front MAX_PENDING_RESPONSES 4
set_instance_parameter_value front PIPELINE_COMMAND 1
set_instance_parameter_value front PIPELINE_RESPONSE 1
add_instance bridge altera_avalon_mm_clock_crossing_bridge
set_instance_parameter_value bridge DATA_WIDTH 32
set_instance_parameter_value bridge ADDRESS_WIDTH 12
set_instance_parameter_value bridge USE_AUTO_ADDRESS_WIDTH 0
set_instance_parameter_value bridge MAX_BURST_SIZE 1
set_instance_parameter_value bridge COMMAND_FIFO_DEPTH 4
set_instance_parameter_value bridge RESPONSE_FIFO_DEPTH 4
set_instance_parameter_value bridge MASTER_SYNC_DEPTH 2
set_instance_parameter_value bridge SLAVE_SYNC_DEPTH 2
add_instance slow_clk clock_source
set_instance_parameter_value slow_clk clockFrequency 100000000
set_instance_parameter_value slow_clk resetSynchronousEdges {DEASSERT}

# PIOs: {name dir width reset base}
set pios {pio_leds Output 9 85 0x000  pio_magic Input 32 0 0x010  pio_uptime Input 32 0 0x020  pio_scratch Output 32 0 0x030
          pio_status Input 32 0 0x050  pio_temp Input 32 0 0x180
          pio_gctl Output 32 0 0x500  pio_dmaclo Output 32 0 0x510  pio_dmachi Output 32 0 0x520  pio_smaclo Output 32 0 0x530  pio_smachi Output 32 0 0x540
          pio_sip4 Output 32 0 0x550  pio_dip4 Output 32 0 0x560  pio_ports Output 32 0 0x570  pio_pfxa Output 32 0 0x580  pio_pfxb Output 32 0 0x590
          pio_sip6a Output 32 0 0x5A0  pio_sip6b Output 32 0 0x5B0  pio_sip6c Output 32 0 0x5C0  pio_sip6d Output 32 0 0x5D0
          pio_origin Output 32 0 0x5E0  pio_size Output 32 0 0x5F0  pio_originb Output 32 0 0x600  pio_nconn Output 32 1 0x610
          pio_gap Output 32 0 0x620  pio_seed Output 32 0 0x630  pio_isn Output 32 0 0x640
          pio_gframes Input 32 0 0x700  pio_gpixels Input 32 0 0x710  pio_gpasses Input 32 0 0x720  pio_gstall Input 32 0 0x730
          pio_gcycles Input 32 0 0x740  pio_gstat Input 32 0 0x750}
set sidebase(q) 0x800
set sideregs {lctl lstat freq0 freq1 freq2 freq3 am0 am1 am2 am3 bad0 bad1 bad2 bad3 blk0 blk1 blk2 blk3 align amg rxf rxcrc rxctrl rxshort fin fdrop flvl fout txf txpz txg txdbg}
foreach s {q} {
    set off 0
    foreach r $sideregs {
        set dir [expr {[string equal $r "lctl"] ? "Output" : "Input"}]
        lappend pios pio_$s$r $dir 32 0 [format 0x%03x [expr {$sidebase($s) + $off}]]
        incr off 16
    }
}
foreach {n dir w rv b} $pios {
    add_instance $n altera_avalon_pio
    set_instance_parameter_value $n direction $dir
    set_instance_parameter_value $n width $w
    set_instance_parameter_value $n resetValue $rv
}
add_instance sysid altera_avalon_sysid_qsys
set_instance_parameter_value sysid id 3396993057
add_instance i2c1 altera_avalon_i2c
set_instance_parameter_value i2c1 FIFO_DEPTH 16
add_instance i2c altera_avalon_i2c
set_instance_parameter_value i2c FIFO_DEPTH 16
add_instance tsd altera_temp_sense
# transceivers: the QSFP lanes at 10.3125 Gb/s, one ATX PLL and one reset controller
foreach {p rate volt} {q 10312.5 0} {
    add_instance pll$p altera_xcvr_atx_pll_a10
    set_instance_parameter_value pll$p set_output_clock_frequency [expr {$rate / 2.0}]
    set_instance_parameter_value pll$p set_auto_reference_clock_frequency 644.53125
    set_instance_parameter_value pll$p enable_pld_atx_cal_busy_port 1
    add_instance phy$p altera_xcvr_native_a10
    set_instance_parameter_value phy$p protocol_mode basic_enh
    set_instance_parameter_value phy$p duplex_mode duplex
    set_instance_parameter_value phy$p channels 4
    set_instance_parameter_value phy$p set_data_rate $rate
    set_instance_parameter_value phy$p set_cdr_refclk_freq 644.53125
    set_instance_parameter_value phy$p rx_ppm_detect_threshold 1000
    set_instance_parameter_value phy$p enable_simple_interface 0
    set_instance_parameter_value phy$p enh_pcs_pma_width 64
    set_instance_parameter_value phy$p enh_pld_pcs_width 64
    set_instance_parameter_value phy$p enh_tx_64b66b_enable 0
    set_instance_parameter_value phy$p enh_rx_64b66b_enable 0
    set_instance_parameter_value phy$p enh_tx_scram_enable 0
    set_instance_parameter_value phy$p enh_rx_descram_enable 0
    set_instance_parameter_value phy$p enh_rx_blksync_enable 0
    set_instance_parameter_value phy$p enh_txfifo_mode {Phase compensation}
    set_instance_parameter_value phy$p enh_rxfifo_mode {Phase compensation}
    set_instance_parameter_value phy$p enable_port_rx_enh_data_valid 1
    set_instance_parameter_value phy$p enable_port_rx_is_lockedtodata 1
    set_instance_parameter_value phy$p enable_port_rx_is_lockedtoref 1
    set_instance_parameter_value phy$p enable_ports_rx_manual_cdr_mode 1
    set_instance_parameter_value phy$p enable_port_rx_seriallpbken 1
    if {$volt} { set_instance_parameter_value phy$p anlg_voltage 1_1V }
    add_instance rst$p altera_xcvr_reset_control
    set_instance_parameter_value rst$p CHANNELS 4
    set_instance_parameter_value rst$p RX_ENABLE 1
    set_instance_parameter_value rst$p TX_ENABLE 1
    set_instance_parameter_value rst$p TX_PLL_ENABLE 1
    set_instance_parameter_value rst$p RX_PER_CHANNEL 1
    set_instance_parameter_value rst$p TX_PER_CHANNEL 1
    set_instance_parameter_value rst$p SYS_CLK_IN_MHZ 100
    set_instance_parameter_value rst$p gui_rx_auto_reset 1
    set_instance_parameter_value rst$p gui_pll_cal_busy 1
    foreach i {0 1 2 3} { add_connection pll$p.tx_serial_clk phy$p.tx_serial_clk0_ch$i }
}

# clocks / resets / fabric
add_instance cclk altera_clock_bridge
add_connection hip.coreclkout_hip cclk.in_clk
add_connection hip.coreclkout_hip front.clk
add_connection hip.app_nreset_status front.reset
add_connection hip.rxm_bar0 front.s0
set_connection_parameter_value hip.rxm_bar0/front.s0 baseAddress 0x00000
add_connection hip.coreclkout_hip bridge.s0_clk
add_connection hip.app_nreset_status bridge.s0_reset
add_connection slow_clk.clk bridge.m0_clk
add_connection slow_clk.clk_reset bridge.m0_reset
add_connection front.m0 bridge.s0
set_connection_parameter_value front.m0/bridge.s0 baseAddress 0x00000
set slaves {sysid}
foreach {n dir w rv b} $pios { lappend slaves $n }
foreach m $slaves {
    add_connection slow_clk.clk $m.clk
    add_connection slow_clk.clk_reset $m.reset
}
add_connection slow_clk.clk i2c1.clock
add_connection slow_clk.clk_reset i2c1.reset_sink
add_connection slow_clk.clk i2c.clock
add_connection slow_clk.clk_reset i2c.reset_sink
foreach {n dir w rv b} $pios {
    add_connection bridge.m0 $n.s1
    set_connection_parameter_value bridge.m0/$n.s1 baseAddress $b
}
add_connection bridge.m0 sysid.control_slave
set_connection_parameter_value bridge.m0/sysid.control_slave baseAddress 0x00040
add_connection bridge.m0 i2c1.csr
set_connection_parameter_value bridge.m0/i2c1.csr baseAddress 0x00200
add_connection bridge.m0 i2c.csr
set_connection_parameter_value bridge.m0/i2c.csr baseAddress 0x00300

proc export_if {name src type} { eval add_interface $name $type; set_interface_property $name EXPORT_OF $src }
export_if pcie_refclk hip.refclk {clock sink}
export_if slow_clk slow_clk.clk_in {clock sink}
export_if slow_reset slow_clk.clk_in_reset {reset sink}
export_if pcie_npor hip.npor {conduit end}
export_if pcie_serial hip.hip_serial {conduit end}
export_if pcie_ctrl hip.hip_ctrl {conduit end}
export_if pcie_status hip.hip_status {conduit end}
export_if pcie_speed hip.currentspeed {conduit end}
# TXS and the application clock stay exported (tied off in pxgen.v): the hard IP is configured as in pixelflut
export_if txs hip.txs {avalon slave}
export_if coreclk cclk.out_clk {clock source}
foreach {n dir w rv b} $pios { export_if [string range $n 4 end] $n.external_connection {conduit end} }
export_if i2c1 i2c1.i2c_serial {conduit end}
export_if i2c i2c.i2c_serial {conduit end}
export_if tsd_ctl tsd.corectl {conduit end}
export_if tsd_eoc tsd.eoc {conduit end}
export_if tsd_rst tsd.reset {conduit end}
export_if tsd_temp tsd.tempout {conduit end}
foreach inst {phyq pllq rstq} {
    foreach i [get_instance_interfaces $inst] {
        if {[string match "pll*" $inst] && [string equal $i "tx_serial_clk"]} continue
        if {[string match "phy*" $inst] && [string match "tx_serial_clk0_*" $i]} continue
        switch [get_instance_interface_property $inst $i CLASS_NAME] {
            clock_sink   { set t {clock sink} }
            clock_source { set t {clock source} }
            reset_sink   { set t {reset sink} }
            default      { set t {conduit end} }
        }
        export_if ${inst}_$i $inst.$i $t
    }
}
save_system pxgen_sys.qsys
