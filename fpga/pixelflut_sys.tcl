# SPDX-License-Identifier: MIT
# Platform Designer system for pixelflut: PCIe Gen3 x4 endpoint (1172:ca7a, subsystem 0020, BAR0 256 KB) with the
# TXS port exported (bus-master writes into the host framebuffer, 64-bit addresses), one 4-channel Native PHY
# (phyq = QSFP lanes at 10.3125 Gb/s, ATX PLL on Y5), sensors as bitw. Register map (32-bit registers, 16-byte stride):
#   0x0000 leds  0x0010 magic  0x0020 uptime  0x0030 scratch  0x0040 sysid (0xCA7A0020)  0x0050 pcie status ([31:30] = 11: canvas on the
#          card, in DDR4; [29] DDR4 calibrated, [28] DDR4 calibration failed, [27:24] register map revision = 1)
#   0x0180 pio_temp (TSD)  0x0200 i2c1 (bus 1 retimer/QSFP)  0x0300 i2c (bus 2 sensors)
#   pixelflut configuration (written by tools/pixelflut.py):
#   0x0500 pxctl   [0] ARP/ND responder  [1] pixelflut-v6  [2] pingxelflut  [3] TCP  [4] framebuffer writer
#                  [5] pixels only for the pixel prefix  [6] answer NDP for every address of the pixel prefix (on-link
#                  mode; off = the prefix is routed to the card's address)  [8] clear the pixelflut counters (toggle)
#                  [9] clear the canvas on the card (toggle)
#   0x0510 MAC low 32 bits   0x0520 MAC high 16 bits   0x0530 IPv4 address (10.0.0.1 = 0x0A000001)
#   0x0540 width (reset 1920)   0x0550 height (reset 1080; width x height at most 2073600)   0x0560 TCP port (reset 1234)   0x0570 prefix length (reset 64)
#   0x0580..0x05B0 IPv6 address, most significant word first   0x0740..0x0770 pixel prefix, most significant word first
#   0x05C0 chunk address low   0x05D0 chunk address high   0x05E0 chunk set {[8] table valid, [4] toggle = write, [2:0] chunk}:
#          bus address of one of the eight 1 MiB chunks of the host framebuffer (written by the pxfpga driver); the
#          framebuffer writer only runs while [8] is set
#   0x05F0 test pixel generator {[16] 0 = scattered / 1 = rows in order, [8:0] pixels per 256 receive-clock cycles;
#          0 = off, 256 = 161 M pixels/s}: measures the PCIe write capacity (needs the QSFP link up for its clock)
#   counters:
#   0x0600 pixelflut-v6 pixels  0x0610 pingxelflut pixels  0x0620 ARP requests answered  0x0630 solicitations answered
#   0x0640 IPv6 frames seen  0x0650 other frames seen  0x0660 replies sent  0x0670 reply requests dropped (FIFO full)
#   0x0680 / 0x0690 pixels dropped at a full pixel FIFO, connectionless / TCP (always 0: the TCP engine waits)   0x06A0 / 0x06B0 pixels outside the canvas
#   0x06C0 PCIe write bursts  0x06D0 pixels taken into the canvas logs  0x06E0 scan-out passes over the canvas
#   0x0780 pixels dropped because their region's log was full (register map revision 1)
#   0x06F0 TCP connections opened  0x0700 TCP pixels  0x0710 TCP payload bytes parsed
#   0x0720 TCP reply frames queued  0x0730 TCP reply frames dropped
#   QSFP side at 0x800 (same layout as the first registers of a bitw side):
#     +0x000 lctl: [3:0] TX polarity invert per lane, [7:4] rx_set_locktoref, [11:8] rx_set_locktodata, [14] transceiver
#            reset, [16] no alignment markers, [17] clear counters toggle,
#            [21:18] serial loopback per lane, [26] RX header swap, [31:28] RX polarity invert
#     +0x010 lstat: [3:0] lockedtoref, [7:4] lockedtodata, [11:8] block lock, [15:12] rx_ready,
#            [27:24] tx_ready, [28] pll_locked, [29] pll_cal_busy, [30] lanes aligned, [31] QSFP ModPrsL
#     +0x020..050 rx_clkout Hz per lane, +0x060..090 markers [27:0] + last lane id [31:28], +0x0A0..0D0 bad headers,
#     +0x0E0..110 blocks, +0x120 {lanemap[31:24], alignment losses[23:0]}, +0x130 marker groups,
#     +0x140 rx_mac frames, +0x150 rx CRC errors, +0x160 rx MAC-control frames dropped, +0x170 rx runts,
#     +0x180 TCP receive FIFO frames in, +0x190 drops, +0x1A0 level (words), +0x1B0 frames out,
#     +0x1C0 tx_mac frames sent, +0x1D0 PAUSE frames sent, +0x1E0 groups sent by pcs_tx, +0x1F0 tx_mac debug
package require -exact qsys 25.1
create_system pixelflut_sys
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
set_instance_parameter_value hip subsystem_device_id_hwtcl 32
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
          pio_pxctl Output 32 0 0x500  pio_maclo Output 32 0 0x510  pio_machi Output 32 0 0x520  pio_ip4 Output 32 0 0x530
          pio_width Output 32 1920 0x540  pio_height Output 32 1080 0x550  pio_port Output 32 1234 0x560  pio_plen Output 32 64 0x570
          pio_ip6a Output 32 0 0x580  pio_ip6b Output 32 0 0x590  pio_ip6c Output 32 0 0x5A0  pio_ip6d Output 32 0 0x5B0
          pio_dmalo Output 32 0 0x5C0  pio_dmahi Output 32 0 0x5D0  pio_dmaset Output 32 0 0x5E0  pio_tgen Output 32 0 0x5F0
          pio_pfxa Output 32 0 0x740  pio_pfxb Output 32 0 0x750  pio_pfxc Output 32 0 0x760  pio_pfxd Output 32 0 0x770
          pio_ldrop Input 32 0 0x780}
set off 0x600
foreach r {pxv6 pxping arp nd rxv6 rxoth txrep rqdrop adrop bdrop aoob boob bursts pixels fbdbg tcpsyn tcppx tcpbytes ttin ttdrop} {
    lappend pios pio_$r Input 32 0 [format 0x%03x $off]
    incr off 16
}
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
set_instance_parameter_value sysid id 3396993056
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

# DDR4 canvas (canvas_log.v): the top-side channel, 5 x SK hynix H5AN4G6NAFR-UHC (4 Gbit x16: 15 row, 10 column, 2 bank, 1 bank group bits), 72 DQ
# wired (9 byte lanes). Hard controller, quarter rate, DDR4-2133 timing at
# 1066.667 MHz from the 266.667 MHz oscillator Y4; parameters as in the ddr4 project (tested reference
# project tow3rs/catapult-v3-smartnic-re, Projects/DDR4): no ECC, so the Avalon-MM port carries all 72 data lines
# (8 x 72 = 576 bits per word). Nothing inside this system connects to it: all its interfaces are exported.
foreach e {emif} {
    add_instance $e altera_emif
    set_instance_parameter_value $e PROTOCOL_ENUM {PROTOCOL_DDR4}
    set_instance_parameter_value $e SHORT_QSYS_INTERFACE_NAMES 1
    set_instance_parameter_value $e PHY_DDR4_CONFIG_ENUM {CONFIG_PHY_AND_HARD_CTRL}
    set_instance_parameter_value $e PHY_DDR4_MEM_CLK_FREQ_MHZ 1066.667
    set_instance_parameter_value $e PHY_DDR4_DEFAULT_REF_CLK_FREQ 0
    set_instance_parameter_value $e PHY_DDR4_USER_REF_CLK_FREQ_MHZ 266.667
    set_instance_parameter_value $e PHY_DDR4_RATE_ENUM {RATE_QUARTER}
    set_instance_parameter_value $e MEM_DDR4_FORMAT_ENUM {MEM_FORMAT_DISCRETE}
    set_instance_parameter_value $e MEM_DDR4_DQ_WIDTH 72
    set_instance_parameter_value $e MEM_DDR4_DQ_PER_DQS 8
    set_instance_parameter_value $e MEM_DDR4_DISCRETE_CS_WIDTH 1
    set_instance_parameter_value $e MEM_DDR4_ROW_ADDR_WIDTH 15
    set_instance_parameter_value $e MEM_DDR4_COL_ADDR_WIDTH 10
    set_instance_parameter_value $e MEM_DDR4_BANK_ADDR_WIDTH 2
    set_instance_parameter_value $e MEM_DDR4_BANK_GROUP_WIDTH 1
    set_instance_parameter_value $e MEM_DDR4_DM_EN 1
    set_instance_parameter_value $e MEM_DDR4_READ_DBI 1
    set_instance_parameter_value $e MEM_DDR4_ALERT_PAR_EN 1
    set_instance_parameter_value $e MEM_DDR4_SPEEDBIN_ENUM {DDR4_SPEEDBIN_2133}
    set_instance_parameter_value $e MEM_DDR4_TCL 15
    set_instance_parameter_value $e MEM_DDR4_WTCL 12
    set_instance_parameter_value $e MEM_DDR4_TDQSCK_PS 180
    set_instance_parameter_value $e MEM_DDR4_TDVWP_UI 0.69
    set_instance_parameter_value $e MEM_DDR4_TFAW_NS 30.0
    set_instance_parameter_value $e MEM_DDR4_TRAS_NS 33.0
    set_instance_parameter_value $e MEM_DDR4_TRCD_NS 14.06
    set_instance_parameter_value $e MEM_DDR4_TRP_NS 14.06
    set_instance_parameter_value $e MEM_DDR4_TRRD_L_CYC 7
    set_instance_parameter_value $e MEM_DDR4_TRRD_S_CYC 6
    set_instance_parameter_value $e MEM_DDR4_TWLH_PS 125.0
    set_instance_parameter_value $e MEM_DDR4_TWLS_PS 125.0
    set_instance_parameter_value $e MEM_DDR4_TWTR_L_CYC 8
    set_instance_parameter_value $e CTRL_DDR4_ECC_EN 0
    set_instance_parameter_value $e DIAG_DDR4_EXPORT_SEQ_AVALON_SLAVE {CAL_DEBUG_EXPORT_MODE_DISABLED}
    set_instance_parameter_value $e DIAG_DDR4_EX_DESIGN_ISSP_EN 0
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
# the scan-out (canvas_pcie in canvas_log.v) lives outside this system: it needs the TXS slave and the application clock
export_if txs hip.txs {avalon slave}
export_if coreclk cclk.out_clk {clock source}
foreach {n dir w rv b} $pios { export_if [string range $n 4 end] $n.external_connection {conduit end} }
export_if i2c1 i2c1.i2c_serial {conduit end}
export_if i2c i2c.i2c_serial {conduit end}
export_if tsd_ctl tsd.corectl {conduit end}
export_if tsd_eoc tsd.eoc {conduit end}
export_if tsd_rst tsd.reset {conduit end}
export_if tsd_temp tsd.tempout {conduit end}
export_if ddr_ref emif.pll_ref_clk {clock sink}
export_if ddr_grst emif.global_reset_n {reset sink}
export_if ddr_mem emif.mem {conduit end}
export_if ddr_oct emif.oct {conduit end}
export_if ddr_cal emif.status {conduit end}
export_if ddr_uclk emif.emif_usr_clk {clock source}
export_if ddr_urst emif.emif_usr_reset_n {reset source}
export_if ddr_amm emif.ctrl_amm_0 {avalon slave}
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
save_system pixelflut_sys.qsys
