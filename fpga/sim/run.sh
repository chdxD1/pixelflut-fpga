#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Compile and run the iverilog testbenches: sim/run.sh [px|tx|pxin3|clog|tcp|stress|perf|mac|chain ...]
# Default: all; clog takes a few minutes, mac about ten, chain about an hour. stress = tb_tcp with random lines in random segments,
# perf = tb_tcp with one connection of full pixel-only segments (clocks per frame word). mac = tx_mac -> PCS -> rx_mac
# loopback with per-lane skew: random frames and PAUSE, then 20000 minimum frames back to back (several minutes).
cd "$(dirname "$0")/.."
declare -A SRC=([px]="sim/tb_px.v pxrx.v" [tx]="sim/tb_tx.v pxtx.v sim/dcfifo.v" [pxin3]="sim/tb_pxin3.v pxin.v sim/dcfifo.v" [clog]="sim/tb_clog.v canvas_log.v pxlib.v sim/ddr_model.v sim/dcfifo.v" [tcp]="sim/tb_tcp.v tcpeng.v tcpslow.v pxline.v pxlib.v"
                [mac]="sim/tb_mac.v mac40.v pcs40.v crc32_256.v sim/dcfifo.v"
                [chain]="sim/tb_chain.v pxcore.v pxin.v pxrx.v pxtx.v tcpeng.v tcpslow.v pxline.v pxlib.v canvas_log.v mac40.v pcs40.v arb.v crc32_256.v sim/ddr_model.v sim/dcfifo.v")
declare -A DEF=([mac]="-DNFR=20000 -DSK0=0 -DSK1=17 -DSK2=104 -DSK3=133")
rc=0
for t in ${@:-px tx pxin3 clog tcp stress perf mac chain}; do
  echo "=== $t"
  [ $t = tcp ] && python3 sim/tcp_gen.py gen sim/tcp_in.txt
  [ $t = stress ] && python3 sim/tcp_gen.py stressgen sim/tcp_in.txt
  [ $t = perf ] && python3 sim/tcp_gen.py perfgen sim/tcp_in.txt
  [ $t = chain ] && python3 sim/tcp_gen.py chaingen sim/chain_in.txt
  s=$t; [ $t = stress ] || [ $t = perf ] && s=tcp
  iverilog -g2012 -DRWCHECK ${DEF[$t]} -I . -o sim/tb_$t.vvp ${SRC[$s]} 2>&1 | grep -v -i -e warning -e sorry | head -20
  timeout ${TMO:-5400} vvp -N sim/tb_$t.vvp 2>&1 | grep -v '\$finish' | tail -${TAIL:-4} || rc=1
  [ $t = tcp ] && { python3 sim/tcp_gen.py check sim/tcp_out.txt | tail -5 || rc=1; }
  [ $t = stress ] && { python3 sim/tcp_gen.py stresscheck sim/tcp_out.txt | tail -5 || rc=1; }
  [ $t = perf ] && { python3 sim/tcp_gen.py perfcheck sim/tcp_out.txt | tail -5 || rc=1; }
  [ $t = chain ] && { python3 sim/tcp_gen.py chaincheck sim/chain_out.txt | tail -8 || rc=1; }
done
exit $rc
