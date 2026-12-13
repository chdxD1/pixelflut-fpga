#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Compile and run the iverilog testbenches: sim/run.sh [px|tx|fbwr|canvas|tcp|chain ...]
# Default: all but canvas (20 minutes); chain takes two minutes.
cd "$(dirname "$0")/.."; B=.
declare -A SRC=([px]="sim/tb_px.v pxrx.v" [tx]="sim/tb_tx.v pxtx.v $B/sim/dcfifo.v" [fbwr]="sim/tb_fbwr.v fbwr.v $B/sim/dcfifo.v" [canvas]="sim/tb_canvas.v canvas.v $B/sim/dcfifo.v sim/altsyncram.v" [tcp]="sim/tb_tcp.v tcpeng.v"
                [chain]="sim/tb_chain.v pxcore.v pxrx.v pxtx.v tcpeng.v fbwr.v canvas.v $B/mac40.v $B/pcs40.v $B/arb.v $B/crc32_256.v $B/sim/dcfifo.v sim/altsyncram.v")
rc=0
for t in ${@:-px tx fbwr tcp chain}; do
  echo "=== $t"
  [ $t = tcp ] && python3 sim/tcp_gen.py gen sim/tcp_in.txt
  [ $t = chain ] && python3 sim/tcp_gen.py chaingen sim/chain_in.txt
  iverilog -g2012 -DRWCHECK -I . -o sim/tb_$t.vvp ${SRC[$t]} 2>&1 | grep -v -i -e warning -e sorry | head -20
  timeout ${TMO:-1800} vvp -N sim/tb_$t.vvp 2>&1 | grep -v '\$finish' | tail -${TAIL:-4} || rc=1
  [ $t = tcp ] && { python3 sim/tcp_gen.py check sim/tcp_out.txt | tail -5 || rc=1; }
  [ $t = chain ] && { python3 sim/tcp_gen.py chaincheck sim/chain_out.txt | tail -8 || rc=1; }
done
exit $rc
