#!/usr/bin/env bash
# Simulate pxgen_core and check its frames against check.py. Usage: fpga/pxgen/sim/run.sh  (STALL=0: tx_mac never stalls)
set -e
cd "$(dirname "$0")"
t() {   # name mode order x0 y0 w h nconn cycles [cont]
    iverilog -g2012 -DMODE=$2 -DORDER=$3 -DX0=$4 -DY0=$5 -DW=$6 -DH=$7 -DX0B=$(printf %04d $4) -DY0B=$(printf %04d $5) -DNC=$8 -DCYCLES=$9 -DCONT=${10:-0} -DSTALL=${STALL:-1} \
        -o tb_$1.vvp tb_gen.v ../gen.v ../../pxlib.v
    vvp -n tb_$1.vvp | grep -v "^VCD"
    python3 check.py $([ $2 = 1 ] && echo tcp || echo v6) $3 $4 $5 $6 $7 $8
}
t v6rows   0 0 1915 1078 16 4 1 2000
t v6cols   0 1 7 9 3 5 1 600
t v6cont   0 0 0 0 5 3 1 800 1
t tcprows  1 0 1912 1072 16 16 3 6000
t tcpcols  1 1 1995 992 9 16 5 6000
t tcpcont  1 0 0 0 24 6 4 30000 1
