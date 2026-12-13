#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Full Quartus compile of fpga/. Usage: tools/build.sh
# The Platform Designer system is rebuilt from pixelflut_sys.tcl when the .qsys is missing or older.
# Expects the Quartus environment (quartus_sh, qsys-script, qsys-generate on PATH), e.g. from ~/intelFPGA/env.sh.
set -euo pipefail
[ -f "$HOME/intelFPGA/env.sh" ] && . "$HOME/intelFPGA/env.sh"
cd "$(dirname "$0")/../fpga"
part=$(grep -oE "DEVICE [A-Z0-9]+" pixelflut.qsf | head -1 | cut -d" " -f2)
sys=pixelflut_sys
if [ ! -f "$sys.qsys" ] || [ "$sys.tcl" -nt "$sys.qsys" ]; then
  echo "== regenerating $sys from $sys.tcl"
  rm -rf "$sys" "$sys.qsys"
  qsys-script --script="$sys.tcl" > "$sys.script.log" 2>&1 || { grep -E "Error" "$sys.script.log"; exit 1; }
  qsys-generate "$sys.qsys" --synthesis=VERILOG --part="$part" > "$sys.gen.log" 2>&1 || { grep -E "Error" "$sys.gen.log"; exit 1; }
fi
mkdir -p output_files
start=$(date +%s)
quartus_sh --flow compile pixelflut 2>&1 | tee build.log | grep -E "^(Error|Critical Warning|Info: Quartus Prime (Analysis|Fitter|Assembler|Timing)|Info \(332146\))" || true
echo "build took $(( $(date +%s) - start )) s"
ls -la output_files/*.sof
