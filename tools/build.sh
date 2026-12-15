#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Full Quartus compile. Usage: tools/build.sh [pxgen]   (default: the server in fpga/; pxgen: the load generator in fpga/pxgen/)
# The Platform Designer system is rebuilt from <project>_sys.tcl when the .qsys is missing or older.
# Expects the Quartus environment (quartus_sh, qsys-script, qsys-generate on PATH), e.g. from ~/intelFPGA/env.sh.
set -euo pipefail
[ -f "$HOME/intelFPGA/env.sh" ] && . "$HOME/intelFPGA/env.sh"
proj=${1:-pixelflut}
case "$proj" in pixelflut) dir=fpga ;; pxgen) dir=fpga/pxgen ;; *) echo "usage: tools/build.sh [pxgen]" >&2; exit 1 ;; esac
cd "$(dirname "$0")/../$dir"
part=$(grep -oE "DEVICE [A-Z0-9]+" "$proj.qsf" | head -1 | cut -d" " -f2)
sys=${proj}_sys
if [ ! -f "$sys.qsys" ] || [ "$sys.tcl" -nt "$sys.qsys" ]; then
  echo "== regenerating $sys from $sys.tcl"
  rm -rf "$sys" "$sys.qsys"
  qsys-script --script="$sys.tcl" > "$sys.script.log" 2>&1 || { grep -E "Error" "$sys.script.log"; exit 1; }
  qsys-generate "$sys.qsys" --synthesis=VERILOG --part="$part" > "$sys.gen.log" 2>&1 || { grep -E "Error" "$sys.gen.log"; exit 1; }
fi
mkdir -p output_files
start=$(date +%s)
quartus_sh --flow compile "$proj" 2>&1 | tee build.log | grep -E "^(Error|Critical Warning|Info: Quartus Prime (Analysis|Fitter|Assembler|Timing)|Info \(332146\))" || true
echo "build took $(( $(date +%s) - start )) s"
ls -la output_files/*.sof
