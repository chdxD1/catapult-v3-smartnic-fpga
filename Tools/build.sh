#!/usr/bin/env bash
# Full Quartus compile of a project directory. Usage: tools/build.sh <project> [revision]
# If the project has <name>_sys.tcl (Platform Designer script) and the .qsys is missing or older,
# the system is rebuilt from the script and generated first.
set -euo pipefail
. "$HOME/intelFPGA/env.sh"
proj=$1; rev=${2:-$1}
cd "$(dirname "$0")/../$proj"
# revision-specific Platform Designer variant: nic40am -> qsfp40am.variant = nic (see qsfp40am_sys.tcl)
case "$rev" in nic40am) echo nic > "$proj.variant" ;; qsfp40am) echo qsfp > "$proj.variant" ;; esac
part=$(grep -oE "DEVICE [A-Z0-9]+" "$rev.qsf" | head -1 | cut -d" " -f2)
for tcl in *_sys.tcl; do
  [ -f "$tcl" ] || continue
  sys=${tcl%.tcl}
  newer=0; for f in "$tcl" *.variant *.rate *.mode; do [ -f "$f" ] && [ "$f" -nt "$sys.qsys" ] && newer=1; done
  if [ ! -f "$sys.qsys" ] || [ "$newer" = 1 ]; then
    echo "== regenerating $sys from $tcl"
    rm -rf "$sys" "$sys.qsys"
    qsys-script --script="$tcl" > "$sys.script.log" 2>&1 || { grep -E "Error" "$sys.script.log"; exit 1; }
    qsys-generate "$sys.qsys" --synthesis=VERILOG --part="$part" > "$sys.gen.log" 2>&1 || { grep -E "Error" "$sys.gen.log"; exit 1; }
    grep -E "Error|Warning" "$sys.gen.log" | grep -viE "simulation|hrdrstctl" || true
  fi
done
mkdir -p output_files
start=$(date +%s)
quartus_sh --flow compile "$rev" 2>&1 | tee build.log | grep -E "^(Error|Critical Warning|Info: Quartus Prime (Analysis|Fitter|Assembler|Timing)|Info \(332146\))" || true
echo "build took $(( $(date +%s) - start )) s"
ls -la output_files/*.sof
