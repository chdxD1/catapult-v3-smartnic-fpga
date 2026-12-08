#!/usr/bin/env bash
# Compile and run the iverilog testbenches: sim/run.sh [fwd|edit|repl|mac|chain|hash ...] (default: all). Output .vvp files go to $OUT (default sim/).
cd "$(dirname "$0")/.."; OUT=${OUT:-sim}
declare -A SRC=([fwd]="sim/tb_fwd.v fwd.v tables.v" [edit]="sim/tb_edit.v edit.v tables.v" [mac]="sim/tb_mac.v mac40.v pcs40.v crc32_256.v sim/dcfifo.v" [repl]="sim/tb_repl.v repl.v tables.v" [ff]="sim/tb_ff.v mac40.v pcs40.v crc32_256.v sim/dcfifo.v" [aes]="sim/tb_aes.v aes.v tables.v" [gcm]="sim/tb_gcm.v gcm.v aes.v tables.v" [gcmd]="sim/tb_gcmd.v gcm.v aes.v tables.v"
                [chain]="sim/tb_chain.v fwd.v tables.v edit.v arb.v repl.v mac40.v pcs40.v crc32_256.v sim/dcfifo.v" [hash]="sim/tb_hash.v")
rc=0
for t in ${@:-fwd edit repl ff aes gcm gcmd mac chain hash}; do
  echo "=== $t"
  iverilog -g2012 -DRWCHECK -I . -o $OUT/tb_$t.vvp ${SRC[$t]} 2>&1 | grep -v -i -e warning -e sorry | head -20
  timeout ${TMO:-1800} vvp -N $OUT/tb_$t.vvp 2>&1 | tail -${TAIL:-4} || rc=1
done
exit $rc
