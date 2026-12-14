#!/usr/bin/env bash
# Compile and run the iverilog testbench of ddrtest: sim/run.sh
cd "$(dirname "$0")/.."
iverilog -g2012 -o sim/tb_ddrtest.vvp sim/tb_ddrtest.v ddrtest.v 2>&1 | grep -v -i -e warning -e sorry | head -20
vvp -N sim/tb_ddrtest.vvp | grep -v '\$finish' | tail -12
