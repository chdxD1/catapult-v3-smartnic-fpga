# Tools

Run on the host that has the card in a PCIe slot and the on-board FT232H on USB.

| tool | purpose |
|---|---|
| `build.sh <project> [revision]` | regenerate the Platform Designer system from `<project>_sys.tcl` if needed, then `quartus_sh --flow compile` |
| `program.sh <sof>` | SOF -> SVF, quiesce the driver, remove the PCIe device, load over JTAG with OpenOCD, rescan |
| `killbuild.sh` | stop a running compile |
| `pcie_regs.py` | BAR0 register access without a driver (`pcie_leds`) |
| `telemetry.py` | I2C bus 2 sensors (TMP411, LM25066, MP2958), bus 1 retimer/QSFP, die temperature (`telemetry`) |
| `qsfp40.py` | hard 10GBASE-R PCS test on the QSFP lanes (`qsfp40`) |
| `qsfp40am.py` | soft 40GBASE-R PCS: locks, markers, captures, software PCS decode; retimer rate (`qsfp40am`, `nic40am`) |
| `nic_listen.py` | raw lane listener on the NIC-facing lanes (`niclisten`) |
| `nic_prbs.py` | PRBS exchange with the ConnectX-4 Lx in mstlink test mode (`nicprbs`, `nicprbs50`) |
| `bitw.py` | bump-in-the-wire status per side, knobs, captures, retimer (`bitw`) |
| `bitw_test.sh` | end-to-end traffic test: the second NIC in a network namespace, ping / iperf3 through the card |
| `vlan_test.sh` | VLAN table scenarios (pass, drop, swap, pop/push, untagged) with VLAN subinterfaces on both ends |
| `flash_dump.py`, `eeprom_dump.py` | configuration flash and board EEPROM readers (`flashdump`, `telemetry`) |
| `u22_sweep.py` | experiment with the U22 level shifter GPIOs (`telemetry`) |

All Python tools map BAR0 through sysfs and need root. The Quartus environment is expected in `~/intelFPGA/env.sh`.
