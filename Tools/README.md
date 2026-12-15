# Tools

Run on the host that has the card in a PCIe slot and the on-board FT232H on USB.

| tool | purpose |
|---|---|
| `build.sh <project> [revision]` | regenerate the Platform Designer system from `<project>_sys.tcl` if needed, then `quartus_sh --flow compile` |
| `program.sh <sof>` | SOF -> SVF, quiesce the driver, remove the PCIe device, load over JTAG with OpenOCD, rescan |
| `killbuild.sh` | stop a running compile |
| `pcie_regs.py` | BAR0 register access without a driver (`pcie_leds`) |
| `ddr4.py` | DDR4 status, recalibration, pattern test, self-test, random-write benchmark, peek/poke (`ddr4`) |
| `telemetry.py` | I2C bus 2 sensors (TMP411, LM25066, MP2958), bus 1 retimer/QSFP, die temperature (`telemetry`) |
| `qsfp40.py` | hard 10GBASE-R PCS test on the QSFP lanes (`qsfp40`) |
| `qsfp40am.py` | soft 40GBASE-R PCS: locks, markers, captures, software PCS decode; retimer rate (`qsfp40am`, `nic40am`) |
| `nic_listen.py` | raw lane listener on the NIC-facing lanes (`niclisten`) |
| `nic_prbs.py` | PRBS exchange with the ConnectX-4 Lx in mstlink test mode (`nicprbs`, `nicprbs50`) |
| `bitw.py` | `bitw` status per side (links, MAC, forwarding, editor, FIFOs), knobs, captures, retimer, and the lookup tables (`--vtep/--vlan/--vni/--mac/--nh/--route/--default/--flood`, `--load topo.json`, `--tables-clear`, `--activity`, `--learn`, `--resp`, `--punt-limit`) |
| `bitw_test.sh` | end-to-end traffic test: the second NIC in a network namespace, ping / iperf3 through the card |
| `evpnd.py` | EVPN control-plane daemon: runs in the gateway namespace next to FRR, mirrors the kernel state (bridges, FDB, neighbours, VRF routes) into the card's tables via netlink events; `--once`, `--dry-run`, `-v` |
| `evpn_frr.sh` | the full thing: FRR instances for the gateway, a far leaf (Linux VXLAN) and a BGP-speaking workload, each in its namespace (bind-mounted `/etc/frr` and `/run/frr` per instance), `evpnd.py` as a transient systemd unit; `setup`, `ping`, `iperf`, `bgp`, `log`, `status`, `clean`, `all` |
| `aesgcm.py` | AES-256 key schedule and GHASH key powers for the ESP engines (pure Python, checked against the generator's reference) |
| `sriov.sh` | SR-IOV control VF: `fw` (firmware SR-IOV settings via mstconfig), `setup` (one VF, e-switch in switchdev mode, flower rules with VLAN pop/push), `status`, `clean`; `evpn_frr.sh` uses the VF as control interface when it exists |
| `evpn_test.sh` | EVPN topology in namespaces: two workload VLANs and the gateway behind the control VLAN on the host NIC, a Linux VXLAN L2VNI and L3VNI on the far NIC; `setup`, `ping`, `iperf`, `status`, `clean`, `all` |
| `flash_dump.py`, `eeprom_dump.py` | configuration flash and board EEPROM readers (`flashdump`, `telemetry`) |
| `u22_sweep.py` | experiment with the U22 level shifter GPIOs (`telemetry`) |
| `cardsel.py` | card selection for hosts with several cards (`CATAPULT_CARD`), used by the other tools |

With more than one card in the host, `CATAPULT_CARD=<n>` selects a card for `program.sh` and the Python tools (`cardsel.py`). The card table lives on the host, not in the repo: `~/.config/catapult/cards.conf` (of the calling user also under sudo; `CATAPULT_CARDS` overrides the path), one line per card with its number, the USB location of its FT232H (`lsusb -t`, as `bus-port`) and the PCIe ports directly above its endpoints:

```
# card  jtag  ports
1       1-2   0000:00:01.1 0000:00:01.2
2       3-1   0000:02:00.0
```

`program.sh` then uses only that card's JTAG adapter and removes and rescans only the devices below its ports; with two FT232H and no `CATAPULT_CARD` it refuses to guess. The Python tools pick the matching `1172:ca7a` device and stop if several match without a selection.

All Python tools map BAR0 through sysfs and need root; `evpnd.py` additionally needs `python3-pyroute2`, `evpn_frr.sh` the `frr` package. The Quartus environment is expected in `~/intelFPGA/env.sh`.
