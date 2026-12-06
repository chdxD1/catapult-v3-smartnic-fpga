## Project overview
This repository builds on [tow3rs/catapult-v3-smartnic-re](https://github.com/tow3rs/catapult-v3-smartnic-re), which documents the Microsoft Catapult v3 SmartNICs (pinouts, BOM, datasheets, first Quartus projects). Everything about the board itself is there and is not repeated here.

We work with the PCI Express variant, codename `Longs Peak` (Arria 10 GX, ConnectX-4 Lx, one QSFP+ cage, two x8 PCIe Gen3 interfaces on the edge connector, a third x8 for the NIC on an OCuLink connector). The focus is different from the reference repo: instead of characterising the hardware we try to turn the card into a usable **bump-in-the-wire network function** between the host NIC and the QSFP port, with our own bitstreams, host tools and a small Linux driver.

What this means in practice:
- the FPGA is a PCIe endpoint for control only (no DMA engine); the ConnectX-4 Lx stays the host-facing NIC, so VFs, offloads and the kernel's network stack come for free
- the FPGA sits between the NIC's Ethernet lanes and the QSFP port and forwards frames in both directions
- the target is a **VXLAN EVPN** leaf in the FPGA: the fabric side is the underlay port, the host side carries workload VLANs mapped to VNIs, FRR in a container does BGP EVPN over a punt/inject channel, and the FPGA data plane does classification, MAC/IP lookups, VXLAN encapsulation and decapsulation, policy and mirroring rules

## What works
| piece | project | notes |
|---|---|---|
| LEDs, JTAG flow | `blinky` | load over the on-board FT232H with OpenOCD (no Quartus programmer needed) |
| PCIe endpoint, BAR0 register map | `pcie_leds` | Arria 10 PCIe hard IP (Avalon-MM), Gen3 x4 on the first edge interface |
| Sensors over I2C, die temperature | `telemetry` | TMP411, LM25066, MP2958, retimer and QSFP module over the two I2C buses |
| Configuration flash read-out | `flashdump` | dump of the factory image for safekeeping |
| QSFP: hard 10GBASE-R PCS per lane | `qsfp40` | loopback through the retimer |
| QSFP: soft 40GBASE-R PCS with alignment markers | `qsfp40am` | **40 GbE link with a ConnectX-3 Pro over a passive DAC**, frames decoded |
| NIC lanes: listener and PRBS | `niclisten`, `nicprbs`, `nicprbs50` | lane mapping, polarity and bit error rate against the ConnectX-4 Lx in `mstlink` test mode |
| NIC lanes: the same soft PCS at 12.890625 Gb/s | `qsfp40am` revision `nic40am` | **the ConnectX-4 Lx links up at 50GbE** (`enp…` carrier, frames decoded) |
| Bump-in-the-wire with MAC layer | `bitw` | both PCS back to back, frames reassembled into 256-bit words (`mac40.v`): FCS checked on receive and regenerated on transmit, store-and-forward FIFO, PAUSE terminated per link, honoured (the link's transmitter stalls) and generated from the FIFO level. host ↔ NIC ↔ FPGA ↔ QSFP ↔ second NIC is a transparent L2 wire: ping ~40 µs, 24 Gb/s TCP each way (limited by the second NIC's PCIe slot), zero drops and zero CRC errors with flow control end to end; simulated end to end in `bitw/sim` before every build |
| Punt / inject channel | `bitw` (`fwd.v`) | a gateway MAC and a control VLAN: frames for the control plane get the control tag pushed and are hairpinned to the host NIC (control VF); frames arriving on the control VLAN get it popped and go to the workload VLANs (inner tag) or to the fabric (no inner tag). Everything from the fabric that is not VXLAN to the local VTEP (ARP, BGP, BGP unnumbered over IPv6 link-local, ICMP, LLDP) is punted; 17 Gb/s TCP through either punt path |
| **EVPN forwarding plane** | `bitw` (`fwd.v`, `edit.v`, `tables.v`) | per side a lookup pipeline over host-written tables (VLAN → VRF/L2VNI/SVI, 2-way hashed MAC table per bridge domain, VNI table, VTEP table, IPv4 longest-prefix match as one hash table per prefix length plus a per-VRF default, next-hop table) produces a per-frame descriptor; a frame editor on the transmit side applies it: VLAN tag operations, **VXLAN encapsulation and decapsulation** (UDP 4789, IPv4 header checksum computed in the first word), **routing** with the NIC as anycast gateway (MAC rewrite, TTL, checksum) between local VLANs, into an L3VNI and from an L3VNI (symmetric IRB), VRFs. Traffic to the gateway's own SVI address (e.g. BGP from a workload) is punted. Verified against a Linux VXLAN far side (`Tools/evpn_test.sh`): L2VNI stretch, inter-VLAN routing on the card, L3VNI both ways; 17–21 Gb/s TCP per path |
| **EVPN control plane** | `Tools/evpnd.py`, `Tools/evpn_frr.sh` | FRR (zebra + bgpd, BGP EVPN) runs in the gateway namespace behind the control VLAN and peers with the fabric over the punt/inject channel; the kernel is configured the standard Linux way (one VLAN-unaware bridge per VNI with the anycast gateway SVI, L3VNI bridge in the VRF). `evpnd.py` watches netlink and keeps the card's tables equal to the kernel state: bridges → VLAN/VNI entries, FDB → local and remote MACs, VRF routes and SVI neighbours → routes with next hops resolved through neighbour + FDB (local, L2VNI, L3VNI with the remote router MAC), underlay neighbours → VTEP MACs; only differences are written. Verified with a far FRR leaf and a BGP-speaking workload: type-2, type-3, type-5, symmetric IRB, withdrawals; 12 paths, 8–17 Gb/s TCP |

## Findings that are not in the reference repo
- **The NIC side is Mellanox 50GBASE-KR4 = 40GBASE-R at 12.890625 Gb/s per lane.** `mstconfig` names the firmware "Longs Peak - ConnectX-4 Lx EN 50GE (4X12.89) 1P to FPGA"; it offers only that mode (`PTYS` bit 19), forced, no FEC, no auto-negotiation, no link training. The 40GBASE-R PCS (64b/66b, one scrambler over the four lanes, Clause 82 markers every 16384 blocks) at 12.89 Gb/s makes the NIC declare link up.
- **The NIC transmits nothing until it sees a signal on its own receiver.** With the FPGA lanes silent the port sits in `Polling / ETH_AN_FSM_ABILITY_DETECT` forever; any 12.89 Gb/s signal (even PRBS) wakes its transmitter, a valid PCS stream links.
- **NIC lane n is FPGA lane n** on the pins given in the reference pinout, with one correction: `TX_CH2n` is **A36**, not A38. Serial order is bit 0 of each 64-bit word first; the NIC's PRBS31 is the inverted (ITU) sequence.
- **Quartus refuses 12.89 Gb/s on the N4 speed grade** the card identifies as (`10AX115N4F40E3SG`): the PMA model stops at 12.5 Gb/s. The designs that need it are compiled for `10AX115N2F40E2SG`, the same die one transceiver grade up (the board obviously runs it). Timing models are then one fabric grade optimistic, so keep real slack.
- **Transceiver banks:** NIC lanes and Y6 are bank 1J, QSFP lanes and Y5 bank 1G, PCIe #1 bank 1C. Each NIC `TX_CHn/RX_CHn` pair is one duplex channel.
- **QSFP side with a ConnectX-3 Pro and a passive CR4 cable:** the CX-3 only honours forced 40G without auto-negotiation when it can read the cable's EEPROM; with a badly seated plug it runs Clause 73 pages on lane 0 and never links. Reading that EEPROM from the FPGA over bus 1 can wedge the Avalon I2C master until the module is re-plugged (the NIC's own module I2C is on the same bus).
- **The retimer configuration is volatile.** The DS250DF810 comes up at 25.78 Gb/s after every power cycle; set 10.3125 over I2C (`qsfp40am.py`/`bitw.py --retimer-rate`) before expecting anything on the QSFP side. Channels 0–3 are FPGA → QSFP, 4–7 QSFP → FPGA.
- **Hardware block sync and gearbox of the Enhanced PCS hide everything until lock;** the soft 64:66 gearbox + block synchroniser in fabric was easier to debug and is what all 40G designs use. Any setup miss on the PCIe `coreclkout` domain is a functional bug (BAR reads hang), hence the 128-bit pipelined bridge behind the hard IP and the 100 MHz clock-crossing bridge for the register slaves.
- **Flow control.** The MAC terminates PAUSE per link: quanta received from a partner stall that link's transmitter, the FIFO behind it fills, and the FPGA pauses the other partner from the FIFO level (XOFF above 128 KB, XON below 64 KB). Measured: the second NIC pausing the FPGA translates into the host NIC being paused, no drops anywhere. A detail that cost a build: the FCS must only be appended to the final word of a frame, a non-final word with a short `lb` gets corrupted otherwise.

## Connecting the NIC
The ConnectX-4 Lx's PCIe x8 leaves the card on the OCuLink connector, which is the 8i (80-pin) variant. We bring it to the host with an [OCuLink 8i to 2x OCuLink 4i cable](https://www.amazon.de/dp/B0GSZKGSW6) and an [M.2 NVMe to OCuLink 4i host adapter](https://www.amazon.de/dp/B0BMPZDBWD) in an M.2 slot: the NIC then links at Gen3 x4, which is plenty for control traffic and the tests here. The NIC's SR-IOV VF BARs are large; enable above-4G decoding in the BIOS before using VFs.

## Layout
- `Projects/` one directory per bitstream: Verilog top level, `*_sys.tcl` (Platform Designer system as a script, with the register map in its header), `.qsf` pins, `.sdc`. `bitw/` also has the reusable PCS (`pcs40.v`) and MAC (`mac40.v`) modules, the forwarding engine (`fwd.v`, table layouts in its header), the frame editor (`edit.v`), the generated CRC and hash networks (`gen/`) and iverilog testbenches (`sim/`: byte-exact references for the editor, directed cases for the forwarding engine, a loaded end-to-end chain).
- `Tools/` host side: build and JTAG programming scripts, one Python tool per bitstream, the EVPN control-plane daemon, the end-to-end traffic tests. See `Tools/README.md`.
- `Driver/` a small kernel module that binds to our endpoint (PCI `1172:ca7a`, subsystem ID = bitstream), exposes the Avalon I2C masters as `/dev/i2c-N` and the temperatures as hwmon, so `sensors` and `i2cdetect` just work.

## Build and program
Quartus Prime Standard 25.1 (the Arria 10 GX 1150 needs a licence). `Tools/build.sh <project> [revision]` regenerates the Platform Designer system from the `.tcl` when it changed and compiles; `Tools/program.sh <sof>` converts to SVF, removes the PCIe device, loads over JTAG with the system OpenOCD and rescans the bus. The designs contain an internal power-on reset for the PCIe hard IP, so no reboot is needed between loads. Compile times are 6 to 25 minutes depending on the project.

## TODO
- MAC and neighbour activity feedback from the card (local MAC entries and SVI neighbours never age while the hardware forwards the traffic), hardware MAC learning
- BUM by ingress replication (today one flood VTEP per VLAN), IPv6 routing (the editor already handles the hop limit), hardware ARP/ND responder for the anycast gateway, punt rate limiting
- real control VF (SR-IOV) instead of the PF subinterfaces used in the tests
- policy routing and mirroring rules
- second PCIe interface and the DDR4 channels

## External resources
- [tow3rs/catapult-v3-smartnic-re](https://github.com/tow3rs/catapult-v3-smartnic-re) – the hardware documentation this work stands on
- Intel Arria 10 Transceiver PHY User Guide, Avalon-MM PCIe Hard IP User Guide
- NVIDIA mstflint (`mstconfig`, `mstlink`, `mstreg`) for everything on the ConnectX side

## Disclaimer
Hobby project, no affiliation with Microsoft, Intel/Altera or NVIDIA/Mellanox. Everything here was found by poking at the hardware; use at your own risk.
