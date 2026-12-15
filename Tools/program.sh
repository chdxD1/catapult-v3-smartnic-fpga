#!/usr/bin/env bash
# Load a SOF into the Arria 10 over the on-board FT232H (volatile; flash untouched).
# Usage: [CATAPULT_CARD=n] tools/program.sh blinky/output_files/blinky.sof
# With several cards, CATAPULT_CARD picks one from the host's card table (see tools/cardsel.py): only that card's
# JTAG adapter is used and only the PCIe devices below its ports are removed and rescanned.
# Steps: SOF -> SVF (quartus_cpf), detach the PCIe device so the host does not touch a vanishing
# endpoint, play the SVF with OpenOCD, rescan PCIe.
set -euo pipefail
. "$HOME/intelFPGA/env.sh"
sof=$1
svf=${sof%.sof}.svf
# Every FPGA endpoint goes away during reconfiguration: the factory shell shows two x8 devices
# (1414:b204 + 1414:b205, root ports 00:03.1/00:03.2), our designs one (1172:ca7a). PCIDEV overrides.
khz=${JTAG_KHZ:-6000}
conf=${CATAPULT_CARDS:-$HOME/.config/catapult/cards.conf}
card=${CATAPULT_CARD:-}
ocd_loc=()
ports=""
if [ -n "$card" ]; then
  line=$(sed 's/#.*//' "$conf" 2>/dev/null | awk -v c="$card" '$1 == c')
  [ -n "$line" ] || { echo "card $card not in $conf" >&2; exit 1; }
  jtag=$(echo "$line" | awk '{print $2}'); ports=$(echo "$line" | awk '{$1 = $2 = ""; print}' | xargs)
  ocd_loc=(-c "adapter usb location $jtag")
  echo "== card $card: JTAG at usb $jtag, PCIe ports $ports"
elif [ "$(lsusb -d 0403:6014 | wc -l)" -gt 1 ]; then
  echo "several JTAG adapters (0403:6014): set CATAPULT_CARD (card table $conf)" >&2; exit 1
fi
under_ports() {   # PCI devices (from stdin) whose parent port is one of $ports; all of them without a card
  while read -r d; do
    [ -n "$d" ] || continue
    if [ -z "$ports" ] || [[ " $ports " == *" $(basename "$(dirname "$(readlink -f /sys/bus/pci/devices/$d)")") "* ]]; then echo "$d"; fi
  done
}
pcidevs=${PCIDEV:-$( (lspci -D -d 1414: | cut -d" " -f1; lspci -D -d 1172: | cut -d" " -f1) | under_ports)}

[ -f "$sof" ] || { echo "no such file: $sof" >&2; exit 1; }
if [ ! -f "$svf" ] || [ "$sof" -nt "$svf" ]; then
  echo "== converting $sof -> $svf (JTAG VCCIO 1.8 V)"
  quartus_cpf -c -q 12.0MHz -g 1.8 -n p "$sof" "$svf"
fi

# quiesce users of the endpoint first: the fan service polls hwmon and the catapult driver owns the BAR; removing the
# device under them is suspected to have frozen the host once
sudo systemctl stop catapult-fan 2>/dev/null || true
if [ -n "$card" ]; then
  # only this card: detach its devices from their drivers, the other card keeps its driver
  for pcidev in $pcidevs; do
    [ -e "/sys/bus/pci/devices/$pcidev/driver" ] && echo "$pcidev" | sudo tee "/sys/bus/pci/devices/$pcidev/driver/unbind" >/dev/null
  done
else
  sudo rmmod catapult 2>/dev/null || true
fi
for pcidev in $pcidevs; do
  if [ -e "/sys/bus/pci/devices/$pcidev" ]; then
    echo "== removing $pcidev from the PCI bus"
    echo 1 | sudo tee "/sys/bus/pci/devices/$pcidev/remove" >/dev/null
  fi
done

echo "== programming over JTAG at ${khz} kHz"
"${OPENOCD:-/usr/bin/openocd}" -c "adapter driver ftdi" -c "ftdi vid_pid 0x0403 0x6014" "${ocd_loc[@]}" -c "ftdi channel 0" \
        -c "ftdi layout_init 0x0008 0x000b" -c "transport select jtag" -c "adapter speed $khz" \
        -c "jtag newtap arria10 tap -irlen 10 -expected-id 0x02e060dd" \
        -c init -c "svf -tap arria10.tap -quiet -progress $svf" -c shutdown 2>&1 | grep -vE "^\s*$"

# Bring the new endpoint back without a reboot. The root port (e.g. 00:03.1) must
# already exist, i.e. the BIOS saw a card at POST (warm reboot once after a cold power-on).
ids=${PCIIDS:-1172:ca7a}
rootport=${ROOTPORT:-${ports%% *}}
rootport=${rootport:-0000:00:03.1}
found() { lspci -D -d "$ids" | cut -d" " -f1 | under_ports | grep -q .; }
sleep 2
echo "== rescanning PCI"
echo 1 | sudo tee /sys/bus/pci/rescan >/dev/null; sleep 1
if ! found && [ -e "/sys/bus/pci/devices/$rootport" ]; then
  echo "== not found: retrain link on $rootport and rescan"
  lc=$(sudo setpci -s "$rootport" CAP_EXP+10.w); sudo setpci -s "$rootport" CAP_EXP+10.w=$(printf %04x $((0x$lc | 0x20))); sleep 1
  echo 1 | sudo tee "/sys/bus/pci/devices/$rootport/rescan" >/dev/null; sleep 1
fi
if ! found && [ -e "/sys/bus/pci/devices/$rootport" ]; then
  echo "== not found: secondary bus reset on $rootport and rescan"
  bc=$(sudo setpci -s "$rootport" BRIDGE_CONTROL); sudo setpci -s "$rootport" BRIDGE_CONTROL=$(printf %04x $((0x$bc | 0x40))); sleep 0.1
  sudo setpci -s "$rootport" BRIDGE_CONTROL=$bc; sleep 1
  echo 1 | sudo tee "/sys/bus/pci/devices/$rootport/rescan" >/dev/null; sleep 1
fi
if ! found && [ -e "/sys/bus/pci/devices/$rootport" ]; then
  echo "== not found: remove $rootport and rescan the whole bus"
  echo 1 | sudo tee "/sys/bus/pci/devices/$rootport/remove" >/dev/null; sleep 1
  echo 1 | sudo tee /sys/bus/pci/rescan >/dev/null; sleep 2
fi
if found; then
  for d in $(lspci -D -d "$ids" | cut -d" " -f1 | under_ports); do lspci -nn -s "$d"; done
  for d in $(lspci -D -d "$ids" | cut -d" " -f1 | under_ports); do echo 1 | sudo tee "/sys/bus/pci/devices/$d/enable" >/dev/null 2>&1 || true; done  # memory decoding on when no driver bound (busy = catapult.ko already did it)
  sudo modprobe catapult 2>/dev/null || true
  for d in $(lspci -D -d "$ids" | cut -d" " -f1 | under_ports); do echo "$d" | sudo tee /sys/bus/pci/drivers_probe >/dev/null; done
  sudo systemctl start catapult-fan 2>/dev/null || true
else echo "(no $ids device; if $rootport is missing the BIOS never saw the card: warm reboot)"; fi
