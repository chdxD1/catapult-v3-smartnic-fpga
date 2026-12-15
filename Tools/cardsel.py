"""Pick one card when several are installed.

CATAPULT_CARD=<n> selects card n from the host's card table (default ~/.config/catapult/cards.conf,
override with CATAPULT_CARDS). One line per card: number, JTAG adapter USB location, then the PCIe ports
directly above the card's endpoint(s):

    # card  jtag  ports
    1       1-2   0000:00:01.1 0000:00:01.2      # e.g. a card in a bifurcated x16 slot (two x8 endpoints)
    2       3-1   0000:02:00.0                   # e.g. a second card behind a switch

Without CATAPULT_CARD the tools work as before as long as only one matching device is present.
"""
import glob, os, sys

HOME = os.path.expanduser("~" + os.environ.get("SUDO_USER", ""))      # under sudo: the calling user's table
CONF = os.environ.get("CATAPULT_CARDS", os.path.join(HOME, ".config/catapult/cards.conf"))


def card_entry(card):
    """(jtag location, [ports]) of card `card` from the card table."""
    try:
        for line in open(CONF):
            f = line.split("#", 1)[0].split()
            if f and f[0] == str(card):
                return f[1], f[2:]
    except OSError:
        sys.exit(f"CATAPULT_CARD={card} set but no card table at {CONF}")
    sys.exit(f"card {card} not listed in {CONF}")


def port_of(dev):
    """PCIe port directly above a /sys/bus/pci/devices/* entry."""
    return os.path.basename(os.path.dirname(os.path.realpath(dev)))


def find(vendor, device, subdevice=None, missing=None):
    hits = []
    for d in sorted(glob.glob("/sys/bus/pci/devices/*")):
        try:
            ids = [int(open(f"{d}/{n}").read(), 16) for n in ("vendor", "device", "subsystem_device")]
        except OSError:
            continue
        if ids[:2] == [vendor, device] and (subdevice is None or ids[2] == subdevice):
            hits.append(d)
    card = os.environ.get("CATAPULT_CARD")
    if card:
        ports = card_entry(card)[1]
        hits = [d for d in hits if port_of(d) in ports]
    if not hits:
        where = f" on card {card}" if card else ""
        sys.exit(missing or f"no PCI device {vendor:04x}:{device:04x}{where} (is the bitstream loaded and the bus rescanned?)")
    if len(hits) > 1:
        sys.exit(f"{len(hits)} devices {vendor:04x}:{device:04x} found ({', '.join(os.path.basename(h) for h in hits)}): "
                 f"set CATAPULT_CARD (card table: {CONF})")
    return hits[0]
