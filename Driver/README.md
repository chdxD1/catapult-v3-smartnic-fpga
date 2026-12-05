# catapult kernel module

Binds to the card (PCI 1172:ca7a) when one of our bitstreams with a known PCI subsystem ID is loaded and exposes:

- the Avalon I2C master(s) as `/dev/i2c-N` adapters (telemetry: bus 2 sensors + bus 1 retimer/QSFP; qsfp40/qsfp40am: bus 1),
- a `tmp411` (lm90 driver) client at 0x4c on bus 2 so `sensors` shows the board and FPGA diode temperatures,
- the Arria 10 temperature sensing diode as hwmon `catapult_fpga`.

Build on the host: `make` (needs linux-headers), `sudo insmod catapult.ko`, `i2cdetect -l`, `sensors`.
`tools/program.sh` removes the PCI device before reprogramming, so the driver unbinds/rebinds with every load.
Userspace mmap of BAR0 keeps working alongside; just do not drive an I2C core from both sides at once.
