# RF2040

[简体中文](README.md) · English

**rf2040** is a 13.56 MHz NFC reader built around the Raspberry Pi RP2040. It uses the RP2040 and external analog circuitry to read, write and emulate cards without a dedicated NFC front-end chip.

![KiCad render of RF2040 1.0.0 with white solder mask, ENIG pads, surface-mount components and a blue RP2040-Zero](hardware/1.0.0/RF2040-1.0.0.png)

It supports ISO 14443-A/B, ISO 15693 and FeliCa. The firmware can read and write NTAG pages and MIFARE Classic blocks. It also supports raw frame exchange with ISO 14443-B cards.

USB serial and UART support a [subset of PN532 commands](firmware/README.md#pn532). A host can poll for cards with `InAutoPoll` and use `InDataExchange` to read or write NTAG pages or exchange APDUs with ISO-DEP cards. In [target mode](firmware/docs/pn532-target.md), `TgInitAsTarget` lets the host answer an external reader as an NFC-A or FeliCa card.

The board can emulate NTAG21x, MIFARE Classic and [FeliCa Lite-S](firmware/docs/felica-lite-s-msc.md) cards from images on its USB drive. It can also [capture NFC-A traffic](firmware/docs/sniff-r10.md).

The optional [Aime, ICCA and Taiko arcade reader protocols](firmware/docs/rf2040.md) are enabled with `-DRF2040_ARCADE=ON`.

## Hardware and assembly

[Gerbers](hardware/1.0.0/jlc/RF2040-1.0.0-gerbers.zip) · [BOM](hardware/1.0.0/jlc/BOM.csv) · [Pick and place](hardware/1.0.0/jlc/position.csv) · [Schematic (A2 PDF)](hardware/1.0.0/RF2040-1.0.0.pdf) · [EasyEDA Pro project](hardware/1.0.0/RF2040-1.0.0.epro2)

The four-turn antenna is on the left of the PCB and the analog front end is on the right. For JLCPCB Economy assembly, order a **headerless RP2040-Zero** separately and solder it to U6.

1. Upload the Gerber ZIP to JLCPCB. Check that the outline is 86 × 54 mm and that the cutout under the USB connector is visible. Use two layers, 1.6 mm FR-4 and 1 oz copper. We recommend **white solder mask** so you can skip the separate reflector under the light guide.
2. Select top-side assembly and upload the BOM and pick-and-place file. **Skip U6.** The BOM lists all 67 parts, but the placement file contains only the 66 SMT parts. JLCPCB's Economy service can't mount the Zero. If you buy from Taobao, even Waveshare's official store is much cheaper.
3. Check the preview with the USB cutout at the top. All four LEDs should face left toward the coil. Fit R37 and leave R28, R32 and J2 empty.
4. When the board arrives, line up the Zero's USB connector with the cutout. Check all three rows of pads before soldering. Leave SJ1 open for USB power.

## Flash the firmware

**C4** was the development name for hardware revision **1.0.0**. Boards marked `C4` or `1.0.0` use the same firmware. It drives GP3 as an output, so keep it off boards that use GP3 for UART input.

You'll need Pico SDK 2.3.1 with its TinyUSB submodule, the Arm GNU toolchain with newlib and libstdc++, CMake, Ninja and Python 3. From the repository root, set the SDK path and build the default r25 firmware.

```sh
export PICO_SDK_PATH=/path/to/pico-sdk
cmake -S firmware -B firmware/build-1.0.0-r25 -G Ninja \
  -DPICO_SDK_PATH="$PICO_SDK_PATH" -DRF2040_APP=ON \
  -DRF2040_CARRIER=1.0.0 -DRF2040_BOARD=ZERO
cmake --build firmware/build-1.0.0-r25
```

The default r25 overclocks the RP2040 to 339 MHz. If your Zero is unstable, add `-DRF2040_SYS_PER_FC=10` to the configure command and use `build-1.0.0-r10` in both commands. This builds r10 at 135.6 MHz. Check stability on each module.

Hold **BOOT** on the Zero while plugging in USB. Once the `RPI-RP2` drive appears, release the button and copy `rf2040.uf2` from your build directory to the drive. The board will reboot.

## Reading tags over USB

Open the USB serial port at 115200 baud with DTR enabled and local echo off. Type `info`, press Enter and look for `carrier=1.0.0` in the reply. Tab completes commands and lists matching options.

Place an NFC-A tag in the middle of the coil and send these commands one line at a time.

```text
reader open
reader poll a
```

A line starting with `card tech=… uid=…` gives you the tag ID. If you get `ok cards=0`, try `reader poll a` again. In automatic mode, the reader tries the opposite receive polarity on the next poll after a miss.

For other cards, replace `a` with `b` for NFC-B, `f` for FeliCa or `v` for ISO 15693. Type `help reader` for page and block reads. Send `reader close` when you're done.

## Card emulation from an image

Copy your NTAG21x image to `ISO14A/NTAG21X.BIN` on the board’s USB drive. Each card occupies 1,024 bytes. Eject the drive in the OS and leave USB power connected.

Send `tag start ntag 0` over USB serial to emulate the first card in the file. Use `tag stop` to stop emulation. For other card types, `help tag` lists file names and record sizes.

[How the LEDs affect reception](firmware/docs/1.0.0-rgb-bench.md) · [Hardware (Chinese)](hardware/1.0.0/README.md) · [Enclosures and soldering jig (Chinese)](mech/README.md) · [Firmware docs (Chinese)](firmware/docs/README.md)

## Licensing

RF2040’s original firmware and tools are licensed under MIT. The circuits, PCB layouts, manufacturing files, mechanical designs and enclosures are covered by CERN-OHL-W-2.0. Original documentation is licensed under CC BY 4.0. Third-party material retains its original licenses. See [LICENSE](LICENSE) for details.
