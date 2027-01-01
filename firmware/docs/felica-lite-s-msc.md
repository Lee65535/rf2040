# FeliCa Lite-S on USB storage

The rf2040 M3 application emulates one selected FeliCa Lite-S record at
212 kb/s. USB mass storage holds the images. The USB CDC port selects a
record or stops emulation. Both the default and Aime builds support this.

## Select a record from a terminal

1. Connect the board and open its FAT12 volume, normally named
   `PICO_UDISK`. Copy your [test image](#image-layout) to
   `FeliCa Lite-S/FELICA.BIN`. Back up any existing file first.
   Create the folder if needed. An existing `felica lite-s` folder works too.
2. Eject the volume and leave USB connected. Open the USB serial port
   with DTR enabled. On an idle board, send `tag start felica 0` for
   the first record. For the second record, use `tag start felica 1`.
3. A successful start for the first record replies
   `/tag started type=felica record=0`. Check `tag status` for
   `mode=0x0430 record=0 active=1 busy=0` and `stats tag` for activity.
   Use a separate FeliCa reader to poll system `FFFF` and compare the
   returned IDm and PMm with the first 16 bytes of the image.
4. Closing the terminal leaves the tag active. Send `tag stop` before
   changing records or remounting the volume. This clears Mode and
   TagAddr and discards unsaved changes.

If the terminal reports `/tag eject`, verify `msc status` and eject the
disk on the host. A `/tag busy` response leaves the selection unchanged.
After `/tag pending`, wait for `busy=0` and check `active` before deciding
whether to retry. If the file is missing or the record cannot be loaded,
`/tag failed` may leave Mode set. Use `tag stop` before selecting again.

## Image layout

`FELICA.BIN` contains consecutive **402-byte** rf2040 images in the existing
[M3 slot layout](m3-design.md#card-images). Each record starts at
`402 × record_number`. The first IDm starts at byte zero. Records have no extra headers,
sector padding or trailing partial record. If exporting from an rf2040
4 KiB slot, copy only the first 402 bytes. A FeLeeCa console backup or a
memory dump of its internal card structure requires conversion.

| Relative bytes | Stored contents |
|---|---|
| 0–7 | IDm in wire order |
| 8–15 | PMm in wire order |
| 16–17 | Primary system code, big-endian |
| 18–257 | Fifteen 16-byte blocks `00`–`0E`, through REG |
| 258–401 | Nine 16-byte system blocks `80`–`88` |

The header supplies the IDm, PMm and first system code. The loader uses
bytes 8–15 of block `82` as the ID tail, up to four little-endian service
codes from block `84` and up to four big-endian system codes from block
`85`. An empty service list uses the firmware defaults. The slot layout
omits block `0F` and live authentication state. Export rebuilds system
blocks from the active card, so reserved bytes can change. The firmware
uses the existing protected Lite-S profile with MAC disabled. The image
has plaintext fields for CKV and CK. Use synthetic data and keep secrets
off this USB drive.

## Register interface and persistence

The PN532 register tunnel and I²C expose the same registers. Values are
little-endian.

| Operation | Registers |
|---|---|
| Select a card | Write its zero-based index to TagAddr `0x0006`, then Mode `0x0430` to `0x0004`. A single contiguous write at `0x0004` also works, e.g. `30 04 01 00` for record 1. RFConfig is ignored. |
| Check completion | From a cleared NFCStatus at `0x0010`, wait for BUSY (`0x8000`) to clear. A successful start leaves status zero. |
| Load the disk image into staging | With the same Mode and TagAddr, write `2` to EpWrite `0x0029`. After BUSY clears, read the first 402 bytes of the window at `0x1000`. |
| Save explicitly | With storage unmounted, keep the same TagAddr and write `1` to EpWrite. This exports the running Lite-S card, stops emulation and updates the selected existing record. Without a matching session it writes staging. Check completion before remounting. |
| Stop without saving | Write four zeros at `0x0004` to reset Mode and TagAddr together. A two-byte Mode reset preserves TagAddr. |

Keep a backup before using EpWrite 1. A record can span two noncontiguous 512-byte sectors in
different 4 KiB erase blocks. A completed save preserves neighboring
records, but a power cut can interrupt a data block update or leave part
of the record saved. The metadata journal does not make the entire
record update atomic.

NFCStatus `0x0040` can indicate a missing folder or file, an out-of-range
record, a partial file, a broken cluster chain or an erased (all `FF`)
image at startup. A read-only file allows emulation but refuses explicit
save. File operations never extend the file. Check the exact path and
file size, unmount storage, and retry. Valid older volumes retain their
existing directory layout and README.

## Verify without hardware

From `firmware/`, run `sh tests/host/run.sh`.
Firmware tests `test_fat12`, `test_pers_lookup`, `fwtest_pers_switch`,
`fwtest_store` and `fwtest_usb_msc` cover the directory and file layout,
storage and card behavior. The storage harness simulates power cuts during first boot, including
the journalled directory write before publishing its root entry. The USB
harness models a fragmented three-card file and verifies the whole
volume after a save and reboot. The
personality harness checks polling, reading, a simulated block write and
export through the actual Lite-S card logic. These checks use simulated
USB and RF hardware.
