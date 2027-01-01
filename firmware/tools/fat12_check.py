#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Stdlib-only FAT12 image checker for the rf2040 USB drive (docs/m3-design.md §7.2, §12.1:
the fallback when mtools is not installed). Written fresh for rf2040 from the FAT on-disk format.

    fat12_check.py IMAGE [--list] [--extract PATH OUT] [--sectors N] [-q]

Checks (any failure -> exit 1, usage errors -> exit 2):
  BPB     jump byte (EB xx / E9), bytes/sector 512, sectors/cluster a power of two, reserved >= 1,
          FATs 1..2, root entries >= 1, total sectors (16- or 32-bit field) within the image and
          <= --sectors (default 256), media 0xF0 / 0xF8..0xFF, FAT size large enough, data region
          inside the volume, cluster count 1..4084 (FAT12), signature 0x55AA at 510.
  FAT     FAT[0] = 0xF00 | media, FAT[1] >= 0xFF8; all FAT copies identical; no entry 1 / 0xFF0..0xFF6
          (reserved values) on a used cluster.
  tree    every directory reachable from the root; per entry: valid SFN characters, no '.'/'..' outside
          the first two slots of a subdirectory, '.' -> own cluster, '..' -> parent (0 = root);
          volume label only in the root, at most one; no duplicate names (SFN or LFN, case-folded);
          attribute bits sane; file cluster 0 iff size 0.
  LFN     sequence numbers count down from the 0x40-flagged entry to 1, every entry's checksum equals
          the VFAT checksum of the following SFN entry, name terminated by 0x0000 then 0xFFFF padding.
  chains  start in range, end in an EOC, never hit a free / bad / reserved value, no loops, no
          cluster in two chains (cross-link), file chain length == ceil(size / cluster bytes),
          directory chains non-empty.
  lost    no allocated cluster outside every chain.
"""
import argparse
import sys

SFN_OK = set(b"ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789!#$%&'()-@^_`{}~ ") | set(range(0x80, 0x100))
LFN_OFF = (1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30)


def u16(b, o):
    return b[o] | (b[o + 1] << 8)


def u32(b, o):
    return u16(b, o) | (u16(b, o + 2) << 16)


def lfn_checksum(sfn):
    s = 0
    for c in sfn:
        s = ((((s & 1) << 7) | (s >> 1)) + c) & 0xFF
    return s


class Checker:
    def __init__(self, img, max_sectors):
        self.img = img
        self.max_sectors = max_sectors
        self.errors = []
        self.files = {}          # path -> (attr, clus, size, chain)
        self.listing = []

    def err(self, msg):
        self.errors.append(msg)

    # ---- BPB ----
    def bpb(self):
        b = self.img
        if len(b) < 512:
            self.err("image shorter than one sector")
            return False
        if not (b[0] == 0xEB or b[0] == 0xE9):
            self.err("jump byte 0x%02X (want EB or E9)" % b[0])
        self.bps = u16(b, 11)
        self.spc = b[13]
        self.rsvd = u16(b, 14)
        self.nfats = b[16]
        self.root_ents = u16(b, 17)
        tot = u16(b, 19) or u32(b, 32)
        self.media = b[21]
        self.fatsz = u16(b, 22)
        ok = True
        if self.bps != 512:
            self.err("bytes/sector %d (want 512)" % self.bps); ok = False
        if self.spc == 0 or self.spc & (self.spc - 1):
            self.err("sectors/cluster %d not a power of two" % self.spc); ok = False
        if self.rsvd < 1:
            self.err("reserved sectors 0"); ok = False
        if not 1 <= self.nfats <= 2:
            self.err("FAT count %d" % self.nfats); ok = False
        if self.root_ents < 1:
            self.err("root entries 0"); ok = False
        if tot == 0 or tot > self.max_sectors:
            self.err("total sectors %d (volume holds %d)" % (tot, self.max_sectors)); ok = False
        if tot * 512 > len(b):
            self.err("total sectors %d beyond the image (%d bytes)" % (tot, len(b))); ok = False
        if not (self.media == 0xF0 or self.media >= 0xF8):
            self.err("media 0x%02X" % self.media); ok = False
        if self.fatsz < 1:
            self.err("FAT size 0"); ok = False
        if b[510] != 0x55 or b[511] != 0xAA:
            self.err("no 0x55AA signature")
        if not ok:
            return False
        self.total = tot
        self.root_lba = self.rsvd + self.nfats * self.fatsz
        self.root_secs = (self.root_ents * 32 + 511) // 512
        self.data_lba = self.root_lba + self.root_secs
        if self.data_lba >= tot:
            self.err("data region starts at %d, volume has %d sectors" % (self.data_lba, tot))
            return False
        self.nclus = (tot - self.data_lba) // self.spc
        if not 1 <= self.nclus < 4085:
            self.err("cluster count %d is not FAT12" % self.nclus)
            return False
        if self.fatsz * 512 * 2 // 3 < self.nclus + 2:
            self.err("FAT of %d sectors cannot hold %d clusters" % (self.fatsz, self.nclus))
            return False
        self.cbytes = self.spc * 512
        return True

    # ---- FAT ----
    def fat_copy(self, k):
        o = (self.rsvd + k * self.fatsz) * 512
        return self.img[o:o + self.fatsz * 512]

    def fat(self):
        f0 = self.fat_copy(0)
        for k in range(1, self.nfats):
            if self.fat_copy(k) != f0:
                self.err("FAT copy %d differs from copy 0" % k)
        ent = []
        for n in range(self.nclus + 2):
            o = n + n // 2
            v = f0[o] | (f0[o + 1] << 8)
            ent.append((v >> 4) if n & 1 else (v & 0xFFF))
        self.fatv = ent
        if ent[0] != 0xF00 | self.media:
            self.err("FAT[0] = 0x%03X (want 0x%03X)" % (ent[0], 0xF00 | self.media))
        if ent[1] < 0xFF8:
            self.err("FAT[1] = 0x%03X (want >= 0xFF8)" % ent[1])
        self.owner = {}

    def chain(self, start, what):
        """Follow a chain; returns the cluster list (possibly cut at an error)."""
        out = []
        c = start
        seen = set()
        while True:
            if not 2 <= c < self.nclus + 2:
                self.err("%s: cluster %d out of range" % (what, c))
                break
            if c in seen:
                self.err("%s: chain loops at cluster %d" % (what, c))
                break
            seen.add(c)
            if c in self.owner:
                self.err("%s: cluster %d cross-linked with %s" % (what, c, self.owner[c]))
            else:
                self.owner[c] = what
            out.append(c)
            v = self.fatv[c]
            if v >= 0xFF8:
                break
            if v == 0:
                self.err("%s: chain runs into free cluster after %d" % (what, c)); break
            if v == 0xFF7:
                self.err("%s: chain runs into a bad cluster after %d" % (what, c)); break
            if v == 1 or 0xFF0 <= v <= 0xFF6:
                self.err("%s: reserved FAT value 0x%03X at cluster %d" % (what, v, c)); break
            c = v
        return out

    def clus_data(self, chain):
        out = bytearray()
        for c in chain:
            o = (self.data_lba + (c - 2) * self.spc) * 512
            out += self.img[o:o + self.cbytes]
        return bytes(out)

    # ---- directories ----
    def walk(self, raw, path, is_root, self_clus, parent_clus, depth):
        if depth > 32:
            self.err("%s: directory nesting > 32" % path)
            return
        names = set()
        lfn = None          # (expected next seq, checksum, chars dict)
        labels = 0
        nents = len(raw) // 32
        for i in range(nents):
            e = raw[i * 32:(i + 1) * 32]
            if e[0] == 0x00:
                break
            if e[0] == 0xE5:
                lfn = None
                continue
            attr = e[11]
            if attr & 0x3F == 0x0F:
                seq = e[0] & 0x1F
                if e[0] & 0x40:
                    if lfn is not None:
                        self.err("%s: entry %d: new LFN run before the previous one ended" % (path, i))
                    if not 1 <= seq <= 20:
                        self.err("%s: entry %d: LFN sequence %d" % (path, i, seq))
                        lfn = None
                        continue
                    lfn = [seq, e[13], {}, seq]
                elif lfn is None or seq != lfn[0] or e[13] != lfn[1]:
                    self.err("%s: entry %d: LFN entry out of sequence (seq %d)" % (path, i, seq))
                    lfn = None
                    continue
                if u16(e, 26) != 0:
                    self.err("%s: entry %d: LFN cluster field nonzero" % (path, i))
                for k, off in enumerate(LFN_OFF):
                    lfn[2][(seq - 1) * 13 + k] = u16(e, off)
                lfn[0] = seq - 1
                continue
            name = bytes(e[0:11])
            disp_sfn = name.replace(b"\x05", b"\xE5", 1) if name[0] == 0x05 else name
            long_name = None
            if lfn is not None:
                if lfn[0] != 0:
                    self.err("%s: entry %d: LFN run incomplete (missing seq %d)" % (path, i, lfn[0]))
                elif lfn[1] != lfn_checksum(name):
                    self.err("%s: entry %d: LFN checksum 0x%02X, SFN %r has 0x%02X" %
                             (path, i, lfn[1], name, lfn_checksum(name)))
                else:
                    chars = [lfn[2][k] for k in range(lfn[3] * 13)]
                    if 0 in chars:
                        n = chars.index(0)
                        if any(c != 0xFFFF for c in chars[n + 1:]):
                            self.err("%s: entry %d: LFN padding after the terminator is not 0xFFFF" % (path, i))
                        chars = chars[:n]
                    if not chars:
                        self.err("%s: entry %d: empty LFN" % (path, i))
                    long_name = "".join(chr(c) for c in chars)
                lfn = None
            if attr & 0x08:
                if not is_root:
                    self.err("%s: volume label inside a subdirectory" % path)
                labels += 1
                continue
            if attr & 0xC0:
                self.err("%s: entry %d: reserved attribute bits 0x%02X" % (path, i, attr))
            dot = name in (b".          ", b"..         ")
            if dot:
                if is_root or i > 1:
                    self.err("%s: entry %d: dot entry %r out of place" % (path, i, name))
                want = self_clus if name[1] == 0x20 else (0 if parent_clus is None else parent_clus)
                if u16(e, 26) != want:
                    self.err("%s: %r points to cluster %d (want %d)" % (path, name.strip(), u16(e, 26), want))
                continue
            if not is_root and i < 2:
                self.err("%s: entry %d is %r, want the '.'/'..' entries first" % (path, i, name))
            if any(c not in SFN_OK for c in disp_sfn) or name[0] == 0x20:
                self.err("%s: entry %d: invalid SFN %r" % (path, i, name))
            base = disp_sfn[:8].rstrip().decode("latin-1")
            ext = disp_sfn[8:].rstrip().decode("latin-1")
            sfn_str = base + ("." + ext if ext else "")
            shown = long_name if long_name is not None else sfn_str
            for key in {sfn_str.upper(), shown.upper()}:
                if key in names:
                    self.err("%s: duplicate name %s" % (path, key))
                names.add(key)
            clus = u16(e, 26)
            size = u32(e, 28)
            full = path.rstrip("/") + "/" + shown
            if attr & 0x10:
                if size != 0:
                    self.err("%s: directory with size %d" % (full, size))
                if clus == 0:
                    self.err("%s: directory without a cluster" % full)
                    continue
                ch = self.chain(clus, full)
                self.listing.append(("%s/" % full, 0))
                self.files[full.upper()] = (attr, clus, 0, ch)
                if ch:
                    self.walk(self.clus_data(ch), full, False, clus, 0 if is_root else self_clus, depth + 1)
            else:
                if (size == 0) != (clus == 0):
                    self.err("%s: size %d with first cluster %d" % (full, size, clus))
                ch = self.chain(clus, full) if clus else []
                want = (size + self.cbytes - 1) // self.cbytes
                if clus and len(ch) != want:
                    self.err("%s: %d clusters for %d bytes (want %d)" % (full, len(ch), size, want))
                self.listing.append((full, size))
                self.files[full.upper()] = (attr, clus, size, ch)
        if lfn is not None:
            self.err("%s: LFN run without its SFN entry at the end of the directory" % path)
        if is_root and labels > 1:
            self.err("root: %d volume labels" % labels)

    def run(self):
        if not self.bpb():
            return
        self.fat()
        o = self.root_lba * 512
        root = self.img[o:o + self.root_ents * 32]
        self.walk(root, "", True, 0, None, 0)
        lost = [c for c in range(2, self.nclus + 2) if self.fatv[c] != 0 and c not in self.owner]
        if lost:
            self.err("lost clusters (allocated, in no chain): %s" % lost[:16])

    def extract(self, path):
        key = "/" + path.strip("/")
        f = self.files.get(key.upper())
        if f is None or f[0] & 0x10:
            return None
        return self.clus_data(f[3])[:f[2]]


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("image")
    ap.add_argument("--list", action="store_true", help="print the directory tree")
    ap.add_argument("--extract", nargs=2, metavar=("PATH", "OUT"), help="write a file's content to OUT")
    ap.add_argument("--sectors", type=int, default=256, help="volume size in sectors (default 256)")
    ap.add_argument("-q", action="store_true", help="errors only")
    a = ap.parse_args(argv)
    with open(a.image, "rb") as f:
        img = f.read()
    c = Checker(img, a.sectors)
    c.run()
    if a.list:
        for p, s in c.listing:
            print("%8d  %s" % (s, p))
    if a.extract:
        data = c.extract(a.extract[0])
        if data is None:
            print("fat12_check: %s: not found" % a.extract[0], file=sys.stderr)
            return 1
        with open(a.extract[1], "wb") as f:
            f.write(data)
    for e in c.errors:
        print("fat12_check: %s" % e)
    if not a.q:
        print("fat12_check: %s: %s (%d entries, %d errors)" %
              (a.image, "OK" if not c.errors else "FAIL", len(c.listing), len(c.errors)))
    return 1 if c.errors else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
