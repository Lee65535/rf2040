#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Generate the FeliCa Lite-S DES tables (src/felica/felica_des_tab.h) and the MAC known-answer vectors
(tests/host/felica_mac_vectors.h).

Ported from FeLeeCa tools/felica_mac_ref.py (project owner's code, D11); the DES reference is now a self-contained
pure-Python implementation of FIPS 46-3 (its own tables below), checked against FIPS / NIST known answers, so no
third-party package is needed. pycryptodome, when installed, is used as an additional cross-check only.

    python3 tools/gen_felica_des.py            # (re)write src/felica/felica_des_tab.h
    python3 tools/gen_felica_des.py --vectors  # (re)write tests/host/felica_mac_vectors.h
    python3 tools/gen_felica_des.py --check    # verify, write nothing; exit 1 on any mismatch

`--check`:
  1. the pure-Python DES (straight FIPS 46-3 permutations) against the FIPS 46-3 / SP 800-17 known answers (and
     pycryptodome when present);
  2. the model of src/felica/felica_mac.c's exact data flow (SP tables, rotated halves, PC-2 nibble tables)
     against the pure DES on 2000 seeded random keys and blocks, both directions;
  3. the checked-in tables header and vectors header against a fresh generation (byte for byte).

The tables are built from the FIPS 46-3 tables below in the layout felica_mac.c uses (round keeps both halves rotated
right by one bit; see that file). The MAC vectors follow nfcpy's FelicaLite(S) conventions (src/nfc/tag/tt3_sony.py
at nfcpy 8a19526): every 8-byte half is reversed before DES and the MAC after it, the reader writes RC and CK as
rc[7::-1] + rc[15:7:-1], the session key is 3DES-CBC(CK, IV 0) of RC, a MAC is 3DES-CBC(SK, IV RC1) of the data, and
a write's MAC_A uses the session key with its halves swapped. The MAC_A of a read covers a first block of the block
numbers (2 bytes each, FF-padded), as Proxmark3's `hf felica liteauth` and Flipper Zero's felica_calculate_mac_read()
build it (behavioural reference only, D9); a write's covers WCNT, 00, the block number, 00, 91, 00. All keys, RCs and
IDms here are made up.
"""
import os
import random
import sys

try:  # optional cross-check
    from Crypto.Cipher import DES as _CDES
except ImportError:
    _CDES = None

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.dirname(HERE)
TAB_PATH = os.path.join(FW, 'src', 'felica', 'felica_des_tab.h')
VEC_PATH = os.path.join(FW, 'tests', 'host', 'felica_mac_vectors.h')

# ---- FIPS 46-3 -----------------------------------------------------------------------------------------------------
IP = [58, 50, 42, 34, 26, 18, 10, 2, 60, 52, 44, 36, 28, 20, 12, 4, 62, 54, 46, 38, 30, 22, 14, 6,
      64, 56, 48, 40, 32, 24, 16, 8, 57, 49, 41, 33, 25, 17, 9, 1, 59, 51, 43, 35, 27, 19, 11, 3,
      61, 53, 45, 37, 29, 21, 13, 5, 63, 55, 47, 39, 31, 23, 15, 7]
E = [32, 1, 2, 3, 4, 5, 4, 5, 6, 7, 8, 9, 8, 9, 10, 11, 12, 13, 12, 13, 14, 15, 16, 17,
     16, 17, 18, 19, 20, 21, 20, 21, 22, 23, 24, 25, 24, 25, 26, 27, 28, 29, 28, 29, 30, 31, 32, 1]
P = [16, 7, 20, 21, 29, 12, 28, 17, 1, 15, 23, 26, 5, 18, 31, 10,
     2, 8, 24, 14, 32, 27, 3, 9, 19, 13, 30, 6, 22, 11, 4, 25]
PC1 = [57, 49, 41, 33, 25, 17, 9, 1, 58, 50, 42, 34, 26, 18, 10, 2, 59, 51, 43, 35, 27, 19, 11, 3, 60, 52, 44, 36,
       63, 55, 47, 39, 31, 23, 15, 7, 62, 54, 46, 38, 30, 22, 14, 6, 61, 53, 45, 37, 29, 21, 13, 5, 28, 20, 12, 4]
PC2 = [14, 17, 11, 24, 1, 5, 3, 28, 15, 6, 21, 10, 23, 19, 12, 4, 26, 8, 16, 7, 27, 20, 13, 2,
       41, 52, 31, 37, 47, 55, 30, 40, 51, 45, 33, 48, 44, 49, 39, 56, 34, 53, 46, 42, 50, 36, 29, 32]
SHIFTS = [1, 1, 2, 2, 2, 2, 2, 2, 1, 2, 2, 2, 2, 2, 2, 1]
SBOX = [
    [14, 4, 13, 1, 2, 15, 11, 8, 3, 10, 6, 12, 5, 9, 0, 7, 0, 15, 7, 4, 14, 2, 13, 1, 10, 6, 12, 11, 9, 5, 3, 8,
     4, 1, 14, 8, 13, 6, 2, 11, 15, 12, 9, 7, 3, 10, 5, 0, 15, 12, 8, 2, 4, 9, 1, 7, 5, 11, 3, 14, 10, 0, 6, 13],
    [15, 1, 8, 14, 6, 11, 3, 4, 9, 7, 2, 13, 12, 0, 5, 10, 3, 13, 4, 7, 15, 2, 8, 14, 12, 0, 1, 10, 6, 9, 11, 5,
     0, 14, 7, 11, 10, 4, 13, 1, 5, 8, 12, 6, 9, 3, 2, 15, 13, 8, 10, 1, 3, 15, 4, 2, 11, 6, 7, 12, 0, 5, 14, 9],
    [10, 0, 9, 14, 6, 3, 15, 5, 1, 13, 12, 7, 11, 4, 2, 8, 13, 7, 0, 9, 3, 4, 6, 10, 2, 8, 5, 14, 12, 11, 15, 1,
     13, 6, 4, 9, 8, 15, 3, 0, 11, 1, 2, 12, 5, 10, 14, 7, 1, 10, 13, 0, 6, 9, 8, 7, 4, 15, 14, 3, 11, 5, 2, 12],
    [7, 13, 14, 3, 0, 6, 9, 10, 1, 2, 8, 5, 11, 12, 4, 15, 13, 8, 11, 5, 6, 15, 0, 3, 4, 7, 2, 12, 1, 10, 14, 9,
     10, 6, 9, 0, 12, 11, 7, 13, 15, 1, 3, 14, 5, 2, 8, 4, 3, 15, 0, 6, 10, 1, 13, 8, 9, 4, 5, 11, 12, 7, 2, 14],
    [2, 12, 4, 1, 7, 10, 11, 6, 8, 5, 3, 15, 13, 0, 14, 9, 14, 11, 2, 12, 4, 7, 13, 1, 5, 0, 15, 10, 3, 9, 8, 6,
     4, 2, 1, 11, 10, 13, 7, 8, 15, 9, 12, 5, 6, 3, 0, 14, 11, 8, 12, 7, 1, 14, 2, 13, 6, 15, 0, 9, 10, 4, 5, 3],
    [12, 1, 10, 15, 9, 2, 6, 8, 0, 13, 3, 4, 14, 7, 5, 11, 10, 15, 4, 2, 7, 12, 9, 5, 6, 1, 13, 14, 0, 11, 3, 8,
     9, 14, 15, 5, 2, 8, 12, 3, 7, 0, 4, 10, 1, 13, 11, 6, 4, 3, 2, 12, 9, 5, 15, 10, 11, 14, 1, 7, 6, 0, 8, 13],
    [4, 11, 2, 14, 15, 0, 8, 13, 3, 12, 9, 7, 5, 10, 6, 1, 13, 0, 11, 7, 4, 9, 1, 10, 14, 3, 5, 12, 2, 15, 8, 6,
     1, 4, 11, 13, 12, 3, 7, 14, 10, 15, 6, 8, 0, 5, 9, 2, 6, 11, 13, 8, 1, 4, 10, 7, 9, 5, 0, 15, 14, 2, 3, 12],
    [13, 2, 8, 4, 6, 15, 11, 1, 10, 9, 3, 14, 5, 0, 12, 7, 1, 15, 13, 8, 10, 3, 7, 4, 12, 5, 6, 11, 0, 14, 9, 2,
     7, 11, 4, 1, 9, 12, 14, 2, 0, 6, 10, 13, 15, 3, 5, 8, 2, 1, 14, 7, 4, 10, 8, 13, 15, 12, 9, 0, 3, 5, 6, 11],
]
M32 = 0xFFFFFFFF


def ror(x, n):
    return ((x >> n) | (x << (32 - n))) & M32


def rol(x, n):
    return ((x << n) | (x >> (32 - n))) & M32


def bit(v, n, width):
    """Bit n (1 = most significant) of a width-bit value."""
    return (v >> (width - n)) & 1


# ---- the layout of felica_des.c -----------------------------------------------------------------------------------
# The round works on l = ror(L, 1), r = ror(R, 1). From r, the E expansion's groups 1, 3, 5, 7 sit in bits 26-31, 18-23,
# 10-15, 2-7, and those of rol(r, 4) are groups 2, 4, 6, 8 at the same places: each group's 6 bits are the byte offset
# (times 4) into its 64-word SP table. A subkey is two words with the groups at those places (k0: 1, 3, 5, 7; k1: 2, 4,
# 6, 8). An SP table holds ror(P(S-box output), 1), so it is XORed into l as it is.
FIELD = {1: 26, 2: 26, 3: 18, 4: 18, 5: 10, 6: 10, 7: 2, 8: 2}


def sp_tables():
    tabs = []
    for j in range(8):
        t = []
        for x in range(64):
            row = ((x >> 4) & 2) | (x & 1)
            col = (x >> 1) & 15
            s = SBOX[j][row * 16 + col]
            v = s << (28 - 4 * j)                        # S output bits 4j+1..4j+4 (FIPS numbering)
            p = 0
            for m in range(32):
                p |= bit(v, P[m], 32) << (31 - m)
            t.append(ror(p, 1))
        tabs.append(t)
    return tabs


def pc2_contrib(cd_bit):
    """The (k0, k1) bits that bit cd_bit (1..56 of C||D) gives a subkey, (0, 0) when PC-2 drops it."""
    if cd_bit not in PC2:
        return 0, 0
    m = PC2.index(cd_bit)                                # subkey bit m + 1
    g, q = m // 6 + 1, m % 6
    v = 1 << (FIELD[g] + 5 - q)
    return (v, 0) if g % 2 else (0, v)


def pc2_tables(offset):
    """7 nibbles x 16 values x (k0, k1) for C (offset 0) or D (offset 28); nibble n holds int bits 4n..4n+3 of the 28-bit
    half, whose bit 27 is its first bit."""
    out = []
    for n in range(7):
        row = []
        for v in range(16):
            k0 = k1 = 0
            for b in range(4):
                if v >> b & 1:
                    pos = 4 * n + b                      # int bit of the half
                    a, c = pc2_contrib(offset + 28 - pos)
                    k0 |= a
                    k1 |= c
            row.append((k0, k1))
        out.append(row)
    return out


SP = sp_tables()
PC2C = pc2_tables(0)
PC2D = pc2_tables(28)


def model_schedule(key):
    """felica_des_key(): 16 rounds x (k0, k1)."""
    hi, lo = int.from_bytes(key[:4], 'big'), int.from_bytes(key[4:], 'big')
    c = d = 0
    for j in range(28):
        b = PC1[j] - 1
        c |= (((hi >> (31 - b)) if b < 32 else (lo >> (63 - b))) & 1) << (27 - j)
        b = PC1[28 + j] - 1
        d |= (((hi >> (31 - b)) if b < 32 else (lo >> (63 - b))) & 1) << (27 - j)
    ks = []
    for i in range(16):
        s = SHIFTS[i]
        c = ((c << s) | (c >> (28 - s))) & 0x0FFFFFFF
        d = ((d << s) | (d >> (28 - s))) & 0x0FFFFFFF
        k0 = k1 = 0
        for n in range(7):
            a, b2 = PC2C[n][(c >> (4 * n)) & 15]
            k0 |= a
            k1 |= b2
            a, b2 = PC2D[n][(d >> (4 * n)) & 15]
            k0 |= a
            k1 |= b2
        ks.append((k0, k1))
    return ks


def model_ip(hi, lo):
    """The swap network of felica_des.c: standard L, R, then rotated right by 1."""
    l, r = hi, lo
    t = ((l >> 4) ^ r) & 0x0F0F0F0F; r ^= t; l ^= t << 4
    t = ((l >> 16) ^ r) & 0x0000FFFF; r ^= t; l ^= t << 16
    t = ((r >> 2) ^ l) & 0x33333333; l ^= t; r ^= t << 2
    t = ((r >> 8) ^ l) & 0x00FF00FF; l ^= t; r ^= t << 8
    t = ((l >> 1) ^ r) & 0x55555555; r ^= t; l ^= t << 1
    return ror(l & M32, 1), ror(r & M32, 1)


def model_fp(l, r):
    """The inverse of model_ip() on (R16, L16): rotate back, then the network backwards."""
    l, r = rol(l, 1), rol(r, 1)
    t = ((l >> 1) ^ r) & 0x55555555; r ^= t; l ^= t << 1
    t = ((r >> 8) ^ l) & 0x00FF00FF; l ^= t; r ^= t << 8
    t = ((r >> 2) ^ l) & 0x33333333; l ^= t; r ^= t << 2
    t = ((l >> 16) ^ r) & 0x0000FFFF; r ^= t; l ^= t << 16
    t = ((l >> 4) ^ r) & 0x0F0F0F0F; r ^= t; l ^= t << 4
    return l & M32, r & M32


def model_f(r, k0, k1):
    a = r ^ k0
    b = rol(r, 4) ^ k1
    f = 0
    for j, (w, sh) in enumerate([(a, 24), (b, 24), (a, 16), (b, 16), (a, 8), (b, 8), (a, 0), (b, 0)]):
        f ^= SP[j][((w >> sh) & 0xFC) >> 2]
    return f


def model_des(ks, block, decrypt=False):
    hi, lo = int.from_bytes(block[:4], 'big'), int.from_bytes(block[4:], 'big')
    l, r = model_ip(hi, lo)
    order = list(range(15, -1, -1)) if decrypt else list(range(16))
    for i in range(0, 16, 2):
        k0, k1 = ks[order[i]]
        l ^= model_f(r, k0, k1)
        k0, k1 = ks[order[i + 1]]
        r ^= model_f(l, k0, k1)
    hi, lo = model_fp(r, l)
    return hi.to_bytes(4, 'big') + lo.to_bytes(4, 'big')



# ---- pure-Python DES straight from FIPS 46-3 (the reference; slow and obvious) -------------------------------------
FP = [40, 8, 48, 16, 56, 24, 64, 32, 39, 7, 47, 15, 55, 23, 63, 31, 38, 6, 46, 14, 54, 22, 62, 30,
      37, 5, 45, 13, 53, 21, 61, 29, 36, 4, 44, 12, 52, 20, 60, 28, 35, 3, 43, 11, 51, 19, 59, 27,
      34, 2, 42, 10, 50, 18, 58, 26, 33, 1, 41, 9, 49, 17, 57, 25]


def _permute(v, table, width):
    out = 0
    for p in table:
        out = (out << 1) | ((v >> (width - p)) & 1)
    return out


def _subkeys(key):
    k = int.from_bytes(key, 'big')
    cd = _permute(k, PC1, 64)
    c, d = cd >> 28, cd & 0x0FFFFFFF
    out = []
    for s in SHIFTS:
        c = ((c << s) | (c >> (28 - s))) & 0x0FFFFFFF
        d = ((d << s) | (d >> (28 - s))) & 0x0FFFFFFF
        out.append(_permute((c << 28) | d, PC2, 56))
    return out


def ref_des(key, block, decrypt=False):
    """Plain DES of one 8-byte block (FIPS 46-3)."""
    ks = _subkeys(key)
    if decrypt:
        ks = ks[::-1]
    v = _permute(int.from_bytes(block, 'big'), IP, 64)
    l, r = v >> 32, v & M32
    for k in ks:
        x = _permute(r, E, 32) ^ k
        f = 0
        for j in range(8):
            g = (x >> (42 - 6 * j)) & 63
            row = ((g >> 4) & 2) | (g & 1)
            f = (f << 4) | SBOX[j][row * 16 + ((g >> 1) & 15)]
        l, r = r, l ^ _permute(f, P, 32)
    return _permute((r << 32) | l, FP, 64).to_bytes(8, 'big')


# FIPS 46-3 worked example, NIST SP 800-17 variable-plaintext / variable-key and a few classic answers.
DES_KAT = [
    ('133457799BBCDFF1', '0123456789ABCDEF', '85E813540F0AB405'),
    ('0101010101010101', '8000000000000000', '95F8A5E5DD31D900'),
    ('0101010101010101', '4000000000000000', 'DD7F121CA5015619'),
    ('0101010101010101', '2000000000000000', '2E8653104F3834EA'),
    ('8001010101010101', '0000000000000000', '95A8D72813DAA94D'),
    ('4001010101010101', '0000000000000000', '0EEC1487DD8C26D5'),
    ('0000000000000000', '0000000000000000', '8CA64DE9C1B123A7'),
    ('FFFFFFFFFFFFFFFF', 'FFFFFFFFFFFFFFFF', '7359B2163E4EDC58'),
    ('3000000000000000', '1000000000000001', '958E6E627A05557B'),
    ('0123456789ABCDEF', '4E6F772069732074', '3FA40E8A984D4815'),
]


def des_enc(key, blk):
    return ref_des(key, blk)


def self_check():
    """Known answers for the pure DES, then the felica_mac.c data-flow model against it."""
    for k, pt, ct in DES_KAT:
        k, pt, ct = bytes.fromhex(k), bytes.fromhex(pt), bytes.fromhex(ct)
        if ref_des(k, pt) != ct or ref_des(k, ct, decrypt=True) != pt:
            sys.exit("pure DES disagrees with the FIPS 46-3 / SP 800-17 known answer %s" % k.hex())
    rnd = random.Random(20261120)
    for _ in range(2000):
        key = bytes(rnd.randrange(256) for _ in range(8))
        blk = bytes(rnd.randrange(256) for _ in range(8))
        ks = model_schedule(key)
        want = ref_des(key, blk)
        if model_des(ks, blk) != want:
            sys.exit("model DES encrypt disagrees with the reference DES")
        if model_des(ks, want, decrypt=True) != blk:
            sys.exit("model DES decrypt disagrees")
        if _CDES is not None and _CDES.new(key, _CDES.MODE_ECB).encrypt(blk) != want:
            sys.exit("pycryptodome disagrees with the reference DES")


def words(seq, per=6):
    out = []
    for i in range(0, len(seq), per):
        out.append('    ' + ' '.join('0x%08Xu,' % v for v in seq[i:i + per]))
    return '\n'.join(out)


def emit_tables():
    self_check()
    o = []
    o.append('/* Generated by tools/gen_felica_des.py: do not edit (python3 tools/gen_felica_des.py --check verifies it).')
    o.append(' * FIPS 46-3 DES in the layout of felica_mac.c, checked against FIPS known answers before it was written.')
    o.append(' * FELICA_DES_SP_QUAL (const, or empty = .data on the firmware build) is defined by felica_mac.c. */')
    o.append('#ifndef FELICA_DES_TAB_H\n#define FELICA_DES_TAB_H\n')
    o.append('/* SP[j][x]: ror(P(S-box j+1 of x), 1), read at byte offset 4x. */')
    o.append('static FELICA_DES_SP_QUAL uint32_t felica_des_sp[8][64] = {')
    for j in range(8):
        o.append('  {')
        o.append(words(SP[j]))
        o.append('  },')
    o.append('};\n')
    o.append('/* PC-1: the key bit (0 = most significant) that is bit j of C (j < 28) or of D, first bit first. */')
    o.append('static const uint8_t felica_des_pc1[56] = {')
    o.append('    ' + ', '.join(str(b - 1) for b in PC1))
    o.append('};\n')
    for name, tab in (('c', PC2C), ('d', PC2D)):
        o.append('/* PC-2 of the 28-bit half %s, a nibble at a time: [nibble][value] = {k0 bits, k1 bits}. */' % name.upper())
        o.append('static const uint32_t felica_des_pc2%s[7][16][2] = {' % name)
        for n in range(7):
            o.append('  {')
            flat = [w for pair in tab[n] for w in pair]
            for i in range(0, 32, 4):
                o.append('    ' + ' '.join('{0x%08Xu, 0x%08Xu},' % (flat[i + k], flat[i + k + 1]) for k in (0, 2)))
            o.append('  },')
        o.append('};\n')
    o.append('#endif')
    return '\n'.join(o) + '\n'


# ---- the independent reference: the pure DES + nfcpy's conventions ----------------------------------------------
def e3(k16, x8):
    """Two-key EDE of one block with key halves K1, K2."""
    k1, k2 = k16[:8], k16[8:]
    return ref_des(k1, ref_des(k2, ref_des(k1, x8), decrypt=True))


def cbc(k16, iv, data):
    out, prev = b'', iv
    for i in range(0, len(data), 8):
        prev = e3(k16, bytes(a ^ b for a, b in zip(prev, data[i:i + 8])))
        out += prev
    return out


def card(x16):
    """nfcpy: what the reader writes to RC / CK for a 16-byte value: each half reversed."""
    return x16[7::-1] + x16[15:7:-1]


def generate_mac(data, key, iv, flip_key=False):
    """nfcpy FelicaLite.generate_mac()."""
    key = key[8:] + key[:8] if flip_key else key
    txt = b''.join(data[i:i + 8][::-1] for i in range(0, len(data), 8))
    return cbc(key, iv, txt)[:-9:-1]


def first_read(blocks):
    """The first block of a read's MAC_A: each block number, 00; FF after the last."""
    b = bytearray(b'\xff' * 8)
    for i, n in enumerate(blocks):
        b[2 * i], b[2 * i + 1] = n, 0
    return bytes(b)


def c_bytes(name, b):
    return 'static const uint8_t %s[%d] = { %s };' % (name, len(b), ', '.join('0x%02X' % v for v in b))


def emit_vectors():
    o = []
    o.append("/* Generated by tools/gen_felica_des.py --vectors: do not edit. Pure-Python FIPS 46-3 DES with nfcpy's")
    o.append(' * FelicaLite(S) conventions; made-up keys, RCs and IDms. */')
    o.append('#ifndef FELICA_MAC_VECTORS_H\n#define FELICA_MAC_VECTORS_H\n#include <stdint.h>\n')
    rnd = random.Random(7)
    des_cases = [(bytes.fromhex('133457799BBCDFF1'), bytes.fromhex('0123456789ABCDEF'))]
    for _ in range(7):
        des_cases.append((bytes(rnd.randrange(256) for _ in range(8)), bytes(rnd.randrange(256) for _ in range(8))))
    o.append('static const struct { uint8_t key[8], pt[8], ct[8]; } kat_des[] = {')
    for k, pt in des_cases:
        ct = ref_des(k, pt)
        o.append('    { {%s}, {%s}, {%s} },' % tuple(', '.join('0x%02X' % v for v in x) for x in (k, pt, ct)))
    o.append('};\n')

    cases = [
        ('factory', bytes(16), bytes.fromhex('00112233445566778899AABBCCDDEEFF')),
        ('user', bytes.fromhex('0F1E2D3C4B5A69788796A5B4C3D2E1F0'), bytes.fromhex('5A5A0102A5A50304C3C30506F0F00708')),
        ('ascii', b'FeLeeCa-TestKey!', bytes.fromhex('0123456789ABCDEFFEDCBA9876543210')),
    ]
    idm = bytes.fromhex('0127A1B2C3D4E5F6')
    id_block = idm + bytes.fromhex('0078000000000000')
    ckv_block = bytes.fromhex('0100') + bytes(14)
    wcnt = bytes.fromhex('050000')
    wcnt_block = wcnt + bytes(13)
    state = b'\x01' + bytes(15)
    user = bytes(range(0x10, 0x20))
    for n, b in (('vec_idm', idm), ('vec_id_block', id_block), ('vec_ckv_block', ckv_block),
                 ('vec_wcnt_block', wcnt_block), ('vec_state', state), ('vec_user', user)):
        o.append(c_bytes(n, b))
    o.append('')
    o.append('static const struct {')
    o.append('    const char *name;')
    o.append('    uint8_t ck[16];        /* block 87 as the reader writes it (card order) */')
    o.append('    uint8_t rc[16];        /* block 80 as written */')
    o.append("    uint8_t sk[16];        /* the session key, DES order (nfcpy's sk) */")
    o.append('    uint8_t mac_id[8];     /* read 82, 81: block 81 bytes 0-7 */')
    o.append('    uint8_t maca_id[8];    /* read 82, 91: block 91 bytes 0-7 */')
    o.append('    uint8_t maca_aic[8];   /* read 82, 86, 90, 91 (vec_ckv_block, vec_wcnt_block) */')
    o.append('    uint8_t maca_w_state[8]; /* write 92 + 91 of vec_state at WCNT vec_wcnt_block[0..2] */')
    o.append('    uint8_t maca_w_user[8];  /* write 05 + 91 of vec_user at WCNT 000000 */')
    o.append('    uint8_t mac_user3[8];  /* read 00, 01, 02, 81 with blocks 00-02 = vec_user, id, state */')
    o.append('} vec_mac[] = {')
    f = lambda b: '{%s}' % ', '.join('0x%02X' % v for v in b)
    for name, key, rc in cases:
        sk = cbc(key, bytes(8), rc)
        iv = rc[:8]
        mac_id = generate_mac(id_block, sk, iv)
        maca_id = generate_mac(first_read([0x82, 0x91]) + id_block, sk, iv)
        maca_aic = generate_mac(first_read([0x82, 0x86, 0x90, 0x91]) + id_block + ckv_block + wcnt_block, sk, iv)
        w_state = generate_mac(wcnt + b'\x00\x92\x00\x91\x00' + state, sk, iv, flip_key=True)
        w_user = generate_mac(bytes(3) + b'\x00\x05\x00\x91\x00' + user, sk, iv, flip_key=True)
        mac3 = generate_mac(user + id_block + state, sk, iv)
        o.append('    { "%s", %s, %s, %s, %s, %s, %s, %s, %s, %s },' % (
            name, f(card(key)), f(card(rc)), f(sk), f(mac_id), f(maca_id), f(maca_aic), f(w_state), f(w_user), f(mac3)))
    o.append('};\n')
    o.append('#endif')
    return '\n'.join(o) + '\n'


def main(argv):
    vectors = '--vectors' in argv
    check = '--check' in argv
    unknown = [a for a in argv if a not in ('--vectors', '--check')]
    if unknown:
        sys.exit(__doc__)
    if check:
        self_check()
        ok = True
        for path, gen in ((TAB_PATH, emit_tables), (VEC_PATH, emit_vectors)):
            try:
                have = open(path).read()
            except OSError:
                have = None
            if have != gen():
                print('MISMATCH: %s differs from a fresh generation' % os.path.relpath(path, FW))
                ok = False
        if _CDES is None:
            print('note: pycryptodome not installed (optional cross-check skipped)')
        print('ok' if ok else 'FAILED')
        return 0 if ok else 1
    path, gen = (VEC_PATH, emit_vectors) if vectors else (TAB_PATH, emit_tables)
    text = gen()
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as fh:
        fh.write(text)
    print('wrote', os.path.relpath(path, FW))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
