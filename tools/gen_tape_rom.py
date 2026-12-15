# Builds the overlay ROMs: python tools/gen_tape_rom.py <48K ROM> rtl
# The Spectrum font (48K ROM #3D00), icons and the fixed texts of the tape overlay.
import sys

rom = open(sys.argv[1], 'rb').read()
font = rom[0x3D00:0x4000]
assert len(font) == 768

# characters 80-85: play, fast, pause, stop, next block, previous block
ICONS = [
    "........ ..#..... ..##.... ..###... ..####.. ..###... ..##.... ..#.....",
    "........ ........ .#...#.. .##..##. .###.### .##..##. .#...#.. ........",
    "........ .##..##. .##..##. .##..##. .##..##. .##..##. .##..##. .##..##.",
    "........ .######. .######. .######. .######. .######. .######. ........",
    "........ ........ #..#..#. ##.##.#. #######. ##.##.#. #..#..#. ........",
    "........ ........ .#..#..# .#.##.## .####### .#.##.## .#..#..# ........",
]
for ic in ICONS:
    font += bytes(int(r.replace('#', '1').replace('.', '0'), 2) for r in ic.split())

# (address, text): each field starts at a fixed place
STR = [
    (0x000, "TAP CSW TZX PZX "),
    (0x010, "PLAY    FAST    PAUSE   END     READY   "),
    (0x050, "PROGRAM NUMBERS CHARS   BYTES   "),
    (0x0B0, "PAUSED - PRESS F1"),
    (0x0D0, 'LOAD "" OR PRESS F1 TO PLAY     '),
]
mem = [0x20] * 256
for a, s in STR:
    assert a + len(s) <= 256, (a, s)
    for k, ch in enumerate(s):
        mem[a + k] = ord(ch)


def write_mif(path, data, depth):
    o = ["WIDTH=8;\nDEPTH=%d;\nADDRESS_RADIX=HEX;\nDATA_RADIX=HEX;\nCONTENT BEGIN\n" % depth]
    for i in range(depth):
        o.append("\t%04X : %02X;\n" % (i, data[i] if i < len(data) else 0))
    o.append("END;\n")
    open(path, 'wb').write(''.join(o).encode())


write_mif(sys.argv[2] + '/tape_info_font.mif', font, 1024)
write_mif(sys.argv[2] + '/tape_info_str.mif', mem, 256)
print('ok', len(font), len(mem))
