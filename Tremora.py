from PIL import Image

W = H = 110                      # identical to LOGO_W / LOGO_H

def rgb565(r, g, b):
    return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)

def write_array(f, values, fmt, per_line=16):
    for i, v in enumerate(values):
        f.write(fmt % v)
        f.write("," if i < len(values) - 1 else "")
        f.write("\n" if (i + 1) % per_line == 0 or i == len(values) - 1 else "")

def main(src="tremora.png", out="Tremora.h", bg_tol=28):
    img = Image.open(src)
    has_alpha = img.mode in ("RGBA", "LA")
    img = img.convert("RGBA").resize((W, H), Image.LANCZOS)
    px = list(img.getdata())

    # Corner-sampled background key (only if PNG has no alpha)
    if not has_alpha:
        corners = [px[0], px[W-1], px[-W], px[-1]]
        bg = tuple(sum(c[i] for c in corners) // 4 for i in range(3))

    colors = [rgb565(r, g, b) for r, g, b, a in px]

    # 1 bit per pixel, MSB-first (TFT_eSPI pushImage compatible)
    bits = []
    for r, g, b, a in px:
        if has_alpha:
            bits.append(1 if a >= 128 else 0)
        else:
            d = max(abs(r-bg[0]), abs(g-bg[1]), abs(b-bg[2]))
            bits.append(0 if d <= bg_tol else 1)
    packed = []
    for i in range(0, len(bits), 8):
        byte = 0
        for j, bit in enumerate(bits[i:i+8]):
            byte |= bit << (7 - j)
        packed.append(byte)

    with open(out, "w") as f:
        f.write("#pragma once\n#include <stdint.h>\n")
        f.write("#define TREMORA_W 110\n#define TREMORA_H 110\n")
        f.write("const uint16_t tremora_img[TREMORA_W*TREMORA_H] = {\n")
        write_array(f, colors, "0x%04X")
        f.write("};\n")
        f.write("const uint8_t tremora_mask[(TREMORA_W*TREMORA_H+7)/8] = {\n")
        write_array(f, packed, "0x%02X")
        f.write("};\n")
    print(f"Wrote {out}")

main()