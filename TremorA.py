from PIL import Image
import colorsys

SRC, W, H = "Tremora.jpeg", 140, 110
SCHEME = "dark"        # "dark": black bg + light wordmark | "light": pale-blue bg + navy wordmark
BG_LIGHT = 0xEFBF

def rgb565(r, g, b): return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)

img = Image.open(SRC).convert("RGB")
w0, h0 = img.size
px = img.load()

# 1) auto-crop: find bounding box of real content (colored waves OR dark text)
xs, ys = [], []
for y in range(h0):
    for x in range(w0):
        r, g, b = px[x, y]
        mx, mn = max(r, g, b), min(r, g, b)
        if mx - mn > 60 or mx < 180:
            xs.append(x); ys.append(y)
pad = 6
box = (max(min(xs)-pad, 0), max(min(ys)-pad, 0), min(max(xs)+pad, w0), min(max(ys)+pad, h0))
bw, bh = box[2]-box[0], box[3]-box[1]
sc = min(W/bw, H/bh)                      # fit, no distortion
nw, nh = int(bw*sc), int(bh*sc)
crop = img.crop(box).resize((nw, nh), Image.LANCZOS)

# 2) recolor per scheme
def transform(r, g, b):
    h, s, v = colorsys.rgb_to_hsv(r/255, g/255, b/255)
    if SCHEME == "light":
        return BG_LIGHT if (s < 0.30 and v > 0.80) else rgb565(r, g, b)
    if s < 0.15 and v > 0.85: return 0x0000          # key background to black
    if v < 0.55: v = 1.0 - v                          # lift dark navy strokes -> light
    r, g, b = colorsys.hsv_to_rgb(h, s, v)
    return rgb565(int(r*255), int(g*255), int(b*255))

bg = 0x0000 if SCHEME == "dark" else BG_LIGHT
vals = [bg] * (W*H)
ox, oy = (W-nw)//2, (H-nh)//2
cp = crop.load()
for y in range(nh):
    for x in range(nw):
        vals[(oy+y)*W + ox+x] = transform(*cp[x, y])

# 3) write header, count guaranteed
assert len(vals) == W*H
with open("Tremora.h", "w") as f:
    f.write("#pragma once\n#include <stdint.h>\n")
    f.write(f"#define TREMORA_W {W}\n#define TREMORA_H {H}\n")
    f.write("const uint16_t tremora_img[TREMORA_W*TREMORA_H] = {\n")
    for i in range(0, len(vals), 16):
        f.write(",".join(f"0x{c:04X}" for c in vals[i:i+16]) + ",\n")
    f.write("};\n")
print(f"{SCHEME}: {W}x{H}, content {nw}x{nh} (was ~60% of frame)")
