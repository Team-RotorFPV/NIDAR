"""Generate tactical RescueSwarm GCS app icons (PNG + multi-size ICO) using Pillow."""

from pathlib import Path
from PIL import Image, ImageDraw

OUT = Path(__file__).resolve().parent / "icons"
OUT.mkdir(parents=True, exist_ok=True)

SIZE = 512
img = Image.new("RGBA", (SIZE, SIZE), (0, 0, 0, 0))
d = ImageDraw.Draw(img)

# Rounded obsidian tile with crisp border
d.rounded_rectangle([24, 24, SIZE - 24, SIZE - 24], radius=108, fill=(10, 14, 22, 255), outline=(94, 168, 255, 220), width=10)
# Subtle radar rings
for r, alpha in ((165, 60), (112, 95), (56, 130)):
    c = SIZE // 2
    d.ellipse([c - r, c - r, c + r, c + r], outline=(94, 168, 255, alpha), width=5)
# Crosshair ticks
c = SIZE // 2
for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
    d.line([c + dx * 124, c + dy * 124, c + dx * 182, c + dy * 182], fill=(243, 246, 251, 190), width=7)
# Three-drone swarm triangle nodes (blue, violet, amber)
nodes = [
    (c, c - 98, (94, 168, 255, 255), 24),
    (c - 90, c + 66, (184, 140, 255, 255), 22),
    (c + 90, c + 66, (232, 155, 82, 255), 22),
]
d.line([(nodes[0][0], nodes[0][1]), (nodes[1][0], nodes[1][1]), (nodes[2][0], nodes[2][1]), (nodes[0][0], nodes[0][1])],
       fill=(243, 246, 251, 110), width=5)
for x, y, color, r in nodes:
    d.ellipse([x - r, y - r, x + r, y + r], fill=color, outline=(7, 9, 13, 255), width=6)
# Center telemetry pulse dot
d.ellipse([c - 14, c - 14, c + 14, c + 14], fill=(63, 191, 116, 255))

img.save(OUT / "icon.png")
img.save(OUT / "icon.ico", sizes=[(256, 256), (128, 128), (64, 64), (48, 48), (32, 32), (16, 16)])
print(f"Wrote {OUT / 'icon.png'} and {OUT / 'icon.ico'}")
