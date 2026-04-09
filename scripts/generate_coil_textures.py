#!/usr/bin/env python3
"""Generate cylindrical surface textures with steel coil numbers.

Creates PNG images that UV-wrap around the coil cylinder side face.
Each image has a metallic-grey background with a large stenciled coil number
(e.g. SG240101) mimicking spray-paint / stencil markings on real steel coils.
"""

import os
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

TEXTURE_DIR = Path(__file__).resolve().parent.parent / "simulation" / "models" / "coil_textures"

WIDTH = 2048   # unwrapped circumference pixels
HEIGHT = 512   # coil height pixels
BG_COLOR = (160, 160, 168)
TEXT_COLOR = (30, 30, 40)
SECONDARY_COLOR = (80, 80, 90)

COIL_PREFIX = "SG2401"
NUM_COILS = 30


def _get_font(size: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    for name in [
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationMono-Bold.ttf",
        "/System/Library/Fonts/Menlo.ttc",
        "/System/Library/Fonts/Helvetica.ttc",
    ]:
        if os.path.exists(name):
            return ImageFont.truetype(name, size)
    return ImageFont.load_default()


def generate_texture(coil_id: str, output_path: Path) -> None:
    img = Image.new("RGB", (WIDTH, HEIGHT), BG_COLOR)
    draw = ImageDraw.Draw(img)

    # Subtle scratches / grain
    for y in range(0, HEIGHT, 3):
        noise_val = (BG_COLOR[0] + (y * 7 % 11) - 5,) * 3
        draw.line([(0, y), (WIDTH, y)], fill=noise_val, width=1)

    font_large = _get_font(160)
    font_small = _get_font(60)

    # Main coil number (centered, repeated twice for full wrap visibility)
    bbox = draw.textbbox((0, 0), coil_id, font=font_large)
    tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]

    x1 = WIDTH // 4 - tw // 2
    x2 = 3 * WIDTH // 4 - tw // 2
    y_center = HEIGHT // 2 - th // 2

    draw.text((x1, y_center), coil_id, fill=TEXT_COLOR, font=font_large)
    draw.text((x2, y_center), coil_id, fill=TEXT_COLOR, font=font_large)

    # Weight / grade info (smaller, below main number)
    info_text = f"Q235B  {5.0 + (int(coil_id[-2:]) % 20) * 0.5:.1f}T"
    draw.text((x1, y_center + th + 20), info_text, fill=SECONDARY_COLOR, font=font_small)
    draw.text((x2, y_center + th + 20), info_text, fill=SECONDARY_COLOR, font=font_small)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    img.save(str(output_path))


def main() -> None:
    print(f"Generating {NUM_COILS} coil textures in {TEXTURE_DIR}")
    for i in range(1, NUM_COILS + 1):
        coil_id = f"{COIL_PREFIX}{i:02d}"
        out = TEXTURE_DIR / f"{coil_id}.png"
        generate_texture(coil_id, out)
        print(f"  {coil_id}.png")
    print("Done.")


if __name__ == "__main__":
    main()
