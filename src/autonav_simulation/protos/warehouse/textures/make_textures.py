# Draws every picture used by the distribution centre world, so none are downloaded.
# Run it after changing a colour, a floor marking or a station position:
#   python3 make_textures.py

import random
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

FOLDER = Path(__file__).resolve().parent
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"

YELLOW = (242, 190, 28)
BLACK = (32, 32, 34)
WHITE = (236, 236, 232)
GREEN = (30, 145, 75)
BLUE = (30, 95, 185)

# The floor picture covers this area of the world [m]; keep it equal to the floor plane.
FLOOR_LEFT_M, FLOOR_RIGHT_M = -1.3, 7.1
FLOOR_BOTTOM_M, FLOOR_TOP_M = -3.5, 3.5
PIXELS_PER_M = 240


def noise(width, height, cell, strength, seed):
    # Soft random patches: small random picture, enlarged smoothly.
    small = np.random.default_rng(seed).normal(0.0, strength, (height // cell + 2, width // cell + 2))
    image = Image.fromarray(small.astype("float32")).resize((width, height), Image.BICUBIC)
    return np.asarray(image)


def surface(width, height, colour, patches, seed):
    # A plain colour with natural variation; patches is a list of (cell size, strength).
    values = np.ones((height, width, 3)) * np.array(colour, dtype=float)
    for index, (cell, strength) in enumerate(patches):
        values += noise(width, height, cell, strength, seed + index)[:, :, None]
    return Image.fromarray(values.clip(0, 255).astype("uint8"))


def centred_text(draw, x, y, text, size, colour):
    draw.text((x, y), text, font=ImageFont.truetype(FONT, size), fill=colour, anchor="mm")


def hazard_stripes(width, height, stripe):
    image = Image.new("RGB", (width, height), YELLOW)
    draw = ImageDraw.Draw(image)
    for x in range(-height, width + height, 2 * stripe):
        draw.polygon([(x, height), (x + stripe, height), (x + stripe + height, 0), (x + height, 0)], fill=BLACK)
    return image


def make_floor():
    width = round((FLOOR_RIGHT_M - FLOOR_LEFT_M) * PIXELS_PER_M)
    height = round((FLOOR_TOP_M - FLOOR_BOTTOM_M) * PIXELS_PER_M)
    floor = surface(width, height, (150, 153, 154), [(300, 5), (60, 3), (4, 3), (1, 3)], 1)

    def px(x_m, y_m):
        # World metres to picture pixels; the top of the picture is +Y.
        return (x_m - FLOOR_LEFT_M) * PIXELS_PER_M, (FLOOR_TOP_M - y_m) * PIXELS_PER_M

    def box(x1, y1, x2, y2):
        left, top = px(x1, y2)
        right, bottom = px(x2, y1)
        return [left, top, right, bottom]

    draw = ImageDraw.Draw(floor)

    # Saw-cut joints between concrete slabs.
    for x_m in (0.8, 2.9, 5.0):
        draw.rectangle(box(x_m - 0.006, FLOOR_BOTTOM_M, x_m + 0.006, FLOOR_TOP_M), fill=(118, 120, 121))
    for y_m in (-1.75, 0.0, 1.75):
        draw.rectangle(box(FLOOR_LEFT_M, y_m - 0.006, FLOOR_RIGHT_M, y_m + 0.006), fill=(118, 120, 121))

    # Paint goes on its own layer so that a little concrete shows through.
    paint = Image.new("RGBA", floor.size, (0, 0, 0, 0))
    pen = ImageDraw.Draw(paint)

    def line(x1, y1, x2, y2, colour=YELLOW, wide=0.06):
        half = wide / 2
        pen.rectangle(box(min(x1, x2) - half, min(y1, y2) - half, max(x1, x2) + half, max(y1, y2) + half), fill=colour)

    def outline(x1, y1, x2, y2, colour=YELLOW):
        line(x1, y1, x2, y1, colour)
        line(x1, y2, x2, y2, colour)
        line(x1, y1, x1, y2, colour)
        line(x2, y1, x2, y2, colour)

    # Edges of the storage blocks.
    outline(0.95, 0.63, 3.75, 1.47)
    outline(0.95, -1.47, 2.95, -0.63)
    line(1.50, 2.63, 5.10, 2.63)
    line(-1.10, -2.63, 1.75, -2.63)

    def arrow(x_m, y_m, direction):
        # A floor arrow along +X or -X.
        points = [(-0.28, -0.035), (0.06, -0.035), (0.06, -0.12), (0.28, 0), (0.06, 0.12), (0.06, 0.035), (-0.28, 0.035)]
        pen.polygon([px(x_m + direction * x, y_m + y) for x, y in points], fill=WHITE)

    for x_m in (1.6, 3.1):
        arrow(x_m, 0.0, 1)
    for x_m in (1.6, 3.1):
        arrow(x_m, 2.05, -1)
    arrow(1.2, -2.05, -1)

    def station(x_m, y_m, colour, name):
        pen.rectangle(box(x_m - 0.5, y_m - 0.5, x_m + 0.5, y_m + 0.5), fill=WHITE)
        pen.rectangle(box(x_m - 0.45, y_m - 0.45, x_m + 0.45, y_m + 0.45), fill=colour)
        centred_text(pen, *px(x_m, y_m), name, 34, WHITE)

    station(0.0, 1.75, GREEN, "PICKUP")
    station(4.0, -1.75, BLUE, "DELIVERY")

    # Home position in front of the charger.
    outline(-0.42, -0.36, 0.42, 0.36, WHITE)
    centred_text(pen, *px(0.0, -0.50), "HOME", 34, WHITE)

    # Keep the loading door clear.
    left, top, right, bottom = (round(value) for value in box(5.85, -1.7, 6.95, 0.3))
    pen.rectangle([left, top, right, bottom], fill=(0, 0, 0, 0))
    paint.paste(hazard_stripes(right - left, bottom - top, 26), (left, top))
    pen.rectangle(box(5.97, -1.58, 6.95, 0.18), fill=(0, 0, 0, 0))
    centred_text(pen, *px(6.42, -0.60), "KEEP", 46, YELLOW)
    centred_text(pen, *px(6.42, -0.86), "CLEAR", 46, YELLOW)

    # Worn paint: lower the strength a little, unevenly.
    alpha = np.asarray(paint.getchannel("A")).astype(float)
    wear = 0.86 + noise(width, height, 5, 0.05, 20) + noise(width, height, 60, 0.04, 21)
    paint.putalpha(Image.fromarray((alpha * wear.clip(0.5, 1.0)).astype("uint8")))
    floor.paste(paint, (0, 0), paint)
    # Webots wants sides that are powers of two; the plane stretches it back.
    floor.resize((2048, 2048), Image.LANCZOS).save(FOLDER / "floor.jpg", quality=90)


def make_carton():
    image = surface(256, 256, (178, 134, 86), [(40, 4), (3, 3)], 30)
    draw = ImageDraw.Draw(image)
    draw.rectangle([0, 0, 255, 255], outline=(140, 102, 62), width=4)
    # Packing tape and a shipping label.
    draw.rectangle([112, 0, 144, 255], fill=(200, 163, 114))
    draw.rectangle([158, 150, 232, 214], fill=(235, 234, 228))
    generator = random.Random(3)
    x = 166
    while x < 222:
        wide = generator.choice([1, 2, 3])
        draw.rectangle([x, 158, x + wide, 186], fill=BLACK)
        x += wide + generator.choice([2, 3])
    draw.rectangle([166, 194, 214, 198], fill=(90, 90, 90))
    draw.rectangle([166, 203, 200, 206], fill=(90, 90, 90))
    image.save(FOLDER / "carton.jpg", quality=90)


def make_wood():
    values = np.ones((128, 512, 3)) * np.array([186, 150, 104], dtype=float)
    grain = np.random.default_rng(40).normal(0, 9, (128, 1))
    values += grain[:, :, None] + noise(512, 128, 8, 4, 41)[:, :, None]
    Image.fromarray(values.clip(0, 255).astype("uint8")).filter(ImageFilter.GaussianBlur(0.8)).save(
        FOLDER / "wood.jpg", quality=90
    )


def make_wall():
    # One metre of ribbed steel cladding with a painted band at the bottom.
    image = surface(256, 614, (214, 218, 220), [(80, 2), (2, 1)], 50)
    draw = ImageDraw.Draw(image)
    draw.rectangle([0, 384, 255, 613], fill=(62, 92, 122))
    draw.rectangle([0, 378, 255, 384], fill=(235, 235, 232))
    values = np.asarray(image).astype(float)
    ribs = 1.0 + 0.045 * np.sign(np.sin(np.arange(256) / 256 * 2 * np.pi * 8))
    values *= ribs[None, :, None]
    Image.fromarray(values.clip(0, 255).astype("uint8")).resize((256, 512)).save(
        FOLDER / "wall.jpg", quality=90
    )


def make_door():
    # Roller shutter: horizontal slats, a hazard strip and the door number.
    values = np.ones((512, 512, 3)) * np.array([176, 182, 187], dtype=float)
    values += 14 * np.sin(np.arange(512) / 512 * 2 * np.pi * 22)[:, None, None]
    image = Image.fromarray(values.clip(0, 255).astype("uint8"))
    image.paste(hazard_stripes(512, 36, 26), (0, 476))
    draw = ImageDraw.Draw(image)
    centred_text(draw, 256, 170, "DOCK 1", 84, (52, 62, 74))
    image.save(FOLDER / "door.jpg", quality=90)


def make_sign(name):
    image = Image.new("RGB", (256, 256), (28, 72, 132))
    draw = ImageDraw.Draw(image)
    draw.rectangle([10, 10, 245, 245], outline=WHITE, width=6)
    centred_text(draw, 128, 128, name, 170, WHITE)
    image.save(FOLDER / f"sign_{name}.jpg", quality=90)


if __name__ == "__main__":
    make_floor()
    make_carton()
    make_wood()
    make_wall()
    make_door()
    hazard_stripes(256, 256, 32).save(FOLDER / "hazard.jpg", quality=90)
    for letter in "ABCD":
        make_sign(letter)
