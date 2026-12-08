from PIL import Image
import numpy as np
import matplotlib.pyplot as plt

# ===== 1. CONFIG =====
IMAGE_PATH = "image.bmp"   # change to your bmp filename
WIDTH = 32
HEIGHT = 32

# ===== 2. EXACT PALETTE =====
PALETTE = {
    (255, 0, 0):   (1, "RED"),
    (255, 255, 0): (2, "YELLOW"),
    (0, 255, 0):   (3, "GREEN"),
    (0, 0, 255):   (4, "BLUE"),
    (255, 255, 255):(5, "WHITE"),
    (0, 0, 0):     (6, "BLACK"),
}

ID_TO_RGB = {
    1: (255, 0, 0),
    2: (255, 255, 0),
    3: (0, 255, 0),
    4: (0, 0, 255),
    5: (255, 255, 255),
    6: (0, 0, 0),
    0: (128, 128, 128),  # unknown
}

def get_exact_color_id(rgb):
    return PALETTE.get(rgb, (0, "UNKNOWN"))[0]

# ===== 3. LOAD IMAGE =====
img = Image.open(IMAGE_PATH).convert("RGB")

if img.size != (WIDTH, HEIGHT):
    raise ValueError(f"Image must be 32x32. Found: {img.size}")

pixels = np.array(img)

# ===== 4. SIMULATE MACHINE READING =====
# top-to-bottom, left-to-right interpreted image
color_id_grid = np.zeros((HEIGHT, WIDTH), dtype=int)
interpreted_img = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)

for y in range(HEIGHT):
    for x in range(WIDTH):
        rgb = tuple(pixels[y, x])
        color_id = get_exact_color_id(rgb)
        color_id_grid[y, x] = color_id
        interpreted_img[y, x] = ID_TO_RGB[color_id]

# ===== 5. SAVE RESULT =====
Image.fromarray(interpreted_img).save("interpreted_output.png")

# ===== 6. PRINT GRID =====
print("\nColor ID Grid:")
for y in range(HEIGHT):
    row = " ".join(str(color_id_grid[y, x]) for x in range(WIDTH))
    print(f"R{y:02d}: {row}")

# ===== 7. SHOW ORIGINAL VS INTERPRETED =====
plt.figure(figsize=(10, 5))

plt.subplot(1, 2, 1)
plt.imshow(pixels)
plt.title("Original BMP")
plt.axis("off")

plt.subplot(1, 2, 2)
plt.imshow(interpreted_img)
plt.title("Machine Interpreted Output")
plt.axis("off")

plt.tight_layout()
plt.show()

print("\nSaved interpreted image as: interpreted_output.png")