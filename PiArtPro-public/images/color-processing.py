from PIL import Image

# Open BMP image
img = Image.open("input.bmp").convert("RGB")

# Process every pixel
pixels = img.load()

for y in range(img.height):
    for x in range(img.width):
        r, g, b = pixels[x, y]

        # Detect green pixels
        if g > r * 1.2 and g > b * 1.2:
            pixels[x, y] = (255, 255, 255)  # White

# Save result
img.save("output.bmp")

print("Done! Green pixels converted to white.")