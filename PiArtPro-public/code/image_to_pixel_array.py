from PIL import Image
import os

# --- CONFIGURATION ---
INPUT_IMAGE_FILE = 'input.jpg' # << RENAME YOUR IMAGE TO THIS
OUTPUT_C_FILE = 'pixel_data.h'
PIXEL_SIZE = 32

# --- MOTOR COLOR MAPPING ---
# Define the 6 colors your motors correspond to (as RGB tuples).
# This is a simple *example* mapping. Your motors should correspond
# to the 6 physical colors you are sorting.
# (R, G, B) -> Motor Index (0 to 5)
MOTOR_COLOR_MAP = {
    (255, 0, 0): 0,      # Red -> Motor 0
    (0, 255, 0): 1,      # Green -> Motor 1
    (0, 0, 255): 2,      # Blue -> Motor 2
    (255, 255, 0): 3,    # Yellow -> Motor 3
    (255, 255, 255): 4,  # White -> Motor 4
    (0, 0, 0): 5         # Black -> Motor 5
}

def closest_color(r, g, b):
    """Finds the closest color in the MOTOR_COLOR_MAP."""
    min_dist = float('inf')
    closest_motor = -1
    
    # Simple Euclidean distance in RGB space
    for color, motor_index in MOTOR_COLOR_MAP.items():
        cr, cg, cb = color
        # Distance squared avoids slow square root calculation
        distance = (r - cr)**2 + (g - cg)**2 + (b - cb)**2
        
        if distance < min_dist:
            min_dist = distance
            closest_motor = motor_index
            
    return closest_motor

def generate_pixel_array(image_path):
    print(f"Loading image: {image_path}")
    if not os.path.exists(image_path):
        print(f"Error: Image file not found at {image_path}")
        return

    img = Image.open(image_path).convert('RGB')
    
    # 1. Resize to 32x32 (Pixelation step)
    img_pixelated = img.resize((PIXEL_SIZE, PIXEL_SIZE), Image.Resampling.NEAREST)
    img_pixelated.save("output_32x32_preview.png") # Save a preview for verification
    print(f"Image resized to {PIXEL_SIZE}x{PIXEL_SIZE}. Preview saved as 'output_32x32_preview.png'.")

    # 2. Convert to C++ Array format
    cpp_array_data = f"// Automatically generated pixel data from {image_path}\n"
    cpp_array_data += f"// Pixel format: uint8_t motor_index[HEIGHT][WIDTH] = {{ ... }}\n\n"
    cpp_array_data += f"const int IMAGE_WIDTH = {PIXEL_SIZE};\n"
    cpp_array_data += f"const int IMAGE_HEIGHT = {PIXEL_SIZE};\n"
    cpp_array_data += "const uint8_t motor_index[IMAGE_HEIGHT][IMAGE_WIDTH] = {\n"

    pixels = img_pixelated.load()
    
    # Iterate through the 32x32 grid
    for y in range(PIXEL_SIZE):
        row_str = "    {"
        for x in range(PIXEL_SIZE):
            r, g, b = pixels[x, y]
            motor_idx = closest_color(r, g, b)
            
            row_str += f"{motor_idx}"
            if x < PIXEL_SIZE - 1:
                row_str += ", "
        
        row_str += "}"
        if y < PIXEL_SIZE - 1:
            row_str += ","
        row_str += f" // Row {y}\n"
        cpp_array_data += row_str

    cpp_array_data += "};\n"
    
    # 3. Write to .h file
    with open(OUTPUT_C_FILE, 'w') as f:
        f.write(cpp_array_data)
        
    print(f"\nSuccess! C++ array data written to '{OUTPUT_C_FILE}'.")
    print("Copy the contents of this file into your ESP32 Arduino sketch.")

if __name__ == "__main__":
    generate_pixel_array(INPUT_IMAGE_FILE)