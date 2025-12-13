import cv2
import numpy as np

# Image dimensions (High res for clarity)
width = 800  # Representing 0.8m total width
height = 800 # A square tile
img = np.zeros((height, width, 3), np.uint8) # Black background

# Colors
white = (255, 255, 255)

# 1. Solid Divider Line (Center of road)
# Located at 50% of width (representing the gap between the two 40cm lanes)
cv2.line(img, (400, 0), (400, 800), white, 10) 

# 2. Dashed Lines (Center of each lane)
# Left Lane Center = 25% of width (pixel 200)
# Right Lane Center = 75% of width (pixel 600)
lane_centers = [200, 600]
dash_length = 50
gap_length = 50

for x in lane_centers:
    for y in range(0, height, dash_length + gap_length):
        cv2.line(img, (x, y), (x, y + dash_length), white, 5)

# Save the file
cv2.imwrite("road_texture.png", img)
print("road_texture.png created!")