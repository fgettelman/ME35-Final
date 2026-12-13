# make_tags.py - makes the ArUco tags to print:  python make_tags.py
# Needs:  pip install "opencv-python>=4.7" pillow
#
# Saves tags/tags.pdf: one tag per US Letter page, with the black square exactly TAG_MM wide.
# PRINT THE PDF AT "ACTUAL SIZE" / 100% (not "fit to page"), then check the square with a ruler.
# It also saves one PNG per tag (same size information, for other printing tools).
# Keep the white border around each tag: the camera needs it to find the tag.
import os
import cv2
import numpy as np
from PIL import Image

ARUCO_DICT = cv2.aruco.DICT_4X4_50   # must match tracker.py
TAG_MM = 100                         # side of the black square; must match TAG_MM in tracker.py
TAGS = [                             # (ID, label) - the IDs must match tracker.py
    (0, "ROBOT"),
    (1, "ZONE B"),
    (2, "ZONE A"),
    (3, "ZONE C"),
    (4, "DRAWING"),
    (5, "HOME"),
]
TAG_PX = 600                         # black square in pixels
DPI = TAG_PX / (TAG_MM / 25.4)       # so that TAG_PX pixels print as TAG_MM
PAGE_W, PAGE_H = round(8.5 * DPI), round(11 * DPI)   # US Letter
BORDER_PX = round(15 / 25.4 * DPI)   # 15 mm white border around the square

dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
os.makedirs("tags", exist_ok=True)
pages = []

for tag_id, label in TAGS:
    page = np.full((PAGE_H, PAGE_W), 255, np.uint8)
    tag = cv2.aruco.generateImageMarker(dictionary, tag_id, TAG_PX)
    x0 = (PAGE_W - TAG_PX) // 2
    y0 = round(30 / 25.4 * DPI)                          # 30 mm from the top of the page
    page[y0:y0 + TAG_PX, x0:x0 + TAG_PX] = tag

    # Dotted cut line around the white border
    x1, y1 = x0 - BORDER_PX, y0 - BORDER_PX
    x2, y2 = x0 + TAG_PX + BORDER_PX, y0 + TAG_PX + BORDER_PX
    for i in range(x1, x2, 20):
        page[y1, i:i + 8] = 160
        page[y2, i:i + 8] = 160
    for i in range(y1, y2, 20):
        page[i:i + 8, x1] = 160
        page[i:i + 8, x2] = 160

    # Text well below the cut line, so the camera never sees it next to the tag.
    # The top of the page is the tag's "front": on the robot it points the way the robot drives;
    # on the drawing tag it points at the 3-lane grid (towards the robot).
    y = y2 + 70
    for text, scale, thick in [("%s  (ID %d)" % (label, tag_id), 1.4, 2),
                               ("top of the page = front", 1.0, 1),
                               ("black square must measure %d mm:" % TAG_MM, 0.8, 1),
                               ("print at Actual Size / 100%, not Fit to Page", 0.8, 1),
                               ("cut along the dotted line, keeping the white border", 0.8, 1)]:
        cv2.putText(page, text, (x1, y), cv2.FONT_HERSHEY_SIMPLEX, scale, 0, thick)
        y += 50

    img = Image.fromarray(page)
    name = "tags/tag_%d_%s.png" % (tag_id, label.replace(" ", "_").lower())
    img.save(name, dpi=(DPI, DPI))
    pages.append(img)
    print("Saved", name)

pages[0].save("tags/tags.pdf", save_all=True, append_images=pages[1:], resolution=DPI)
print("Saved tags/tags.pdf  (print at Actual Size / 100%%, black square = %d mm)" % TAG_MM)
