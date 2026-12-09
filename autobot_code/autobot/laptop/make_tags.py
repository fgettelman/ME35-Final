# make_tags.py - makes the ArUco tags to print:  python make_tags.py
# Needs:  pip install "opencv-python>=4.7"
# Saves one PNG per tag in tags/, plus tags/all_tags.png with all of them on one sheet.
# Print them all at the SAME size: the black square must be TAG_MM in tracker.py (100 mm),
# so check it with a ruler. Keep the white border: the camera needs it to find the tag.
import os
import cv2
import numpy as np

ARUCO_DICT = cv2.aruco.DICT_4X4_50   # must match tracker.py
TAGS = [                             # (ID, label) - the IDs must match tracker.py
    (0, "ROBOT"),
    (1, "ZONE A"),
    (2, "ZONE B"),
    (3, "ZONE C"),
    (4, "DRAWING"),
]
TAG_PX = 600       # size of the black square
BORDER_PX = 100    # white border around it

dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
os.makedirs("tags", exist_ok=True)
pages = []

for tag_id, label in TAGS:
    tag = cv2.aruco.generateImageMarker(dictionary, tag_id, TAG_PX)
    tag = cv2.copyMakeBorder(tag, BORDER_PX, BORDER_PX, BORDER_PX, BORDER_PX,
                             cv2.BORDER_CONSTANT, value=255)
    # Label under the tag, outside the border, so it doesn't confuse the camera.
    # The top of the page is the tag's "front": on the robot it points the way the robot drives;
    # on the drawing tag it points at the 3-lane grid (towards the robot).
    page = np.full((tag.shape[0] + 160, tag.shape[1]), 255, np.uint8)
    page[:tag.shape[0]] = tag
    cv2.putText(page, "%s  (ID %d)" % (label, tag_id), (BORDER_PX, tag.shape[0] + 50),
                cv2.FONT_HERSHEY_SIMPLEX, 1.4, 0, 2)
    cv2.putText(page, "top of the page = front", (BORDER_PX, tag.shape[0] + 120),
                cv2.FONT_HERSHEY_SIMPLEX, 1.0, 0, 1)
    name = "tags/tag_%d_%s.png" % (tag_id, label.replace(" ", "_").lower())
    cv2.imwrite(name, page)
    pages.append(page)
    print("Saved", name)

# All tags on one sheet, 3 across
blank = np.full_like(pages[0], 255)
while len(pages) % 3:
    pages.append(blank)
rows = [np.hstack(pages[i:i + 3]) for i in range(0, len(pages), 3)]
cv2.imwrite("tags/all_tags.png", np.vstack(rows))
print("Saved tags/all_tags.png")
