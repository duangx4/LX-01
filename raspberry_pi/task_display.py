"""Render the confirmed task and counts for a display backend or saved image."""
from .task_plan import competition_task

WIDTH = 640
HEIGHT = 256


def render_task(text, picks=0, places=0):
    """Return a BGR frame with a fixed code line and two independent field counts."""
    import cv2
    import numpy as np

    code = competition_task(text)["text"]
    if any(type(n) is not int or not 0 <= n <= 12 for n in (picks, places)):
        raise ValueError("expected field pick/place counts between zero and twelve")
    frame = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
    for label, baseline in ((code, 63), (f"PICK {picks:02}", 148), (f"PLACE {places:02}", 232)):
        # A 52 px cap line on the fixture's 640 px / 160 mm display is 13 mm high.
        image = np.zeros((72, 1100), np.uint8)
        cv2.putText(image, label, (3, 59), cv2.FONT_HERSHEY_SIMPLEX, 2.35, 255, 4, cv2.LINE_8)
        x, y, w, h = cv2.boundingRect(image)
        glyphs = image[y:y+h, x:x+w]
        if w > WIDTH-24:
            glyphs = cv2.resize(glyphs, (WIDTH-24, h), interpolation=cv2.INTER_NEAREST)
        frame[baseline-h:baseline, 12:12+glyphs.shape[1]] = glyphs[:, :, None]
    return frame
