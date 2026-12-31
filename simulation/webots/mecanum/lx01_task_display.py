"""Present camera-confirmed task on an optional, simulated chassis-mounted display."""
import cv2
import numpy as np

from raspberry_pi.task_display import HEIGHT, WIDTH, render_task

DISPLAY_NAME = "lx01_task_display"
DISPLAY_NODE = f"""
    Display {{
      name "{DISPLAY_NAME}"
      translation 0 0 .395
      width {WIDTH} height {HEIGHT}
      children [ Shape {{
        appearance PBRAppearance {{ baseColorMap ImageTexture {{ filtering 0 }} roughness 1 metalness 0 }}
        geometry Plane {{ size .160 .064 }}
      }} ]
    }}"""


class OnboardDisplay:
    def __init__(self, robot, code):
        self.device = robot.s.getDevice(DISPLAY_NAME)
        if self.device is None or (self.device.getWidth(), self.device.getHeight()) != (WIDTH, HEIGHT):
            raise RuntimeError("task display is missing or has an unexpected resolution")
        self.code = code
        self.completed = set()
        self.frames = robot.result["display_frames"] = []
        self.draw(robot, "confirmed")

    def counts(self):
        picks = sum(operation in ("raw_pick", "rough_pick") for operation, _ in self.completed)
        return picks, len(self.completed) - picks

    def confirm(self, robot, operation, piece):
        if operation not in ("raw_pick", "rough_pick", "rough_place", "staging_place"):
            raise ValueError("unknown competition display operation")
        if (operation, piece) in self.completed:
            return
        self.completed.add((operation, piece))
        self.draw(robot, operation, piece)

    def draw(self, robot, operation, piece=None):
        picks, places = self.counts()
        frame = render_task(self.code, picks, places)
        image = self.device.imageNew(frame.tobytes(), self.device.RGB, WIDTH, HEIGHT)
        if not image:
            raise RuntimeError("could not allocate task display image")
        self.device.imagePaste(image, 0, 0, False)
        self.device.imageDelete(image)
        self.capture(robot, operation, piece)

    def capture(self, robot, operation, piece=None):
        """Read back actual display pixels, also at garage entry without repainting."""
        image = self.device.imageCopy(0, 0, WIDTH, HEIGHT)
        if not image:
            raise RuntimeError("could not read back task display")
        name = f"task_display_{len(self.frames):02d}.png"
        self.device.imageSave(image, str(robot.out / name))
        self.device.imageDelete(image)
        picks, places = self.counts()
        actual = cv2.imread(str(robot.out / name))
        if actual is None or not np.array_equal(actual, render_task(self.code, picks, places)):
            raise RuntimeError(f"task display pixels disagree at {operation}")
        self.frames.append(dict(image=name, time_s=robot.s.getTime(), event=operation, piece=piece,
                                text=self.code, picks=picks, places=places))


def display_confirmation(robot, operation, piece):
    display = getattr(robot, "task_display", None)
    if display is not None:
        display.confirm(robot, operation, piece)

def audit_task_display(folder, result, code, *, items, batches):
    """Verify each saved framebuffer against the scanned order and terminal field counts."""
    from raspberry_pi.task_plan import competition_task
    task = competition_task(code)
    expected = [("confirmed", None)]
    for batch in range(batches):
        pieces = [colour + 6 * batch for colour in task["batches"][batch][:items]]
        stations = ("raw_pick", "rough_place", "rough_pick", "staging_place") if batches == 2 else ("raw_pick", "staging_place")
        for station in stations:
            expected.extend((station, piece) for piece in pieces)
    expected.append(("garage", None))
    rows = result.get("display_frames", [])
    issues = []
    if [(r["event"], r["piece"]) for r in rows] != expected:
        issues.append("display updates do not match the scanned field task")
    last, picks, places = -1., 0, 0
    for index, row in enumerate(rows):
        picks += int(row["event"] in ("raw_pick", "rough_pick"))
        places += int(row["event"] in ("rough_place", "staging_place"))
        if ((row["text"], row["picks"], row["places"]) != (code, picks, places) or
                row["time_s"] <= last or row["image"] != f"task_display_{index:02d}.png"):
            issues.append(f"incorrect display update {index}")
        last = row["time_s"]
        image = cv2.imread(str(folder / row["image"]))
        if image is None or not np.array_equal(image, render_task(code, picks, places)):
            issues.append(f"framebuffer mismatch {index}")
    return dict(ok=not issues, text=code, displayed_picks=picks, displayed_places=places,
                readbacks=len(rows), issues=issues)
