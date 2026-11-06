"""Save Z-up orthographic/iso views of the active design to docs/views/."""
import os

import adsk.core

from . import util

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

VIEWS = {  # name: (eye direction from target, up vector)
    "top": ((0, 0, 1), (1, 0, 0)),
    "bottom": ((0, 0, -1), (1, 0, 0)),
    "front": ((1, 0, 0), (0, 0, 1)),
    "left": ((0, 1, 0), (0, 0, 1)),
    "iso": ((1, 1, 0.8), (0, 0, 1)),
    "iso_rear": ((-1, -1, 0.8), (0, 0, 1)),
}


def run(names=None, w=1400, h=1000, dist_cm=80.0):
    util.find_target_design(activate=True)
    vp = util.app().activeViewport
    out = []
    for name, (eye, up) in VIEWS.items():
        if names and name not in names:
            continue
        cam = vp.camera
        cam.isSmoothTransition = False
        cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType if name not in ("iso", "iso_rear") else adsk.core.CameraTypes.PerspectiveCameraType
        tgt = adsk.core.Point3D.create(0, 0, 4.0)
        n = sum(c * c for c in eye) ** 0.5
        cam.target = tgt
        cam.eye = adsk.core.Point3D.create(eye[0] / n * dist_cm, eye[1] / n * dist_cm, 4.0 + eye[2] / n * dist_cm)
        cam.upVector = adsk.core.Vector3D.create(*up)
        vp.camera = cam
        vp.fit()
        path = os.path.join(HERE, "docs", "views", f"{name}.png")
        vp.saveAsImageFile(path, w, h)
        out.append(path)
    return out
