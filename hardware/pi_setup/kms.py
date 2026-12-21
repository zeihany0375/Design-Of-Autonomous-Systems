"""Placeholder for Raspberry Pi OS's kms++ (pykms) display bindings.

Picamera2 imports kms at load time only for its DRM monitor preview. The robot
runs headless and publishes images through ROS, so the preview is never used.
Names resolve so the import succeeds; any real use fails loudly.
"""

_MSG = ("DRM preview is not available on this Ubuntu setup (kms++ is not "
        "installed). Use ROS image topics instead.")


class _Names(type):
    def __getattr__(cls, name):
        if name.startswith("__"):
            raise AttributeError(name)
        return name  # e.g. PixelFormats.RGB888 -> "RGB888", only used as a lookup key


class PixelFormats(metaclass=_Names):
    pass


def __getattr__(name):
    if name.startswith("__"):
        raise AttributeError(name)

    def unavailable(*args, **kwargs):
        raise RuntimeError(f"kms.{name}: {_MSG}")
    return unavailable
