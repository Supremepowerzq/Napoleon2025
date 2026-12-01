"""Validate live camera snapshots used by AutoNav."""

import time
from typing import Optional

import numpy as np

from .config import (
    CHECKPOINT_VIEW_MAX_AGE_S,
    CHECKPOINT_VIEW_MIN_CONTRAST,
    CHECKPOINT_VIEW_SIZE,
)

_Y, _X = np.ogrid[-1:1:complex(CHECKPOINT_VIEW_SIZE), -1:1:complex(CHECKPOINT_VIEW_SIZE)]
_VIEW_MASK = _X**2 + _Y**2 <= 0.8**2


def _has_contrast(image: bytes) -> bool:
    if not isinstance(image, bytes) or len(image) != CHECKPOINT_VIEW_SIZE**2:
        return False
    pixels = np.frombuffer(image, dtype=np.uint8).reshape(CHECKPOINT_VIEW_SIZE, CHECKPOINT_VIEW_SIZE)
    return bool(pixels[_VIEW_MASK].std() >= CHECKPOINT_VIEW_MIN_CONTRAST)


def usable_view(visual: dict) -> Optional[bytes]:
    stamp = visual.get("checkpoint_frame_timestamp", 0.0)
    image = visual.get("checkpoint_frame")
    if not isinstance(stamp, (int, float)) or not 0 <= time.monotonic() - stamp <= CHECKPOINT_VIEW_MAX_AGE_S:
        return None
    return image if _has_contrast(image) else None
