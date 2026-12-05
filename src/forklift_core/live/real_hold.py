"""The SLAM hold's limit over the extract (docs/plans/2026-12-03-real-full-pipeline.md, transport plan PR-a 5).

The real truck's hold begins in the approach and is released at the stand after the extract, so a 1.34 m insert and a
0.65 m extract pass ``real_autonomy.HOLD_MAX_M`` (1.5 m). The base limit is not raised; instead one hold of one mission
gets, at its extract entry, ``extract_limit(h0, L_extract)`` = max(base, h0 + L_extract + ``EXTRACT_MARGIN_M``): the
extension exists only when the base's rest does not cover the extract, and then the travel past the entry is bounded
by the extract and its margin. The key is (mission id, hold start); only a real authority stop (the permit's
``on_stop``), the outputs closing, another mission or a new hold discard it -- never a wait frame."""

from __future__ import annotations

from forklift_core.live.real_autonomy import HOLD_MAX_M

EXTRACT_MARGIN_M = 0.05


def extract_limit(h0_m: float, extract_m: float, *, base_m: float = HOLD_MAX_M) -> float:
    """The hold's limit past its extract entry: never below ``base_m``."""
    return max(float(base_m), float(h0_m) + float(extract_m) + EXTRACT_MARGIN_M)


class HoldAllowance:
    """One hold's extension: granted once per key, read for that key only, discarded for good."""

    def __init__(self, base_m: float = HOLD_MAX_M) -> None:
        self.base_m = float(base_m)
        self.key = None
        self.value: float | None = None
        self._spent: set = set()  # keys granted or discarded: not granted again

    def limit(self, key) -> float:
        return self.value if key is not None and key == self.key and self.value is not None else self.base_m

    def grant(self, key, h0_m: float, extract_m: float) -> float | None:
        """The limit for ``key`` from its extract entry; None when this key was granted or discarded already."""
        if key is None or key in self._spent:
            return None
        self._spent.add(key)
        self.key, self.value = key, extract_limit(h0_m, extract_m, base_m=self.base_m)
        return self.value

    def discard(self) -> None:
        self.key, self.value = None, None


__all__ = ["EXTRACT_MARGIN_M", "HoldAllowance", "extract_limit"]
