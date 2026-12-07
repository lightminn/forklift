"""A read module whose import outlasts the pool's ready wait (read-pool tests)."""
import time

time.sleep(30)


def read(scene, spec, *, stage, b_openings_through=None, params=None):
    return scene
