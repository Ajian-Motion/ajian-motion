"""Collect only the analytic geometry of the scene made by this solve."""
current = {}

def capture(scene):
    global current
    if isinstance(scene, dict):
        current = scene
