"""D1-D3 scene factories."""
from . import d1, d2, d3

SCENES = {"D1": d1, "D2": d2, "D3": d3}


def make(task: str, case: int = 1):
    task = task.upper()
    if task not in SCENES:
        raise ValueError(f"Unknown task {task!r}; choose D1, D2 or D3")
    return SCENES[task].make(case)
