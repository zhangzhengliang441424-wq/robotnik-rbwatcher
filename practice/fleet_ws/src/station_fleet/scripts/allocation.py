"""Robot selection policy. Coordinates are metres in robot_map, speeds in m/s."""
import math


def choose_robot(task, candidates):
    """Return the ID of an eligible robot or None to defer the task.

    task contains id, skill and xy. candidates maps each eligible robot ID to
    its current xy, navigation speed and skills. This function also runs when
    interrupted work is offered again.
    """
    return min(candidates, key=lambda robot: (
        math.dist(candidates[robot]["xy"], task["xy"]) / candidates[robot]["speed"], robot),
        default=None)
