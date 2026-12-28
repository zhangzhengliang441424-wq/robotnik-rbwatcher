"""One wall-clock budget per allocation proposal, shared by all solvers in a round."""
from contextlib import contextmanager
from contextvars import ContextVar
from time import perf_counter

_deadline = ContextVar('allocation_deadline', default=None)


def remaining(default):
    deadline = _deadline.get()
    if deadline is None:
        return default
    seconds = deadline - perf_counter()
    if seconds <= 0:
        raise TimeoutError('Allocation decision timed out')
    return seconds


def allocation_limit(seconds, source):
    # Offline deterministic experiments may disable the wall-clock deadline with 0.
    if source == 'model' and seconds == 0:
        return None
    # The field interlock must be polled promptly, even for built-in methods.
    return min(seconds, 2.) if source == 'field' else seconds


@contextmanager
def decision_budget(seconds):
    token = _deadline.set(perf_counter() + seconds if seconds is not None else None)
    try:
        yield
        remaining(None)  # Discard late returns before validating or committing any routes.
    finally:
        _deadline.reset(token)
