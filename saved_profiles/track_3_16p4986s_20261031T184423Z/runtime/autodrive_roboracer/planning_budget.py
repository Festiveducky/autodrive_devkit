"""Cooperative offline-search deadlines with bounded individual solver calls."""
import time


def expired(deadline):
    return deadline is not None and time.monotonic() >= deadline


def solver_budget(deadline):
    if deadline is None:
        return {}
    return dict(time_limit=max(.001, min(5., deadline-time.monotonic())))
