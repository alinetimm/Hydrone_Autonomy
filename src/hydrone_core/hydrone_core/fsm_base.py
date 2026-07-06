from __future__ import annotations


class SustainedGuard:
    """Guarda temporal: True apenas quando ``cond`` se mantém contínua por
    ``duration`` segundos."""

    def __init__(self, duration: float) -> None:
        self.duration = float(duration)
        self._t_inicio: float | None = None

    def update(self, cond: bool, now: float) -> bool:
        if not cond:
            self._t_inicio = None
            return False
        if self._t_inicio is None:
            self._t_inicio = now
        return (now - self._t_inicio) >= self.duration

    def reset(self) -> None:
        self._t_inicio = None


class Freshness:
    """Marca a última chegada de um dado e informa se está obsoleto (timeout)."""

    def __init__(self, timeout: float) -> None:
        self.timeout = float(timeout)
        self._t_ultimo: float | None = None

    def touch(self, now: float) -> None:
        self._t_ultimo = now

    def stale(self, now: float) -> bool:
        if self._t_ultimo is None:
            return True
        return (now - self._t_ultimo) > self.timeout