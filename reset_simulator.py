"""Offline-only reset workflow demonstration.

All requests, responses and follow-up samples are invented fixtures.
No wire protocol, transport, robot state or motion-control integration.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class Outcome(str, Enum):
    BLOCKED = "blocked"
    REJECTED = "rejected"
    TIMEOUT = "timeout"
    UNVERIFIED = "unverified"
    STILL_ACTIVE = "still_active"
    REPORTED_CLEAR = "reported_clear"


@dataclass(frozen=True)
class Scenario:
    title: str
    safety_fault: bool
    response: bool | None
    follow_up: tuple[str, ...] | None
    fresh: bool = True


SCENARIOS = (
    Scenario("Учебная ошибка: подтверждение и исчезновение", False, True, ()),
    Scenario("Подтверждение, но ошибка остаётся", False, True, ("DEMO_FAULT",)),
    Scenario("Отказ в сбросе", False, False, ("DEMO_FAULT",)),
    Scenario("Нет ответа", False, None, None),
    Scenario("Ответ есть, свежей телеметрии нет", False, True, (), False),
    Scenario("Неисправность защитной цепи (пример 0x0203)", True, True, ()),
    Scenario("Ответ есть, статус не получен", False, True, None),
)


@dataclass(frozen=True)
class SimulationResult:
    outcome: Outcome
    events: tuple[str, ...]

    def report(self):
        return "\n".join(("СИМУЛЯЦИЯ — НЕТ ПОДКЛЮЧЕНИЯ К РОБОТУ", "",
                           *self.events, "", "Результат: " + self.outcome.value,
                           "Разрешение движения не выдаётся."))


def simulate(scenario: Scenario) -> SimulationResult:
    """Evaluate one fixed fixture; no I/O and no call to a real controller."""
    events = ["Начальное состояние: " +
              ("модель неисправности защитной цепи" if scenario.safety_fault else "DEMO_FAULT")]
    if scenario.safety_fault:
        events.append("Запрос заблокирован в имитаторе; требуется штатная диагностика.")
        return SimulationResult(Outcome.BLOCKED, tuple(events))
    events.append("Создан локальный учебный запрос Clear Error (без сетевого пакета).")
    if scenario.response is None:
        events.append("Ответ имитатора отсутствует.")
        return SimulationResult(Outcome.TIMEOUT, tuple(events))
    if scenario.response is not True:
        events.append("Имитатор отклонил запрос.")
        return SimulationResult(Outcome.REJECTED, tuple(events))
    events.append("Имитатор подтвердил приём запроса.")
    if scenario.follow_up is None or not scenario.fresh:
        events.append("Актуальный статус после запроса отсутствует.")
        return SimulationResult(Outcome.UNVERIFIED, tuple(events))
    if scenario.follow_up:
        events.append("В повторном статусе: " + ", ".join(scenario.follow_up))
        return SimulationResult(Outcome.STILL_ACTIVE, tuple(events))
    events.append("В повторном учебном статусе кодов ошибок нет.")
    return SimulationResult(Outcome.REPORTED_CLEAR, tuple(events))
