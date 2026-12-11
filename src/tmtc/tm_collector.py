__author__ = "Aleksa Stanivuk"
__maintainer__ = "Louis Burtz"
__email__ = "ljburtz@jaops.com"

import copy
import threading
from typing import Any, Iterable, Mapping


class TMCollector:
    """
    Holds the latest (single) value of every defined TM parameter

    Functions as a bridge between the flight software and Yamcs publication
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()  # protects the stored values in case updates come from threads other than the sender's (for example ROS2 callbacks)
        self._values: dict[str, Any] = {}

    def define_parameter(self, name: str) -> None:
        self.define_parameters([name])

    def define_parameters(self, names: Iterable[str]) -> None:
        names = list(names)
        with self._lock:
            # validate first, so that a duplicate name does not leave a partial definition behind
            seen = set()
            for name in names:
                if name in self._values or name in seen:
                    raise ValueError(f"TM parameter '{name}' is already defined")
                seen.add(name)
            for name in names:
                self._values[name] = None

    def is_defined(self, name: str) -> bool:
        return name in self._values

    def get_parameter_names(self) -> list[str]:
        # preserves definition order, which can be relied upon for the packet layout
        return list(self._values)

    def update(self, name: str, value: Any) -> None:
        with self._lock:
            self._set(name, value)

    def update_many(self, values: Mapping[str, Any]) -> None:
        with self._lock:
            # validate first, so that a bad name does not leave a partial update behind
            for name in values:
                self._check_defined(name)
            for name, value in values.items():
                self._set(name, value)

    def get(self, name: str) -> Any:
        with self._lock:
            self._check_defined(name)
            return copy.deepcopy(self._values[name])

    def take_snapshot(self) -> dict[str, Any]:
        with self._lock:
            return copy.deepcopy(self._values)

    def _set(self, name: str, value: Any) -> None:
        self._check_defined(name)
        self._values[name] = copy.deepcopy(value)

    def _check_defined(self, name: str) -> None:
        if name not in self._values:
            raise KeyError(f"TM parameter '{name}' is not defined")
