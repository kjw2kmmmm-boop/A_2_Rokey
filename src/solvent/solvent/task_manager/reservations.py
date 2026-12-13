"""
범용 자원 예약 장부 (순수 Python, ROS 비의존).

IBC, 스테이션, 로봇, 구역처럼 종류가 다른 자원을 소유자 ID 기준으로
전부 예약하거나 전혀 예약하지 않는(all-or-nothing) 방식으로 관리한다.
실제 로봇 제어나 물리적 안전 정책, 시간 기반 자동 해제는 포함하지 않는다.
공유 상태는 내부 잠금으로 보호한다.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import threading
from types import MappingProxyType
from typing import Iterable, Mapping


class ReservationError(Exception):
    """예약 처리 중 발생한 오류의 공통 기반 클래스."""


class InvalidOwnerError(ReservationError, ValueError):
    """소유자 ID가 문자열이 아니거나 비어 있을 때 발생한다."""


class InvalidResourceError(ReservationError, ValueError):
    """자원 요청이 비었거나 자원 형식이 잘못됐을 때 발생한다."""


class ResourceKind(str, Enum):
    """예약 가능한 자원의 종류."""

    IBC = 'ibc'
    STATION = 'station'
    ROBOT = 'robot'
    ZONE = 'zone'


@dataclass(frozen=True)
class Resource:
    """종류와 이름으로 식별되는 불변 자원."""

    kind: ResourceKind
    name: str

    def __post_init__(self) -> None:
        """생성 시 자원 종류와 이름을 검증한다."""
        if not isinstance(self.kind, ResourceKind):
            raise InvalidResourceError('자원 종류는 ResourceKind여야 합니다.')
        if not isinstance(self.name, str) or not self.name.strip():
            raise InvalidResourceError('자원 이름은 비어 있지 않은 문자열이어야 합니다.')


class ReservationConflictError(ReservationError):
    """요청한 자원을 다른 소유자가 이미 점유하고 있을 때 발생한다."""

    def __init__(self, conflicts: Iterable[Resource]) -> None:
        """충돌한 자원 목록을 보관하고 메시지를 만든다."""
        self.conflicts: tuple[Resource, ...] = tuple(conflicts)
        joined = ', '.join(
            f'{resource.kind.value}:{resource.name}'
            for resource in self.conflicts
        )
        super().__init__(f'이미 다른 소유자가 예약한 자원: {joined}')


def _validate_owner_id(owner_id: str) -> str:
    """소유자 ID가 비어 있지 않은 문자열인지 확인하고 그대로 돌려준다."""
    if not isinstance(owner_id, str):
        raise InvalidOwnerError('소유자 ID는 문자열이어야 합니다.')
    if not owner_id.strip():
        raise InvalidOwnerError('소유자 ID는 비어 있을 수 없습니다.')
    return owner_id


def _normalize_resources(resources: Iterable[Resource]) -> tuple[Resource, ...]:
    """요청 자원을 검증하고 중복을 제거한 불변 튜플로 만든다."""
    if isinstance(resources, (str, bytes)):
        raise InvalidResourceError('자원 목록은 Resource의 반복 가능 객체여야 합니다.')
    try:
        materialized = list(resources)
    except TypeError as exc:
        raise InvalidResourceError('자원 목록을 반복할 수 없습니다.') from exc
    if not materialized:
        raise InvalidResourceError('자원 요청은 비어 있을 수 없습니다.')
    unique: dict[Resource, None] = {}
    for resource in materialized:
        if not isinstance(resource, Resource):
            raise InvalidResourceError('자원은 Resource 인스턴스여야 합니다.')
        unique.setdefault(resource, None)
    return tuple(unique)


class ReservationBook:
    """
    스레드 안전한 범용 자원 예약 장부.

    소유자 ID는 호출자가 넘기며, 한 번 예약에 사용한 ID는 그대로 유지된다.
    모든 변경은 내부 잠금 안에서 원자적으로 적용된다.
    """

    def __init__(self) -> None:
        """빈 예약 장부를 만든다."""
        self._lock = threading.Lock()
        self._owners: dict[Resource, str] = {}

    def claim(
        self,
        owner_id: str,
        resources: Iterable[Resource],
    ) -> tuple[Resource, ...]:
        """
        요청한 자원을 전부 예약하거나 하나도 예약하지 않는다.

        이미 같은 소유자가 가진 자원은 중복 오류 없이 유지한다.
        다른 소유자가 가진 자원이 하나라도 있으면 아무것도 바꾸지 않고
        ``ReservationConflictError`` 를 발생시킨다.
        반환값은 이 호출로 상태가 변경된 자원이다.
        """
        owner = _validate_owner_id(owner_id)
        requested = _normalize_resources(resources)
        with self._lock:
            conflicts = [
                resource
                for resource in requested
                if self._owners.get(resource) not in (None, owner)
            ]
            if conflicts:
                raise ReservationConflictError(conflicts)
            newly = tuple(
                resource for resource in requested
                if resource not in self._owners
            )
            for resource in newly:
                self._owners[resource] = owner
            return newly

    def release(
        self,
        owner_id: str,
        resources: Iterable[Resource],
    ) -> tuple[Resource, ...]:
        """
        소유자 본인만 자원을 해제할 수 있으며, 반복 해제는 무시한다.

        이미 해제됐거나 애초에 예약되지 않은 자원은 오류 없이 건너뛴다.
        다른 소유자가 가진 자원이 하나라도 있으면 아무것도 바꾸지 않고
        ``ReservationConflictError`` 를 발생시킨다.
        반환값은 이 호출로 상태가 변경된 자원이다.
        """
        owner = _validate_owner_id(owner_id)
        requested = _normalize_resources(resources)
        with self._lock:
            conflicts = [
                resource
                for resource in requested
                if self._owners.get(resource) not in (None, owner)
            ]
            if conflicts:
                raise ReservationConflictError(conflicts)
            released = tuple(
                resource for resource in requested
                if self._owners.get(resource) == owner
            )
            for resource in released:
                del self._owners[resource]
            return released

    def snapshot(self) -> Mapping[Resource, str]:
        """
        현재 예약 상태의 불변 사본을 반환한다.

        반환된 매핑은 읽기 전용이며, 이후 장부가 바뀌어도 영향을 받지 않는다.
        """
        with self._lock:
            return MappingProxyType(dict(self._owners))


__all__ = [
    'InvalidOwnerError',
    'InvalidResourceError',
    'ReservationBook',
    'ReservationConflictError',
    'ReservationError',
    'Resource',
    'ResourceKind',
]
