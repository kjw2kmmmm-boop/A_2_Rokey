"""
In-memory history adapter for PKG-07 (mock only, no DB or ROS).

The official event fields, ROS message types and DB schema are not decided
yet (MODULE_INTERFACE_SPEC I08/I09), so this package only provides a
deterministic in-memory adapter that tests the central idempotence and
ordering rules. It must not be treated as the real DB contract.
"""
from solvent.history.mock_history import (
    HistoryEvent,
    HistoryResult,
    MockHistory,
)

__all__ = ['HistoryEvent', 'HistoryResult', 'MockHistory']
