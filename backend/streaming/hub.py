"""WebSocket fan-out. Publishing happens from the simulation thread."""

from __future__ import annotations

import asyncio
from collections import defaultdict


class StreamHub:
    def __init__(self) -> None:
        self.loop: asyncio.AbstractEventLoop | None = None
        self.subscribers: dict[str, set[asyncio.Queue]] = defaultdict(set)
        self.sequence: dict[str, int] = defaultdict(int)

    def subscribe(self, simulation_id: str) -> asyncio.Queue:
        queue: asyncio.Queue = asyncio.Queue(maxsize=4)
        self.subscribers[simulation_id].add(queue)
        return queue

    def unsubscribe(self, simulation_id: str, queue: asyncio.Queue) -> None:
        self.subscribers[simulation_id].discard(queue)

    def publish(self, simulation_id: str, message_type: str, payload: dict) -> None:
        if self.loop is None:
            return
        self.sequence[simulation_id] += 1
        message = {
            "type": message_type,
            "simulation_id": simulation_id,
            "sequence": self.sequence[simulation_id],
            "schema_version": 1,
            "sim_time": payload.get("sim_time", 0.0),
            "data": payload,
        }
        for queue in list(self.subscribers.get(simulation_id, ())):
            self.loop.call_soon_threadsafe(self._offer, queue, message)

    @staticmethod
    def _offer(queue: asyncio.Queue, message: dict) -> None:
        if queue.full():
            try:
                queue.get_nowait()
            except asyncio.QueueEmpty:
                return
        try:
            queue.put_nowait(message)
        except asyncio.QueueFull:
            return
