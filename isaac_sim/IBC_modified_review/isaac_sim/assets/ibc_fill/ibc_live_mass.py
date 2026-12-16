"""Isaac Sim: attach the review fill quantity to the live rigid-body mass."""

import asyncio

import numpy as np
import omni.kit.app
import omni.physics.tensors as tensors
import omni.timeline
import omni.usd


class MassLink:
    def __init__(self, body_path="/World/IBC/Base"):
        self.stage = omni.usd.get_context().get_stage()
        self.body_path = body_path
        fill = self.stage.GetPrimAtPath(body_path + "/Fill")
        if not fill:
            raise ValueError(f"Fill prim missing below {body_path}")
        self.volume = fill.GetAttribute("fill:volumeLiters")
        self.handle_mass = 0.27
        self.tare = fill.GetAttribute("fill:emptyMassKg").Get() - self.handle_mass
        self.density = fill.GetAttribute("fill:fluidDensityKgPerLiter").Get()
        self.data = np.zeros((1, 1), dtype=np.float32)
        self.indices = np.array([0], dtype=np.int32)
        self.timeline = omni.timeline.get_timeline_interface()
        self.sim = None
        self.body = None
        self.last_mass = None
        self.pending = None
        self.events = self.timeline.get_timeline_event_stream().create_subscription_to_pop(
            self._on_timeline
        )

    def _on_timeline(self, event):
        if event.type == int(omni.timeline.TimelineEventType.STOP):
            self._unbind()
        elif event.type == int(omni.timeline.TimelineEventType.PLAY) and self.body is None:
            self.start()

    def start(self):
        if self.pending is None:
            self.pending = asyncio.ensure_future(self._bind())

    async def _bind(self):
        try:
            app = omni.kit.app.get_app()
            await app.next_update_async()
            await app.next_update_async()
            if not self.timeline.is_playing():
                return
            self.sim = tensors.create_simulation_view("numpy")
            self.sim.set_subspace_roots("/")
            self.body = self.sim.create_rigid_body_view(self.body_path)
            if self.body is None or self.body.count != 1:
                raise RuntimeError(f"Expected one live PhysX rigid body at {self.body_path}")
            self._update()
            self.updates = app.get_update_event_stream().create_subscription_to_pop(self._update)
        except Exception:
            self.body = self.sim = None
            raise
        finally:
            self.pending = None

    def _update(self, _event=None):
        if not self.timeline.is_playing() or omni.usd.get_context().get_stage() != self.stage:
            return
        frame = self.timeline.get_current_time() * self.stage.GetTimeCodesPerSecond()
        mass = self.tare + self.density * self.volume.Get(frame)
        if self.last_mass == mass:
            return
        self.data[0, 0] = mass
        self.body.set_masses(self.data, self.indices)
        self.last_mass = mass

    def get_mass_kg(self):
        return None if self.body is None else float(self.body.get_masses()[0, 0]) + self.handle_mass

    def _unbind(self):
        if self.pending is not None:
            self.pending.cancel()
            self.pending = None
        self.updates = self.body = self.sim = self.last_mass = None

    def close(self):
        self._unbind()
        self.events = None


def install(body_path="/World/IBC/Base"):
    link = MassLink(body_path)
    if link.timeline.is_playing():
        link.start()
    return link
