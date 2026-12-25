"""PhysX loaded plate contacts accumulated between 60 Hz trace samples."""

import math


COUNTER = (
    "/World/Kitchen/Kitchen_Cabinet002/Kitchen_Cabinet002/Collisions/"
    "Kitchen_Cabinet002_C021_Shape"
)


class Contact:
    """Create before reset, read after each set of physics substeps, then close."""

    def __init__(self, stage, tips, plate):
        from omni.physx import get_physx_simulation_interface
        from pxr import PhysicsSchemaTools, PhysxSchema, UsdPhysics

        counter = stage.GetPrimAtPath(COUNTER)
        if not counter or not counter.HasAPI(UsdPhysics.CollisionAPI):
            raise ValueError(f"Missing target counter collider {COUNTER}")
        if len(tips) != 4 or not all(
            p and p.HasAPI(UsdPhysics.RigidBodyAPI) for p in (*tips, plate)
        ):
            raise ValueError("Expected four fingertip rigid bodies (LL, LR, RL, RR) and a plate body")

        def body_id(prim):
            return PhysicsSchemaTools.sdfPathToInt(prim.GetPath())

        self.plate = body_id(plate)
        self.counter = body_id(counter)
        self.fingers = {body_id(p): i for i, p in enumerate(tips[2:])}
        self._hits = [False] * 3
        PhysxSchema.PhysxContactReportAPI.Apply(plate).CreateThresholdAttr().Set(0.0)
        self._subscription = get_physx_simulation_interface().subscribe_contact_report_events(
            self._contacts
        )

    def _contacts(self, headers, data):
        for pair in headers:
            if not pair.num_contact_data:
                continue
            if pair.actor0 == self.plate:
                other, shape = pair.actor1, pair.collider1
            elif pair.actor1 == self.plate:
                other, shape = pair.actor0, pair.collider0
            else:
                continue
            # A cabinet body includes many different surfaces. Count only C021.
            index = 2 if shape == self.counter else self.fingers.get(other)
            if index is None or self._hits[index]:
                continue
            start = pair.contact_data_offset
            # Same single-contact impulse threshold (N s) as kitchen_cycle_capture.
            for j in range(start, start + pair.num_contact_data):
                if math.hypot(*data[j].impulse) > 1e-5:
                    self._hits[index] = True
                    break

    def read(self):
        hits, self._hits = self._hits, [False] * 3
        return hits

    def close(self):
        # The PhysX subscription is owned by its Python handle.
        self._subscription = None
