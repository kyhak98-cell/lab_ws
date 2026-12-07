"""Render only the camera needed by the current integration phase."""

import omni.graph.core as og

CAMERAS = ("ConveyorPickup", "SortTable", "CollectionDeck", "LabADock", "LabAOutput")


class IntegrationCameras:
    def __init__(self, graph_scope):
        self.inputs = {
            name: (
                og.Controller.attribute(f"{graph_scope}/{name}/Render.inputs:enabled"),
                og.Controller.attribute(f"{graph_scope}/{name}/RGB.inputs:enabled"),
            )
            for name in CAMERAS
        }
        for render, rgb in self.inputs.values():
            rgb.set(False)
            render.set(False)
        self.active = None
        self.disabling = False

    def step(self, desired):
        """Call after a rendered frame so RGB cleanup runs before render is disabled."""
        if self.disabling:
            render, _ = self.inputs[self.active]
            render.set(False)
            self.active = None
            self.disabling = False

        if desired == self.active:
            return
        if self.active is not None:
            _, rgb = self.inputs[self.active]
            rgb.set(False)
            self.disabling = True
            return
        if desired is not None:
            render, rgb = self.inputs[desired]
            render.set(True)
            rgb.set(True)
            self.active = desired
            print(f"[cctv] active: {desired}", flush=True)


def camera_for_phase(belt, handoff):
    if belt is not None and belt.phase in ("waiting", "moving", "settling", "stopped"):
        return "ConveyorPickup"
    if handoff.phase == "scanning":
        return "SortTable"
    if handoff.phase == "deck_scan":
        return "CollectionDeck"
    if handoff.phase in ("dock_pending", "dock_scan"):
        return "LabADock"
    if handoff.phase == "lab_cycle" and handoff.output_requested and handoff.output is None:
        return "LabAOutput"
    return None
