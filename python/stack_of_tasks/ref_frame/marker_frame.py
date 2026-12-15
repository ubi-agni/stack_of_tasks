import traits.api as ta

from stack_of_tasks.marker.trait_marker import IAMarker
from . import RefFrame, RefFrameRegister


@RefFrameRegister.skip
class MarkerFrame(RefFrame):
    marker = ta.Instance(IAMarker, visible=False)

    name = ta.DelegatesTo("marker", "name")
    frame_id = ta.DelegatesTo("marker", "frame_id")
    T = ta.DelegatesTo("marker", "transform")
    scale = ta.DelegatesTo("marker", "scale")

    def __init__(self, marker: IAMarker, **traits):
        super().__init__(**traits, marker=marker)
