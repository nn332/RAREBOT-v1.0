from .core import CoreMixin
from .kin import KinematicsMixin
from .planar import PlanarMixin
from .motion import MotionMixin
from .lay_down import LayDownMixin
from .trajectory_io import TrajectoryIOMixin


class ROSBridge(CoreMixin, KinematicsMixin, PlanarMixin,
                MotionMixin, LayDownMixin, TrajectoryIOMixin):
    def __init__(self, cfg, offline):
        self.cfg = cfg
        self.offline = offline
        self._last_lay_down_traj = None
        CoreMixin.__init__(self)
