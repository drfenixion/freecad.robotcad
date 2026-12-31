"""
The model for Khalil-Kleinfinger (KK) robot representation

The model for Khalil-Kleinfinger (KK) robot representation
for Qt's Model/View architecture.

"""

from ..gui_utils import tr
from ..kk_robot import KKRobot
from .dh_kk_model import DHKKModel


class KKModel(DHKKModel):

    columns = (
            'theta',
            'r',
            'd',
            'alpha',
            'gamma',
            'epsilon',
            'prismatic',
    )
    column_headers = (
            tr('θ (rad)'),
            tr('r (m)'),
            tr('d (m)'),
            tr('α (rad)'),
            tr('ɣ (rad)'),
            tr('ε (m)'),
            tr('Prismatic?'),
    )

    column_tooltips = (
            tr('Θi: angle between X(i-1) and Xi about Zi, in radians.'),
            tr('ri: distance between Oi and X(i-1), in meters.'),
            tr('di: distance between O(i-1) and Zi, in meters.'),
            tr('ɑi: angle between Z(i-1) and Zi about X(i-1), in radians.'),
            tr("γi: angle between Xi and X'i about Zi, in radians."),
            tr("εi: distance between Oi and O'i, in meters."),
            tr('True if the joint is prismatic, False if revolute.'),
    )

    def __init__(
        self,
        kk_robot: KKRobot,
        parent=None,
    ) -> None:
        super().__init__(kk_robot, parent)
