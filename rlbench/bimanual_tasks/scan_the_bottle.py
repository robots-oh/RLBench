from collections import defaultdict
from typing import List, Tuple
from rlbench.backend.task import BimanualTask
from pyrep.objects.proximity_sensor import ProximitySensor
from rlbench.backend.conditions import DetectedCondition

from pyrep.objects.shape import Shape
from rlbench.backend.spawn_boundary import SpawnBoundary
import numpy as np


class ScanTheBottle(BimanualTask):

    def init_task(self) -> None:
        self.waypoint_mapping = defaultdict(lambda: 'left')
        self.waypoint_mapping.update({'waypoint0': 'right', 'waypoint1': 'right', 'waypoint2': 'right', 'waypoint3': 'right'})
        self.bottle = Shape('bottle')
        self.scanner = Shape('scanner')
        self.scanner_holder = Shape('scanner_holder')
        self.register_graspable_objects([self.bottle, self.scanner])

        self.bottle_boundary = Shape('bottle_boundary')
        self.scanner_boundary = Shape('scanner_boundary')

        self.bottle_boundary_init_pose = self.bottle_boundary.get_pose()
        self.scanner_boundary_init_pose = self.scanner_boundary.get_pose()

        self.success_sensor = ProximitySensor('success_sensor')
        self.register_success_conditions([
            DetectedCondition(self.bottle, self.success_sensor)
        ])

    def init_episode(self, index: int) -> List[str]:

        self.bottle_boundary.set_pose(self.bottle_boundary_init_pose)
        self.scanner_boundary.set_pose(self.scanner_boundary_init_pose)

        b_bottle = SpawnBoundary([self.bottle_boundary])
        b_scanner = SpawnBoundary([self.scanner_boundary])

        b_bottle.clear()
        b_scanner.clear()

        b_bottle.sample(self.bottle, min_distance=0.01, max_rotation=(0, 0, 0.3), min_rotation=(0, 0, -0.3))
        b_scanner.sample(self.scanner_holder, min_distance=0.01, max_rotation=(0, 0, 0.3), min_rotation=(0, 0, -0.3))

        return ['scan the bottle']

    def variation_count(self) -> int:
        # TODO: The number of variations for this task.
        return 1

    def base_rotation_bounds(self) -> Tuple[List[float], List[float]]:
        return [0, 0, - np.pi / 16], [0, 0, np.pi / 16]

    
