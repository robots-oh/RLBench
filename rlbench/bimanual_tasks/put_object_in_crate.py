from typing import List, Tuple
from collections import defaultdict
from rlbench.backend.task import BimanualTask
from pyrep.objects.shape import Shape
from rlbench.backend.spawn_boundary import SpawnBoundary
from pyrep.objects.proximity_sensor import ProximitySensor
from rlbench.backend.conditions import DetectedCondition
import numpy as np

class PutObjectInCrate(BimanualTask):

    def init_task(self) -> None:
        self.waypoint_mapping = defaultdict(lambda: 'left')
        self.waypoint_mapping.update({'waypoint1': 'right', 'waypoint2': 'right', 'waypoint3': 'right', 'waypoint8': 'right'})

        self.crate = Shape('crate')
        self.toy = Shape('toy')

        self.register_graspable_objects([self.toy, self.crate])

        self.crate_boundary = Shape('crate_boundary')
        self.toy_boundary = Shape('toy_boundary')

        self.crate_boundary_init_pose = self.crate_boundary.get_pose()
        self.toy_boundary_init_pose = self.toy_boundary.get_pose()

        success_sensor = ProximitySensor('success_sensor')
        self.register_success_conditions([
            DetectedCondition(self.toy, success_sensor)
        ])

    def init_episode(self, index: int) -> List[str]:
        self.crate_boundary.set_pose(self.crate_boundary_init_pose)
        self.toy_boundary.set_pose(self.toy_boundary_init_pose)

        b_crate = SpawnBoundary([self.crate_boundary])
        b_toy = SpawnBoundary([self.toy_boundary])

        b_crate.clear()
        b_toy.clear()

        b_crate.sample(self.crate, min_distance=0.01,  max_rotation=(0, 0, 1), min_rotation=(0, 0, -1))
        b_toy.sample(self.toy, min_distance=0.01,  max_rotation=(0, 0, 1), min_rotation=(0, 0, -1))

        return ['put object in crate']

    def variation_count(self) -> int:
        return 1

    def base_rotation_bounds(self) -> Tuple[List[float], List[float]]:
        return [0, 0, - np.pi / 8], [0, 0, np.pi / 8]