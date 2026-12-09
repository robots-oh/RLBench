from collections import defaultdict
from typing import List, Tuple
from rlbench.backend.task import BimanualTask
from pyrep.objects.proximity_sensor import ProximitySensor
from rlbench.backend.conditions import DetectedCondition
from pyrep.objects.shape import Shape
from rlbench.backend.spawn_boundary import SpawnBoundary
import numpy as np


class VaseAndFlower(BimanualTask):

    def init_task(self) -> None:
        self.waypoint_mapping = defaultdict(lambda: 'left')
        self.waypoint_mapping.update({'waypoint0': 'right', 'waypoint2': 'right', 'waypoint4': 'right', 'waypoint6': 'right'})

        self.flower = Shape('flower')
        # self.flower_stand = Shape('flower_stand')
        self.vase = Shape('vase')
        self.holder = Shape('holder')

        self.register_graspable_objects([self.flower, self.vase])

        self.vase_boundary = Shape('vase_boundary')
        self.flower_boundary = Shape('flower_boundary')

        self.vase_boundary_init_pose = self.vase_boundary.get_pose()
        self.flower_boundary_init_pose = self.flower_boundary.get_pose()

        success_sensor = ProximitySensor('success_sensor')
        self.register_success_conditions([
            DetectedCondition(self.flower, success_sensor)
        ])

        pass

    def init_episode(self, index: int) -> List[str]:
        self.vase_boundary.set_pose(self.vase_boundary_init_pose)
        self.flower_boundary.set_pose(self.flower_boundary_init_pose)

        b_vase = SpawnBoundary([self.vase_boundary])
        b_flower = SpawnBoundary([self.flower_boundary])

        b_vase.clear()
        b_flower.clear()

        b_vase.sample(self.vase, min_distance=0.01, max_rotation=(0, 0, 0), min_rotation=(0, 0, 0))
        b_flower.sample(self.holder, min_distance=0.01, max_rotation=(0, 0, 0), min_rotation=(0, 0, 0))

        return ['put flower in the vase']


    def variation_count(self) -> int:
        return 1
    
    def base_rotation_bounds(self) -> Tuple[List[float], List[float]]:
        return [0, 0, - np.pi / 8], [0, 0, np.pi / 8]