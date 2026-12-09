from collections import defaultdict
from typing import List, Tuple
import numpy as np
from pyrep.objects.proximity_sensor import ProximitySensor
from pyrep.objects.shape import Shape
from pyrep.objects.dummy import Dummy
from pyrep.objects.object import Object
from rlbench.backend.conditions import DetectedCondition
from rlbench.backend.task import BimanualTask
from rlbench.backend.spawn_boundary import SpawnBoundary


class ScrewTheBottleCap(BimanualTask):

    def init_task(self) -> None:
        self.bottle = Shape('bottle')
        self.cap = Shape('bottlecap')
        self.detect0 = Shape('forsensor0')
        self.detect1 = Shape('forsensor1')
        

        self.register_graspable_objects([self.bottle, self.cap])

        success_sensor0 = ProximitySensor('success_sensor0')
        success_sensor1 = ProximitySensor('success_sensor1')
        


        self.register_success_conditions([
            DetectedCondition(self.detect0, success_sensor0),
            DetectedCondition(self.detect1, success_sensor1)
            ])
        
        self.waypoint_mapping = defaultdict(lambda: 'left')
        self.waypoint_mapping.update({'waypoint0': 'right', 'waypoint1': 'right', 'waypoint2': 'right', 'waypoint3': 'right'})
        self.left_boundary = Shape('bottlecap_boundary')
        self.right_boundary = Shape('bottle_boundary')


    def init_episode(self, index: int) -> List[str]:
        self._variation_index = index
        b_cap = SpawnBoundary([self.left_boundary])
        b_bottle = SpawnBoundary([self.right_boundary])

        b_cap.sample(self.cap, min_distance=0.01, max_rotation=(0, 0, 0), min_rotation=(0, 0, 0))
        b_bottle.sample(self.bottle, min_distance=0.01, max_rotation=(0, 0, 0), min_rotation=(0, 0, 0))

        return["Screw the cap onto the bottle"]

    def variation_count(self) -> int:
        # TODO: The number of variations for this task.
        return 1

    def base_rotation_bounds(self) -> Tuple[List[float], List[float]]:
        return [0, 0, - np.pi / 12], [0, 0, np.pi / 12]
