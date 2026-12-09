from collections import defaultdict
from typing import List, Tuple
from rlbench.backend.task import BimanualTask
from pyrep.objects.proximity_sensor import ProximitySensor
from rlbench.backend.conditions import DetectedCondition
from pyrep.objects.shape import Shape
from rlbench.backend.spawn_boundary import SpawnBoundary
import numpy as np


class PlaceTheFigure(BimanualTask):

    def init_task(self) -> None:
        self.waypoint_mapping = defaultdict(lambda: 'left')
        self.waypoint_mapping.update({'waypoint0': 'right', 'waypoint1': 'right', 'waypoint2': 'right', 'waypoint3': 'right'})

        self.figure = Shape('figure')
        self.showcase = Shape('showcase')
        self.register_graspable_objects([self.figure, self.showcase])

        self.figure_boundary = Shape('figure_boundary')
        self.showcase_boundary = Shape('showcase_boundary')

        self.figure_boundary_init_pose = self.figure_boundary.get_pose()
        self.showcase_boundary_init_pose = self.showcase_boundary.get_pose()

        success_sensor = ProximitySensor('success_sensor')
        self.register_success_conditions([
            DetectedCondition(self.figure, success_sensor)
        ])


        pass

    def init_episode(self, index: int) -> List[str]:
        self.figure_boundary.set_pose(self.figure_boundary_init_pose)
        self.showcase_boundary.set_pose(self.showcase_boundary_init_pose)

        b_figure = SpawnBoundary([self.figure_boundary])
        b_showcase = SpawnBoundary([self.showcase_boundary])

        b_figure.clear()
        b_showcase.clear()

        b_figure.sample(self.figure, min_distance=0.005, max_rotation=(0, 0, 0), min_rotation=(0, 0, 0))
        b_showcase.sample(self.showcase, min_distance=0.005, max_rotation=(0, 0, 0), min_rotation=(0, 0, 0.3))

        return ['place the figure in the showcase']

    def variation_count(self) -> int:
        return 1
    
    def base_rotation_bounds(self) -> Tuple[List[float], List[float]]:
        return [0, 0, - np.pi / 16], [0, 0, np.pi / 16]
