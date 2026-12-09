from typing import List, Tuple
from collections import defaultdict
from rlbench.backend.task import BimanualTask
from pyrep.objects.shape import Shape
from rlbench.backend.spawn_boundary import SpawnBoundary
from pyrep.objects.proximity_sensor import ProximitySensor
from rlbench.backend.conditions import DetectedCondition
import numpy as np

class CloseThePotLid(BimanualTask):

    def init_task(self) -> None:
        self.blackpot = Shape('black_pot')
        self.lid = Shape('lid')
        self.register_graspable_objects([self.blackpot, self.lid])
        
        self.waypoint_mapping = defaultdict(lambda: 'left')
        self.waypoint_mapping.update({'waypoint0': 'right',
                                      'waypoint1': 'right',
                                      'waypoint2': 'right',
                                      'waypoint6': 'right',
                                    #   'waypoint7': 'left',
                                      })
        
        success_sensor = [ProximitySensor(f'success_sensor{i}') for i in range(3)]
        self.register_success_conditions([
            DetectedCondition(self.lid, sensor) for sensor in success_sensor
            ])
        
        self.blackpot = Shape('black_pot')
        self.lid = Shape('lid')
        self.register_graspable_objects([self.blackpot, self.lid])


        self.blackpot_boundary = Shape('blackpot_boundary')
        self.lid_boundary = Shape('lid_boundary')

        self.blackpot_boundary_init_pose = self.blackpot_boundary.get_pose()
        self.lid_boundary_init_pose = self.lid_boundary.get_pose()
        

    def init_episode(self, index: int) -> List[str]:
        self.blackpot_boundary.set_pose(self.blackpot_boundary_init_pose)
        self.lid_boundary.set_pose(self.lid_boundary_init_pose)

        b_blackpot = SpawnBoundary([self.blackpot_boundary])
        b_lid = SpawnBoundary([self.lid_boundary])

        b_blackpot.clear()
        b_lid.clear()

        b_blackpot.sample(self.blackpot, min_distance=0.1, max_rotation=(0, 0, 0.3), min_rotation=(0, 0, -0.3))
        b_lid.sample(self.lid, min_distance=0.1, max_rotation=(0, 0, 0.3), min_rotation=(0, 0, -0.3))
        return ['Close the pot lid']

    def variation_count(self) -> int:
        # TODO: The number of variations for this task.
        return 1

    def base_rotation_bounds(self) -> Tuple[List[float], List[float]]:
        return [0, 0, - np.pi / 8], [0, 0, np.pi / 8]
