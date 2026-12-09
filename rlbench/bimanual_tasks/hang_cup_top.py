from typing import List, Tuple
from collections import defaultdict
from rlbench.backend.task import BimanualTask
from pyrep.objects.shape import Shape
from rlbench.backend.spawn_boundary import SpawnBoundary
from pyrep.objects.proximity_sensor import ProximitySensor
from rlbench.backend.conditions import DetectedCondition, NothingGrasped, OrConditions
import numpy as np
from pyrep.objects.dummy import Dummy


class HangCupTop(BimanualTask):
    def validate(self) -> None:
        from rlbench.backend.waypoints import Point
        waypoint_dummies = []
        i = 0
        while True:
            try:
                dw = Dummy('waypoint%d' % i)
                waypoint_dummies.append(dw)
                i += 1
            except:
                break
        
        self._waypoints = []
        for dw in waypoint_dummies:
            w_name = dw.get_name()
            arm_side = self.waypoint_mapping[w_name]
            target_arm = self.robot.left_arm if arm_side == 'left' else self.robot.right_arm
            self._waypoints.append(Point(dw, target_arm))
        print(f"[Success] Manually mapped {len(self._waypoints)} waypoints.")

    def init_task(self) -> None:
        self.waypoint_mapping = defaultdict(lambda: 'left')
        self.waypoint_mapping.update({
            'waypoint2': 'right', 'waypoint3': 'right',
            'waypoint4': 'right', 'waypoint5': 'right'
        })

        self._cup = Shape('cup')
        self._stand_base = Shape('stand')
        self._stand_boundary = Shape('stand_boundary')
        
        self._cup_boundary = Shape('cup_boundary')
        success_detector = ProximitySensor('success_detector0')
        self.register_success_conditions([
            DetectedCondition(self._cup, success_detector)
        ])


        self.register_graspable_objects([self._cup, self._stand_base])

    def init_episode(self, index: int) -> List[str]:

        b_stand = SpawnBoundary([self._stand_boundary])
        b_stand.sample(self._cup, min_distance=0.01, max_rotation=(0, 0, 0), min_rotation=(0, 0, 0))
        b_cup = SpawnBoundary([self._cup_boundary])
        b_cup.sample(self._cup, min_distance=0.01, max_rotation=(0, 0, 0), min_rotation=(0, 0, 0))
        
        
      
        return ['place the cup on the top spoke of the holder']


    def variation_count(self) -> int:
        return 1

    def base_rotation_bounds(self) -> Tuple[List[float], List[float]]:
        return [0.0, 0.0, -np.pi / 2], [0.0, 0.0, np.pi / 2]