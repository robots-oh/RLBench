from collections import defaultdict
from typing import List, Tuple
from rlbench.backend.task import BimanualTask
from pyrep.objects.proximity_sensor import ProximitySensor
from rlbench.backend.conditions import Condition
from pyrep.objects.shape import Shape
from rlbench.backend.spawn_boundary import SpawnBoundary
import numpy as np

# 1. 사용자 정의 Condition 클래스 수정
class OneTimeCondition(Condition):
    def __init__(self, success_check_func):
        self.success_check_func = success_check_func

    def condition_met(self):
        met = self.success_check_func()
        # 수정된 부분: (성공 여부, 에피소드 즉시 종료 여부) 튜플을 반환해야 함
        return met, False 

class CheersCokeEasy(BimanualTask):

    def init_task(self) -> None:
        self.waypoint_mapping = defaultdict(lambda: 'left')
        self.waypoint_mapping.update({'waypoint0': 'right', 'waypoint1': 'right', 'waypoint2': 'right', 'waypoint6': 'right', 'waypoint8': 'right', 'waypoint10': 'right'})
        self.coke0 = Shape('coke0')
        self.coke1 = Shape('coke1')
        self.register_graspable_objects([self.coke0, self.coke1])

        self.coke0_boundary = Shape('coke0_boundary')
        self.coke1_boundary = Shape('coke1_boundary')

        self.coke0_boundary_init_pose = self.coke0_boundary.get_pose()
        self.coke1_boundary_init_pose = self.coke1_boundary.get_pose()

        self.success_sensor = ProximitySensor('success_sensor')
        self.has_clinked = False

        # Condition 등록
        self.register_success_conditions([
            OneTimeCondition(lambda: self.has_clinked)
        ])

    def init_episode(self, index: int) -> List[str]:
        self.has_clinked = False # 초기화 필수

        self.coke0_boundary.set_pose(self.coke0_boundary_init_pose)
        self.coke1_boundary.set_pose(self.coke1_boundary_init_pose)

        b_coke0 = SpawnBoundary([self.coke0_boundary])
        b_coke1 = SpawnBoundary([self.coke1_boundary])

        b_coke0.clear()
        b_coke1.clear()

        b_coke0.sample(self.coke0, min_distance=0.01, max_rotation=(0, 0, 0.3), min_rotation=(0, 0, -0.3))
        b_coke1.sample(self.coke1, min_distance=0.01, max_rotation=(0, 0, 0.3), min_rotation=(0, 0, -0.3))

        return ['Cheers']

    def variation_count(self) -> int:
        return 1
    
    def base_rotation_bounds(self) -> Tuple[List[float], List[float]]:
        return [0, 0, - np.pi / 16], [0, 0, np.pi / 16]

    def step(self) -> None:
        # 건배 감지 로직
        if not self.has_clinked:
            if self.success_sensor.is_detected(self.coke1):
                self.has_clinked = True
        
        super().step()