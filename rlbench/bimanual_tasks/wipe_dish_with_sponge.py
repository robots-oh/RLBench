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
from rlbench.backend.conditions import Condition


class NStrikeCondition(Condition):
    def __init__(self, obj: Shape, sensor_left: ProximitySensor, sensor_right: ProximitySensor,required_count_left: int = 2, required_count_right: int =3):
        self.obj = obj
        self.sensor_left = sensor_left
        self.sensor_right = sensor_right
        self.required_count_left = required_count_left
        self.required_count_right = required_count_right
        self.current_count_left = 0
        self.current_count_right = 0
        self.is_in_contact = False 

    def condition_met(self) -> Tuple[bool, bool]:
        detected_left = self.sensor_left.is_detected(self.obj)
        detected_right = self.sensor_right.is_detected(self.obj)

        if detected_left and not self.is_in_contact:
            self.current_count_left += 1
            self.is_in_contact = True
            print(f"left swiped! Count: {self.current_count_left}/{self.required_count_left}")
        elif detected_right and not self.is_in_contact:
            self.current_count_right += 1
            self.is_in_contact = True
            print(f"right swiped! Count: {self.current_count_right}/{self.required_count_right}") 

        elif not detected_left and not detected_right:
            self.is_in_contact = False

       
        is_success_left = self.current_count_left >= self.required_count_left
        is_success_right = self.current_count_right >= self.required_count_right
        return is_success_left and is_success_right, False
    
    def reset(self):
        self.current_count_left = 0
        self.current_count_right = 0
        self.is_in_contact = False

class WipeDishWithSponge(BimanualTask):

    def init_task(self) -> None:
        self.plate = Shape('plate')
        self.sponge = Shape('sponge')
        self.dishrack= Shape('dishrack')
        self.register_graspable_objects([self.plate, self.sponge])
        
        success_sensor_left = ProximitySensor('success_sensor0')
        success_sensor_right = ProximitySensor('success_sensor1')
        self.strike_condition = NStrikeCondition(self.sponge, success_sensor_left, success_sensor_right, required_count_left=2, required_count_right=3)
        self.register_success_conditions([self.strike_condition])
        # self.plate_boundary = [Shape(f'plate_boundary{i}') for i in range(5)]
        # self.rack_boundary = Shape('dishrack_boundary')
        self.sponge_boundary = Shape('sponge_boundary')

        # self.plate_boundary_init_poses = [b.get_pose() for b in self.plate_boundary]
        # self.rack_boundary_init_pose = self.rack_boundary.get_pose()
        self.sponge_boundary_init_pose = self.sponge_boundary.get_pose()

        self.waypoint_mapping = defaultdict(lambda: 'left')
        for i in range(0,7,2):
            self.waypoint_mapping.update({f'waypoint{i}': 'right'})
 

    def init_episode(self, index: int) -> List[str]:
        self._variation_index = index

        # 매 에피소드마다 경계 객체들의 위치와 방향을 초기 상태로 복원합니다.
        # 이것이 위치가 누적되는 문제를 해결하는 핵심입니다.
        # for boundary, pose in zip(self.plate_boundary, self.plate_boundary_init_poses):
            # boundary.set_pose(pose)
        # self.rack_boundary.set_pose(self.rack_boundary_init_pose)
        # self.sponge_boundary.set_pose(self.sponge_boundary_init_pose)

        # 5개의 plate_boundary 중 하나를 무작위로 선택
        # b_rack = SpawnBoundary([self.rack_boundary])
        # selected_plate_boundary = np.random.choice(self.plate_boundary)
        # b_plate = SpawnBoundary([selected_plate_boundary])
        # b_sponge = SpawnBoundary([self.sponge_boundary])
        
        # b_rack.clear()
        # b_plate.clear()
        # b_sponge.clear()

        # b_rack.sample(self.dishrack, min_distance=0, max_rotation=(0, 0, 0), min_rotation=(0, 0, 0))
        # b_plate.sample(self.plate, min_distance=0.01, max_rotation=(0, 0, 0), min_rotation=(0, 0, 0))
        # b_sponge.sample(self.sponge, min_distance=0, max_rotation=(0, 0, 0), min_rotation=(0, 0, 0))

        return ['wipe the dish with the sponge']

    def variation_count(self) -> int:
        return 1


    def base_rotation_bounds(self) -> Tuple[List[float], List[float]]:
        return [0, 0, -np.pi / 16], [0, 0, 0]