import math
import time

import rclpy
from rclpy.node import Node

from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from tjark_agv.detection import DetectedPerson, serialize_persons
from tjark_agv.geometry_utils import clamp


class Pedestrian:
    def __init__(self, cfg):
        self.id = cfg['id']
        self.name = cfg['name']
        self.start_pos = tuple(cfg['start_pos'])
        self.end_pos = tuple(cfg['end_pos'])
        self.speed = cfg['speed']
        self.start_delay = cfg.get('start_delay', 0.0)
        self.delay_remaining = float(self.start_delay)

        self.pos = list(self.start_pos)
        self.direction = 1

        self.path_length = math.hypot(
            self.end_pos[0] - self.start_pos[0],
            self.end_pos[1] - self.start_pos[1],
        )
        self.progress = 0.0

    def update(self, dt):
        if self.delay_remaining > 0:
            self.delay_remaining -= dt
            return
        if self.path_length < 0.001:
            return

        step = self.speed * dt / self.path_length
        self.progress += step * self.direction

        if self.progress < 0.0:
            self.progress = 0.0
            self.direction = 1
        elif self.progress > 1.0:
            self.progress = 1.0
            self.direction = -1

        self.pos[0] = self.start_pos[0] + (self.end_pos[0] - self.start_pos[0]) * self.progress
        self.pos[1] = self.start_pos[1] + (self.end_pos[1] - self.start_pos[1]) * self.progress

    def get_velocity_dir(self):
        return self.speed * self.direction


class PedestrianSimulator(Node):
    def __init__(self):
        super().__init__('pedestrian_simulator')

        self.declare_parameter('use_sim_time', True)
        self.declare_parameter('ped_sim.persons', None)
        self.declare_parameter('ped_sim.update_rate', 20.0)
        self.declare_parameter('ped_sim.loop_trajectories', True)

        persons_cfg = self.get_parameter('ped_sim.persons').value
        if persons_cfg is None:
            persons_cfg = [
                {'id': 0, 'name': 'pedestrian_0',
                 'start_pos': [-3.0, 3.0], 'end_pos': [3.0, 3.0],
                 'speed': 0.5, 'start_delay': 0.0},
                {'id': 1, 'name': 'pedestrian_1',
                 'start_pos': [3.0, 3.0], 'end_pos': [-3.0, 3.0],
                 'speed': 0.5, 'start_delay': 0.0},
                {'id': 2, 'name': 'pedestrian_2',
                 'start_pos': [3.0, 2.8], 'end_pos': [-3.0, 2.8],
                 'speed': 0.3, 'start_delay': 10.0},
            ]

        self.pedestrians = [Pedestrian(cfg) for cfg in persons_cfg]
        self.loop = self.get_parameter('ped_sim.loop_trajectories').value
        self.update_rate = self.get_parameter('ped_sim.update_rate').value

        self.gt_pub = self.create_publisher(String, '/pedestrians/ground_truth', 10)
        self.model_state_pub = self.create_publisher(ModelState, '/gazebo/set_model_state', 10)
        self.spawn_client = self.create_client(SpawnEntity, '/spawn_entity')
        self._spawned = False

        self.create_timer(1.0 / self.update_rate, self.update)
        self.last_time = time.monotonic()

        self.get_logger().info(
            f'PedestrianSimulator started with {len(self.pedestrians)} persons')

    def try_spawn(self):
        if self._spawned:
            return
        if not self.spawn_client.wait_for_service(timeout_sec=0.1):
            return
        for ped in self.pedestrians:
            self.spawn_one(ped)
        self._spawned = True

    def spawn_one(self, ped):
        req = SpawnEntity.Request()
        req.name = ped.name
        req.xml = self.build_sdf(ped)
        req.robot_namespace = ''
        req.initial_pose.position.x = ped.start_pos[0]
        req.initial_pose.position.y = ped.start_pos[1]
        req.initial_pose.position.z = 0.0
        future = self.spawn_client.call_async(req)
        future.add_done_callback(lambda f, p=ped: self.spawn_done(f, p))

    def build_sdf(self, ped):
        colors = ['0.0 0.0 1.0 1.0', '0.0 0.8 0.0 1.0', '1.0 0.0 0.0 1.0']
        c = colors[ped.id % len(colors)]
        return f'''<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{ped.name}">
    <static>false</static>
    <link name="body">
      <pose>0 0 0.9 0 0 0</pose>
      <inertial>
        <mass>70.0</mass>
        <inertia>
          <ixx>2.5</ixx><ixy>0.0</ixy><ixz>0.0</ixz>
          <iyy>2.5</iyy><iyz>0.0</iyz><izz>1.0</izz>
        </inertia>
      </inertial>
      <collision name="collision">
        <geometry><cylinder><radius>0.30</radius><length>1.80</length></cylinder></geometry>
      </collision>
      <visual name="visual">
        <geometry><cylinder><radius>0.30</radius><length>1.80</length></cylinder></geometry>
        <material><ambient>{c}</ambient><diffuse>{c}</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>'''

    def spawn_done(self, future, ped):
        try:
            future.result()
            self.get_logger().info(f'Spawned {ped.name}')
        except Exception as e:
            self.get_logger().error(f'Failed to spawn {ped.name}: {e}')

    def update(self):
        now = time.monotonic()
        dt = clamp(now - self.last_time, 0.001, 0.1)
        self.last_time = now

        self.try_spawn()
        if not self._spawned:
            return

        for ped in self.pedestrians:
            ped.update(dt)

        persons = []
        for ped in self.pedestrians:
            if ped.delay_remaining > 0:
                continue
            dx = (ped.end_pos[0] - ped.start_pos[0])
            dy = (ped.end_pos[1] - ped.start_pos[1])
            norm = math.hypot(dx, dy) if self.pedestrians[0].path_length > 0 else 1.0
            persons.append(DetectedPerson(
                id=ped.id,
                x=ped.pos[0],
                y=ped.pos[1],
                vx=ped.get_velocity_dir() * dx / norm if norm > 0 else 0.0,
                vy=ped.get_velocity_dir() * dy / norm if norm > 0 else 0.0,
                covariance=[0.01, 0.0, 0.0, 0.01],
                confidence=1.0,
                is_tracked=False,
            ))

        msg = String()
        msg.data = serialize_persons(persons, timestamp=now, frame_id='odom')
        self.gt_pub.publish(msg)

        for ped in self.pedestrians:
            if ped.delay_remaining > 0:
                continue
            ms = ModelState()
            ms.model_name = ped.name
            ms.pose.position.x = ped.pos[0]
            ms.pose.position.y = ped.pos[1]
            ms.pose.position.z = 0.0
            ms.pose.orientation.w = 1.0
            ms.twist = Twist()
            ms.reference_frame = 'world'
            self.model_state_pub.publish(ms)


def main(args=None):
    rclpy.init(args=args)
    node = PedestrianSimulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
