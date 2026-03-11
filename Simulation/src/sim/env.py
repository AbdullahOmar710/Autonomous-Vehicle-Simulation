from __future__ import annotations

import random
import math
import pygame
from typing import Optional, Tuple, Dict, List

from sim.robot import Robot
from sim.obstacles import ObstacleMap
from sim.sensors import raycast_distances

# Discrete actions
FORWARD = 0
LEFT = 1
RIGHT = 2
STOP = 3
BACKWARD = 4


class NavigationEnv:
    def __init__(self, width: int = 900, height: int = 600, num_rays: int = 36, max_range: int = 350, use_barn: bool = True):
        self.width = width
        self.height = height
        self.screen_rect = pygame.Rect(0, 0, width, height)

        self.num_rays = num_rays
        self.max_range = max_range
        self.use_barn = use_barn
        if self.use_barn:
            import json, os
            barn_path = os.path.join(os.path.dirname(__file__), "..", "..", "data", "barn_environments.json")
            if os.path.exists(barn_path):
                with open(barn_path, "r") as f:
                    self.barn_envs = json.load(f)
                self.barn_keys = list(self.barn_envs.keys())
            else:
                self.use_barn = False

        # These start as None until reset() is called
        self.robot: Optional[Robot] = None
        self.obstacle_map: Optional[ObstacleMap] = None

        self.steps = 0
        self.max_steps = 2000

    def reset(self) -> List[float]:
        self.steps = 0

        self.obstacle_map = ObstacleMap()

        if getattr(self, "use_barn", False):
            # choose a random environment
            env_id = random.choice(self.barn_keys)
            obstacles = self.barn_envs[env_id]
            
            # scaling (convert Gazebo coordinates to Pygame pixels)
            scale = 50.0 # 50 pixels = 1 meter
            offset_x = self.width / 2    
            offset_y = self.height - 100 
            
            for (ox, oy, orad) in obstacles:
                px = offset_x + ox * scale
                py = offset_y - oy * scale
                pr = orad * scale
                self.obstacle_map.add_circle(px, py, pr)
                
            self.robot = Robot(offset_x, offset_y, theta=random.uniform(0, 2*math.pi))
        else:
            self.robot = Robot(self.width / 2, self.height / 2, theta=random.uniform(0, 2*math.pi))
            self.obstacle_map.add_rect(200, 150, 400, 30)
            self.obstacle_map.add_rect(200, 400, 400, 30)
            self.obstacle_map.add_rect(100, 250, 30, 200)

        return self.get_state()

    def step(self, action: int, dt: float) -> Tuple[List[float], bool, Dict]:
        # Safety checks (also silences Pylance because from here robot/map are guaranteed)
        assert self.robot is not None, "Call env.reset() before env.step()."
        assert self.obstacle_map is not None, "Call env.reset() before env.step()."

        self.steps += 1

        # map discrete action -> velocities
        self.robot.v = 0.0
        self.robot.w = 0.0

        if action == FORWARD:
            self.robot.v = 220.0
        elif action == LEFT:
            self.robot.w = -4.0
        elif action == RIGHT:
            self.robot.w = 4.0
        elif action == STOP:
            pass
        elif action == BACKWARD:
            self.robot.v = -180.0

        # move and resolve collision (simple "revert" on hit)
        prev_x, prev_y, prev_theta = self.robot.x, self.robot.y, self.robot.theta
        self.robot.update(dt)

        collided = self.obstacle_map.check_collision(self.robot)
        if collided:
            self.robot.x, self.robot.y, self.robot.theta = prev_x, prev_y, prev_theta

        state = self.get_state()
        done = collided or (self.steps >= self.max_steps)

        info = {"collided": collided}
        return state, done, info

    def get_state(self) -> List[float]:
        assert self.robot is not None, "Call env.reset() before env.get_state()."
        assert self.obstacle_map is not None, "Call env.reset() before env.get_state()."

        distances, _ = raycast_distances(
            self.robot,
            self.obstacle_map.obstacles,
            self.screen_rect,
            num_rays=self.num_rays,
            max_range=self.max_range,
            step=4
        )

        # Normalise 0..1 for ML
        return [d / self.max_range for d in distances]
