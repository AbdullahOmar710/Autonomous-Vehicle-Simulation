import math
import pygame

class Robot:
    def __init__(self, x: float, y: float, theta: float = 0.0, radius: int = 18):
        self.x = x
        self.y = y
        self.theta = theta
        self.radius = radius

        # velocities (pixels/sec and radians/sec)
        self.v = 0.0
        self.w = 0.0

    def update(self, dt: float):
        # simple unicycle model
        self.theta += self.w * dt
        self.x += self.v * math.cos(self.theta) * dt
        self.y += self.v * math.sin(self.theta) * dt

    def draw(self, screen: pygame.Surface):
        # body
        pygame.draw.circle(screen, (200, 200, 200), (int(self.x), int(self.y)), self.radius)

        # heading line
        hx = self.x + self.radius * math.cos(self.theta)
        hy = self.y + self.radius * math.sin(self.theta)
        pygame.draw.line(screen, (255, 100, 100), (int(self.x), int(self.y)), (int(hx), int(hy)), 3)
