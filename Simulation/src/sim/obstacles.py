import pygame

import pygame

class RectObstacle:
    def __init__(self, x, y, w, h):
        self.rect = pygame.Rect(x, y, w, h)
    
    def collidepoint(self, x, y):
        return self.rect.collidepoint(x, y)
    
    def check_robot_collision(self, robot):
        closest_x = max(self.rect.left, min(robot.x, self.rect.right))
        closest_y = max(self.rect.top, min(robot.y, self.rect.bottom))
        dx = robot.x - closest_x
        dy = robot.y - closest_y
        return dx * dx + dy * dy < robot.radius * robot.radius

    def draw(self, screen):
        pygame.draw.rect(screen, (120, 120, 120), self.rect)

class CircleObstacle:
    def __init__(self, x, y, radius):
        self.x = x
        self.y = y
        self.radius = radius
        
    def collidepoint(self, px, py):
        dx = px - self.x
        dy = py - self.y
        return dx * dx + dy * dy <= self.radius * self.radius

    def check_robot_collision(self, robot):
        dx = robot.x - self.x
        dy = robot.y - self.y
        dist_sq = dx * dx + dy * dy
        r_sum = self.radius + robot.radius
        return dist_sq < r_sum * r_sum

    def draw(self, screen):
        pygame.draw.circle(screen, (120, 120, 120), (int(self.x), int(self.y)), int(self.radius))

class ObstacleMap:
    def __init__(self):
        self.obstacles = []

    def add_rect(self, x, y, w, h):
        self.obstacles.append(RectObstacle(x, y, w, h))
        
    def add_circle(self, x, y, radius):
        self.obstacles.append(CircleObstacle(x, y, radius))

    def draw(self, screen):
        for obs in self.obstacles:
            obs.draw(screen)

    def check_collision(self, robot):
        for obs in self.obstacles:
            if obs.check_robot_collision(robot):
                return True
        return False
