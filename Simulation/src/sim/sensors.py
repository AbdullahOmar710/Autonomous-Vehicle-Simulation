import math
import pygame

def raycast_distances(robot, obstacles, screen_rect, num_rays=36, max_range=250, step=4):
    """
    Returns a list of distances (length = num_rays) for a 360° lidar-like sensor.
    Distances are in pixels, capped at max_range.
    """
    distances = []
    hit_points = []  # for drawing/debug

    for i in range(num_rays):
        angle = robot.theta + (2 * math.pi) * (i / num_rays)  # 0..2pi
        dx = math.cos(angle)
        dy = math.sin(angle)

        dist = 0
        hit_x, hit_y = robot.x, robot.y

        # march along the ray
        while dist < max_range:
            test_x = robot.x + dx * dist
            test_y = robot.y + dy * dist

            # out of bounds => treat as wall hit
            if not screen_rect.collidepoint(test_x, test_y):
                hit_x, hit_y = test_x, test_y
                break

            # obstacle hit?
            hit = False
            for obs in obstacles:
                if obs.collidepoint(test_x, test_y):
                    hit = True
                    break

            if hit:
                hit_x, hit_y = test_x, test_y
                break

            dist += step

        distances.append(min(dist, max_range))
        hit_points.append((hit_x, hit_y))

    return distances, hit_points


def draw_rays(screen, robot, hit_points):
    """Draw rays for debugging."""
    for hx, hy in hit_points:
        pygame.draw.line(
            screen,
            (80, 180, 255),
            (int(robot.x), int(robot.y)),
            (int(hx), int(hy)),
            1
        )
