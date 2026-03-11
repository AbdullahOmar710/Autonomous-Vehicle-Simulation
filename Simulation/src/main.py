import csv
import pygame
import os
import random
from datetime import datetime


from sim.env import BACKWARD, NavigationEnv, FORWARD, LEFT, RIGHT, STOP
from sim.sensors import raycast_distances, draw_rays

WIDTH, HEIGHT = 900, 600
FPS = 60

# If we are near a boundary, turn away (boundaries act like walls)
# With robot-relative rays, "front" already sees the boundary, but this helps prevent sliding along edges.
def autopilot_action(state):
    n = len(state)
    front_width = max(2, n // 10)

    front = state[:front_width] + state[-front_width:]
    left  = state[n//4 - front_width : n//4 + front_width]
    right = state[3*n//4 - front_width : 3*n//4 + front_width]

    front_min = min(front)
    left_avg = sum(left) / len(left)
    right_avg = sum(right) / len(right)

    # 1) Emergency: too close -> reverse or hard turn
    if front_min < 0.12:
        # 70% reverse, 30% turn away
        if random.random() < 0.7:
            return BACKWARD
        return LEFT if left_avg > right_avg else RIGHT

    # 2) Avoidance: obstacle near -> turn toward open side
    if front_min < 0.25:
        if left_avg > right_avg:
            return LEFT
        else:
            return RIGHT

    # 3) Exploration noise
    r = random.random()
    if r < 0.02:
        return LEFT
    if r < 0.04:
        return RIGHT

    return FORWARD

prev_pos = None
stuck_frames = 0

def main():
    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("MECH3895 Navigation Simulator")
    clock = pygame.time.Clock()

    env = NavigationEnv(width=WIDTH, height=HEIGHT, num_rays=36, max_range=220)
    state = env.reset()

    os.makedirs("data/logs", exist_ok=True)

    # --- logging ---
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = f"data/logs/state_action_log_{timestamp}.csv"
    log_file = open(log_path, "w", newline="")
    writer = csv.writer(log_file)
    writer.writerow([f"ray_{i}" for i in range(env.num_rays)] + ["action"])
    log_file.flush()

    use_autopilot = True  # start in autopilot mode

    prev_pos = None
    stuck_frames = 0
    escape_timer = 0.0
    escape_action = STOP

    running = True
    try:
        while running:
            dt = clock.tick(FPS) / 1000.0

            # --- events ---
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False

                if event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_SPACE:
                        use_autopilot = not use_autopilot

            # --- choose action ---
            assert env.robot is not None

            # Escape mode: if active, override action for a short time
            if escape_timer > 0.0:
                # two-phase escape: first half reverse, second half turn
                if escape_timer > 0.45:
                    action = BACKWARD
                else:
                    action = getattr(env, "_escape_turn", LEFT)
                escape_timer -= dt
            else:
                if use_autopilot:
                    action = autopilot_action(state)
                else:
                    keys = pygame.key.get_pressed()
                    if keys[pygame.K_w]:
                        action = FORWARD
                    elif keys[pygame.K_s]:
                        action = BACKWARD
                    elif keys[pygame.K_a]:
                        action = LEFT
                    elif keys[pygame.K_d]:
                        action = RIGHT
                    else:
                        action = STOP

            # --- step environment ---
            next_state, done, info = env.step(action, dt)

            # --- stuck detection ---
            pos = (env.robot.x, env.robot.y)

            if prev_pos is not None:
                dx = pos[0] - prev_pos[0]
                dy = pos[1] - prev_pos[1]
                moved = (dx * dx + dy * dy) ** 0.5

                # if barely moved this frame, count it
                if moved < 0.5:
                    stuck_frames += 1
                else:
                    stuck_frames = 0

            prev_pos = pos

            # If stuck for ~1 second, trigger escape routine (reverse + turn)
            if stuck_frames > 60:
                n = len(state)
                fw = max(2, n // 10)
                left_sector = state[n//4 - fw : n//4 + fw]
                right_sector = state[3*n//4 - fw : 3*n//4 + fw]
                left_avg = sum(left_sector) / len(left_sector)
                right_avg = sum(right_sector) / len(right_sector)

                # reverse first
                escape_action = BACKWARD
                escape_timer = 0.8 # total escape time
                # first ~0.35 reverse, remaining ~0.45 turn

                # after reverse finishes, force a turn by immediately starting a second escape
                # (we do this by setting a flag using escape_action value swap when timer ends)
                # simplest: choose a turn and extend escape time: first half reverse, second half turn
                # We'll implement this by checking timer in the action selection block:
                escape_turn = LEFT if left_avg >= right_avg else RIGHT

                # store the turn choice on the env object (quick hack) or as a global
                # easiest: attach to env as dynamic attribute
                env._escape_turn = escape_turn  # type: ignore

                stuck_frames = 0

            # --- log ---
            writer.writerow(list(next_state) + [action])
            log_file.flush()

            state = next_state

            if done:
                state = env.reset()

            # --- draw ---
            screen.fill((25, 25, 25))

            assert env.robot is not None
            assert env.obstacle_map is not None

            env.obstacle_map.draw(screen)

            # debug rays
            _, hit_points = raycast_distances(
                env.robot,
                env.obstacle_map.obstacles,
                screen.get_rect(),
                num_rays=env.num_rays,
                max_range=env.max_range,
                step=4
            )
            draw_rays(screen, env.robot, hit_points)

            env.robot.draw(screen)
            pygame.display.flip()

    finally:
        log_file.close()
        pygame.quit()

if __name__ == "__main__":
    main()
