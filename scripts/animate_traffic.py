import csv
import math
from collections import defaultdict
import pygame

CSV_FILE = "results/trace.csv"
ROAD_LEN = 100.0
WINDOW_SIZE = 920
PANEL_W = 300
MARGIN = 65
FPS = 25

frames = defaultdict(list)
phases = defaultdict(dict)   # phases[step][(ix, iy)] = phase (0=NS green, 1=EW green)
rl_info = defaultdict(dict)  # rl_info[step][(ix, iy)] = (q_keep, q_switch, reward, epsilon)
roads_set = set()
max_x, max_y = 0, 0

with open(CSV_FILE, newline="") as f:
    reader = csv.DictReader(f)
    has_phase = "dest_phase" in reader.fieldnames
    has_rl = "q_keep" in reader.fieldnames
    for row in reader:
        step = int(row["step"])
        fx, fy = int(row["from_x"]), int(row["from_y"])
        tx, ty = int(row["to_x"]), int(row["to_y"])
        pos = float(row["pos"])
        spd = float(row["speed"])
        vid = int(row["veh_id"])

        roads_set.add((fx, fy, tx, ty))
        max_x = max(max_x, fx, tx)
        max_y = max(max_y, fy, ty)
        frames[step].append((fx, fy, tx, ty, pos, spd, vid))

        if has_phase:
            phases[step][(tx, ty)] = int(row["dest_phase"])
        if has_rl:
            rl_info[step][(tx, ty)] = (
                float(row["q_keep"]),
                float(row["q_switch"]),
                float(row["reward"]),
                float(row["epsilon"]),
            )

steps = sorted(frames.keys())
if not steps:
    raise RuntimeError("No frames found in results/trace.csv")

grid_w = max(max_x, 1)
grid_h = max(max_y, 1)
cell = min((WINDOW_SIZE - 2 * MARGIN) / grid_w, (WINDOW_SIZE - 2 * MARGIN) / grid_h)

road_width = max(26, int(cell * 0.38))
lane_offset = road_width * 0.25
car_len = max(10, int(cell * 0.13))
car_wid = max(5, int(road_width * 0.30))

def to_screen(gx, gy):
    return (MARGIN + gx * cell, MARGIN + (grid_h - gy) * cell)

def make_car_surface(body_color, braking=False):
    surf = pygame.Surface((car_len, car_wid), pygame.SRCALPHA)
    pygame.draw.rect(surf, body_color, (0, 0, car_len, car_wid), border_radius=3)
    ws_x, ws_w = int(car_len * 0.55), max(2, int(car_len * 0.22))
    rw_x, rw_w = int(car_len * 0.15), max(1, int(car_len * 0.14))
    pygame.draw.rect(surf, (25, 38, 52), (ws_x, 1, ws_w, car_wid - 2), border_radius=1)
    pygame.draw.rect(surf, (25, 38, 52), (rw_x, 1, rw_w, car_wid - 2), border_radius=1)
    pygame.draw.circle(surf, (255, 250, 190), (car_len - 1, 2), 1)
    pygame.draw.circle(surf, (255, 250, 190), (car_len - 1, car_wid - 2), 1)
    tail = (255, 30, 30) if braking else (120, 20, 20)
    pygame.draw.circle(surf, tail, (1, 2), 2 if braking else 1)
    pygame.draw.circle(surf, tail, (1, car_wid - 2), 2 if braking else 1)
    return surf

def draw_signal_head(surface, x, y, is_green):
    box = pygame.Rect(int(x) - 5, int(y) - 9, 10, 18)
    pygame.draw.rect(surface, (18, 18, 22), box, border_radius=3)
    pygame.draw.rect(surface, (90, 90, 95), box, width=1, border_radius=3)
    red_col = (255, 45, 45) if not is_green else (65, 20, 20)
    grn_col = (45, 235, 95) if is_green else (20, 65, 30)
    pygame.draw.circle(surface, red_col, (int(x), int(y) - 4), 3)
    pygame.draw.circle(surface, grn_col, (int(x), int(y) + 4), 3)

PALETTE = [
    (52, 152, 219), (231, 76, 60), (241, 196, 15), (46, 204, 113),
    (236, 240, 241), (155, 89, 182), (230, 126, 34), (149, 165, 166),
]
car_sprites = {(i, b): make_car_surface(c, b) for i, c in enumerate(PALETTE) for b in (False, True)}

pygame.init()
screen = pygame.display.set_mode((WINDOW_SIZE + PANEL_W, WINDOW_SIZE))
pygame.display.set_caption("Urban Traffic Simulator — Real Intersections & Q-Learning")
clock = pygame.time.Clock()
font = pygame.font.SysFont("monospace", 15, bold=True)
title_font = pygame.font.SysFont("monospace", 17, bold=True)
small_font = pygame.font.SysFont("monospace", 14)

# Pre-render static background
bg = pygame.Surface((WINDOW_SIZE, WINDOW_SIZE))
bg.fill((38, 66, 42))

undirected = set()
for fx, fy, tx, ty in roads_set:
    key = tuple(sorted(((fx, fy), (tx, ty))))
    if key in undirected:
        continue
    undirected.add(key)
    p1, p2 = to_screen(fx, fy), to_screen(tx, ty)
    pygame.draw.line(bg, (55, 58, 64), p1, p2, road_width)
    dx, dy = p2[0] - p1[0], p2[1] - p1[1]
    dist = math.hypot(dx, dy)
    if dist > 0:
        ux, uy = dx / dist, dy / dist
        d = road_width * 0.65
        while d < dist - road_width * 0.65:
            s = (p1[0] + ux * d, p1[1] + uy * d)
            e = (
                p1[0] + ux * min(d + 10, dist - road_width * 0.65),
                p1[1] + uy * min(d + 10, dist - road_width * 0.65),
            )
            pygame.draw.line(bg, (230, 195, 65), s, e, 2)
            d += 20

half = road_width // 2
for ix in range(max_x + 1):
    for iy in range(max_y + 1):
        cx, cy = to_screen(ix, iy)
        pygame.draw.rect(bg, (50, 53, 59), pygame.Rect(cx - half, cy - half, road_width, road_width))
        stripe_n = 4
        step_s = road_width / (stripe_n + 1)
        for k in range(1, stripe_n + 1):
            off = -half + k * step_s
            pygame.draw.line(bg, (225, 225, 225), (cx - half - 6, cy + off), (cx - half - 1, cy + off), 2)
            pygame.draw.line(bg, (225, 225, 225), (cx + half + 1, cy + off), (cx + half + 6, cy + off), 2)
            pygame.draw.line(bg, (225, 225, 225), (cx + off, cy - half - 6), (cx + off, cy - half - 1), 2)
            pygame.draw.line(bg, (225, 225, 225), (cx + off, cy + half + 1), (cx + off, cy + half + 6), 2)

stop_margin = (road_width * 0.5) + 8  # stop before crosswalk
min_gap_px = car_len + 4              # bumper-to-bumper spacing in pixels

sel_ix, sel_iy = max_x // 2, max_y // 2
reward_history = []

idx, paused, running, play_fps = 0, False, True, FPS
while running:
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False
        elif event.type == pygame.KEYDOWN:
            if event.key == pygame.K_ESCAPE:
                running = False
            elif event.key == pygame.K_SPACE:
                paused = not paused
            elif event.key == pygame.K_UP:
                play_fps = min(120, play_fps + 5)
            elif event.key == pygame.K_DOWN:
                play_fps = max(5, play_fps - 5)
        elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            mx, my = event.pos
            if mx < WINDOW_SIZE:
                gx = round((mx - MARGIN) / cell)
                gy = grid_h - round((my - MARGIN) / cell)
                if 0 <= gx <= max_x and 0 <= gy <= max_y:
                    sel_ix, sel_iy = gx, gy
                    reward_history.clear()

    screen.blit(bg, (0, 0))
    step = steps[idx]

    # Draw traffic light housings at every intersection
    for ix in range(max_x + 1):
        for iy in range(max_y + 1):
            cx, cy = to_screen(ix, iy)
            if has_phase and (ix, iy) in phases[step]:
                ns_green = (phases[step][(ix, iy)] == 0)
            else:
                ns_green = ((step // 30) % 2 == 0)
            draw_signal_head(screen, cx - half - 10, cy - half - 12, ns_green)       # NS signal
            draw_signal_head(screen, cx + half + 10, cy + half + 12, not ns_green)   # EW signal

    # Highlight selected intersection
    sx, sy = to_screen(sel_ix, sel_iy)
    pygame.draw.rect(
        screen, (241, 196, 15),
        pygame.Rect(sx - half - 4, sy - half - 4, road_width + 8, road_width + 8),
        width=2, border_radius=4,
    )

    # Group vehicles by directed road segment so we can space them cleanly
    pts = frames[step]
    by_road = defaultdict(list)
    for fx, fy, tx, ty, pos, spd, vid in pts:
        by_road[(fx, fy, tx, ty)].append((pos, spd, vid))

    for (fx, fy, tx, ty), cars in by_road.items():
        p1, p2 = to_screen(fx, fy), to_screen(tx, ty)
        dx, dy = p2[0] - p1[0], p2[1] - p1[1]
        dist = math.hypot(dx, dy)
        if dist <= 2 * stop_margin:
            continue

        ux, uy = dx / dist, dy / dist
        nx, ny = -uy, ux
        usable_len = dist - 2 * stop_margin
        angle_deg = -math.degrees(math.atan2(dy, dx))

        # Sort front-to-back (closest to destination intersection first)
        cars.sort(key=lambda c: c[0], reverse=True)

        prev_s = None
        for pos, spd, vid in cars:
            alpha = max(0.0, min(1.0, pos / ROAD_LEN))
            s = stop_margin + alpha * usable_len

            # Push back if too close to the car ahead (prevents visual overlap)
            if prev_s is not None and s > prev_s - min_gap_px:
                s = prev_s - min_gap_px
            if s < stop_margin:
                s = stop_margin
            prev_s = s

            vx = p1[0] + ux * s + nx * lane_offset
            vy = p1[1] + uy * s + ny * lane_offset

            braking = spd < 2.0
            rotated = pygame.transform.rotate(car_sprites[(vid % len(PALETTE), braking)], angle_deg)
            screen.blit(rotated, rotated.get_rect(center=(vx, vy)))

    # Top HUD bar
    mode = "REAL SIGNALS" if has_phase else "VISUAL SIGNALS"
    hud = f"Step: {step:4d} | Cars: {len(pts):4d} | {mode} | FPS: {play_fps} | [SPACE] Pause [UP/DOWN] Speed"
    screen.blit(font.render(hud, True, (245, 245, 245), (18, 18, 22)), (12, 12))

    # Q-Learning Inspector Side Panel
    panel = pygame.Rect(WINDOW_SIZE, 0, PANEL_W, WINDOW_SIZE)
    pygame.draw.rect(screen, (24, 26, 32), panel)
    pygame.draw.line(screen, (70, 74, 84), (WINDOW_SIZE, 0), (WINDOW_SIZE, WINDOW_SIZE), 2)

    x0 = WINDOW_SIZE + 18
    y = 24
    screen.blit(title_font.render("Q-LEARNING INSPECTOR", True, (241, 196, 15)), (x0, y))
    y += 30
    screen.blit(small_font.render(f"Node: ({sel_ix}, {sel_iy}) [click to change]", True, (200, 205, 215)), (x0, y))
    y += 26

    if has_phase and (sel_ix, sel_iy) in phases[step]:
        p_txt = "NS GREEN" if phases[step][(sel_ix, sel_iy)] == 0 else "EW GREEN"
        p_col = (46, 204, 113) if phases[step][(sel_ix, sel_iy)] == 0 else (230, 126, 34)
        screen.blit(small_font.render(f"Phase: {p_txt}", True, p_col), (x0, y))
        y += 28

    if has_rl and (sel_ix, sel_iy) in rl_info[step]:
        qk, qs, rew, eps = rl_info[step][(sel_ix, sel_iy)]
        if not paused:
            reward_history.append(rew)
            if len(reward_history) > 60:
                reward_history.pop(0)

        screen.blit(small_font.render(f"Epsilon (ε):  {eps:.4f}", True, (220, 220, 220)), (x0, y)); y += 22
        screen.blit(small_font.render(f"Reward (r_t): {rew:+.4f}", True, (110, 235, 130) if rew >= 0 else (255, 100, 100)), (x0, y)); y += 30

        max_q = max(abs(qk), abs(qs), 0.01)
        bar_w = PANEL_W - 40
        for label, val, col in [("Q(s, KEEP)", qk, (52, 152, 219)), ("Q(s, SWITCH)", qs, (230, 126, 34))]:
            screen.blit(small_font.render(f"{label}: {val:+.4f}", True, (235, 235, 235)), (x0, y)); y += 20
            pygame.draw.rect(screen, (45, 48, 56), (x0, y, bar_w, 16), border_radius=3)
            fill_w = int(bar_w * min(abs(val) / max_q, 1.0))
            pygame.draw.rect(screen, col, (x0, y, fill_w, 16), border_radius=3)
            y += 28

        y += 16
        screen.blit(small_font.render("Recent Reward Trend", True, (200, 205, 215)), (x0, y)); y += 22
        box = pygame.Rect(x0, y, bar_w, 90)
        pygame.draw.rect(screen, (34, 37, 44), box, border_radius=4)
        if len(reward_history) >= 2:
            rmin, rmax = min(reward_history), max(reward_history)
            span = max(rmax - rmin, 1e-4)
            pts_line = [
                (
                    x0 + 4 + (bar_w - 8) * (i / (len(reward_history) - 1)),
                    y + 84 - 78 * ((v - rmin) / span),
                )
                for i, v in enumerate(reward_history)
            ]
            pygame.draw.lines(screen, (46, 204, 113), False, pts_line, 2)
    else:
        screen.blit(small_font.render("No RL columns in trace.csv", True, (170, 170, 180)), (x0, y))

    pygame.display.flip()
    if not paused:
        idx = (idx + 1) % len(steps)
    clock.tick(play_fps)

pygame.quit()