import math
import sys
import threading

import pygame
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM8"

# Fix how the sensor is mounted (applied to both the board and the target)
SWAP_ROLL_PITCH = True
ROLL_SIGN = 1
PITCH_SIGN = -1

TOLERANCE, HOLD_MS, FAR = 5.0, 3000, 40.0
RED, YELLOW, GREEN = (225, 55, 55), (240, 200, 60), (50, 205, 95)

# ---------------------------------------------------------------- serial
ser = serial.Serial(PORT, 115200, timeout=1)
latest = None   # [roll, pitch, target_roll, target_pitch, error, hold_ms, passed]


def reader():
    global latest
    while True:
        parts = ser.readline().decode(errors="ignore").strip().split(",")
        if len(parts) == 7:
            try:
                latest = [float(p) for p in parts]
            except ValueError:
                pass    # boot messages or a partial line


threading.Thread(target=reader, daemon=True).start()

# ---------------------------------------------------------------- 3D drawing
W, H = 900, 700
view_az = math.radians(-30)
EL = math.radians(25)

# Breadboard-shaped box: vertex i has x from bit 2, y from bit 1, z from bit 0
VERTS = [(x, y, z) for x in (-1.6, 1.6) for y in (-1.0, 1.0) for z in (-0.15, 0.15)]
FACES = [  # (vertex loop, outward normal)
    ([0, 1, 3, 2], (-1, 0, 0)), ([4, 5, 7, 6], (1, 0, 0)),
    ([0, 1, 5, 4], (0, -1, 0)), ([2, 3, 7, 6], (0, 1, 0)),
    ([0, 2, 6, 4], (0, 0, -1)), ([1, 3, 7, 5], (0, 0, 1)),
]
EDGES = [(i, j) for i in range(8) for j in range(i + 1, 8) if bin(i ^ j).count("1") == 1]


def rotation(roll, pitch):
    """Rotation matrix for roll (about x) then pitch (about y), in degrees."""
    if SWAP_ROLL_PITCH:
        roll, pitch = pitch, roll
    r, p = math.radians(ROLL_SIGN * roll), math.radians(PITCH_SIGN * pitch)
    cr, sr, cp, sp = math.cos(r), math.sin(r), math.cos(p), math.sin(p)
    return [[cp, sp * sr, sp * cr], [0, cr, -sr], [-sp, cp * sr, cp * cr]]


def rotate(R, v):
    return [sum(R[i][k] * v[k] for k in range(3)) for i in range(3)]


def project(p):
    """3D point -> (screen x, screen y, depth). Camera above and behind the board."""
    x, y, z = p
    ca, sa = math.cos(view_az), math.sin(view_az)
    x, y = ca * x - sa * y, sa * x + ca * y
    depth = math.cos(EL) * x - math.sin(EL) * z
    up = math.sin(EL) * x + math.cos(EL) * z
    f = 9 / (9 + depth)                          # perspective
    return W / 2 - 130 * y * f, H / 2 + 30 - 130 * up * f, depth


def draw_board(R, colour):
    faces = []
    for loop, normal in FACES:
        pts = [project(rotate(R, VERTS[i])) for i in loop]
        shade = 0.55 + 0.45 * rotate(R, normal)[2]           # lit from above
        if normal == (1, 0, 0):
            shade *= 0.6                                       # darker front end (+X)
        faces.append((sum(p[2] for p in pts), [p[:2] for p in pts], shade))
    for _, pts, shade in sorted(faces, reverse=True):          # far faces first
        pygame.draw.polygon(screen, [max(0, int(c * shade)) for c in colour], pts)
        pygame.draw.polygon(screen, (15, 15, 20), pts, 2)


def draw_target(R):
    pts = [project(rotate(R, v))[:2] for v in VERTS]
    for i, j in EDGES:
        pygame.draw.line(screen, (240, 240, 240), pts[i], pts[j], 2)


def error_colour(err):
    t = min(1.0, max(0.0, (err - TOLERANCE) / (FAR - TOLERANCE)))   # 0 = close, 1 = far
    a, b, t = (GREEN, YELLOW, t * 2) if t < 0.5 else (YELLOW, RED, (t - 0.5) * 2)
    return [int(a[i] + (b[i] - a[i]) * t) for i in range(3)]


# ---------------------------------------------------------------- main loop
pygame.init()
screen = pygame.display.set_mode((W, H))
pygame.display.set_caption(f"Attitude Alignment - {PORT}")
font = pygame.font.SysFont("consolas", 26, bold=True)
small = pygame.font.SysFont("consolas", 18)
clock = pygame.time.Clock()

while True:
    for e in pygame.event.get():
        if e.type == pygame.QUIT or (e.type == pygame.KEYDOWN and e.key == pygame.K_ESCAPE):
            pygame.quit()
            sys.exit()
        if e.type == pygame.KEYDOWN and e.key in (pygame.K_r, pygame.K_SPACE):
            ser.write(b"N")
        if e.type == pygame.KEYDOWN and e.key == pygame.K_v:
            view_az += math.pi

    screen.fill((18, 20, 26))
    if latest is None:
        screen.blit(font.render(f"Waiting for data on {PORT}...", True, (200, 200, 200)), (30, 30))
    else:
        roll, pitch, t_roll, t_pitch, err, hold, passed = latest
        colour = GREEN if passed else error_colour(err)

        draw_board(rotation(roll, pitch), colour)
        draw_target(rotation(t_roll, t_pitch))

        if passed:
            status = "PASSED!  Press R for a new target"
        elif hold > 0:
            status = f"HOLD STEADY  {hold / 1000:.1f} / {HOLD_MS / 1000:.0f} s"
        else:
            status = f"ALIGN TO TARGET   error {err:.1f}°"

        pygame.draw.rect(screen, colour, (20, 20, W - 40, 50), border_radius=10)
        screen.blit(font.render(status, True, (15, 15, 20)), (35, 30))
        pygame.draw.rect(screen, colour, (4, 4, W - 8, H - 8), 4, border_radius=12)

        info = f"Board  roll {roll:6.1f}  pitch {pitch:6.1f}     Target  roll {t_roll:6.1f}  pitch {t_pitch:6.1f}"
        screen.blit(small.render(info, True, (200, 200, 205)), (30, 82))

        bar_w = int((W - 40) * min(1.0, hold / HOLD_MS))
        pygame.draw.rect(screen, (45, 48, 58), (20, H - 50, W - 40, 26), border_radius=8)
        pygame.draw.rect(screen, GREEN, (20, H - 50, bar_w, 26), border_radius=8)

    screen.blit(small.render("R = new target   V = flip view   ESC = quit", True, (140, 145, 155)), (30, H - 85))
    pygame.display.flip()
    clock.tick(60)
