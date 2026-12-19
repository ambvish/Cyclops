import math
import queue
import socket
import threading
import time
import argparse
import pygame

TILE_CM = 61.0
FIELD_W = 4 * TILE_CM
FIELD_L = 7 * TILE_CM
TAPE_CM = 4.8
GAP_CM = 7.4
SNAP_MAX = 40.0  # largest drift fixed at the tape
VIEW = 250.0

ROBOT_R = 17.0
HEAD_CM = 13.5  # turret ahead of the wheels
CLIFF_POS = [(8, 14), (15, 7), (15, -7), (8, -14)]  # L, FL, FR, R
KEEPALIVE = 0.08  # robot stops after 300 ms

MAX_RANGE_CM = 50.0
OBJ_RANGE = 45.0
MIN_WIDTH = 3.0
MAX_WIDTH = 30.0
PILLAR_WIDTH = 8.0
HOLE_PAST = 12.0

BG = (30, 34, 52)
GRID = (70, 78, 108)
AXIS = (150, 162, 210)
TEXT = (235, 238, 245)
RED = (235, 70, 70)
YELLOW = (245, 197, 24)
GREEN = (110, 210, 150)
PARK_GREEN = (60, 220, 110)
PARK_BLUE = (70, 120, 230)
BLUE = (88, 160, 255)
ORANGE = (255, 150, 60)
WHITE = (245, 245, 245)
TRAIL = (120, 110, 70)
TEAL = (60, 200, 190)
FLOOR = (40, 45, 64)
HOLE_FILL = (110, 30, 40)
SUPPLY = (245, 197, 24)
BTN = (232, 234, 238)
BTN_DOWN = (190, 196, 210)

STORY = {
    "PILLAR": ("pillar", "support pillar (tall, thin)"),
    "CART": ("cart", "equipment cart (tall, wide)"),
    "BIN": ("bin", "parts bin (short, bumped)"),
    "HOLE": ("opening", "maintenance opening (hole)"),
}

FIELD_NUDGE = {pygame.K_j: (-5, 0), pygame.K_l: (5, 0), pygame.K_i: (0, 5), pygame.K_k: (0, -5)}
DRIVE_KEYS = {
    pygame.K_w: "w", pygame.K_UP: "w", pygame.K_s: "s", pygame.K_DOWN: "s",
    pygame.K_a: "a", pygame.K_LEFT: "a", pygame.K_d: "d", pygame.K_RIGHT: "d",
}

class Link:
    def __init__(self, host, port):
        self.host = host
        self.port = port
        self.sock = None
        self.connected = False
        self.lines = queue.Queue()
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            try:
                self.sock = socket.create_connection((self.host, self.port))
                self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)  # send each key right away
                self.connected = True
                self.lines.put("connected")
                buffer = b""
                while data := self.sock.recv(4096):
                    *lines, buffer = (buffer + data).split(b"\n")
                    for line in lines:
                        if line.strip():
                            self.lines.put(line.decode(errors="replace").strip())
            except OSError:
                pass
            self.sock = None
            self.connected = False
            time.sleep(1)  # retry

    def send(self, char):
        try:
            self.sock.sendall(char.encode())
        except (OSError, AttributeError):
            pass

class Button:
    def __init__(self, label, key=None, action=None):
        self.label = label
        self.key = key
        self.action = action
        self.rect = pygame.Rect(0, 0, 0, 0)

class App:
    def __init__(self, host, port, size):
        pygame.init()
        pygame.display.set_caption("Cyclops Courier - Warehouse Floor")
        self.screen = pygame.display.set_mode(size, pygame.RESIZABLE)
        self.font = pygame.font.SysFont("consolas,dejavusansmono,couriernew", 15)
        self.small = pygame.font.SysFont("consolas,dejavusansmono,couriernew", 12)
        self.clock = pygame.time.Clock()
        self.link = Link(host, port)

        self.pose = [0.0, 0.0, 90.0]  
        self.trail = []
        self.points = []
        self.objects = []  
        self.marks = []
        self.parks = []
        self.votes = {}
        self.show_dots = True
        self.state = 0
        self.parked = False
        self.bump = (0, 0)
        self.floor = (0, 0, 0, 0)
        self.field = [-FIELD_W / 2, -TILE_CM / 2] 
        self.offset = [0.0, 0.0]  # drift correction from the tape
        self.scan = None
        self.status = "waiting for cybot (set the servo angles on the lcd first)"
        self.view = VIEW
        self.held = []
        self.mouse_key = None
        self.last_send = 0.0
        self.running = True
        self.buttons = [
            Button("forward", key="w"),
            Button("back", key="s"),
            Button("left", key="a"),
            Button("right", key="d"),
            Button("stop", action=self.stop),
            Button("start", action=lambda: self.link.send("g")),
            Button("park", action=lambda: self.link.send("p")),
            Button("scan", action=self.start_scan),
            Button("dots on/off", action=self.toggle_dots),
            Button("reset_pos", action=self.reset_pos),
            Button("clear_map", action=self.clear_map),
        ]

    def send_cmd(self, char):
        self.held.clear()
        self.mouse_key = None
        self.link.send(char)

    def stop(self):
        self.send_cmd("x")

    def start_scan(self):
        self.send_cmd("m")

    def reset_pos(self):
        self.link.send("r")
        self.trail.clear()
        self.offset = [0.0, 0.0]

    def clear_map(self):
        for items in (self.points, self.objects, self.marks, self.parks, self.votes):
            items.clear()

    def toggle_dots(self):
        self.show_dots = not self.show_dots

    def drive_key(self):
        if self.mouse_key:
            return self.mouse_key
        return self.held[-1] if self.held else None

    def press(self, key):
        if key in self.held:
            self.held.remove(key)
        self.held.append(key)
        self.link.send(key)
        self.last_send = time.time()

    def release(self, key):
        if key in self.held:
            self.held.remove(key)
        if not self.drive_key():
            self.link.send(" ")

    def beam(self, pose, angle, cm):
        x, y, h = pose
        sx = x + HEAD_CM * math.cos(math.radians(h))
        sy = y + HEAD_CM * math.sin(math.radians(h))
        b = math.radians(h +angle - 90)  # servo 0 = right, 180 = left
        return sx + cm * math.cos(b), sy + cm * math.sin(b)

    def read_pose(self, p):
        x, y = self.shift(int(p[0]) / 10, int(p[1])/ 10)  
        return x, y, int(p[2]) /10

    def handle(self, line):
        p = line.split()
        try:
            if p[0] == "P":
                self.pose = list(self.read_pose(p[1:4]))
                self.state = int(p[4])
                self.bump = (int(p[5]), int(p[6]))
                self.floor = tuple(int(v) for v in p[7:11])
                x, y, _ = self.pose
                if not self.trail or math.dist((x, y), self.trail[-1]) >0.5:
                    self.trail.append((x, y))
                    
            elif p[0] == "SB":
                self.scan = {"pose": self.read_pose(p[1:4]), "angle":0, "count":0}
                self.points = []
                self.status = "scanning"
                
            elif p[0] == "S" and self.scan:
                angle, ir = int(p[1]), int(p[2])/ 10
                self.scan["angle"] = angle
                if 0< ir <= MAX_RANGE_CM:
                    self.points.append(self.beam(self.scan["pose"], angle, ir))
                    
            elif p[0] == "O" and self.scan:
                mid, ping, width, ir = int(p[4]), int(p[5]) / 10, int(p[6]) / 10, int(p[7]) / 10
                dist = ping if ping > 0 else ir
                if 0 <dist <= OBJ_RANGE and MIN_WIDTH <= width <= MAX_WIDTH:
                    self.add_object(*self.beam(self.scan["pose"], mid, dist + width / 2), width)
                    self.scan["count"] += 1
                    
            elif p[0] == "SE":
                found = self.scan["count"] if self.scan else 0
                self.status = "scan %s, %d objects"%(p[1] if len(p) > 1 else "", found)
                self.scan = None
                
            elif p[0] == "H":
                pose = self.read_pose(p[3:6])
                if p[1] == "EDGE":
                    self.status = "boundary"
                    pose = self.snap(int(p[2]), pose)
                self.mark(p[1], int(p[2]), pose)
            elif p[0] == "I" and p[1:2] != ["IMU"]:
                self.info(" ".join(p[1:]).lower())
        except (ValueError, IndexError):
            pass

    def info(self, text):
        self.status = text
        if text == "pose reset":
            self.trail.clear()
            self.offset = [0.0, 0.0]
        elif text == "boundary stop":
            self.status = "BOUNDARY - stopped, turn or back up"
        elif text == "parked":
            self.parked = True
            bay = self.bay_name(self.pose[0])
            self.parks.append((self.pose[0], self.pose[1], bay))
            self.status = "PARKED at %s - ready for pickup" %bay
        elif text == "started":
            self.parked = False
            self.status = "started - drive with w a s d"

    def bay_name(self, x):
        return "BAY 1" if x < self.field[0] + FIELD_W / 2 else "BAY 2"

    def object_kind(self, width):
        return "PILLAR" if width < PILLAR_WIDTH else "CART"

    def tile_at(self, x, y):
        col = math.floor((x - self.field[0]) / TILE_CM)
        row = math.floor((y - self.field[1]) / TILE_CM)
        return (col, row) if 0 <= col <4 and 0<= row < 7 else None

    def tile_name(self, tile):
        return "ABCD"[tile[0]] + str(tile[1] + 1)

    def hole_tile(self):
        return max(self.votes, key=self.votes.get) if self.votes else None

    def vote_hole(self, mask, pose):
        x, y, _ = pose
        for sx, sy in self.cliff_spots(mask, pose):
            d = math.dist((x, y), (sx, sy)) or 1
            tile = self.tile_at(sx + (sx - x) / d * HOLE_PAST, sy + (sy - y) / d * HOLE_PAST)
            if tile:
                self.votes[tile] = self.votes.get(tile, 0) + 1

    def add_object(self, x, y, width):
        for obj in self.objects:
            if math.dist(obj[:2], (x, y)) < (obj[2] + width) / 2 + 5:  # same object, average it
                seen = obj[3]
                obj[0] = (obj[0] * seen + x) / (seen + 1)
                obj[1] = (obj[1] * seen + y) / (seen + 1)
                obj[2] = (obj[2] * seen + width) / (seen + 1)
                obj[3] = seen + 1
                return
        self.objects.append([x, y, width, 1])

    def shift(self, x, y):
        return x + self.offset[0], y + self.offset[1]

    def cliff_spot(self, pose, i):
        x, y, h = pose
        fwd, left = CLIFF_POS[i]
        hr = math.radians(h)
        return (x + fwd * math.cos(hr) - left * math.sin(hr),
                y + fwd * math.sin(hr) + left * math.cos(hr))

    def cliff_spots(self, mask, pose):
        return [self.cliff_spot(pose, i) for i in range(4) if mask & (1 << i)]

    def snap(self, mask, pose):
        x0, y0 = self.field
        x1, y1 = x0 + FIELD_W, y0 + FIELD_L
        on_tape = 1.5
        for i in range(4):
            if not mask & (1 << i):
                continue
            sx, sy = self.cliff_spot(pose, i)
            edges = [(abs(sx - x0), x0 - on_tape - sx, 0), (abs(sx - x1), x1 + on_tape - sx, 0),
                     (abs(sy - y0), y0 - on_tape - sy, 1), (abs(sy - y1), y1 + on_tape - sy, 1)]
            gap, shift, axis = min(edges)
            if gap > SNAP_MAX:
                continue
            self.offset[axis] += shift
            x, y, h = pose
            pose = (x + shift, y, h) if axis == 0 else (x, y + shift, h)
            self.pose = list(pose)
            if abs(shift) > 2:
                self.status = "boundary - map re-aligned %+.0f cm" % shift
        return pose

    def mark(self, kind, mask, pose):
        x, y, h = pose
        if kind == "BUMP":
            hr = math.radians(h)
            ang = hr if mask == 3 else hr + math.radians(40 if mask & 1 else -40)
            spots = [(x + (ROBOT_R + 5) * math.cos(ang), y + (ROBOT_R + 5) * math.sin(ang))]
            self.status = "bumped a parts bin (short object)"
        else:
            spots = self.cliff_spots(mask, pose)
            if kind == "HOLE":
                self.vote_hole(mask, pose)
                tile = self.hole_tile()
                self.status = "maintenance opening at %s - avoided" % self.tile_name(tile) if tile else "hole - avoided"
        for sx, sy in spots:
            if all(math.dist((sx, sy), (m[0], m[1])) > 4 or m[2] != kind for m in self.marks):
                self.marks.append((sx, sy, kind))

    def scale(self):
        w, h = self.screen.get_size()
        return min(w, h) / (2 * self.view)

    def to_screen(self, x, y):
        w, h = self.screen.get_size()
        s = self.scale()
        cx = self.field[0] + FIELD_W / 2
        cy = self.field[1] + FIELD_L / 2
        return w / 2 + 110 + (x - cx) * s, h / 2 - (y - cy) * s  

    def draw_grid(self):
        w, h = self.screen.get_size()
        x0, y0 = self.field
        a = self.to_screen(x0, y0 + FIELD_L)
        b = self.to_screen(x0 + FIELD_W, y0)
        pygame.draw.rect(self.screen, FLOOR, pygame.Rect(a, (b[0] - a[0], b[1] - a[1])))
        tile = self.hole_tile()
        if tile:
            a = self.to_screen(x0 + tile[0] * TILE_CM, y0 + (tile[1] + 1) * TILE_CM)
            b = self.to_screen(x0 + (tile[0] + 1) * TILE_CM, y0 + tile[1] * TILE_CM)
            box = pygame.Rect(a, (b[0] - a[0], b[1] - a[1]))
            pygame.draw.rect(self.screen, HOLE_FILL, box)
            pygame.draw.rect(self.screen, RED, box, 2)
            for k, word in enumerate(("MAINTENANCE", "OPENING")):
                t = self.small.render(word, True, TEXT)
                self.screen.blit(t, (box.centerx - t.get_width() / 2, box.centery - 14 + k * 14))
        for i in range(-10, 15):
            sx, _ = self.to_screen(x0 + i * TILE_CM, 0)
            _, sy = self.to_screen(0, y0 + i * TILE_CM)
            pygame.draw.line(self.screen, GRID, (sx, 0), (sx, h))
            pygame.draw.line(self.screen, GRID, (0, sy), (w, sy))

        # double white tape the inner strip is the boundary and outer strip is never reached
        self.draw_strip(0, TAPE_CM, WHITE)
        self.draw_strip(TAPE_CM + GAP_CM, TAPE_CM, (120, 124, 138))

        for i in range(4):
            t = self.small.render("ABCD"[i], True, AXIS)
            px, py = self.to_screen(x0 + (i + 0.5) * TILE_CM, y0 - 22)
            self.screen.blit(t, (px - t.get_width() / 2, py))
        for j in range(7):
            t = self.small.render(str(j + 1), True, AXIS)
            px, py = self.to_screen(x0 - 22, y0 + (j + 0.5) * TILE_CM)
            self.screen.blit(t, (px - t.get_width(), py - 7))

        sx, sy = self.to_screen(0, 0)  # start spot is the supply station parts get loaded here
        r = max(4, ROBOT_R * self.scale())
        pygame.draw.rect(self.screen, SUPPLY, pygame.Rect(sx - r - 4, sy - r - 4, 2 * r + 8, 2 * r + 8), 2)
        t = self.small.render("SUPPLY STATION", True, SUPPLY)
        self.screen.blit(t, (sx - t.get_width() / 2, sy + r + 6))

    def draw_strip(self, out, width, color):
        x, y = self.field
        margin = out + width

        left, top = self.to_screen(x - margin, y + FIELD_L + margin)
        right, bottom = self.to_screen(x + FIELD_W + margin, y - margin)

        box = pygame.Rect(left, top, right - left, bottom - top)
        thickness = max(2, int(width * self.scale()))
        pygame.draw.rect(self.screen, color, box, thickness)

    def draw_scale(self):
        scale = self.scale()
        right = self.screen.get_width() - 20
        left = right - TILE_CM * scale
        y = self.screen.get_height() - 24

        pygame.draw.line(self.screen, TEXT, (left, y), (right, y), 2)

        for cm in range(0, 61, 10):
            x = left + cm * scale
            tick_height = 4
            if cm == 0 or cm == 60:
                tick_height = 8
            pygame.draw.line(self.screen, TEXT, (x, y - tick_height), (x, y))

        pygame.draw.line(self.screen, TEXT, (right, y - 8), (right, y))
        label = self.small.render("61 cm = 1 tile, ticks 10 cm", True, TEXT)
        self.screen.blit(label, (right - label.get_width(), y + 4))

    def draw_x(self, x, y, color):
        pygame.draw.line(self.screen, color, (x - 5, y - 5), (x + 5, y + 5), 3)
        pygame.draw.line(self.screen, color, (x - 5, y + 5), (x + 5, y - 5), 3)

    def draw_marks(self):
        for x, y, kind in self.marks:
            px, py = self.to_screen(x, y)

            if kind == "BUMP":
                box = (px - 6, py - 6, 12, 12)
                pygame.draw.rect(self.screen, ORANGE, box, 2)
                label = self.small.render(STORY["BIN"][0], True, ORANGE)
                self.screen.blit(label, (px + 9, py - 7))
            elif kind == "HOLE":
                self.draw_x(px, py, RED)
            else:
                self.draw_x(px, py, WHITE)

    def draw_scan(self):
        if self.show_dots:
            for x, y in self.points:
                point = self.to_screen(x, y)
                pygame.draw.circle(self.screen, GREEN, point, 2)

        for x, y, width, _ in self.objects:
            kind = self.object_kind(width)
            color = TEAL
            if kind == "PILLAR":
                color = BLUE

            px, py = self.to_screen(x, y)
            radius = max(4, int(width * self.scale() / 2))
            pygame.draw.circle(self.screen, color, (px, py), radius)
            pygame.draw.circle(self.screen, TEXT, (px, py), radius, 1)

            name = STORY[kind][0]
            label = self.small.render(f"{name} {width:.0f} cm", True, color)
            self.screen.blit(label, (px + radius + 4, py - 7))

    def draw_robot(self):
        if len(self.trail) > 1:
            trail = []
            for x, y in self.trail:
                trail.append(self.to_screen(x, y))
            pygame.draw.lines(self.screen, TRAIL, False, trail, 2)

        for x, y, bay in self.parks:
            self.draw_park_sign(x, y, bay)

        x, y, heading = self.pose
        cx, cy = self.to_screen(x, y)
        scale = self.scale()
        radius = max(6, int(ROBOT_R * scale))

        color = RED
        if self.parked:
            color = PARK_GREEN

        pygame.draw.circle(self.screen, color, (cx, cy), radius, 2)
        pygame.draw.line(self.screen, color, (cx - radius, cy), (cx + radius, cy))
        pygame.draw.line(self.screen, color, (cx, cy - radius), (cx, cy + radius))

        # Find the direction the robot is facing.
        angle = math.radians(heading)
        dx = math.cos(angle)
        dy = math.sin(angle)

        sensor = self.to_screen(x + HEAD_CM * dx, y + HEAD_CM * dy)
        tip_distance = ROBOT_R + 8
        tip = self.to_screen(x + tip_distance * dx, y + tip_distance * dy)
        pygame.draw.line(self.screen, color, (cx, cy), tip, 3)

        if self.parked:
            badge = pygame.Rect(0, 0, 18, 18)
            badge.center = (cx + radius, cy - radius)
            pygame.draw.rect(self.screen, PARK_GREEN, badge, border_radius=4)
            label = self.font.render("P", True, BG)
            self.screen.blit(label, label.get_rect(center=badge.center))

        scan_radius = max(4, int(MAX_RANGE_CM * scale))
        pygame.draw.circle(self.screen, (90, 150, 110), sensor, scan_radius, 1)

        if self.scan:
            end_x, end_y = self.beam(self.pose, self.scan["angle"], 50)
            end = self.to_screen(end_x, end_y)
            pygame.draw.line(self.screen, YELLOW, sensor, end, 1)

        pygame.draw.circle(self.screen, TEXT, sensor, 3)

    def draw_park_sign(self, x, y, bay):
        sign = pygame.Rect(0, 0, 20, 20)
        sign.center = self.to_screen(x, y)

        pygame.draw.rect(self.screen, PARK_BLUE, sign, border_radius=3)
        pygame.draw.rect(self.screen, WHITE, sign, 1, border_radius=3)

        letter = self.font.render("P", True, WHITE)
        self.screen.blit(letter, letter.get_rect(center=sign.center))

        label = self.small.render(bay, True, PARK_BLUE)
        self.screen.blit(label, label.get_rect(midtop=(sign.centerx, sign.bottom + 2)))

    def draw_banner(self):
        if not self.parked:
            return

        bay = ""
        if self.parks:
            bay = self.parks[-1][2]

        message = f"PARKED at {bay} - Ready for pickup"
        label = self.font.render(message, True, BG)
        box = label.get_rect().inflate(30, 14)
        box.midtop = (self.screen.get_width() // 2 + 110, 8)

        pygame.draw.rect(self.screen, PARK_GREEN, box, border_radius=8)
        self.screen.blit(label, label.get_rect(center=box.center))

    def draw_legend(self):
        rows = [
            ("PILLAR", BLUE, STORY["PILLAR"][1]),
            ("CART", TEAL, STORY["CART"][1]),
            ("BIN", ORANGE, STORY["BIN"][1]),
            ("HOLE", RED, STORY["HOLE"][1]),
            ("tape", WHITE, "boundary tape touched"),
            ("supply", SUPPLY, "supply station (start)"),
        ]

        x = 10
        y = 278
        title = self.font.render("Warehouse legend", True, YELLOW)
        self.screen.blit(title, (x, y - 22))

        for kind, color, description in rows:
            center = (x + 7, y + 7)
            square = (x, y, 14, 14)

            if kind == "PILLAR":
                pygame.draw.circle(self.screen, color, center, 4)
            elif kind == "CART":
                pygame.draw.circle(self.screen, color, center, 7)
            elif kind == "BIN":
                pygame.draw.rect(self.screen, color, (x + 1, y + 1, 12, 12), 2)
            elif kind == "HOLE":
                pygame.draw.rect(self.screen, HOLE_FILL, square)
                pygame.draw.rect(self.screen, color, square, 1)
            elif kind == "tape":
                self.draw_x(x + 7, y + 7, color)
            else:
                pygame.draw.rect(self.screen, color, square, 2)

            label = self.small.render(description, True, TEXT)
            self.screen.blit(label, (x + 22, y))
            y += 18
    def draw_text(self):
        x, y, heading = self.pose
        lines = [
            "Cyclops Courier - Warehouse Floor",
            "Robot: x=%dmm y=%dmm r=%.1f°" % (
                round(x * 10), round(y * 10), round(heading, 1) % 360
            ),
            "Link: %s %s:%d" % (
                "connected" if self.link.connected else "offline",
                self.link.host, self.link.port
            ),
            "Mode: %s" % ("idle", "driving", "auto avoiding", "parked")[min(self.state, 3)],
            "Bump: L=%d R=%d" % self.bump,
            "Floor: %d %d %d %d" % self.floor,
            "Objects: %s" % self.object_summary(),
            "Opening: %s" % (
                self.tile_name(self.hole_tile()) if self.hole_tile() else "not found yet"
            ),
            "Status: %s" % self.status
        ]
        # Display the robot information on the screen
        for i, line in enumerate(lines):
            color = YELLOW if i == 0 else TEXT
            self.screen.blit(self.font.render(line, True, color), (10, 8 + i * 18))
    def object_summary(self):
        kinds = [self.object_kind(obj[2]) for obj in self.objects]
        bins = sum(1 for mark in self.marks if mark[2] == "BUMP")
        return "%d pillars, %d carts, %d bins" % (
            kinds.count("PILLAR"), kinds.count("CART"), bins
        )
    def draw_buttons(self):
        y = self.screen.get_height() - 10 - len(self.buttons) * 28
        # Draw the control buttons
        for button in self.buttons:
            button.rect = pygame.Rect(10, y, 110, 24)
            pressed = button.key is not None and button.key == self.drive_key()
            color = BTN_DOWN if pressed else BTN
            pygame.draw.rect(self.screen, color, button.rect)
            pygame.draw.rect(self.screen, (120, 126, 140), button.rect, 1)
            label = self.font.render(button.label, True, BG)
            self.screen.blit(label, (button.rect.x + 6, button.rect.y + 3))
            y += 28
    def events(self):
        # Handle keyboard and mouse input
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.running = False
            elif event.type == pygame.VIDEORESIZE:
                self.screen = pygame.display.set_mode(event.size, pygame.RESIZABLE)
            elif event.type == pygame.KEYDOWN:
                if event.key in DRIVE_KEYS:
                    self.press(DRIVE_KEYS[event.key])
                elif event.key in (pygame.K_SPACE, pygame.K_x):
                    self.stop()
                elif event.key == pygame.K_m:
                    self.start_scan()
                elif event.key == pygame.K_g:
                    self.link.send("g")
                elif event.key == pygame.K_p:
                    self.link.send("p")
                elif event.key == pygame.K_r:
                    self.reset_pos()
                elif event.key == pygame.K_c:
                    self.clear_map()
                elif event.key in FIELD_NUDGE:
                    dx, dy = FIELD_NUDGE[event.key]
                    self.field[0] += dx
                    self.field[1] += dy
                elif event.key == pygame.K_ESCAPE:
                    self.running = False
            elif event.type == pygame.KEYUP and event.key in DRIVE_KEYS:
                self.release(DRIVE_KEYS[event.key])
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                for button in self.buttons:
                    if button.rect.collidepoint(event.pos):
                        if button.key:
                            self.mouse_key = button.key
                            self.link.send(button.key)
                            self.last_send = time.time()
                        else:
                            button.action()
            elif event.type == pygame.MOUSEBUTTONUP and event.button == 1 and self.mouse_key:
                self.mouse_key = None
                if not self.drive_key():
                    self.link.send(" ")
            elif event.type == pygame.MOUSEWHEEL:
                if event.y > 0:
                    self.view *= 0.9
                else:
                    self.view *= 1.1
                self.view = min(1000, max(60, self.view))
            elif event.type == pygame.WINDOWFOCUSLOST and self.drive_key():
                self.stop()
    def frame(self):
        # Handle any new user input
        self.events()
        # Read messages received from the CyBot
        while not self.link.lines.empty():
            line = self.link.lines.get()

            if line == "connected":
                self.status = "connected"
                self.link.send("?")
            else:
                self.handle(line)
        # Keep sending the movement command while a key is held
        key = self.drive_key()
        if key and time.time() - self.last_send >= KEEPALIVE:
            self.link.send(key)
            self.last_send = time.time()
        # Redraw the warehouse and robot display
        self.screen.fill(BG)
        self.draw_grid()
        self.draw_marks()
        self.draw_scan()
        self.draw_robot()
        self.draw_scale()
        self.draw_legend()
        self.draw_text()
        self.draw_buttons()
        pygame.display.flip()
    def run(self):
        # Keep the GUI running until it is closed
        while self.running:
            self.frame()
            self.clock.tick(60)

        self.link.send("x")
        pygame.quit()
# Start the GUI
if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="192.168.1.1")
    parser.add_argument("--port", type=int, default=288)
    args = parser.parse_args()
    App(args.host, args.port, (1150, 950)).run()