# fake cybot for testing gui_client.py without the robot
# python mock_cybot_server.py, then python gui_client.py --host 127.0.0.1 --port 2880
import argparse
import math
import random
import socket
import threading
import time

HEAD = 13.5
RADIUS = 17.0
FLOOR_POS = [(8, 14), (15, 7), (15, -7), (8, -14)]
FIELD = (-122, -30.5, 122, 396.5)  # tape boundary around the start tile, cm
HOLE = (-61, 152.5, 0, 213.5)
TALL = [(40, 60, 7.0), (-70, 120, 3.0), (70, 140, 3.0), (-40, 280, 5.0)]  # x, y, radius
SHORT = [(-20, 85, 6.0), (60, 220, 6.0)]  # below the ir, only the bumper finds these


def rotate(forward, left, h):
    r = math.radians(h)
    return forward * math.cos(r) - left * math.sin(r), forward * math.sin(r) + left * math.cos(r)


class Bot:
    def __init__(self):
        self.x, self.y, self.h = 0.0, 0.0, 90.0
        self.key = None
        self.deadline = 0
        self.latch = False
        self.parked = False
        self.avoid = None  # [stage, done, turn]
        self.last = (0, 0, 0)
        self.scan_req = False
        self.cancel = False
        self.out = []
        self.lock = threading.Lock()

    def send(self, text):
        with self.lock:
            self.out.append(text)

    def pose(self):
        drift = 1.06  # pretend odometry over-reads a little, the gui snaps it back at the tape
        return "%d %d %d" % (round(self.x * drift * 10), round(self.y * drift * 10), round(self.h * 10))

    def command(self, c):
        if c in "wasd":
            if self.parked or self.avoid or self.latch:
                return
            self.key = c
            self.deadline = time.time() + 0.3
        elif c == " ":
            self.latch = False
            if not self.avoid:
                self.key = None
        elif c == "x":
            self.key = None
            self.avoid = None
            self.latch = False
            self.cancel = True
        elif c == "m":
            self.key = None
            self.avoid = None
            self.cancel = False
            self.scan_req = True
        elif c == "r":
            self.x, self.y, self.h = 0.0, 0.0, 90.0
            self.send("I POSE RESET")
        elif c == "?":
            self.send("I READY")
            self.send("F 800 800 800 800 2620 2610 2480 2625")
            self.send("I IMU OK")
        elif c == "p":
            self.key = None
            self.avoid = None
            self.parked = True
            self.send("I PARKED")
        elif c == "g":
            self.parked = False
            self.send("I STARTED")

    def floor(self, x, y):
        x0, y0, x1, y1 = HOLE
        if x0 <= x <= x1 and y0 <= y <= y1:
            return random.randint(10, 30) if min(x - x0, x1 - x, y - y0, y1 - y) < 4 else 350
        fx0, fy0, fx1, fy1 = FIELD
        out = max(fx0 - x, x - fx1, fy0 - y, y - fy1)  # cm outside the inner tape edge
        if 0 <= out <= 4.8 or 12.2 <= out <= 17.0:
            return random.randint(2770, 2810)  # white tape
        return random.randint(2150, 2460)  # floor, close to white

    def floors(self):
        out = []
        for f, l in FLOOR_POS:
            dx, dy = rotate(f, l, self.h)
            out.append(self.floor(self.x + dx, self.y + dy))
        return out

    def bumped(self):
        bl = br = 0
        for cx, cy, r in SHORT + TALL:
            if math.dist((cx, cy), (self.x, self.y)) < RADIUS + r + 0.5:
                a = (math.degrees(math.atan2(cy - self.y, cx - self.x)) - self.h + 540) % 360 - 180
                if -90 < a < 90:
                    bl |= a >= -10
                    br |= a <= 10
        return int(bl), int(br)

    def ray(self, bearing, sx, sy):
        best = None
        bx, by = math.cos(math.radians(bearing)), math.sin(math.radians(bearing))
        for cx, cy, r in TALL:
            fx, fy = cx - sx, cy - sy
            t = fx * bx + fy * by
            d2 = fx * fx + fy * fy - t * t
            if t > 0 and d2 <= r * r:
                hit = t - math.sqrt(r * r - d2)
                best = hit if best is None else min(best, hit)
        return best

    def run_scan(self):
        self.send("SB %s" % self.pose())
        dx, dy = rotate(HEAD, 0, self.h)
        sx, sy = self.x + dx, self.y + dy
        ir = {}
        for angle in range(0, 181, 2):
            if self.cancel:
                self.send("SE cancel")
                return
            time.sleep(0.02)
            d = self.ray(self.h + angle - 90, sx, sy)
            ir[angle] = d + random.gauss(0, 0.5) if d is not None and 9 <= d <= 50 else -1
            self.send("S %d %d" % (angle, round(ir[angle] * 10) if ir[angle] > 0 else -10))
        groups, run = [], []
        for angle in sorted(ir):
            if ir[angle] > 0 and (not run or abs(ir[angle] - ir[run[-1]]) < 5):
                run.append(angle)
            else:
                if len(run) >= 2:
                    groups.append(run)
                run = [angle] if ir[angle] > 0 else []
        if len(run) >= 2:
            groups.append(run)
        for n, run in enumerate(groups, 1):
            mid = run[len(run) // 2]
            closest = min(ir[a] for a in run)
            ping = self.ray(self.h + mid - 90, sx, sy) or -1
            if random.random() < 0.3:
                ping += 60  # ping hears the wall behind, the firmware falls back to ir
            if ping <= 0 or abs(ping - closest) > 10:
                ping = closest
            s = math.sin((run[-1] - run[0] + 2) * math.pi / 360)
            width = 2 * ping * s / (1 - s)
            self.send("O %d %d %d %d %d %d %d" % (n, run[0], run[-1], mid, round(ping * 10),
                                                   round(width * 10), round(closest * 10)))
        self.send("SE done")

    def hazards(self, bump):
        floors = self.floors()
        hole = edge = 0
        for i, v in enumerate(floors):
            if v < 800:
                hole |= 1 << i
            elif v > (2620, 2610, 2480, 2625)[i]:
                edge |= 1 << i
        bmask = bump[0] | (bump[1] << 1)
        fresh = (hole & ~self.last[0], edge & ~self.last[1], bmask & ~self.last[2])
        self.last = (hole, edge, bmask)
        for kind, mask in zip(("HOLE", "EDGE", "BUMP"), fresh):
            if mask:
                self.send("H %s %d %s" % (kind, mask, self.pose()))

        forward = self.key == "w"
        if forward and (fresh[1] or (edge & 6)):
            self.key = None
            self.latch = True
            self.send("I BOUNDARY STOP")
            return floors
        turning = self.key in ("a", "d") or (self.avoid and self.avoid[0] == "turn")
        if not forward and not turning:
            return floors
        if not (fresh[0] or fresh[2]) and not (forward and (bmask or (hole & 6))):
            return floors  # boundary is only reported
        if self.avoid and self.avoid[0] == "turn":
            self.avoid = None
            self.send("I AVOID STOP")
            return floors
        hit = hole
        left = (hit & 3) or (bmask & 1)
        right = (hit & 12) or (bmask & 2)
        turn = -180 if hit & 6 else (-90 if left and right else (-45 if left else 45))
        self.key = None
        self.latch = True
        self.avoid = ["back", 0.0, turn]
        self.send("I AVOID")
        return floors

    def loop(self):
        last = 0
        while True:
            if self.scan_req:
                self.scan_req = False
                self.run_scan()
            if self.key and time.time() > self.deadline:
                self.key = None
            dt = 0.03
            time.sleep(dt)
            d = a = 0.0
            turn_rate = math.degrees(2 * 8 * dt / 23.5)
            if self.avoid:
                if self.avoid[0] == "back":
                    d = -15 * dt
                    self.avoid[1] += 15 * dt
                    if self.avoid[1] >= 5:
                        self.avoid[0], self.avoid[1] = "turn", 0.0
                else:
                    a = turn_rate if self.avoid[2] > 0 else -turn_rate
                    self.avoid[1] += turn_rate
                    if self.avoid[1] >= abs(self.avoid[2]) - 1:
                        self.avoid = None
                        self.send("I AVOID DONE")
            elif self.key == "w":
                d = 15 * dt
            elif self.key == "s":
                d = -15 * dt
            elif self.key == "a":
                a = turn_rate
            elif self.key == "d":
                a = -turn_rate
            old = (self.x, self.y)
            self.x += d * math.cos(math.radians(self.h + a / 2))
            self.y += d * math.sin(math.radians(self.h + a / 2))
            self.h = (self.h + a) % 360
            bump = self.bumped()
            if any(bump) and d > 0:
                self.x, self.y = old
            floors = self.hazards(bump)
            state = 3 if self.parked else (2 if self.avoid else (1 if self.key else 0))
            if state or time.time() - last > 0.2:
                self.send("P %s %d %d %d %d %d %d %d" % (self.pose(), state, bump[0], bump[1], *floors))
                last = time.time()


def serve(host, port):
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((host, port))
    server.listen(1)
    print("mock cybot on %s:%d" % (host, port))
    bot = Bot()
    threading.Thread(target=bot.loop, daemon=True).start()
    while True:
        conn, addr = server.accept()
        print("gui connected", addr)
        alive = [True]

        def writer():
            while alive[0]:
                with bot.lock:
                    out, bot.out = bot.out, []
                if out:
                    try:
                        conn.sendall("".join(line + "\r\n" for line in out).encode())
                    except OSError:
                        alive[0] = False
                time.sleep(0.01)

        threading.Thread(target=writer, daemon=True).start()
        bot.send("I READY")
        try:
            while alive[0]:
                data = conn.recv(1024)
                if not data:
                    break
                for c in data.decode():
                    bot.command(c)
        except OSError:
            pass
        alive[0] = False
        bot.key = None
        conn.close()
        print("gui disconnected")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2880)
    args = parser.parse_args()
    serve(args.host, args.port)
