import math
import platform
import queue
import threading
import time
import pygame
import serial

try:
    import pyttsx3
except ImportError:
    pyttsx3 = None

PORT = "COM6"
BAUD = 9600
MAX_CM = 100
CLOSE_ALERT_CM = 15
VOICE_INTERVAL_S = 2.0        # Interval between continuous voice announcements
TARGET_LOST_TIMEOUT_S = 1.8   # Time without echo before treating target as disappeared

W, H = 960, 580
OX, OY = W // 2, H - 50
R = 425

pygame.init()
screen = pygame.display.set_mode((W, H))
pygame.display.set_caption("Ultrasonic Radar - Approach Target Tracker")
clock = pygame.time.Clock()
font = pygame.font.SysFont("consolas", 15)
small_font = pygame.font.SysFont("consolas", 12)


class ContinuousVoiceTracker:
    """Speaks continuously at intervals without blocking Pygame or freezing after 1st phrase."""

    def __init__(self):
        self.q = queue.Queue(maxsize=2)
        self.enabled = pyttsx3 is not None
        if self.enabled:
            threading.Thread(target=self._worker, daemon=True).start()
        else:
            print("pyttsx3 not installed. Install with: pip install pyttsx3")

    def _speak_once(self, text: str):
        driver = "sapi5" if platform.system() == "Windows" else None
        engine = pyttsx3.init(driverName=driver) if driver else pyttsx3.init()
        engine.setProperty("rate", 175)
        engine.say(text)
        engine.runAndWait()
        engine.stop()

    def _worker(self):
        while True:
            phrase = self.q.get()
            if phrase is None:
                break
            try:
                self._speak_once(phrase)
            except Exception as exc:
                print(f"Voice error: {exc}")

    def enqueue(self, phrase: str):
        if not self.enabled or not phrase:
            return
        while not self.q.empty():
            try:
                self.q.get_nowait()
            except queue.Empty:
                break
        try:
            self.q.put_nowait(phrase)
        except queue.Full:
            pass


voice = ContinuousVoiceTracker()

ser = None
motor_mode = "SIMULATED MOTOR (no hardware connected)"
try:
    ser = serial.Serial(PORT, BAUD, timeout=0.05)
    time.sleep(1.5)
    ser.reset_input_buffer()
    motor_mode = f"LIVE SERIAL ({PORT})"
    print(f"Connected to {PORT} at {BAUD} baud")
except serial.SerialException:
    print(f"No motor/serial on {PORT}; running simulated motor sweep.")

angle = 10
sweep_dir = 1
last_step_time = time.monotonic()
step_interval_s = 0.03
last_serial_time = -10.0
distance = -1

sim_start_t = time.monotonic()
scan_map = {}
frame_count = 0

tracked_targets = []
next_target_id = 1


def polar_to_xy(deg: float, dist_cm: float, radius_px: float):
    rad = math.radians(deg)
    px = (max(0.0, min(MAX_CM, dist_cm)) / MAX_CM) * radius_px
    return int(OX + px * math.cos(rad)), int(OY - px * math.sin(rad))


def simulate_sensor_reading(deg: float, elapsed: float) -> int:
    # Phase 0..3.5s: target stays around 68 cm ("Target has been identified")
    # Phase 3.5..9.5s: target approaches from 68 cm down to 8 cm ("Target approaching, X centimeters")
    # Phase 9.5..12s: target disappears (silent)
    phase = elapsed % 12.0
    if phase < 3.5:
        app_dist = 68.0
        app_deg = 85.0
    elif phase < 9.5:
        progress = (phase - 3.5) / 6.0
        app_dist = 68.0 - (60.0 * progress)
        app_deg = 85.0 + 8.0 * math.sin(elapsed * 0.7)
    else:
        return -1

    if abs(deg - app_deg) <= 8.0:
        return int(round(app_dist))
    return -1


def record_reading(ang: int, dist_cm: int, now_s: float):
    if not (0 <= ang <= 180):
        return

    if dist_cm <= 0 or dist_cm > MAX_CM:
        if ang in scan_map and (now_s - scan_map[ang]["time"]) > 0.45:
            del scan_map[ang]
        return

    prev = scan_map.get(ang)
    vel = 0.0
    if prev is not None:
        dt = max(0.02, now_s - prev["time"])
        vel = (float(dist_cm) - prev["dist"]) / dt

    scan_map[ang] = {
        "dist": float(dist_cm),
        "time": now_s,
        "vel": vel,
    }


def build_sectors(sorted_angles):
    if not sorted_angles:
        return []

    sectors = []
    grp = [sorted_angles[0]]
    for ang in sorted_angles[1:]:
        prev_ang = grp[-1]
        if (ang - prev_ang) <= 3 and abs(scan_map[ang]["dist"] - scan_map[prev_ang]["dist"]) <= 10.0:
            grp.append(ang)
        else:
            sectors.append(grp)
            grp = [ang]
    sectors.append(grp)
    return sectors


def compute_is_approaching(t_state, current_avg_dist: float, instant_vel: float) -> tuple[bool, float]:
    """Determine reliably whether a tracked target is moving closer toward the radar."""
    samples = [d for (d, _) in t_state["dist_samples"]]
    if len(samples) >= 2:
        earlier_ref = sum(samples[: max(1, len(samples) // 2)]) / max(1, len(samples) // 2)
        recent_ref = sum(samples[-max(1, len(samples) // 2) :]) / max(1, len(samples) // 2)
        net_drop = earlier_ref - recent_ref
        step_drop = samples[-2] - samples[-1]
    else:
        net_drop = 0.0
        step_drop = 0.0

    # Approaching if distance drops noticeably over recent scans or is moving inward
    approaching = (net_drop >= 1.5) or (step_drop >= 1.0) or (instant_vel < -1.5)
    approach_speed = max(0.0, -instant_vel) if instant_vel < 0 else max(0.0, net_drop)
    return approaching, approach_speed


def update_targets_and_voice(sectors, now_s: float):
    global next_target_id

    tracked_targets[:] = [
        t for t in tracked_targets if (now_s - t["last_seen"]) <= TARGET_LOST_TIMEOUT_S
    ]

    sector_summaries = []
    for grp in sectors:
        dists = [scan_map[a]["dist"] for a in grp]
        vels = [scan_map[a]["vel"] for a in grp]
        avg_dist = sum(dists) / len(dists)
        min_dist = min(dists)
        avg_vel = sum(vels) / len(vels)
        mid_deg = (grp[0] + grp[-1]) / 2.0
        sector_summaries.append((grp, mid_deg, avg_dist, min_dist, avg_vel))

    used_indices = set()
    matched_pairs = []

    for grp, mid_deg, avg_dist, min_dist, avg_vel in sector_summaries:
        best_idx = None
        best_score = 9999.0
        for idx, t in enumerate(tracked_targets):
            if idx in used_indices:
                continue
            d_deg = abs(t["deg"] - mid_deg)
            d_dist = abs(t["dist"] - avg_dist)
            if d_deg <= 28.0 and d_dist <= 35.0:
                score = d_deg + d_dist
                if score < best_score:
                    best_score = score
                    best_idx = idx

        if best_idx is not None:
            used_indices.add(best_idx)
            t = tracked_targets[best_idx]
            dt = max(0.05, now_s - t["last_seen"])
            instant_vel = (avg_dist - t["dist"]) / dt

            t["dist_samples"].append((avg_dist, now_s))
            if len(t["dist_samples"]) > 16:
                t["dist_samples"].pop(0)

            approaching, speed_metric = compute_is_approaching(t, avg_dist, instant_vel)
            # Keep approaching state sticky once triggered while distance keeps decreasing or <= CLOSE_ALERT_CM
            if avg_dist > t["dist"] + 1.5 and not approaching:
                t["approaching"] = False
            elif approaching:
                t["approaching"] = True

            t["dist"] = avg_dist
            t["deg"] = mid_deg
            t["vel"] = speed_metric
            t["last_seen"] = now_s
            t["trail"].append((mid_deg, avg_dist, now_s))
            if len(t["trail"]) > 35:
                t["trail"].pop(0)

            matched_pairs.append((t, grp, min_dist))
        else:
            new_t = {
                "id": next_target_id,
                "deg": mid_deg,
                "dist": avg_dist,
                "vel": 0.0,
                "last_seen": now_s,
                "last_voice": 0.0,
                "approaching": False,
                "dist_samples": [(avg_dist, now_s)],
                "trail": [(mid_deg, avg_dist, now_s)],
            }
            next_target_id += 1
            tracked_targets.append(new_t)
            matched_pairs.append((new_t, grp, min_dist))

    for t, _, min_dist in matched_pairs:
        if (now_s - t["last_voice"]) >= VOICE_INTERVAL_S:
            cm_val = int(round(min_dist))
            if t["approaching"]:
                voice.enqueue(f"Target approaching, {cm_val} centimeters")
            else:
                voice.enqueue("Target has been identified")
            t["last_voice"] = now_s

    return matched_pairs


def draw_red_sector(target_surface, t_state, grp, min_dist: float, now_s: float):
    avg_dist = t_state["dist"]
    approaching = t_state["approaching"]
    vel = t_state["vel"]

    start_deg = max(0.0, grp[0] - 1.5)
    end_deg = min(180.0, grp[-1] + 1.5)
    steps = max(10, int((end_deg - start_deg) * 2))

    wedge_pts = [(OX, OY)]
    outer_arc_pts = []
    for s in range(steps + 1):
        deg = start_deg + (end_deg - start_deg) * (s / steps)
        pt = polar_to_xy(deg, avg_dist, R)
        wedge_pts.append(pt)
        outer_arc_pts.append(pt)
    wedge_pts.append((OX, OY))

    if min_dist <= CLOSE_ALERT_CM:
        red_fill = (255, 35, 35, 235)
    elif approaching:
        red_fill = (245, 45, 25, 215)
    else:
        red_fill = (220, 25, 25, 195)

    pygame.draw.polygon(target_surface, red_fill, wedge_pts)

    if len(outer_arc_pts) >= 2:
        pygame.draw.lines(target_surface, (90, 255, 80, 245), False, outer_arc_pts, 4)

    recent_trail = [
        polar_to_xy(d, r, R)
        for (d, r, ts) in t_state["trail"]
        if (now_s - ts) <= 3.0
    ]
    if len(recent_trail) >= 2:
        pygame.draw.lines(target_surface, (255, 230, 80, 210), False, recent_trail, 2)

    mid_deg = (start_deg + end_deg) / 2.0
    mx, my = polar_to_xy(mid_deg, avg_dist, R)

    if approaching:
        pygame.draw.circle(target_surface, (255, 240, 90, 220), (mx, my), 9, 2)
        inward_pt = polar_to_xy(mid_deg, max(2.0, avg_dist - 8.0), R)
        pygame.draw.line(target_surface, (255, 240, 90, 230), (mx, my), inward_pt, 2)

    tag = f"T{t_state['id']}: {avg_dist:.0f} cm"
    if approaching:
        tag += f" | TARGET APPROACHING ({vel:.1f} cm)"

    lbl_col = (255, 240, 120) if approaching or min_dist <= CLOSE_ALERT_CM else (210, 255, 200)
    screen.blit(small_font.render(tag, True, lbl_col), (mx + 8, max(35, my - 16)))


running = True
while running:
    frame_count += 1
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

    now = time.monotonic()
    using_live_serial = False

    if ser is not None and ser.is_open:
        try:
            while ser.in_waiting:
                raw = ser.readline().decode("utf-8", errors="ignore").strip()
                if not raw:
                    continue
                parts = raw.split(",")
                if len(parts) == 2:
                    try:
                        pkt_angle = int(parts[0])
                        pkt_dist = int(parts[1])
                        if 0 <= pkt_angle <= 180:
                            angle = pkt_angle
                            distance = pkt_dist
                            last_serial_time = now
                            using_live_serial = True
                            motor_mode = f"LIVE SERIAL ({PORT})"
                            record_reading(pkt_angle, pkt_dist, now)
                    except ValueError:
                        pass
        except serial.SerialException as exc:
            print(f"Serial read error: {exc}")
            ser.close()
            ser = None
            motor_mode = "SIMULATED MOTOR (serial disconnected)"

    if not using_live_serial and (now - last_serial_time) > 0.15:
        motor_mode = "SIMULATED MOTOR (no hardware connected)"
        if (now - last_step_time) >= step_interval_s:
            last_step_time = now
            angle += sweep_dir
            if angle >= 180:
                angle = 180
                sweep_dir = -1
            elif angle <= 10:
                angle = 10
                sweep_dir = 1

            sim_dist = simulate_sensor_reading(angle, now - sim_start_t)
            distance = sim_dist
            record_reading(angle, sim_dist, now)

    stale_angles = [a for a, info in scan_map.items() if (now - info["time"]) > 0.85]
    for a in stale_angles:
        del scan_map[a]

    screen.fill((5, 12, 25))
    overlay = pygame.Surface((W, H), pygame.SRCALPHA)

    for frac in (0.25, 0.5, 0.75, 1.0):
        rad_px = int(R * frac)
        pygame.draw.arc(screen, (95, 210, 35), (OX - rad_px, OY - rad_px, rad_px * 2, rad_px * 2), 0, math.pi, 1)
        lbl = small_font.render(f"{int(MAX_CM * frac)} cm", True, (130, 235, 65))
        screen.blit(lbl, (OX + rad_px + 6, OY - 16))

    for deg in range(0, 181, 30):
        th = math.radians(deg)
        pygame.draw.line(screen, (95, 210, 35), (OX, OY), (OX + int(R * math.cos(th)), OY - int(R * math.sin(th))), 1)
        ang_lbl = small_font.render(f"{deg}°", True, (130, 235, 65))
        screen.blit(ang_lbl, (OX + int((R + 14) * math.cos(th)) - 10, OY - int((R + 14) * math.sin(th)) - 8))

    sectors = build_sectors(sorted(scan_map.keys()))
    matched = update_targets_and_voice(sectors, now)

    for t_state, grp, min_dist in matched:
        draw_red_sector(overlay, t_state, grp, min_dist, now)

    for offset in range(18, 0, -1):
        trail_deg = angle - (offset * sweep_dir)
        if 0 <= trail_deg <= 180:
            th = math.radians(trail_deg)
            alpha_val = max(10, int(130 * (1.0 - offset / 19.0)))
            pygame.draw.line(overlay, (60, 240, 50, alpha_val), (OX, OY), (OX + int(R * math.cos(th)), OY - int(R * math.sin(th))), 3)

    th = math.radians(angle)
    pygame.draw.line(screen, (140, 255, 90), (OX, OY), (OX + int(R * math.cos(th)), OY - int(R * math.sin(th))), 3)

    screen.blit(overlay, (0, 0))

    dist_str = f"{distance} cm" if distance > 0 else "No echo"
    approaching_count = sum(1 for t in tracked_targets if t["approaching"])
    track_str = (
        f"Approaching: {approaching_count}"
        if approaching_count > 0
        else (f"Tracking: {len(tracked_targets)}" if tracked_targets else "No Target (Silent)")
    )
    hud = font.render(
        f"Angle: {angle}°   Echo: {dist_str}   {track_str}   [{motor_mode}]",
        True,
        (170, 255, 130),
    )
    screen.blit(hud, (15, 14))

    pygame.display.flip()
    clock.tick(60)

if ser is not None and ser.is_open:
    ser.close()
pygame.quit()