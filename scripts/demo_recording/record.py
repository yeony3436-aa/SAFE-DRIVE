"""Record the Gazebo client window while a SAFE-Drive scene runs, then encode MP4.

usage: record.py OUT_DIR TITLE LAUNCH_FILE MAX_SECONDS DONE_FILE [launch args...]
The recording stops TAIL seconds after DONE_FILE appears, or at MAX_SECONDS.

When REC_TELEMETRY=1 (default) and rclpy is available, subscribes to live ROS 2
topics (/safe_drive/ego/odom, /safe_drive/safety/ttc,
/safe_drive/vehicle_signal/state, /safe_drive/scenario/state) and overlays a
synchronized telemetry HUD on each captured frame.
"""
import math
import os
import signal
import struct
import subprocess
import sys
import threading
import time

from PIL import Image, ImageDraw, ImageFont

FPS = 8
WIDTH = 1280
TAIL = float(os.environ.get('REC_TAIL', '4'))
FOLLOW = os.environ.get('REC_FOLLOW', 'safe_drive_ego')
# Pause physics as soon as gzserver answers, so nothing moves before the GUI
# window and follow camera are ready; unpause when capture starts.
PAUSE = os.environ.get('REC_PAUSE', '0') == '1'
USE_TELEMETRY = os.environ.get('REC_TELEMETRY', '1') == '1'
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'


class TelemetryListener:
    """Optional background ROS 2 subscriber for live HUD overlay."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.speed_mps: float | None = None
        self.ttc_s: float | None = None
        self.signal_state: str = ''
        self.scenario_state: str = ''
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if not USE_TELEMETRY:
            return
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def snapshot(self) -> dict:
        with self.lock:
            return {
                'speed_mps': self.speed_mps,
                'ttc_s': self.ttc_s,
                'signal_state': self.signal_state,
                'scenario_state': self.scenario_state,
            }

    def _run(self) -> None:
        try:
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import DurabilityPolicy, QoSProfile
            from nav_msgs.msg import Odometry
            from std_msgs.msg import Float64, String
        except Exception:
            return

        try:
            rclpy.init(args=None)
            node = Node('safe_drive_record_telemetry')
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

            def on_odom(msg: Odometry) -> None:
                vx = msg.twist.twist.linear.x
                vy = msg.twist.twist.linear.y
                with self.lock:
                    self.speed_mps = math.hypot(vx, vy)

            def on_ttc(msg: Float64) -> None:
                val = float(msg.data)
                with self.lock:
                    self.ttc_s = val if math.isfinite(val) else None

            def on_sig(msg: String) -> None:
                with self.lock:
                    self.signal_state = msg.data

            def on_state(msg: String) -> None:
                with self.lock:
                    self.scenario_state = msg.data

            node.create_subscription(Odometry, '/safe_drive/ego/odom', on_odom, 10)
            node.create_subscription(Float64, '/safe_drive/safety/ttc', on_ttc, 10)
            node.create_subscription(String, '/safe_drive/vehicle_signal/state', on_sig, latched)
            node.create_subscription(String, '/safe_drive/scenario/state', on_state, latched)

            while not self._stop.is_set() and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)

            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            return


out_dir, title, launch_file, max_seconds, done_file = sys.argv[1:6]
extra = sys.argv[6:]
max_seconds = float(max_seconds)
frames_dir = os.path.join(out_dir, 'frames')
os.makedirs(frames_dir, exist_ok=True)
for f in os.listdir(frames_dir):
    os.remove(os.path.join(frames_dir, f))
if os.path.exists(done_file):
    os.remove(done_file)

env = dict(os.environ, DISPLAY=':0')
log = open(os.path.join(out_dir, 'launch.log'), 'w')
proc = subprocess.Popen(['ros2', 'launch', 'safe_drive_bringup', launch_file, *extra],
                        stdout=log, stderr=subprocess.STDOUT, start_new_session=True, env=env)
telemetry = TelemetryListener()
telemetry.start()

font_big = ImageFont.truetype(FONT, 26, index=1)  # index 1 = KR in the collection
font_small = ImageFont.truetype(FONT, 18, index=1)
font_hud = ImageFont.truetype(FONT, 20, index=1)
mode = None

SIGNAL_COLOR = {
    'RED': ((220, 38, 38), '적색신호'),
    'YELLOW': ((245, 158, 11), '황색신호'),
    'GREEN': ((16, 185, 129), '녹색신호'),
}

STATE_LABEL = {
    'WAITING_FOR_EGO': '차량 대기',
    'ARMED': '대기 중',
    'ACTIVE': '보행자 횡단',
    'COMPLETED': '횡단 완료',
    'CONTACT': '접촉 감지',
    'TIMED_OUT': '시간 초과',
}


def grab() -> Image.Image | None:
    global mode
    r = subprocess.run(['xwd', '-name', 'Gazebo', '-silent'], capture_output=True, env=env)
    if r.returncode != 0 or len(r.stdout) < 100:
        return None
    dump = r.stdout
    h = struct.unpack('>25I', dump[:100])
    w, hh, bpl, nc = h[4], h[5], h[12], h[19]
    data = dump[h[0] + nc * 12:h[0] + nc * 12 + bpl * hh]
    if len(data) < bpl * hh:
        return None
    if mode is None:
        mode = 'BGR'  # Xwayland: packed BGR even when rows are padded to 4 bytes/pixel
    return Image.frombuffer('RGB', (w, hh), data, 'raw', mode, bpl, 1)


def decorate(img: Image.Image, elapsed: float, snap: dict) -> Image.Image:
    # Keep only the 3D view: drop the left panel, menu/toolbar, follow-mode hint
    # and the bottom time bar (measured on the 2170x1336 gzclient window).
    img = img.crop((270, 100, img.width - 19, img.height - 59))
    scale = WIDTH / img.width
    img = img.resize((WIDTH, int(img.height * scale) // 2 * 2))
    d = ImageDraw.Draw(img, 'RGBA')

    # Top-right live telemetry HUD card
    if USE_TELEMETRY:
        spd = snap['speed_mps']
        ttc = snap['ttc_s']
        sig = snap['signal_state']
        st = snap['scenario_state']

        spd_txt = f'{spd:4.2f} m/s ({spd * 3.6:4.1f} km/h)' if spd is not None else '— m/s'
        ttc_txt = f'{ttc:4.2f} s' if ttc is not None else '—'
        st_txt = STATE_LABEL.get(st, st or '—')

        box_w = 340
        box_h = 128 if sig in SIGNAL_COLOR else 100
        bx = img.width - box_w - 18
        by = 16
        d.rounded_rectangle((bx, by, bx + box_w, by + box_h), radius=10, fill=(15, 23, 42, 210))
        d.text((bx + 16, by + 12), f'측정 속도  {spd_txt}', font=font_hud, fill=(248, 250, 252))
        ttc_color = (248, 113, 113) if (ttc is not None and ttc < 2.0) else (226, 232, 240)
        d.text((bx + 16, by + 40), f'시선 TTC   {ttc_txt}', font=font_hud, fill=ttc_color)
        st_color = (251, 191, 36) if st in ('ACTIVE', 'CONTACT') else (203, 213, 225)
        d.text((bx + 16, by + 68), f'진행 상태  {st_txt}', font=font_hud, fill=st_color)
        if sig in SIGNAL_COLOR:
            scol, slabel = SIGNAL_COLOR[sig]
            d.ellipse((bx + 16, by + 100, bx + 30, by + 114), fill=scol)
            d.text((bx + 38, by + 94), f'차량 신호  {slabel}', font=font_hud, fill=(248, 250, 252))

    # Bottom title & timer bar
    d.rectangle((0, img.height - 52, img.width, img.height), fill=(15, 23, 42, 210))
    for i, c in enumerate([(239, 68, 68), (245, 158, 11), (16, 185, 129)]):
        d.ellipse((18 + i * 20, img.height - 33, 32 + i * 20, img.height - 19), fill=c)
    d.text((90, img.height - 43), title, font=font_big, fill='white')
    d.text((img.width - 120, img.height - 37), f'{elapsed:5.1f} s', font=font_small,
           fill=(203, 213, 225))
    return img


def gz(*args: str) -> int:
    try:
        return subprocess.run(['gz', *args], env=env, capture_output=True, timeout=3).returncode
    except subprocess.TimeoutExpired:
        return -1


try:
    t0 = time.time()
    if PAUSE:
        # `gz world -p` returns 0 even without a server; wait for the ego model.
        while time.time() - t0 < 60:
            try:
                r = subprocess.run(['gz', 'model', '-m', FOLLOW, '-i'], env=env,
                                   capture_output=True, text=True, timeout=5)
            except subprocess.TimeoutExpired:
                continue
            if 'name: "' + FOLLOW in r.stdout:
                break
            time.sleep(0.1)
        gz('world', '-p', '1')
        print(f'paused after {time.time() - t0:.1f} s', flush=True)
    while time.time() - t0 < 120 and grab() is None:
        time.sleep(1)
    time.sleep(8 if PAUSE else 6)  # let the world, vehicle and actors appear
    gz('camera', '-c', 'gzclient_camera', '-f', FOLLOW)
    time.sleep(1)
    if PAUSE:
        gz('world', '-p', '0')
    start = time.time()
    n = 0
    done_at = None
    while True:
        now = time.time() - start
        if now > max_seconds:
            break
        if done_at is None and os.path.exists(done_file):
            done_at = now
        if done_at is not None and now - done_at > TAIL:
            break
        img = grab()
        if img is not None:
            # Repeat the frame to fill wall-clock slots, so playback is real time.
            slot = int(now * FPS)
            pic = decorate(img, now, telemetry.snapshot())
            while n <= slot:
                pic.save(os.path.join(frames_dir, f'f_{n:05d}.jpg'), quality=90)
                n += 1
        time.sleep(max(0.0, (n / FPS) - (time.time() - start)))
    print(f'frames={n} seconds={n / FPS:.1f} done={done_at}')
finally:
    telemetry.stop()
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout=25)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()

mp4 = os.path.join(out_dir, 'clip.mp4')
subprocess.run(['gst-launch-1.0', '-q', 'multifilesrc',
                f'location={frames_dir}/f_%05d.jpg', 'index=0',
                f'caps=image/jpeg,framerate={FPS}/1', '!', 'jpegdec', '!', 'videoconvert', '!',
                'video/x-raw,format=I420', '!', 'x264enc', 'speed-preset=medium', 'bitrate=4000',
                '!', 'mp4mux', '!', 'filesink', f'location={mp4}'], check=True)
print(mp4)
