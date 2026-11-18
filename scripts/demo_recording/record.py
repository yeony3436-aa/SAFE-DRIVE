"""Record the Gazebo client window while a SAFE-Drive scene runs, then encode MP4.

usage: record.py OUT_DIR TITLE LAUNCH_FILE MAX_SECONDS DONE_FILE [launch args...]
The recording stops TAIL seconds after DONE_FILE appears, or at MAX_SECONDS.
"""
import os
import signal
import struct
import subprocess
import sys
import time

from PIL import Image, ImageDraw, ImageFont

FPS = 8
WIDTH = 1280
TAIL = float(os.environ.get('REC_TAIL', '4'))
FOLLOW = os.environ.get('REC_FOLLOW', 'safe_drive_ego')
# Pause physics as soon as gzserver answers, so nothing moves before the GUI
# window and follow camera are ready; unpause when capture starts.
PAUSE = os.environ.get('REC_PAUSE', '0') == '1'
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'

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
font_big = ImageFont.truetype(FONT, 30, index=1)  # index 1 = KR in the collection
font_small = ImageFont.truetype(FONT, 20, index=1)
mode = None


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


def decorate(img: Image.Image, elapsed: float) -> Image.Image:
    # Keep only the 3D view: drop the left panel, menu/toolbar, follow-mode hint
    # and the bottom time bar (measured on the 2170x1336 gzclient window).
    img = img.crop((270, 100, img.width - 19, img.height - 59))
    scale = WIDTH / img.width
    img = img.resize((WIDTH, int(img.height * scale) // 2 * 2))
    d = ImageDraw.Draw(img, 'RGBA')
    d.rectangle((0, img.height - 56, img.width, img.height), fill=(47, 58, 70, 200))
    for i, c in enumerate([(217, 96, 76), (242, 184, 75), (78, 154, 133)]):
        d.ellipse((20 + i * 22, img.height - 36, 36 + i * 22, img.height - 20), fill=c)
    d.text((100, img.height - 46), title, font=font_big, fill='white')
    d.text((img.width - 150, img.height - 40), f'{elapsed:5.1f} s', font=font_small,
           fill=(220, 225, 230))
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
            r = subprocess.run(['gz', 'model', '-m', FOLLOW, '-i'], env=env,
                               capture_output=True, text=True, timeout=5)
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
            pic = decorate(img, now)
            while n <= slot:
                pic.save(os.path.join(frames_dir, f'f_{n:05d}.jpg'), quality=90)
                n += 1
        time.sleep(max(0.0, (n / FPS) - (time.time() - start)))
    print(f'frames={n} seconds={n / FPS:.1f} done={done_at}')
finally:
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
