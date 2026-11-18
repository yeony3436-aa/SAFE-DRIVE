"""Make an N-times-faster clip from a recording's frames, marking the speed."""
import os, subprocess, sys
from PIL import Image, ImageDraw, ImageFont
src, factor = sys.argv[1], int(sys.argv[2])
fr = os.path.join(src, 'frames'); out = os.path.join(src, f'frames_x{factor}')
os.makedirs(out, exist_ok=True)
font = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc', 22, index=1)
files = sorted(os.listdir(fr))[::factor]
for i, f in enumerate(files):
    im = Image.open(os.path.join(fr, f)).convert('RGB'); d = ImageDraw.Draw(im, 'RGBA')
    d.rounded_rectangle((im.width - 130, 16, im.width - 16, 56), 10, fill=(47, 58, 70, 200))
    d.text((im.width - 115, 20), f'{factor}배속', font=font, fill='white')
    im.save(os.path.join(out, f'f_{i:05d}.jpg'), quality=90)
mp4 = os.path.join(src, f'clip_x{factor}.mp4')
subprocess.run(['gst-launch-1.0', '-q', 'multifilesrc', f'location={out}/f_%05d.jpg', 'index=0',
    'caps=image/jpeg,framerate=8/1', '!', 'jpegdec', '!', 'videoconvert', '!', 'video/x-raw,format=I420',
    '!', 'x264enc', 'bitrate=4000', '!', 'mp4mux', '!', 'filesink', f'location={mp4}'], check=True)
print(mp4, len(files) / 8, 's')
