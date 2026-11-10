# rob314-picrawler

Rust control for the SunFounder PiCrawler (Raspberry Pi 5 + Robot HAT): the original gait
tables and kinematics ported from [sunfounder/picrawler](https://github.com/sunfounder/picrawler),
a telemetry dashboard, and a low-latency camera stream.

```bash
cargo build --release
./target/release/rob314-picrawler --help            # walking / poses
./target/release/rob314-picrawler --serve demo      # walk + dashboard at http://<pi>:8080/
./target/release/rob314-picrawler camera --help     # camera service
```

## Remote control (joystick)

`rob314-picrawler --serve` starts the dashboard at `http://<pi>:8080/`, with a **Drive** tile
next to the camera:

- **Joystick:** drag up/down to walk forward/backward, left/right to turn. Pushing further walks
  faster, up to the Speed slider. On a keyboard, hold W A S D or the arrow keys.
- **Buttons:** 30° turns, stand, sit, wave, push-up, dance and the look poses. Each runs once
  after the current move finishes (up to 3 queued).
- **STOP** (or Space) clears everything and stops the robot mid-step.
- **View** (header, or keys 1 / 2 / 3): 1 shows the camera with Drive, 2 adds Status,
  Battery, Raspberry Pi and readouts on the camera (stream, battery, CPU, gait), 3 everything
  plus a push-up counter on the camera that counts the
  robot's push-up reps (kept by the server, so it survives reloads; Reset sets it to 0).

Driving is dead-man style: the page re-sends the held direction every 200 ms and the robot only
starts another step while those arrive. Releasing the stick, switching tabs, closing the page or
losing Wi-Fi stops it after the current step (within about 0.6 s). Anyone who can reach port
8080 can drive the robot; start with `--serve --no-control` for a view-only dashboard.
`--dry-run --serve` gives you the full UI without moving the servos.

The API behind it, if you want to script it:

```bash
curl -X POST -d '{"action":"forward","speed":80}' http://picrawler:8080/api/drive   # re-send < 600 ms apart
curl -X POST -d '{}' http://picrawler:8080/api/drive                                # release
curl -X POST -d '{"action":"wave"}' http://picrawler:8080/api/action
curl -X POST http://picrawler:8080/api/stop
curl -X POST http://picrawler:8080/api/pushups/reset   # works with --no-control too
```

## Camera

The camera service runs `rpicam-vid | ffmpeg` and publishes H.264 (Constrained Baseline, no
B-frames, x264 `ultrafast`/`zerolatency`) to [MediaMTX](https://github.com/bluenviron/mediamtx),
which serves it to browsers over WebRTC.

```
IMX415 ──rpicam-vid (raw YUV420)──▶ ffmpeg/libx264 (nice +5) ──RTSP──▶ MediaMTX ──WebRTC──▶ browser
                                                                  rtsp://127.0.0.1:8554/cam    http://<pi>:8889/cam
```

- **Watch:** `http://picrawler:8889/cam` in Chrome or Edge. If Windows can't resolve the bare
  hostname, use `http://picrawler.local:8889/cam` or the Pi's IP address.
- **Dashboard:** the Camera tile in the robot dashboard (`rob314-picrawler --serve …`, port 8080)
  embeds the same player and shows the preset, fps and encoder speed. Its Services tile shows
  whether `mediamtx` and `picrawler-camera` are running and set to start on boot, and when the
  Pi last booted, so you can confirm a reboot came back up from the browser.
- Only the camera service opens the camera; MediaMTX only accepts publishing from the Pi itself.
  Anyone on the network can watch.

### Presets

| Preset | Resolution | fps | Bitrate | GOP | Notes |
|---|---|---|---|---|---|
| `1080p` (default) | 1920×1080 | 44 | 8 Mbps | 44 | lowest latency, light CPU load |
| `4k` | 3840×2160 | 22 | 25 Mbps | 22 | what the CPU encoder holds at 4K; heats the Pi (see Troubleshooting) |

Both read the full sensor (`--mode 3864:2192:10:P`), so the field of view is the same; the ISP
scales to the output size. 44 fps is the ceiling (44.86 fps): the IMX415 driver offers only
this full-resolution mode (no binning or cropping), and libcamera widens each line so the Pi 5
ISP can keep up, which caps the frame rate there. 60 or 90 fps isn't available with this
sensor setup. The program refuses to build with a preset above 44 fps. Size, frame rate, bitrate and GOP (one keyframe per
second) all come from the preset table in `src/camera.rs`; `rob314-picrawler camera --help`
lists it.

The camera never runs faster than the encoder can keep up with; if it can't, latency grows
without bound (see Troubleshooting).

### Install (start on boot)

```bash
cargo build --release
sudo deploy/install.sh
```

This installs MediaMTX v1.21.2 (checksum-verified) to `/usr/local/bin`, its config
(`deploy/mediamtx.yml`) to `/usr/local/etc/mediamtx.yml`, this program to
`/usr/local/bin/rob314-picrawler`, the settings file `/etc/default/picrawler-camera`, and two
systemd units: `mediamtx.service` and `picrawler-camera.service` (runs as the user who ran sudo).
Both are enabled and started. Re-run the script after rebuilding to update the binary.

Uninstall: `sudo deploy/uninstall.sh` (add `--keep-settings` to keep `/etc/default/picrawler-camera`).

### Switch presets / fps overlay

Edit `/etc/default/picrawler-camera`:

```bash
PICRAWLER_CAMERA_PRESET=4k         # leave commented out for the default, 1080p
PICRAWLER_CAMERA_FPS_OVERLAY=1     # draw "44.0 fps 1.00x" on the video; costs CPU
```

then `sudo systemctl restart picrawler-camera`.

Running by hand instead (stop the service first, since only one process can open the camera):

```bash
sudo systemctl stop picrawler-camera
rob314-picrawler camera --preset 4k --fps-overlay
```

### Start / stop / logs

```bash
sudo systemctl start|stop|restart picrawler-camera
sudo systemctl start|stop|restart mediamtx
journalctl -u picrawler-camera -f        # pipeline log, encoder speed every 10 s
journalctl -u mediamtx -f
```

The log line to watch:

```
camera: speed=1.000x fps=44.0 frames=13196 behind=0.01s up=300s
```

`speed` is ffmpeg's encode speed. With a live camera it can't go above ~1.0x, so a healthy
stream reads 0.99–1.00x. `behind` is how far the encoded video's clock has drifted behind real time since the
pipeline started; it should stay near 0. When it climbs, the encoder can't keep up and
rpicam-vid is dropping frames (fps falls below the preset's), so viewers see a stuttering,
lower-fps picture. If either drifts (speed below 0.98x or behind above 1 s
for 30 s), the service logs a warning.

If rpicam-vid or ffmpeg dies or stalls, the pipeline restarts after 1 s, backing off up to 30 s.
On stop, Ctrl+C or SIGTERM it stops both processes; if the service is killed outright, the
kernel stops them too (parent-death signal), so nothing is left holding the camera.

### Troubleshooting

**`error: no camera detected`** (service exits with code 3 and is not restarted): the log includes
`rpicam-hello --list-cameras` output. Check the ribbon cable and
`dtoverlay=imx415,4lane,link-frequency=720000000` in `/boot/firmware/config.txt`, then reboot.
CSI cameras are not hot-pluggable.

**Restarting with "camera in use by another process"**: something else has the camera open
(`rpicam-hello`, another `rob314-picrawler camera`, a Python script). Stop it; the service picks
the camera up on its next restart.

**Latency grows / `WARNING encoder is not keeping up`**: the encoder is falling behind. If you're on
`4k`, switch back to `1080p`; turn the fps overlay off, and check for other CPU-heavy processes (`top`). CPU
temperature over 80 °C means the Pi is throttling (see the dashboard's Raspberry Pi tile); add
cooling.

**Black page or "stream not found" in the browser**: check `systemctl status picrawler-camera
mediamtx`, and that the stream is published:

```bash
curl -s http://127.0.0.1:9997/v3/paths/get/cam    # "ready": true when the camera is publishing
```

WebRTC media uses UDP port 8189 (TCP 8189 as a fallback) in addition to TCP 8889; a firewall
between the PC and the Pi must allow them.

**Debug without the browser** (from any PC with ffmpeg), through MediaMTX:

```bash
ffplay -rtsp_transport tcp -fflags nobuffer -flags low_delay -framedrop \
       -probesize 32 -analyzeduration 0 rtsp://picrawler:8554/cam
ffprobe -v error -rtsp_transport tcp -show_entries stream=codec_name,profile,width,height,has_b_frames \
       rtsp://picrawler:8554/cam    # expect h264, Constrained Baseline, 1920x1080, has_b_frames=0
```

Or bypass MediaMTX entirely: the encoder serves MPEG-TS straight over TCP to one ffplay viewer.

```bash
sudo systemctl stop picrawler-camera
rob314-picrawler camera --debug-tcp          # on the Pi; waits for the viewer to connect
ffplay -fflags nobuffer -flags low_delay -framedrop -probesize 32 -analyzeduration 0 \
       tcp://picrawler:8888                  # on the PC
sudo systemctl start picrawler-camera        # afterwards
```

### Measuring latency

Point the camera at a stopwatch running on the PC's screen (for example an online millisecond
timer), open `http://picrawler:8889/cam` next to it, and take a phone photo of both. The
difference between the two times is the glass-to-glass latency. Take several photos and use the
median.
