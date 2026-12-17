"""四路真机预采集：坤为力、D405 彩色、D405 深度、UMIK-1 音频。

时间戳一律用主进程 time.monotonic_ns()。不接入 control/force，也不驱动机械臂。
"""
from __future__ import annotations

import argparse
import csv
import json
import msvcrt
import queue
import sys
import threading
import time
import traceback
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from control.hardware import KunweiForceSensor


class MockForceSensor:
    """无力传感器时的本地联调。接口与 KunweiForceSensor 的 start/stop/get_latest_force 一致。"""

    def __init__(self):
        self._running = False

    def start(self):
        self._running = True
        print("使用模拟六维力，不打开坤为网口。")

    def get_latest_force(self):
        noise = np.random.normal(0.0, 0.02, size=6)
        return tuple(float(v) for v in noise)

    def stop(self):
        self._running = False


class Shared:
    def __init__(self):
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.latest_bgr = None
        self.latest_stamp = None
        self.latest_force = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        self.audio_rms = 0.0
        self.n_force = 0
        self.n_color = 0
        self.n_depth = 0
        self.n_audio = 0
        self.n_audio_samples = 0
        self.dropped_vision = 0
        self.camera_error = None
        self.audio_error = None
        self.state = 0
        self.water_on = 0
        self.suction_on = 0
        self.error = None
        self.color_size = (848, 480)
        self.fps = 30.0


def open_csv(path, header):
    handle = path.open("w", newline="", encoding="utf-8")
    writer = csv.writer(handle)
    writer.writerow(header)
    handle.flush()
    return handle, writer


def collect_bias(sensor, seconds):
    print(f"请保持探头悬空静止，正在采集 {seconds:.1f} s 零点。")
    samples = []
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        samples.append(sensor.get_latest_force())
        time.sleep(1.0 / 125.0)
    bias = np.mean(np.asarray(samples, dtype=np.float64), axis=0)
    print("零点偏置:", " ".join(f"{v:.4f}" for v in bias))
    return bias, len(samples)


def force_loop(sensor, shared, writer, handle):
    period = 1.0 / 125.0
    next_tick = time.monotonic()
    try:
        while not shared.stop.is_set():
            now = time.monotonic()
            if now < next_tick:
                time.sleep(next_tick - now)
            next_tick += period
            sample = sensor.get_latest_force()
            stamp = time.monotonic_ns()
            writer.writerow([stamp, *sample])
            with shared.lock:
                shared.latest_force = sample
                shared.n_force += 1
                count = shared.n_force
            if count % 125 == 0:
                handle.flush()
    except Exception as exc:
        with shared.lock:
            shared.error = exc
        shared.stop.set()
    finally:
        handle.flush()


def describe_stream(profile, rs, stream):
    video = profile.get_stream(stream).as_video_stream_profile()
    return int(video.width()), int(video.height()), int(video.fps())


def start_d405(rs):
    """先按实测的 848x480@30 开流；失败再使用相机默认配置。"""
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, 848, 480, rs.format.rgb8, 30)
    config.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, 30)
    try:
        profile = pipeline.start(config)
        return pipeline, profile
    except Exception:
        print("848x480@30 启动失败，回退到 pipeline.start() 默认配置。", flush=True)
        traceback.print_exc()
        try:
            pipeline.stop()
        except Exception:
            pass
        pipeline = rs.pipeline()
        profile = pipeline.start()
        return pipeline, profile


def camera_loop(shared, frame_queue):
    import pyrealsense2 as rs

    pipeline = None
    started = False
    try:
        if rs.context().query_devices().size() == 0:
            raise RuntimeError("没有枚举到 RealSense 设备")
        pipeline, profile = start_d405(rs)
        started = True
        color_w, color_h, color_fps = describe_stream(profile, rs, rs.stream.color)
        depth_w, depth_h, depth_fps = describe_stream(profile, rs, rs.stream.depth)
        print(
            f"D405 Color {color_w}x{color_h}@{color_fps}  Depth {depth_w}x{depth_h}@{depth_fps}",
            flush=True,
        )
        with shared.lock:
            shared.color_size = (color_w, color_h)
            shared.fps = float(color_fps)
        align = rs.align(rs.stream.color)
        while not shared.stop.is_set():
            try:
                frames = pipeline.wait_for_frames(timeout_ms=1000)
            except Exception:
                if shared.stop.is_set():
                    break
                raise
            stamp = time.monotonic_ns()
            frames = align.process(frames)
            color = frames.get_color_frame()
            depth = frames.get_depth_frame()
            if not color or not depth:
                continue
            rgb = np.asanyarray(color.get_data())
            depth_image = np.asanyarray(depth.get_data())
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            with shared.lock:
                shared.latest_bgr = bgr
                shared.latest_stamp = stamp
                force_now = shared.latest_force
                rms_now = shared.audio_rms
            item = (stamp, bgr, depth_image.copy(), force_now, rms_now)
            try:
                frame_queue.put_nowait(item)
            except queue.Full:
                try:
                    frame_queue.get_nowait()
                except queue.Empty:
                    pass
                frame_queue.put_nowait(item)
                with shared.lock:
                    shared.dropped_vision += 1
    except Exception:
        traceback.print_exc()
        with shared.lock:
            shared.camera_error = traceback.format_exc()
        shared.stop.set()
    finally:
        if started and pipeline is not None:
            pipeline.stop()
        frame_queue.put(None)


def open_video(path, fps, size):
    video = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, size)
    if not video.isOpened():
        raise RuntimeError(f"无法打开 {path}，尺寸 {size[0]}x{size[1]}")
    return video


def vision_writer(shared, frame_queue, color_path, preview_path, depth_path, index_path, bias, t0_ns):
    handle, writer = open_csv(index_path, ["frame_idx", "t_mono_ns", "brightness", "laplacian"])
    video = None
    preview = None
    depth_frames = []
    depth_stamps = []
    try:
        while True:
            item = frame_queue.get()
            if item is None:
                break
            stamp, bgr, depth, force_sample, rms_sample = item
            if video is None:
                height, width = bgr.shape[:2]
                with shared.lock:
                    fps = shared.fps or 30.0
                video = open_video(color_path, fps, (width, height))
                preview = open_video(preview_path, fps, (width, height))
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            brightness = float(gray.mean())
            sharpness = float(cv2.Laplacian(gray, cv2.CV_64F).var())
            video.write(bgr)
            preview.write(draw_hud(bgr, shared, bias, t0_ns, stamp, force_sample, rms_sample))
            depth_frames.append(depth)
            depth_stamps.append(stamp)
            writer.writerow([len(depth_frames) - 1, stamp, f"{brightness:.4f}", f"{sharpness:.4f}"])
            with shared.lock:
                shared.n_color = len(depth_frames)
                shared.n_depth = len(depth_frames)
            if len(depth_frames) % 30 == 0:
                handle.flush()
    except Exception:
        traceback.print_exc()
        with shared.lock:
            shared.camera_error = traceback.format_exc()
        shared.stop.set()
    finally:
        handle.flush()
        handle.close()
        if video is not None:
            video.release()
        if preview is not None:
            preview.release()
        if depth_frames:
            np.savez_compressed(
                depth_path,
                t_mono_ns=np.asarray(depth_stamps, dtype=np.int64),
                depth=np.stack(depth_frames).astype(np.uint16),
            )


def audio_loop(shared, device, wav_path, chunk_path, meta_audio):
    import sounddevice as sd
    import soundfile as sf

    try:
        _audio_loop(shared, device, wav_path, chunk_path, meta_audio, sd, sf)
    except Exception as exc:
        with shared.lock:
            shared.audio_error = f"UMIK-1: {exc}"


def _audio_loop(shared, device, wav_path, chunk_path, meta_audio, sd, sf):
    info = sd.query_devices(device, "input")
    samplerate = int(round(float(info["default_samplerate"])))
    meta_audio.update({
        "device": int(device) if not isinstance(device, str) else device,
        "name": str(info["name"]),
        "hostapi": int(info["hostapi"]),
        "samplerate": samplerate,
        "channels": 1,
    })
    handle, writer = open_csv(chunk_path, ["chunk_idx", "t_mono_ns", "n_samples"])
    wav = sf.SoundFile(wav_path, mode="w", samplerate=samplerate, channels=1, subtype="PCM_16")
    chunk_index = 0

    def callback(indata, frames, time_info, status):
        nonlocal chunk_index
        del time_info, status
        stamp = time.monotonic_ns()
        block = np.asarray(indata[:, 0], dtype=np.float32).copy()
        wav.write(block)
        writer.writerow([chunk_index, stamp, int(block.shape[0])])
        chunk_index += 1
        rms = float(np.sqrt(np.mean(np.square(block.astype(np.float64))))) if block.size else 0.0
        with shared.lock:
            shared.n_audio = chunk_index
            shared.n_audio_samples += int(block.shape[0])
            shared.audio_rms = rms

    stream = sd.InputStream(
        device=device,
        channels=1,
        samplerate=samplerate,
        dtype="float32",
        callback=callback,
    )
    stream.start()
    try:
        shared.stop.wait()
    finally:
        stream.stop()
        stream.close()
        wav.close()
        handle.flush()
        handle.close()


def format_clock(elapsed):
    elapsed = max(0.0, float(elapsed))
    total_tenths = int(round(elapsed * 10.0))
    minutes, remainder = divmod(total_tenths, 600)
    seconds = remainder / 10.0
    shown = minutes * 60 + seconds
    return f"t={shown:05.1f}s ({minutes:02d}:{int(seconds):02d})"


def draw_hud(frame, shared, bias, t0_ns, stamp_ns=None, force_sample=None, rms_sample=None):
    from PIL import Image, ImageDraw, ImageFont

    now_ns = time.monotonic_ns() if stamp_ns is None else int(stamp_ns)
    elapsed = max(0.0, (now_ns - t0_ns) / 1e9)
    with shared.lock:
        sample = shared.latest_force if force_sample is None else force_sample
        force = np.asarray(sample, dtype=np.float64) - bias
        counts = (shared.n_force, shared.n_color, shared.n_audio_samples)
        rms = float(shared.audio_rms if rms_sample is None else rms_sample)
    magnitude = float(np.linalg.norm(force[:3]))
    image = Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
    draw = ImageDraw.Draw(image, "RGBA")
    font_path = Path("C:/Windows/Fonts/msyh.ttc")
    clock_font = ImageFont.truetype(str(font_path), 32) if font_path.exists() else ImageFont.load_default()
    font = ImageFont.truetype(str(font_path), 22) if font_path.exists() else clock_font
    draw.rectangle((8, 8, 760, 236), fill=(8, 12, 18, 188))
    fx, fy, fz, tx, ty, tz = (float(v) for v in force)
    lines = [
        (format_clock(elapsed), clock_font, (255, 214, 102, 255)),
        (f"力 {counts[0]} 点    视觉 {counts[1]} 帧    音频 {counts[2]} 点", font, (240, 244, 248, 255)),
        (f"||F|| {magnitude:7.3f}", font, (240, 244, 248, 255)),
        (f"Fx {fx:+7.3f}   Fy {fy:+7.3f}   Fz {fz:+7.3f}", font, (240, 244, 248, 255)),
        (f"Tx {tx:+7.3f}   Ty {ty:+7.3f}   Tz {tz:+7.3f}", font, (240, 244, 248, 255)),
    ]
    y = 16
    for text, face, fill in lines:
        draw.text((18, y), text, fill=fill, font=face)
        y += 36 if face is clock_font else 28
    db = 20.0 * np.log10(max(rms, 1e-8))
    level = float(np.clip((db + 80.0) / 80.0, 0.0, 1.0))
    bar_x, bar_y, bar_w, bar_h = 18, y + 4, 420, 18
    draw.rectangle((bar_x, bar_y, bar_x + bar_w, bar_y + bar_h), outline=(220, 226, 232, 255), width=2)
    fill_w = int(round(bar_w * level))
    bar_color = (72, 196, 122, 255) if level < 0.8 else (230, 150, 48, 255)
    if fill_w > 0:
        draw.rectangle((bar_x, bar_y, bar_x + fill_w, bar_y + bar_h), fill=bar_color)
    draw.text((bar_x + bar_w + 12, bar_y - 4), f"RMS {rms:.4f}", fill=(240, 244, 248, 255), font=font)
    return cv2.cvtColor(np.asarray(image.convert("RGB")), cv2.COLOR_RGB2BGR)


def append_label(writer, handle, shared):
    stamp = time.monotonic_ns()
    with shared.lock:
        row = [stamp, shared.state, shared.water_on, shared.suction_on]
    writer.writerow(row)
    handle.flush()


def console_key():
    """终端里按 q 也能退出。窗口焦点不在控制台时，由 OpenCV waitKey 接收。"""
    if not msvcrt.kbhit():
        return ""
    key = msvcrt.getwch()
    return key.lower()


def list_audio():
    import sounddevice as sd

    print(f"{'idx':>4}  {'in':>3}  {'sr':>8}  name")
    for index, info in enumerate(sd.query_devices()):
        if int(info["max_input_channels"]) < 1:
            continue
        print(f"{index:4d}  {int(info['max_input_channels']):3d}  {float(info['default_samplerate']):8.0f}  {info['name']}")


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ft_ip", default="192.168.50.25")
    parser.add_argument("--ft_port", type=int, default=5152)
    parser.add_argument("--mock_ft", action="store_true")
    parser.add_argument("--list_audio", action="store_true")
    parser.add_argument("--audio_device", default="1")
    parser.add_argument("--duration", type=float, default=0.0, help="录制秒数，0 表示直到按 q")
    parser.add_argument("--out", type=Path, default=ROOT / "data" / "real_pilot")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    if args.list_audio:
        list_audio()
        return 0

    device = int(args.audio_device) if str(args.audio_device).isdigit() else args.audio_device
    session = "session_" + datetime.now().strftime("%Y%m%d_%H%M%S")
    out = args.out / session
    out.mkdir(parents=True, exist_ok=True)
    shared = Shared()
    sensor = MockForceSensor() if args.mock_ft else KunweiForceSensor(ip=args.ft_ip, port=args.ft_port)
    frame_queue = queue.Queue(maxsize=90)
    meta_audio = {}
    threads = []
    force_handle = force_writer = None
    label_handle = label_writer = None
    t0_ns = None
    bias = np.zeros(6)
    bias_count = 0
    try:
        sensor.start()
        bias, bias_count = collect_bias(sensor, 1.0)
        force_handle, force_writer = open_csv(
            out / "force_stream.csv",
            ["t_mono_ns", "fx", "fy", "fz", "tx", "ty", "tz"],
        )
        label_handle, label_writer = open_csv(
            out / "labels_events.csv",
            ["t_mono_ns", "state", "water_on", "suction_on"],
        )
        t0_ns = time.monotonic_ns()
        append_label(label_writer, label_handle, shared)
        threads = [
            threading.Thread(target=force_loop, args=(sensor, shared, force_writer, force_handle), daemon=True),
            threading.Thread(target=camera_loop, args=(shared, frame_queue), daemon=True),
            threading.Thread(
                target=vision_writer,
                args=(
                    shared,
                    frame_queue,
                    out / "color.mp4",
                    out / "preview_hud.mp4",
                    out / "depth_frames.npz",
                    out / "vision_index.csv",
                    bias,
                    t0_ns,
                ),
                daemon=False,
            ),
            threading.Thread(
                target=audio_loop,
                args=(shared, device, out / "audio.wav", out / "audio_chunks.csv", meta_audio),
                daemon=True,
            ),
        ]
        for thread in threads:
            thread.start()
        deadline = time.monotonic() + args.duration if args.duration > 0 else None
        print(f"开始录制 {out}。预览窗口或终端按 q 退出。", flush=True)
        shown = False
        while not shared.stop.is_set():
            if deadline is not None and time.monotonic() >= deadline:
                break
            with shared.lock:
                frame = None if shared.latest_bgr is None else shared.latest_bgr.copy()
                stamp = shared.latest_stamp
                camera_error = shared.camera_error
            if camera_error:
                break
            typed = console_key()
            if frame is None:
                if typed == "q":
                    break
                time.sleep(0.02)
                continue
            hud = draw_hud(frame, shared, bias, t0_ns, stamp)
            cv2.imshow("Pilot Recorder", hud)
            key = cv2.waitKey(1) & 0xFF
            shown = True
            if typed:
                key = ord(typed)
            changed = False
            with shared.lock:
                if key in (ord("0"), ord("1"), ord("2"), ord("3")):
                    shared.state = int(chr(key))
                    changed = True
                elif key in (ord("w"), ord("W")):
                    shared.water_on = 1 - shared.water_on
                    changed = True
                elif key in (ord("s"), ord("S")):
                    shared.suction_on = 1 - shared.suction_on
                    changed = True
            if changed:
                append_label(label_writer, label_handle, shared)
            if key in (ord("q"), ord("Q"), 27):
                break
        if not shown and shared.camera_error:
            print("预览窗口没有打开：相机在出第一帧之前失败。", flush=True)
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，正在封装 color.mp4、preview_hud.mp4 并释放力传感器。", flush=True)
    finally:
        shared.stop.set()
        for thread in threads:
            thread.join(timeout=30.0)
        if sensor is not None:
            sensor.stop()
        if force_handle is not None:
            force_handle.close()
        if label_handle is not None:
            label_handle.close()
        cv2.destroyAllWindows()
        with shared.lock:
            counts = {
                "force_rows": shared.n_force,
                "color_frames": shared.n_color,
                "depth_frames": shared.n_depth,
                "audio_chunks": shared.n_audio,
                "audio_samples": shared.n_audio_samples,
                "dropped_vision": shared.dropped_vision,
            }
            err = shared.camera_error or shared.audio_error or (None if shared.error is None else str(shared.error))
        meta = {
            "session": session,
            "created_local": datetime.now().isoformat(timespec="seconds"),
            "clock": "time.monotonic_ns",
            "t0_mono_ns": t0_ns,
            "window_s": 0.4,
            "hop_s": 0.04,
            "ft": {
                "mock": bool(args.mock_ft),
                "ip": args.ft_ip,
                "port": args.ft_port,
                "sample_hz": 125,
                "bias": [float(v) for v in bias],
                "bias_samples": bias_count,
                "bias_window_s": 1.0,
                "units": "device",
            },
            "camera": {
                "width": int(shared.color_size[0]),
                "height": int(shared.color_size[1]),
                "fps": shared.fps,
                "streams": ["color", "depth"],
                "color_mp4": "raw",
                "preview_mp4": "preview_hud.mp4",
            },
            "audio": meta_audio,
            "counts": counts,
            "error": err,
        }
        (out / "meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")
        print(json.dumps({"session": str(out), **counts, "error": err}, ensure_ascii=False))
    if err or counts["force_rows"] < 1 or counts["color_frames"] < 1 or counts["depth_frames"] < 1 or counts["audio_samples"] < 1:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
