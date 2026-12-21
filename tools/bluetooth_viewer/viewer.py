"""蓝牙循线帧查看器。

用 Tkinter 显示控制侧的二值图和逐行边界，接收线程把每个有效帧先写入
``.scframe``，界面只负责显示最新帧。运行 ``python viewer.py --demo`` 可在
没有硬件和串口的情况下检查界面及回放功能。
"""

from __future__ import annotations

import argparse
import math
import queue
import threading
import time
import zlib
from pathlib import Path
from typing import Optional

try:  # 作为包运行
    from .protocol import (CRC, HEADER, MAGIC, ROW, VALUES, VERSION, Frame,
                           FrameStreamParser, decode_packet)
    from .recording import RecordingReader, RecordingWriter
except ImportError:  # 直接运行 viewer.py
    from protocol import (CRC, HEADER, MAGIC, ROW, VALUES, VERSION, Frame,
                          FrameStreamParser, decode_packet)
    from recording import RecordingReader, RecordingWriter

try:
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk
except ImportError:  # pragma: no cover - bundled Python normally includes Tk
    tk = None


ROOT = Path(__file__).resolve().parent
RECORDINGS = ROOT / "recordings"


def _new_recording_path(directory: Path = RECORDINGS) -> Path:
    """Return a unique path without replacing a previous drive recording."""
    directory.mkdir(parents=True, exist_ok=True)
    stem = time.strftime("run-%Y%m%d-%H%M%S")
    candidate = directory / (stem + ".scframe")
    serial = 1
    while candidate.exists():
        candidate = directory / f"{stem}-{serial:02d}.scframe"
        serial += 1
    return candidate


def _demo_packet(sequence: int) -> bytes:
    """Build one legal SCF1 frame for ``--demo`` (no firmware dependency)."""
    width, height = 94, 120
    center = int(width / 2 + 13 * math.sin(sequence / 13.0))
    image = bytearray(width * height)
    rows = bytearray()
    for row in range(height):
        bend = int((row - height / 2) * 0.10)
        left = max(0, center - 30 + bend)
        right = min(width - 1, center + 30 + bend)
        for col in range(left + 1, right):
            image[row * width + col] = 255
        mid = (left + right) // 2
        rows.extend(ROW.pack(left, right, mid, 3))

    packed = bytearray((len(image) + 7) // 8)
    for index, value in enumerate(image):
        if value:
            packed[index >> 3] |= 0x80 >> (index & 7)
    deviation = int((center - width // 2) * 10)
    values = VALUES.pack(deviation, deviation, 0, 500 - deviation // 2,
                         deviation // 2, 300 - abs(deviation) // 3,
                         300 + abs(deviation) // 3, height - 17, len(packed))
    payload = values + bytes(packed) + bytes(rows)
    header = HEADER.pack(MAGIC, VERSION, HEADER.size, len(payload), sequence,
                         sequence * 100, width, height, 0, 0, 16)
    body = header + payload
    return body + CRC.pack(zlib.crc32(body) & 0xFFFFFFFF)


class _Receiver(threading.Thread):
    """Serial reader and durable recorder; it never touches Tk objects."""

    def __init__(self, port: str, baud: int, output: Path, session_id: int,
                 events: "queue.Queue[tuple]", stop: threading.Event) -> None:
        super().__init__(name="scf1-serial", daemon=True)
        self.port, self.baud, self.output = port, baud, output
        self.session_id = session_id
        self.events, self.stop = events, stop

    def run(self) -> None:
        writer: Optional[RecordingWriter] = None
        serial_port = None
        saved_ok = False
        parser = FrameStreamParser()
        try:
            try:
                import serial  # type: ignore
            except ImportError as exc:
                raise RuntimeError("未安装 pyserial，请运行: python -m pip install -r requirements.txt") from exc
            writer = RecordingWriter(self.output)
            serial_port = serial.Serial(self.port, self.baud, timeout=0.15)
            self.events.put(("status", self.session_id,
                             f"已连接 {self.port}，正在记录 {self.output.name}"))
            while not self.stop.is_set():
                data = serial_port.read(4096)
                if not data:
                    continue
                for frame in parser.feed(data):
                    frame.received_ns = time.time_ns()
                    writer.append(frame, frame.received_ns)
                    self.events.put(("frame", self.session_id, frame, parser.crc_errors,
                                     parser.decode_errors, parser.discarded_bytes))
        except Exception as exc:  # surfaced by the Tk thread
            self.events.put(("error", self.session_id, str(exc)))
        finally:
            if serial_port is not None:
                try:
                    serial_port.close()
                except Exception:
                    pass
            if writer is not None:
                try:
                    writer.close()
                    saved_ok = True
                except Exception as exc:
                    self.events.put(("error", self.session_id, f"关闭录像失败: {exc}"))
            self.events.put(("stopped", self.session_id, str(self.output), saved_ok))


class _DemoReceiver(threading.Thread):
    """Generate the same checked protocol stream as a small offline source."""

    def __init__(self, output: Path, session_id: int,
                 events: "queue.Queue[tuple]",
                 stop: threading.Event) -> None:
        super().__init__(name="scf1-demo", daemon=True)
        self.output, self.events, self.stop = output, events, stop
        self.session_id = session_id

    def run(self) -> None:
        writer: Optional[RecordingWriter] = None
        parser = FrameStreamParser()
        saved_ok = False
        try:
            writer = RecordingWriter(self.output)
            self.events.put(("status", self.session_id,
                             f"演示模式，正在记录 {self.output.name}"))
            sequence = 0
            while not self.stop.wait(0.10):
                sequence += 1
                for frame in parser.feed(_demo_packet(sequence)):
                    frame.received_ns = time.time_ns()
                    writer.append(frame, frame.received_ns)
                    self.events.put(("frame", self.session_id, frame, parser.crc_errors,
                                     parser.decode_errors, parser.discarded_bytes))
        except Exception as exc:
            self.events.put(("error", self.session_id, str(exc)))
        finally:
            if writer is not None:
                try:
                    writer.close()
                    saved_ok = True
                except Exception as exc:
                    self.events.put(("error", self.session_id, f"关闭演示录像失败: {exc}"))
            self.events.put(("stopped", self.session_id, str(self.output), saved_ok))


class ViewerApp:
    """Tk application.  Construction is side-effect free until ``start_*``."""

    def __init__(self, root: "tk.Tk", *, demo: bool = False) -> None:
        self.root = root
        self.demo_requested = demo
        self.events: "queue.Queue[tuple]" = queue.Queue()
        self.stop_event: Optional[threading.Event] = None
        self.worker: Optional[threading.Thread] = None
        self.writer_path: Optional[Path] = None
        self.reader: Optional[RecordingReader] = None
        self.latest: Optional[Frame] = None
        self.live = False
        self.playing = False
        self.play_index = 0
        self._last_display_ns = 0
        self._live_count = 0
        self._last_seq: Optional[int] = None
        self._lost_frames = 0
        self._last_fps_ns = time.monotonic_ns()
        self._fps_frames = 0
        self._fps = 0.0
        self._closing = False
        self._close_requested = False
        self._session_id = 0
        self._session_error: Optional[str] = None
        self._play_token = 0
        self._build()
        self.root.after(30, self._poll_events)
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        if demo:
            self.root.after(100, self.start_demo)

    def _build(self) -> None:
        self.root.title("循线控制帧查看器")
        self.root.geometry("1100x740")
        self.root.minsize(850, 560)

        top = ttk.Frame(self.root, padding=6)
        top.pack(fill="x")
        ttk.Label(top, text="串口").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(top, textvariable=self.port_var, width=15)
        self.port_box.pack(side="left", padx=(4, 8))
        ttk.Button(top, text="刷新", command=self.refresh_ports).pack(side="left")
        ttk.Label(top, text="波特率").pack(side="left", padx=(14, 3))
        self.baud_var = tk.StringVar(value="115200")
        ttk.Combobox(top, textvariable=self.baud_var,
                     values=("115200", "230400", "460800", "921600"),
                     width=9).pack(side="left")
        self.connect_button = ttk.Button(top, text="连接并记录", command=self.start_serial)
        self.connect_button.pack(side="left", padx=8)
        ttk.Button(top, text="结束并回放", command=self.stop_live).pack(side="left")
        ttk.Button(top, text="离线演示", command=self.start_demo).pack(side="left", padx=5)
        self.status_var = tk.StringVar(value="未连接")

        output_row = ttk.Frame(self.root, padding=(8, 0, 8, 6))
        output_row.pack(fill="x")
        ttk.Label(output_row, text="录像文件").pack(side="left")
        self.output_var = tk.StringVar()
        ttk.Entry(output_row, textvariable=self.output_var).pack(side="left", fill="x", expand=True, padx=6)
        ttk.Button(output_row, text="选择…", command=self.choose_output).pack(side="left")
        ttk.Button(output_row, text="打开录像", command=self.open_recording).pack(side="left", padx=5)
        ttk.Button(output_row, text="导出 CSV", command=self.export_csv).pack(side="left")
        ttk.Label(self.root, textvariable=self.status_var, anchor="w", wraplength=1050,
                  padding=(8, 0, 8, 5)).pack(fill="x")

        body = ttk.Frame(self.root, padding=(6, 0, 6, 4))
        body.pack(fill="both", expand=True)
        image_frame = ttk.LabelFrame(body, text="处理图像（边界 / 中线）")
        image_frame.pack(side="left", fill="both", expand=True)
        self.canvas = tk.Canvas(image_frame, background="#202020", highlightthickness=0,
                                width=500, height=600)
        self.canvas.pack(fill="both", expand=True, padx=5, pady=5)
        self.image_item = self.canvas.create_image(5, 5, anchor="nw")

        side = ttk.Frame(body, width=340)
        side.pack(side="right", fill="y", padx=(10, 0))
        self.info_var = tk.StringVar(value="等待帧")
        ttk.Label(side, textvariable=self.info_var, justify="left", anchor="nw", wraplength=340,
                  font=("Consolas", 11)).pack(fill="x", pady=(4, 8))
        ttk.Label(side, text="录像帧").pack(anchor="w")
        self.frame_scale = tk.Scale(side, from_=0, to=0, orient="horizontal",
                                    resolution=1, showvalue=True, command=self.seek)
        self.frame_scale.pack(fill="x")
        controls = ttk.Frame(side)
        controls.pack(fill="x", pady=4)
        ttk.Button(controls, text="上一帧", command=self.previous_frame).pack(side="left")
        self.play_button = ttk.Button(controls, text="播放", command=self.toggle_play)
        self.play_button.pack(side="left", padx=4)
        ttk.Button(controls, text="下一帧", command=self.next_frame).pack(side="left")
        ttk.Button(controls, text="回到实时", command=self.return_live).pack(side="left", padx=4)
        ttk.Label(side, text="播放速度").pack(anchor="w", pady=(14, 2))
        self.speed_var = tk.StringVar(value="1.0x")
        ttk.Combobox(side, textvariable=self.speed_var,
                     values=("0.25x", "0.5x", "1.0x", "2.0x", "4.0x"),
                     state="readonly", width=8).pack(anchor="w")
        ttk.Label(side, text="叠加颜色：绿=实测边界  红/蓝=补线  黄=控制中线",
                  wraplength=320, justify="left").pack(anchor="w", pady=(12, 0))

        self.refresh_ports()

    def refresh_ports(self) -> None:
        try:
            from serial.tools import list_ports  # type: ignore
            ports = [p.device for p in list_ports.comports()]
        except ImportError:
            ports = []
            self.status_var.set("未安装 pyserial（演示/回放仍可用）")
        self.port_box["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def _record_path(self) -> Path:
        selected = self.output_var.get().strip()
        if not selected:
            return _new_recording_path()
        path = Path(selected).expanduser()
        if path.suffix.lower() != ".scframe":
            path = path.with_suffix(".scframe")
        path = path.resolve()
        return _new_recording_path(path.parent) if path.exists() else path

    def choose_output(self) -> None:
        path = filedialog.asksaveasfilename(title="选择新的录像文件",
                                            defaultextension=".scframe",
                                            initialdir=str(RECORDINGS),
                                            filetypes=(("循线帧录像", "*.scframe"),))
        if path:
            self.output_var.set(path)

    def start_serial(self) -> None:
        if self.worker and self.worker.is_alive():
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showerror("无法连接", "请先刷新并选择蓝牙串口（例如 COM6）。")
            return
        try:
            baud = int(self.baud_var.get())
        except ValueError:
            messagebox.showerror("无法连接", "波特率必须是数字。")
            return
        self._start_worker(_Receiver, port, baud)

    def start_demo(self) -> None:
        if self.worker and self.worker.is_alive():
            return
        self._start_worker(_DemoReceiver)

    def _start_worker(self, worker_type, *args) -> None:
        if self.worker is not None and self.worker.is_alive():
            self.status_var.set("上一段记录仍在收尾，请稍候")
            return
        self._cancel_playback()
        if self.reader is not None:
            self.reader.close()
            self.reader = None
        self._session_id += 1
        self._session_error = None
        self.stop_event = threading.Event()
        try:
            self.writer_path = self._record_path()
            self.writer_path.parent.mkdir(parents=True, exist_ok=True)
        except Exception as exc:
            self.stop_event = None
            messagebox.showerror("无法创建录像", str(exc))
            self.status_var.set("录像路径不可用，未连接")
            return
        self.output_var.set(str(self.writer_path))
        self._live_count = 0
        self._last_seq = None
        self._lost_frames = 0
        self._fps = 0.0
        self._fps_frames = 0
        self._last_fps_ns = time.monotonic_ns()
        self._parser_stats = (0, 0, 0)
        self.latest = None
        self.live = True
        if worker_type is _Receiver:
            self.worker = worker_type(*(args + (self.writer_path, self._session_id,
                                                self.events, self.stop_event)))
        else:
            self.worker = worker_type(self.writer_path, self._session_id,
                                      self.events, self.stop_event)
        self.worker.start()
        self.status_var.set("正在启动…")

    def stop_live(self) -> None:
        self.live = False
        if self.stop_event is not None:
            self.stop_event.set()
            self.status_var.set("正在结束，等待当前帧写入完成…")

    def _poll_events(self) -> None:
        if self._closing:
            return
        last_frame = None
        try:
            while True:
                event = self.events.get_nowait()
                kind = event[0]
                session_id = event[1]
                if session_id != self._session_id:
                    continue
                if kind == "frame":
                    last_frame = event[2]
                    self._live_count += 1
                    crc, decode, discarded = event[3:6]
                    self._update_stats(last_frame)
                    self._parser_stats = (crc, decode, discarded)
                elif kind == "status":
                    self.status_var.set(event[2])
                elif kind == "error":
                    self.live = False
                    self._session_error = event[2]
                    if self.stop_event is not None:
                        self.stop_event.set()
                    self.status_var.set("接收/记录错误: " + event[2])
                    if not self._close_requested:
                        messagebox.showerror("接收/记录错误", event[2])
                elif kind == "stopped":
                    self.live = False
                    self.worker = None
                    self.stop_event = None
                    path = event[2]
                    saved_ok = event[3]
                    if not self._close_requested and saved_ok:
                        loaded = self._load_path(path, last=True)
                        if not loaded:
                            pass
                        elif self._session_error:
                            self.status_var.set(f"异常停止；可回放已写入帧（可能不完整）: {self._session_error}")
                        else:
                            self.status_var.set(f"已保存并载入全部帧: {path}")
                    elif not self._close_requested:
                        self.status_var.set("录像文件未成功创建或关闭；未标记为已保存")
        except queue.Empty:
            pass
        if last_frame is not None:
            self.latest = last_frame
        if last_frame is not None and self.live:
            self._show_frame(last_frame)
        if self._close_requested and not (self.worker and self.worker.is_alive()):
            self._destroy()
            return
        self.root.after(30, self._poll_events)

    def _update_stats(self, frame: Frame) -> None:
        if self._last_seq is not None and frame.sequence > self._last_seq + 1:
            self._lost_frames += frame.sequence - self._last_seq - 1
        self._last_seq = frame.sequence
        self._fps_frames += 1
        now = time.monotonic_ns()
        if now - self._last_fps_ns >= 1_000_000_000:
            self._fps = self._fps_frames * 1e9 / (now - self._last_fps_ns)
            self._fps_frames = 0
            self._last_fps_ns = now

    def _show_frame(self, frame: Frame) -> None:
        w, h = frame.width, frame.height
        pixels = bytearray(w * h * 3)
        for index, value in enumerate(frame.binary):
            at = index * 3
            pixels[at:at + 3] = bytes((value, value, value))
        # 绘制控制侧最终逐行边界及中线；绿色=实测，红/蓝=补线，黄色=中线。
        for row, (left, right, mid, real_flags) in enumerate(frame.rows):
            base = row * w * 3
            def put(col: int, rgb: tuple[int, int, int]) -> None:
                if 0 <= col < w:
                    at = base + col * 3
                    pixels[at:at + 3] = bytes(rgb)
            if left >= 0:
                put(left, (0, 255, 0) if real_flags & 1 else (255, 80, 80))
            if right >= 0:
                put(right, (0, 255, 0) if real_flags & 2 else (80, 150, 255))
            if mid >= 0:
                put(mid, (255, 220, 0))
        ppm = f"P6\n{w} {h}\n255\n".encode() + bytes(pixels)
        photo = tk.PhotoImage(data=ppm, format="PPM", master=self.root)
        self.canvas.update_idletasks()
        available_w = max(1, self.canvas.winfo_width() - 14)
        available_h = max(1, self.canvas.winfo_height() - 14)
        scale = max(1, min(5, int(min(available_w / w, available_h / h))))
        if scale > 1:
            photo = photo.zoom(scale, scale)
        self._photo = photo
        self.canvas.itemconfigure(self.image_item, image=photo)
        self.canvas.coords(self.image_item, max(5, (available_w - photo.width()) // 2 + 5),
                           max(5, (available_h - photo.height()) // 2 + 5))
        self.canvas.configure(scrollregion=(0, 0, available_w + 10, available_h + 10))
        parser_stats = getattr(self, "_parser_stats", (0, 0, 0))
        flags = frame.flags
        status = " / ".join((
            "电机允许" if flags & 1 else "电机关闭",
            "制动" if flags & 2 else "未制动",
            "已停车" if flags & 4 else "行驶中",
            "斑马线直行" if flags & 8 else "非斑马线帧",
            "图像有效" if flags & 16 else "图像无效",
            "差速开" if flags & 32 else "差速关",
        ))
        self.info_var.set(
            f"序号: {frame.sequence}\n时间: {frame.timestamp_ms} ms\n状态: {frame.state_name}\n"
            f"偏差: {frame.deviation:+.1f}  原始: {frame.raw_deviation:+.1f}\n"
            f"偏置: {frame.bias:+.1f}\n舵机 PWM: {frame.servo_pwm}\n"
            f"舵机 PD: {frame.pd_output:+d}\n左轮 PWM: {frame.left_pwm}\n"
            f"右轮 PWM: {frame.right_pwm}\n左右轮差速(L-R): {frame.wheel_diff:+d}\n"
            f"前瞻行: {frame.look_row}\n帧率: {self._fps:.1f}  丢帧: {self._lost_frames}\n"
            f"录像帧数: {self.reader.count if self.reader else self._live_count}\n"
            f"CRC错误: {parser_stats[0]}  解码错误: {parser_stats[1]}\n{status}"
        )

    def open_recording(self) -> None:
        if self.worker and self.worker.is_alive():
            self.stop_live()
            self.status_var.set("正在结束当前记录，完成后请再次打开录像")
            return
        self._cancel_playback()
        path = filedialog.askopenfilename(title="打开 .scframe 录像",
                                          filetypes=(("SCFRAME录像", "*.scframe"), ("所有文件", "*.*")))
        if not path:
            return
        self._load_path(path, last=False)

    def _load_path(self, path: str | Path, *, last: bool) -> bool:
        self._cancel_playback()
        if self.reader:
            self.reader.close()
            self.reader = None
        try:
            self.reader = RecordingReader(path)
            self.live = False
            self.play_index = max(0, self.reader.count - 1) if last else 0
            self.frame_scale.configure(to=max(0, self.reader.count - 1))
            if self.reader.count:
                self.frame_scale.set(self.play_index)
                self._show_frame(self.reader.get(self.play_index))
            self.output_var.set(str(Path(path).resolve()))
            self.status_var.set(f"回放: {Path(path).name}（{self.reader.count} 帧）")
        except Exception as exc:
            if self.reader:
                self.reader.close()
                self.reader = None
            self.status_var.set("打开录像失败: " + str(exc))
            if not self._close_requested:
                messagebox.showerror("打开录像失败", str(exc))
            return False
        return True

    def export_csv(self) -> None:
        if not self.reader:
            messagebox.showinfo("导出 CSV", "请先打开一份录像。")
            return
        path = filedialog.asksaveasfilename(title="导出 CSV", defaultextension=".csv",
                                            filetypes=(("CSV", "*.csv"),))
        if not path:
            return
        try:
            self.reader.export_csv(path)
            self.status_var.set(f"已导出 {Path(path).name}")
        except Exception as exc:
            messagebox.showerror("导出失败", str(exc))

    def seek(self, value: str) -> None:
        if not self.reader or self.live:
            return
        try:
            index = max(0, min(self.reader.count - 1, int(float(value))))
            self.play_index = index
            self._show_frame(self.reader.get(index))
        except Exception as exc:
            self.status_var.set("回放读取失败: " + str(exc))

    def previous_frame(self) -> None:
        if self.reader and self.reader.count:
            self._cancel_playback()
            self.live = False
            self.play_index = max(0, self.play_index - 1)
            self.frame_scale.set(self.play_index)

    def next_frame(self) -> None:
        if self.reader and self.reader.count:
            self._cancel_playback()
            self.live = False
            self.play_index = min(self.reader.count - 1, self.play_index + 1)
            self.frame_scale.set(self.play_index)

    def toggle_play(self) -> None:
        if not self.reader or not self.reader.count:
            return
        if not self.playing and self.play_index >= self.reader.count - 1:
            self.play_index = 0
            self.frame_scale.set(0)
        self.playing = not self.playing
        self.play_button.configure(text="暂停" if self.playing else "播放")
        if self.playing:
            self.live = False
            self._play_token += 1
            self._play_tick(self._play_token)
        else:
            self._cancel_playback()

    def _cancel_playback(self) -> None:
        self.playing = False
        self._play_token += 1
        if hasattr(self, "play_button"):
            self.play_button.configure(text="播放")

    def _play_tick(self, token: int) -> None:
        if token != self._play_token or not self.playing or not self.reader or not self.reader.count:
            return
        if self.play_index >= self.reader.count - 1:
            self.playing = False
            self.play_button.configure(text="播放")
            return
        try:
            current = self.reader.get(self.play_index)
            next_index = self.play_index + 1
            following = self.reader.get(next_index)
            speed = float(self.speed_var.get().rstrip("x"))
            self.play_index = next_index
            self.frame_scale.set(self.play_index)
        except Exception as exc:
            self._cancel_playback()
            self.status_var.set("回放读取失败: " + str(exc))
            return
        delay = int(max(15, min(2000, (following.timestamp_ms - current.timestamp_ms) / max(speed, .05))))
        self.root.after(delay, lambda: self._play_tick(token))

    def return_live(self) -> None:
        self._cancel_playback()
        self.live = bool(self.worker and self.worker.is_alive())
        if self.live and self.latest:
            self._show_frame(self.latest)
        elif not self.live:
            self.status_var.set("当前没有正在接收的会话，可连接串口或继续查看录像")

    def close(self) -> None:
        if self._close_requested:
            return
        self._close_requested = True
        self._cancel_playback()
        self.stop_live()
        self.status_var.set("正在结束接收并保存最后一帧…")
        if not (self.worker and self.worker.is_alive()):
            self._destroy()

    def _destroy(self) -> None:
        self._closing = True
        if self.reader:
            self.reader.close()
            self.reader = None
        self.root.destroy()


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="蓝牙循线控制帧实时查看、记录与回放")
    parser.add_argument("--demo", action="store_true", help="离线演示，不需要串口")
    parser.add_argument("--open", metavar="FILE", help="启动后打开 .scframe 录像")
    args = parser.parse_args(argv)
    if tk is None:
        raise SystemExit("当前 Python 没有 tkinter；请使用带 Tk 的 Python 3 安装。")
    root = tk.Tk()
    app = ViewerApp(root, demo=args.demo)
    if args.open:
        root.after(150, lambda: app._load_path(args.open, last=False))
    root.mainloop()
    return 0
if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
