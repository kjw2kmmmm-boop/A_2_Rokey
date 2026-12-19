#!/usr/bin/env python3
"""
4대 CCTV 실시간 YOLO 검출 + IBC 상단 밸브 오탐 제외 필터/표시 토글 + North_1~4 / South_1~4 Gray/Yellow 분사 토글 GUI.
실행: ~/yolo_env/bin/python /home/rokey/A2_Rokey_PLEASE/tools/yolo_cctv_gui.py
"""
import argparse
from datetime import datetime
import os
from pathlib import Path
import queue
import socket
import subprocess
import threading
import time
from typing import Dict, List, Optional

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = REPO_ROOT / "isaac_sim" / "scripts"
SHM_DIR = Path("/dev/shm/yolo_cctv_gui")
WEIGHTS = REPO_ROOT / "runs_gray_yellow" / "train_960_m_v1" / "weights" / "best.pt"
OUT_DIR = Path.home() / "yolo_jet_eval_results"
ISAAC_HOST = ("127.0.0.1", 8226)

CAMERAS = [
    ("CCTV_NW", "/cctv/nw/image_raw"),
    ("CCTV_NE", "/cctv/ne/image_raw"),
    ("CCTV_SW", "/cctv/sw/image_raw"),
    ("CCTV_SE", "/cctv/se/image_raw"),
]
TANKS = ["North_1", "North_2", "North_3", "North_4", "South_1", "South_2", "South_3", "South_4"]
PALETTE = [(200, 200, 200), (0, 215, 255), (80, 230, 80)]

# demo_final.usda 640x360 기준 8개 IBC 상단 밸브만(0.30x0.30m, z=1.05~1.32m) 3D->2D 투영 박스 (~1/16 면적)
IBC_TOP_BOXES_640X360: Dict[str, List[tuple]] = {
    "CCTV_NW": [
        ("North_1", (211, 156, 250, 197)), ("North_2", (166, 95, 198, 126)),
        ("North_3", (136, 54, 164, 79)), ("North_4", (115, 25, 139, 46)),
        ("South_1", (472, 51, 502, 76)), ("South_2", (405, 23, 428, 44)),
        ("South_3", (354, 2, 373, 20)),
    ],
    "CCTV_NE": [
        ("North_1", (508, 16, 531, 35)), ("North_2", (486, 41, 512, 65)),
        ("North_3", (457, 76, 487, 105)), ("North_4", (414, 127, 450, 164)),
        ("South_2", (285, 0, 302, 12)), ("South_3", (236, 14, 257, 33)),
        ("South_4", (170, 38, 197, 61)),
    ],
    "CCTV_SW": [
        ("North_1", (137, 51, 167, 76)), ("North_2", (211, 23, 234, 44)),
        ("North_3", (266, 2, 285, 20)), ("South_1", (389, 156, 428, 197)),
        ("South_2", (441, 95, 473, 126)), ("South_3", (475, 54, 503, 79)),
        ("South_4", (500, 25, 524, 46)),
    ],
    "CCTV_SE": [
        ("North_2", (337, 0, 354, 12)), ("North_3", (382, 14, 403, 33)),
        ("North_4", (442, 38, 469, 61)), ("South_1", (108, 16, 131, 35)),
        ("South_2", (127, 41, 153, 65)), ("South_3", (152, 76, 182, 105)),
        ("South_4", (189, 127, 225, 164)),
    ],
}

ISAAC_PREAMBLE = (
    "import sys, importlib\n"
    f"sys.path.insert(0, {str(SCRIPTS_DIR)!r})\n"
    "import verify_jet_spill_sim as v\n"
    "if not hasattr(v, 'toggle_tank'):\n"
    "    sys.modules.pop('verify_jet_spill_sim', None)\n"
    "    importlib.invalidate_caches()\n"
    "    import verify_jet_spill_sim as v\n"
)


def ros_image_to_bgr(msg) -> np.ndarray:
    enc = (msg.encoding or "rgb8").lower()
    channels = 4 if ("rgba" in enc or "bgra" in enc) else (1 if "mono" in enc else 3)
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    row_bytes = msg.step if msg.step > 0 else msg.width * channels
    img = raw.reshape(msg.height, row_bytes)[:, : msg.width * channels]
    if channels == 1:
        return cv2.cvtColor(img.reshape(msg.height, msg.width), cv2.COLOR_GRAY2BGR)
    img = img.reshape(msg.height, msg.width, channels)
    if enc.startswith("rgb"):
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR if channels == 4 else cv2.COLOR_RGB2BGR)
    if enc.startswith("bgr"):
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR) if channels == 4 else img.copy()
    return img[:, :, :3].copy()


def run_ros_relay(domain_id: int) -> None:
    """시스템 Python(/usr/bin/python3)에서 4대 CCTV 토픽을 받아 /dev/shm 에 최신 프레임 저장."""
    os.environ["ROS_DOMAIN_ID"] = str(domain_id)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    SHM_DIR.mkdir(parents=True, exist_ok=True)
    last_write = {c: 0.0 for c, _ in CAMERAS}

    class RelayNode(Node):
        def __init__(self) -> None:
            super().__init__("yolo_cctv_gui_relay")
            for cam_name, topic in CAMERAS:
                self.create_subscription(
                    Image, topic, lambda msg, c=cam_name: self._on_img(c, msg), qos_profile_sensor_data
                )

        def _on_img(self, cam_name: str, msg: Image) -> None:
            now = time.monotonic()
            if now - last_write[cam_name] < 0.08:
                return
            last_write[cam_name] = now
            bgr = ros_image_to_bgr(msg)
            tmp = SHM_DIR / f".{cam_name}.tmp.jpg"
            dst = SHM_DIR / f"{cam_name}.jpg"
            cv2.imwrite(str(tmp), bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
            os.replace(tmp, dst)

    rclpy.init()
    node = RelayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def detect_isaac_domain() -> int:
    try:
        out = subprocess.check_output(["pgrep", "-f", "isaacsim.exp.full.kit"], text=True).strip().splitlines()
        if out:
            env = Path(f"/proc/{out[0]}/environ").read_bytes().split(b"\0")
            for entry in env:
                if entry.startswith(b"ROS_DOMAIN_ID="):
                    return int(entry.split(b"=", 1)[1].decode())
    except Exception:
        pass
    return 0


def send_isaac_code(code: str) -> bool:
    try:
        with socket.create_connection(ISAAC_HOST, timeout=2.5) as s:
            s.sendall(code.encode("utf-8"))
            s.shutdown(socket.SHUT_WR)
        return True
    except OSError:
        return False


def scaled_exclusion_boxes(cam_name: str, w: int, h: int) -> List[tuple]:
    sx, sy = w / 640.0, h / 360.0
    return [
        (tname, (int(x1 * sx), int(y1 * sy), int(x2 * sx), int(y2 * sy)))
        for tname, (x1, y1, x2, y2) in IBC_TOP_BOXES_640X360.get(cam_name, [])
    ]


def is_in_exclusion(x1: int, y1: int, x2: int, y2: int, boxes: List[tuple]) -> bool:
    cx, cy = (x1 + x2) * 0.5, (y1 + y2) * 0.5
    return any(ex1 <= cx <= ex2 and ey1 <= cy <= ey2 for _, (ex1, ey1, ex2, ey2) in boxes)


def draw_result(
    bgr: np.ndarray,
    cam_name: str,
    res,
    names: Dict[int, str],
    yolo_on: bool,
    filter_top: bool,
    show_excl: bool,
) -> tuple:
    vis = bgr.copy()
    h, w = vis.shape[:2]
    excl_boxes = scaled_exclusion_boxes(cam_name, w, h)
    dets = []
    filtered_cnt = 0

    if show_excl and excl_boxes:
        overlay_ex = vis.copy()
        for tname, (ex1, ey1, ex2, ey2) in excl_boxes:
            cv2.rectangle(overlay_ex, (ex1, ey1), (ex2, ey2), (180, 40, 180), -1)
        vis = cv2.addWeighted(overlay_ex, 0.22, vis, 0.78, 0.0)
        for tname, (ex1, ey1, ex2, ey2) in excl_boxes:
            cv2.rectangle(vis, (ex1, ey1), (ex2, ey2), (235, 90, 235), 1)
            cv2.putText(vis, f"EXCL:{tname}", (ex1 + 2, min(h - 4, ey1 + 12)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.34, (255, 190, 255), 1)

    if yolo_on and res is not None and res.boxes is not None and len(res.boxes) > 0:
        keep_indices = []
        for idx in range(len(res.boxes)):
            x1, y1, x2, y2 = [int(round(v)) for v in res.boxes.xyxy[idx].cpu().tolist()]
            if filter_top and is_in_exclusion(x1, y1, x2, y2, excl_boxes):
                filtered_cnt += 1
                continue
            keep_indices.append(idx)

        if res.masks is not None and res.masks.data is not None and keep_indices:
            mask_arr = res.masks.data.cpu().numpy()
            overlay = vis.copy()
            for idx in keep_indices:
                m = mask_arr[idx]
                cls_id = int(res.boxes.cls[idx].item())
                color = PALETTE[cls_id % len(PALETTE)]
                if m.shape[:2] != (h, w):
                    m = cv2.resize(m, (w, h), interpolation=cv2.INTER_LINEAR)
                overlay[m > 0.5] = color
            vis = cv2.addWeighted(overlay, 0.35, vis, 0.65, 0.0)

        for idx in keep_indices:
            x1, y1, x2, y2 = [int(round(v)) for v in res.boxes.xyxy[idx].cpu().tolist()]
            conf = float(res.boxes.conf[idx].item())
            cls_id = int(res.boxes.cls[idx].item())
            label = f"{names.get(cls_id, cls_id)} {conf:.2f}"
            color = PALETTE[cls_id % len(PALETTE)]
            cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
            (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 2)
            ty1 = max(0, y1 - th - 8)
            cv2.rectangle(vis, (x1, ty1), (x1 + tw + 8, ty1 + th + 6), color, -1)
            cv2.putText(vis, label, (x1 + 4, ty1 + th + 2), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (15, 15, 15), 2)
            dets.append((names.get(cls_id, str(cls_id)), conf))

    max_c = max((c for _, c in dets), default=0.0)
    bg = (35, 160, 45) if dets else (60, 60, 60)
    cv2.rectangle(vis, (8, 8), (390, 38), bg, -1)
    cv2.putText(
        vis,
        f"{cam_name} | Det: {len(dets)} (Excl:{filtered_cnt}) | Max: {max_c:.2f}",
        (14, 29),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (255, 255, 255),
        2,
    )
    return vis, dets


class YoloCctvGui:
    def __init__(self, domain_id: int) -> None:
        import tkinter as tk
        from PIL import Image, ImageTk
        from ultralytics import YOLO

        self.tk, self.PIL_Image, self.PIL_ImageTk = tk, Image, ImageTk
        self.domain_id = domain_id
        self.model = YOLO(str(WEIGHTS))
        self.names = dict(self.model.names)

        SHM_DIR.mkdir(parents=True, exist_ok=True)
        for old_img in SHM_DIR.glob("*.jpg"):
            old_img.unlink(missing_ok=True)
        cmd = (
            f"source /opt/ros/jazzy/setup.bash && "
            f"/usr/bin/python3 {Path(__file__).resolve()} --ros-relay --domain {domain_id}"
        )
        self.relay_proc = subprocess.Popen(["bash", "-c", cmd])

        self.running = True
        self.isaac_queue: queue.Queue = queue.Queue()
        threading.Thread(target=self._isaac_worker, daemon=True).start()
        self._enqueue_isaac(ISAAC_PREAMBLE + "v.get_manager().stop_all()\n", "초기 연결 준비")

        self.root = tk.Tk()
        self.root.title(f"4-CCTV YOLO Verifier & Spill Control (ROS_DOMAIN_ID={domain_id})")
        self.root.configure(bg="#1e1e1e")

        self.yolo_enabled = tk.BooleanVar(value=True)
        self.filter_top_var = tk.BooleanVar(value=True)
        self.show_excl_var = tk.BooleanVar(value=True)
        self.conf_var = tk.DoubleVar(value=0.25)
        self.tank_state: Dict[str, Optional[str]] = {t: None for t in TANKS}
        self.tank_buttons: Dict[str, Dict[str, tk.Button]] = {}
        self.latest_grid: Optional[np.ndarray] = None
        self.lock = threading.Lock()

        self._build_ui()
        threading.Thread(target=self._inference_loop, daemon=True).start()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._ui_tick()

    def _build_ui(self) -> None:
        tk = self.tk
        main_frame = tk.Frame(self.root, bg="#1e1e1e")
        main_frame.pack(fill=tk.BOTH, expand=True, padx=8, pady=8)

        self.video_label = tk.Label(
            main_frame, bg="#111111", text="CCTV 영상 수신 대기 중...", fg="#cccccc", font=("Sans", 14)
        )
        self.video_label.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        ctrl = tk.Frame(main_frame, bg="#262626", width=320, padx=10, pady=10)
        ctrl.pack(side=tk.RIGHT, fill=tk.Y, padx=(8, 0))
        ctrl.pack_propagate(False)

        tk.Label(ctrl, text="YOLO 검출 및 예외처리", bg="#262626", fg="#ffffff", font=("Sans", 12, "bold")).pack(
            anchor="w"
        )
        tk.Checkbutton(
            ctrl, text="YOLO 실시간 추론 (best.pt)", variable=self.yolo_enabled,
            bg="#262626", fg="#e0e0e0", selectcolor="#3a3a3a", activebackground="#262626", font=("Sans", 10)
        ).pack(anchor="w", pady=(4, 1))
        tk.Checkbutton(
            ctrl, text="IBC 상단 밸브 오탐 제외 필터", variable=self.filter_top_var,
            bg="#262626", fg="#f0c8ff", selectcolor="#3a3a3a", activebackground="#262626", font=("Sans", 10)
        ).pack(anchor="w", pady=1)
        tk.Checkbutton(
            ctrl, text="제외 영역(보라색 박스) 화면 표시", variable=self.show_excl_var,
            bg="#262626", fg="#f0c8ff", selectcolor="#3a3a3a", activebackground="#262626", font=("Sans", 10)
        ).pack(anchor="w", pady=(1, 4))

        conf_row = tk.Frame(ctrl, bg="#262626")
        conf_row.pack(fill=tk.X, pady=(0, 6))
        tk.Label(conf_row, text="Conf:", bg="#262626", fg="#cccccc").pack(side=tk.LEFT)
        tk.Scale(
            conf_row, from_=0.10, to=0.90, resolution=0.05, orient=tk.HORIZONTAL,
            variable=self.conf_var, bg="#262626", fg="#ffffff", highlightthickness=0, troughcolor="#444444"
        ).pack(side=tk.LEFT, fill=tk.X, expand=True)

        tk.Frame(ctrl, height=2, bg="#3c3c3c").pack(fill=tk.X, pady=6)
        tk.Label(ctrl, text="IBC 밸브 수평 분사 토글", bg="#262626", fg="#ffffff",
                 font=("Sans", 12, "bold")).pack(anchor="w", pady=(0, 4))

        for tank in TANKS:
            row = tk.Frame(ctrl, bg="#262626")
            row.pack(fill=tk.X, pady=2)
            tk.Label(row, text=tank, width=9, anchor="w", bg="#262626", fg="#e8e8e8",
                     font=("Sans", 10, "bold")).pack(side=tk.LEFT)
            b_gray = tk.Button(
                row, text="Gray OFF", width=10, bg="#404040", fg="#e0e0e0",
                command=lambda t=tank: self._toggle(t, "gray")
            )
            b_gray.pack(side=tk.LEFT, padx=3)
            b_yel = tk.Button(
                row, text="Yellow OFF", width=10, bg="#404040", fg="#e0e0e0",
                command=lambda t=tank: self._toggle(t, "yellow")
            )
            b_yel.pack(side=tk.LEFT, padx=3)
            self.tank_buttons[tank] = {"gray": b_gray, "yellow": b_yel}

        tk.Frame(ctrl, height=2, bg="#3c3c3c").pack(fill=tk.X, pady=8)
        tk.Button(
            ctrl, text="전체 분사 끄기 (Clear All)", bg="#a83232", fg="#ffffff",
            font=("Sans", 10, "bold"), command=self._stop_all
        ).pack(fill=tk.X, pady=3)
        tk.Button(
            ctrl, text="Isaac 재연결 / CCTV 켜기", bg="#4e5d6c", fg="#ffffff",
            font=("Sans", 10, "bold"), command=self._reconnect_isaac
        ).pack(fill=tk.X, pady=3)
        tk.Button(
            ctrl, text="현재 4분할 스냅샷 저장", bg="#2d6aa3", fg="#ffffff",
            font=("Sans", 10, "bold"), command=self._save_snapshot
        ).pack(fill=tk.X, pady=3)

        self.status_lbl = tk.Label(ctrl, text="대기 중", bg="#262626", fg="#9ad69a",
                                   font=("Sans", 9), justify=tk.LEFT, wraplength=295)
        self.status_lbl.pack(anchor="w", pady=(8, 0))

    def _enqueue_isaac(self, code: str, label: str) -> None:
        self.isaac_queue.put((code, label))

    def _isaac_worker(self) -> None:
        while self.running:
            try:
                code, label = self.isaac_queue.get(timeout=0.2)
            except queue.Empty:
                continue
            ok = send_isaac_code(code)
            msg = label if ok else f"{label} (Isaac 연결 실패 — 8226 확인)"
            if hasattr(self, "root"):
                self.root.after(0, lambda m=msg: self.status_lbl.config(text=m))

    def _reconnect_isaac(self) -> None:
        for t in TANKS:
            self.tank_state[t] = None
        self._refresh_buttons()
        for old_img in SHM_DIR.glob("*.jpg"):
            old_img.unlink(missing_ok=True)
        self._enqueue_isaac(ISAAC_PREAMBLE + "v.stop_all()\n", "Isaac 재연결 및 CCTV/Play 시작")

    def _toggle(self, tank: str, color: str) -> None:
        cur = self.tank_state[tank]
        enable = cur != color
        self.tank_state[tank] = color if enable else None
        self._refresh_buttons()

        code = ISAAC_PREAMBLE + f"v.toggle_tank({tank!r}, {color!r}, {enable!r}, auto_stop_sec=18.0)\n"
        self._enqueue_isaac(code, f"{tank}: {color.upper()} ON" if enable else f"{tank}: OFF")

    def _stop_all(self) -> None:
        for t in TANKS:
            self.tank_state[t] = None
        self._refresh_buttons()
        self._enqueue_isaac(ISAAC_PREAMBLE + "v.stop_all()\n", "전체 오염물 정지/제거 완료")

    def _refresh_buttons(self) -> None:
        for tank, btns in self.tank_buttons.items():
            st = self.tank_state[tank]
            if st == "gray":
                btns["gray"].config(text="Gray ON", bg="#8c9298", fg="#111111")
            else:
                btns["gray"].config(text="Gray OFF", bg="#404040", fg="#e0e0e0")
            if st == "yellow":
                btns["yellow"].config(text="Yellow ON", bg="#e0a810", fg="#111111")
            else:
                btns["yellow"].config(text="Yellow OFF", bg="#404040", fg="#e0e0e0")

    def _save_snapshot(self) -> None:
        with self.lock:
            grid = None if self.latest_grid is None else self.latest_grid.copy()
        if grid is None:
            self.status_lbl.config(text="저장할 CCTV 영상이 아직 없습니다.")
            return
        OUT_DIR.mkdir(parents=True, exist_ok=True)
        path = OUT_DIR / f"gui_snap_{datetime.now().strftime('%Y%m%d_%H%M%S')}.jpg"
        cv2.imwrite(str(path), grid)
        self.status_lbl.config(text=f"스냅샷 저장: {path}")

    def _inference_loop(self) -> None:
        while self.running:
            frames = {}
            for cam_name, _ in CAMERAS:
                p = SHM_DIR / f"{cam_name}.jpg"
                if p.is_file():
                    img = cv2.imread(str(p), cv2.IMREAD_COLOR)
                    if img is not None:
                        frames[cam_name] = img
            if len(frames) < 4:
                time.sleep(0.1)
                continue

            ordered = [frames[c] for c, _ in CAMERAS]
            yolo_on = self.yolo_enabled.get()
            filter_top = self.filter_top_var.get()
            show_excl = self.show_excl_var.get()
            conf = float(self.conf_var.get())
            results = (
                self.model.predict(source=ordered, imgsz=960, conf=conf, retina_masks=True, verbose=False)
                if yolo_on
                else [None] * 4
            )
            vis_tiles = []
            for (cam_name, _), img, res in zip(CAMERAS, ordered, results):
                vis, _ = draw_result(img, cam_name, res, self.names, yolo_on, filter_top, show_excl)
                vis_tiles.append(cv2.resize(vis, (560, 315)))
            grid = np.vstack([np.hstack(vis_tiles[:2]), np.hstack(vis_tiles[2:])])
            with self.lock:
                self.latest_grid = grid
            time.sleep(0.05)

    def _ui_tick(self) -> None:
        with self.lock:
            grid = None if self.latest_grid is None else self.latest_grid.copy()
        if grid is not None:
            rgb = cv2.cvtColor(grid, cv2.COLOR_BGR2RGB)
            im = self.PIL_Image.fromarray(rgb)
            imgtk = self.PIL_ImageTk.PhotoImage(image=im)
            self.video_label.imgtk = imgtk
            self.video_label.config(image=imgtk, text="")
        if self.running:
            self.root.after(80, self._ui_tick)

    def _on_close(self) -> None:
        self.running = False
        if self.relay_proc and self.relay_proc.poll() is None:
            self.relay_proc.terminate()
        self.root.destroy()

    def run(self) -> None:
        self.root.mainloop()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--ros-relay", action="store_true")
    parser.add_argument("--domain", type=int, default=None)
    args = parser.parse_args()

    domain = args.domain if args.domain is not None else detect_isaac_domain()
    if args.ros_relay:
        run_ros_relay(domain)
    else:
        YoloCctvGui(domain).run()


if __name__ == "__main__":
    main()
