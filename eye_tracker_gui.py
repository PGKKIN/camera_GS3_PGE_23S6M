"""
Eye Tracker Controller & Camera Test GUI
- Camera: FLIR GS3-PGE-23S6M (Spinnaker PySpin)
- Microcontroller: ESP32 (Serial LED Control on Pin 4, Pin 5)
- GUI: Tkinter + OpenCV + PySpin + PySerial
"""

import sys
import time
import threading
import tkinter as tk
from tkinter import ttk, messagebox
import cv2
import numpy as np
import PySpin
import serial
import serial.tools.list_ports
from PIL import Image, ImageTk

class EyeTrackerApp:
    def __init__(self, root):
        self.root = root
        self.root.title("GS3-PGE-23S6M & ESP32 Dual-Ring Eye Tracker")
        self.root.geometry("1220x820")
        self.root.minsize(1000, 700)

        # State Variables
        self.system = None
        self.cam = None
        self.is_streaming = False
        self.serial_conn = None
        self.stop_thread = False
        
        # Display settings
        self.use_opencv_window = tk.BooleanVar(value=False)
        
        # Thread-safe Frame Buffer
        self.latest_frame = None
        self.frame_lock = threading.Lock()
        
        # FPS Tracker
        self.frame_count = 0
        self.fps_start_time = time.time()
        self.display_fps = 0.0

        # Current Camera Settings
        self.current_width = 1024
        self.current_height = 768
        self.exposure_time_us = 8000.0   # 8.0 ms (bright and safe for 100+ FPS)
        self.gain_val = 18.0             # 18 dB for bright clear visibility
        self.gamma_val = 1.4            # 1.4 for bright shadows and natural contrast

        self.setup_ui()
        self.scan_serial_ports()
        
        # Start Main Thread Render Loop (~60 FPS UI refresh)
        self.root.after(20, self._render_loop)

    def setup_ui(self):
        # Main Layout: Left Control Panel, Right Video Display
        main_paned = ttk.PanedWindow(self.root, orient=tk.HORIZONTAL)
        main_paned.pack(fill=tk.BOTH, expand=True, padx=8, pady=8)

        # Control Panel Frame
        control_frame = ttk.Frame(main_paned, width=400, padding=10)
        main_paned.add(control_frame, weight=0)

        # Display Frame
        display_frame = ttk.Frame(main_paned, padding=10)
        main_paned.add(display_frame, weight=1)

        # ================= 1. ESP32 Serial Controls =================
        esp_group = ttk.LabelFrame(control_frame, text=" 🔌 1. ESP32 LED Controller ", padding=10)
        esp_group.pack(fill=tk.X, pady=5)

        port_row = ttk.Frame(esp_group)
        port_row.pack(fill=tk.X, pady=3)
        ttk.Label(port_row, text="COM Port:").pack(side=tk.LEFT)
        self.port_combo = ttk.Combobox(port_row, width=15, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=5)
        ttk.Button(port_row, text="🔄", width=3, command=self.scan_serial_ports).pack(side=tk.LEFT)

        btn_row = ttk.Frame(esp_group)
        btn_row.pack(fill=tk.X, pady=5)
        self.btn_connect_serial = ttk.Button(btn_row, text="Connect ESP32", command=self.toggle_serial)
        self.btn_connect_serial.pack(fill=tk.X)

        # LED Brightness PWM
        pwm_row = ttk.Frame(esp_group)
        pwm_row.pack(fill=tk.X, pady=5)
        ttk.Label(pwm_row, text="Brightness (PWM 0-255):").pack(anchor=tk.W)
        self.pwm_label = ttk.Label(pwm_row, text="128", width=4)
        self.pwm_scale = ttk.Scale(pwm_row, from_=0, to=255, orient=tk.HORIZONTAL, command=self.on_pwm_change)
        self.pwm_label.pack(side=tk.RIGHT, padx=5)
        self.pwm_scale.pack(fill=tk.X, side=tk.LEFT, expand=True)
        self.pwm_scale.set(128)

        # LED Buttons
        led_btn_row = ttk.Frame(esp_group)
        led_btn_row.pack(fill=tk.X, pady=5)
        ttk.Button(led_btn_row, text="Inner (Pin 4)", command=lambda: self.send_led_cmd("1")).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        ttk.Button(led_btn_row, text="Outer (Pin 5)", command=lambda: self.send_led_cmd("2")).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        ttk.Button(led_btn_row, text="ALL OFF", command=lambda: self.send_led_cmd("0")).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)

        # ================= 2. Camera Controls =================
        cam_group = ttk.LabelFrame(control_frame, text=" 📷 2. GS3-PGE-23S6M Camera ", padding=10)
        cam_group.pack(fill=tk.X, pady=5)

        self.btn_cam_connect = ttk.Button(cam_group, text="Connect Camera", command=self.toggle_camera)
        self.btn_cam_connect.pack(fill=tk.X, pady=3)

        # Resolution Selection
        res_row = ttk.Frame(cam_group)
        res_row.pack(fill=tk.X, pady=5)
        ttk.Label(res_row, text="Resolution:").pack(side=tk.LEFT)
        self.res_combo = ttk.Combobox(res_row, values=["1024 x 768 (~104 FPS)", "800 x 600 (~172 FPS)", "1920 x 1200 (~46 FPS)"], state="readonly")
        self.res_combo.current(0)
        self.res_combo.pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=5)
        self.res_combo.bind("<<ComboboxSelected>>", self.on_res_change)

        # Manual Exposure Slider Frame
        self.manual_frame = ttk.Frame(cam_group)
        self.manual_frame.pack(fill=tk.X, pady=4)

        exp_row = ttk.Frame(self.manual_frame)
        exp_row.pack(fill=tk.X, pady=3)
        ttk.Label(exp_row, text="Exposure (ms):").pack(anchor=tk.W)
        self.exp_label = ttk.Label(exp_row, text="5.0 ms", width=7)
        self.exp_scale = ttk.Scale(exp_row, from_=0.1, to=8.5, orient=tk.HORIZONTAL, command=self.on_exposure_change)
        self.exp_label.pack(side=tk.RIGHT, padx=5)
        self.exp_scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
        self.exp_scale.set(5.0)

        # Manual Gain Slider
        gain_row = ttk.Frame(self.manual_frame)
        gain_row.pack(fill=tk.X, pady=3)
        ttk.Label(gain_row, text="Gain (dB):").pack(anchor=tk.W)
        self.gain_label = ttk.Label(gain_row, text="18.0 dB", width=7)
        self.gain_scale = ttk.Scale(gain_row, from_=0, to=30.0, orient=tk.HORIZONTAL, command=self.on_gain_change)
        self.gain_label.pack(side=tk.RIGHT, padx=5)
        self.gain_scale.pack(fill=tk.X, side=tk.LEFT, expand=True)
        self.gain_scale.set(18.0)

        # Gamma (Shadow Brightness) Slider
        gamma_row = ttk.Frame(self.manual_frame)
        gamma_row.pack(fill=tk.X, pady=3)
        ttk.Label(gamma_row, text="Gamma (Shadow Boost):").pack(anchor=tk.W)
        self.gamma_label = ttk.Label(gamma_row, text="1.4", width=7)
        self.gamma_scale = ttk.Scale(gamma_row, from_=0.5, to=2.5, orient=tk.HORIZONTAL, command=self.on_gamma_change)
        self.gamma_label.pack(side=tk.RIGHT, padx=5)
        self.gamma_scale.pack(fill=tk.X, side=tk.LEFT, expand=True)
        self.gamma_scale.set(1.4)

        # Display Options
        opt_row = ttk.Frame(cam_group)
        opt_row.pack(fill=tk.X, pady=4)
        ttk.Checkbutton(opt_row, text="Open High-Speed OpenCV Window", variable=self.use_opencv_window, command=self.toggle_opencv_window).pack(anchor=tk.W)

        # Stream & Capture Buttons
        stream_row = ttk.Frame(cam_group)
        stream_row.pack(fill=tk.X, pady=8)
        self.btn_live = ttk.Button(stream_row, text="▶ Start Live Preview", command=self.toggle_live_preview, state=tk.DISABLED)
        self.btn_live.pack(fill=tk.X, pady=2)

        # Software Trigger Test
        trig_group = ttk.LabelFrame(control_frame, text=" ⚡ 3. Dual-Ring Sequence Test ", padding=10)
        trig_group.pack(fill=tk.X, pady=5)

        self.btn_seq_snap = ttk.Button(trig_group, text="📸 Capture Dual-Ring Pair (Inner -> Outer)", command=self.capture_dual_sequence, state=tk.DISABLED)
        self.btn_seq_snap.pack(fill=tk.X, pady=3)

        # Status & FPS Label
        self.status_var = tk.StringVar(value="Status: Ready")
        lbl_status = ttk.Label(control_frame, textvariable=self.status_var, relief=tk.SUNKEN, padding=5)
        lbl_status.pack(fill=tk.X, side=tk.BOTTOM, pady=5)

        # ================= Video Display Canvas =================
        self.canvas = tk.Canvas(display_frame, bg="#111111", highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True)

        self.image_on_canvas = self.canvas.create_image(0, 0, anchor=tk.NW)
        self.fps_overlay = self.canvas.create_text(20, 20, anchor=tk.NW, text="FPS: 0.0", fill="#00FF66", font=("Consolas", 15, "bold"))
        self.res_overlay = self.canvas.create_text(20, 48, anchor=tk.NW, text="Res: None", fill="#FFFFFF", font=("Consolas", 11))

    def scan_serial_ports(self):
        all_ports = serial.tools.list_ports.comports()
        port_list = []
        best_idx = 0

        for i, p in enumerate(all_ports):
            port_list.append(p.device)
            desc_lower = p.description.lower()
            if any(k in desc_lower for k in ["ch9102", "ch340", "cp210", "ftdi", "usb-serial", "uart", "usb serial"]):
                best_idx = i

        self.port_combo['values'] = port_list
        if port_list:
            self.port_combo.current(best_idx)

    def toggle_serial(self):
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()
            self.serial_conn = None
            self.btn_connect_serial.config(text="Connect ESP32")
            self.status_var.set("ESP32 Disconnected")
        else:
            port = self.port_combo.get()
            if not port:
                messagebox.showwarning("Warning", "No COM Port selected!")
                return
            try:
                self.serial_conn = serial.Serial(port, 115200, timeout=0.1)
                time.sleep(1.5)  # Wait for ESP32 boot
                self.btn_connect_serial.config(text=f"Disconnect ({port})")
                self.status_var.set(f"ESP32 Connected on {port}")
                self.on_pwm_change(self.pwm_scale.get())
            except Exception as e:
                messagebox.showerror("Serial Error", f"Cannot open {port}:\n{e}")

    def send_led_cmd(self, cmd):
        if self.serial_conn and self.serial_conn.is_open:
            try:
                self.serial_conn.write(f"{cmd}\n".encode('utf-8'))
                self.status_var.set(f"Sent LED Command: {cmd}")
            except Exception as e:
                self.status_var.set(f"Serial Error: {e}")
        else:
            self.status_var.set("ESP32 not connected! (Simulated)")

    def on_pwm_change(self, val):
        if hasattr(self, 'pwm_label'):
            pwm_val = int(float(val))
            self.pwm_label.config(text=str(pwm_val))
            if self.serial_conn and self.serial_conn.is_open:
                try:
                    self.serial_conn.write(f"P:{pwm_val}\n".encode('utf-8'))
                except Exception:
                    pass

    def toggle_camera(self):
        if self.cam is not None:
            self.disconnect_camera()
        else:
            self.connect_camera()

    def connect_camera(self):
        try:
            self.system = PySpin.System.GetInstance()
            cam_list = self.system.GetCameras()
            if cam_list.GetSize() == 0:
                cam_list.Clear()
                self.system.ReleaseInstance()
                self.system = None
                messagebox.showerror("Camera Error", "No GS3 camera detected on Gigabit Ethernet!\nPlease make sure Point Grey FlyCapture is CLOSED.")
                return

            self.cam = cam_list[0]
            self.cam.Init()
            cam_list.Clear()

            nodemap = self.cam.GetNodeMap()

            # 1. Ensure Continuous mode
            node_acq_mode = PySpin.CEnumerationPtr(nodemap.GetNode("AcquisitionMode"))
            if PySpin.IsWritable(node_acq_mode):
                node_acq_mode.SetIntValue(node_acq_mode.GetEntryByName("Continuous").GetValue())

            # 2. Disable trigger initially for live preview
            node_trigger_mode = PySpin.CEnumerationPtr(nodemap.GetNode("TriggerMode"))
            if PySpin.IsWritable(node_trigger_mode):
                node_trigger_mode.SetIntValue(node_trigger_mode.GetEntryByName("Off").GetValue())

            # 3. Buffer mode NewestOnly
            s_nodemap = self.cam.GetTLStreamNodeMap()
            node_buf = PySpin.CEnumerationPtr(s_nodemap.GetNode("StreamBufferHandlingMode"))
            if PySpin.IsWritable(node_buf):
                node_buf.SetIntValue(node_buf.GetEntryByName("NewestOnly").GetValue())

            # 4. Apply Center Crop Resolution
            self.apply_resolution(self.current_width, self.current_height)

            # 5. Apply Exposure, Gain & Gamma
            self.apply_exposure(self.exposure_time_us)
            self.apply_gain(self.gain_val)
            self.apply_gamma(self.gamma_val)

            self.btn_cam_connect.config(text="Disconnect Camera")
            self.btn_live.config(state=tk.NORMAL)
            self.btn_seq_snap.config(state=tk.NORMAL)
            self.status_var.set("Camera Connected: GS3-PGE-23S6M")
            print("[INFO] GS3 Camera connected successfully.")

        except Exception as e:
            self.disconnect_camera()
            messagebox.showerror("Camera Error", f"Failed to initialize camera:\n{e}\n\nNote: Close FlyCapture before opening this app!")

    def disconnect_camera(self):
        self.stop_live_preview()
        if self.cam is not None:
            try:
                if self.cam.IsStreaming():
                    self.cam.EndAcquisition()
                self.cam.DeInit()
            except Exception:
                pass
            del self.cam
            self.cam = None

        if self.system is not None:
            try:
                self.system.ReleaseInstance()
            except Exception:
                pass
            self.system = None

        self.btn_cam_connect.config(text="Connect Camera")
        self.btn_live.config(state=tk.DISABLED, text="▶ Start Live Preview")
        self.btn_seq_snap.config(state=tk.DISABLED)
        self.status_var.set("Camera Disconnected")

    def apply_resolution(self, width, height):
        if not self.cam or self.is_streaming:
            return
        nodemap = self.cam.GetNodeMap()
        node_offset_x = PySpin.CIntegerPtr(nodemap.GetNode("OffsetX"))
        node_offset_y = PySpin.CIntegerPtr(nodemap.GetNode("OffsetY"))
        node_w = PySpin.CIntegerPtr(nodemap.GetNode("Width"))
        node_h = PySpin.CIntegerPtr(nodemap.GetNode("Height"))

        # 1. Reset Offsets to 0 first
        if PySpin.IsWritable(node_offset_x):
            node_offset_x.SetValue(0)
        if PySpin.IsWritable(node_offset_y):
            node_offset_y.SetValue(0)

        # 2. Get sensor max dimensions
        sensor_max_w = 1920
        sensor_max_h = 1200
        if PySpin.IsReadable(node_w):
            sensor_max_w = node_w.GetMax()
        if PySpin.IsReadable(node_h):
            sensor_max_h = node_h.GetMax()

        # 3. Apply target Width and Height
        if PySpin.IsWritable(node_w):
            w_inc = node_w.GetInc() if node_w.GetInc() > 0 else 1
            w_val = min(width, sensor_max_w)
            w_val = (w_val // w_inc) * w_inc
            node_w.SetValue(w_val)
            self.current_width = node_w.GetValue()

        if PySpin.IsWritable(node_h):
            h_inc = node_h.GetInc() if node_h.GetInc() > 0 else 1
            h_val = min(height, sensor_max_h)
            h_val = (h_val // h_inc) * h_inc
            node_h.SetValue(h_val)
            self.current_height = node_h.GetValue()

        # 4. Calculate and set Center Crop Offsets
        if PySpin.IsWritable(node_offset_x):
            inc_x = node_offset_x.GetInc() if node_offset_x.GetInc() > 0 else 1
            center_x = ((sensor_max_w - self.current_width) // 2 // inc_x) * inc_x
            center_x = max(node_offset_x.GetMin(), min(center_x, node_offset_x.GetMax()))
            node_offset_x.SetValue(center_x)

        if PySpin.IsWritable(node_offset_y):
            inc_y = node_offset_y.GetInc() if node_offset_y.GetInc() > 0 else 1
            center_y = ((sensor_max_h - self.current_height) // 2 // inc_y) * inc_y
            center_y = max(node_offset_y.GetMin(), min(center_y, node_offset_y.GetMax()))
            node_offset_y.SetValue(center_y)

        # Update Exposure Slider Range for new resolution
        node_exp = PySpin.CFloatPtr(nodemap.GetNode("ExposureTime"))
        if PySpin.IsReadable(node_exp) and hasattr(self, 'exp_scale'):
            max_ms = max(1.0, (node_exp.GetMax() - 100.0) / 1000.0)
            self.exp_scale.config(to=max_ms)

        ox = node_offset_x.GetValue() if PySpin.IsReadable(node_offset_x) else 0
        oy = node_offset_y.GetValue() if PySpin.IsReadable(node_offset_y) else 0
        print(f"[INFO] Centered ROI applied: {self.current_width}x{self.current_height} at Offset ({ox}, {oy})")
        self.canvas.itemconfig(self.res_overlay, text=f"Res: {self.current_width}x{self.current_height} (Centered)")

    def apply_exposure(self, us):
        if not self.cam:
            return
        nodemap = self.cam.GetNodeMap()
        node_auto = PySpin.CEnumerationPtr(nodemap.GetNode("ExposureAuto"))
        if PySpin.IsWritable(node_auto):
            node_auto.SetIntValue(node_auto.GetEntryByName("Off").GetValue())

        node_exp = PySpin.CFloatPtr(nodemap.GetNode("ExposureTime"))
        if PySpin.IsWritable(node_exp):
            max_allowed = node_exp.GetMax() - 50.0
            val = max(node_exp.GetMin(), min(us, max_allowed))
            node_exp.SetValue(val)
            self.exposure_time_us = val
            print(f"[INFO] Exposure set to: {val/1000:.2f} ms")

    def apply_gain(self, db):
        if not self.cam:
            return
        nodemap = self.cam.GetNodeMap()
        node_gain_auto = PySpin.CEnumerationPtr(nodemap.GetNode("GainAuto"))
        if PySpin.IsWritable(node_gain_auto):
            node_gain_auto.SetIntValue(node_gain_auto.GetEntryByName("Off").GetValue())

        node_gain = PySpin.CFloatPtr(nodemap.GetNode("Gain"))
        if PySpin.IsWritable(node_gain):
            val = max(node_gain.GetMin(), min(db, node_gain.GetMax()))
            node_gain.SetValue(val)
            self.gain_val = val
            print(f"[INFO] Gain set to: {val:.1f} dB")

    def apply_gamma(self, gamma):
        if not self.cam:
            return
        nodemap = self.cam.GetNodeMap()
        node_gamma_en = PySpin.CBooleanPtr(nodemap.GetNode("GammaEnable"))
        if PySpin.IsWritable(node_gamma_en):
            node_gamma_en.SetValue(True)

        node_gamma = PySpin.CFloatPtr(nodemap.GetNode("Gamma"))
        if PySpin.IsWritable(node_gamma):
            val = max(node_gamma.GetMin(), min(gamma, node_gamma.GetMax()))
            node_gamma.SetValue(val)
            self.gamma_val = val
            print(f"[INFO] Gamma set to: {val:.2f}")

    def on_res_change(self, event=None):
        sel = self.res_combo.get()
        if "1024" in sel:
            w, h = 1024, 768
        elif "800" in sel:
            w, h = 800, 600
        else:
            w, h = 1920, 1200

        was_streaming = self.is_streaming
        if was_streaming:
            self.stop_live_preview()

        self.apply_resolution(w, h)

        if was_streaming:
            self.start_live_preview()

    def on_exposure_change(self, val):
        if hasattr(self, 'exp_label'):
            ms = float(val)
            self.exp_label.config(text=f"{ms:.1f} ms")
            self.apply_exposure(ms * 1000.0)

    def on_gain_change(self, val):
        if hasattr(self, 'gain_label'):
            db = float(val)
            self.gain_label.config(text=f"{db:.1f} dB")
            self.apply_gain(db)

    def on_gamma_change(self, val):
        if hasattr(self, 'gamma_label'):
            g = float(val)
            self.gamma_label.config(text=f"{g:.1f}")
            self.apply_gamma(g)

    def toggle_opencv_window(self):
        if not self.use_opencv_window.get():
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass

    def toggle_live_preview(self):
        if self.is_streaming:
            self.stop_live_preview()
        else:
            self.start_live_preview()

    def start_live_preview(self):
        if not self.cam:
            return
        try:
            nodemap = self.cam.GetNodeMap()
            node_trigger_mode = PySpin.CEnumerationPtr(nodemap.GetNode("TriggerMode"))
            if PySpin.IsWritable(node_trigger_mode):
                node_trigger_mode.SetIntValue(node_trigger_mode.GetEntryByName("Off").GetValue())

            self.cam.BeginAcquisition()
            self.is_streaming = True
            self.stop_thread = False
            self.frame_count = 0
            self.fps_start_time = time.time()

            self.btn_live.config(text="⏹ Stop Live Preview")
            self.btn_seq_snap.config(state=tk.DISABLED)
            self.res_combo.config(state=tk.DISABLED)

            self.stream_thread = threading.Thread(target=self._stream_worker, daemon=True)
            self.stream_thread.start()
            self.status_var.set("Live Preview Active (Continuous)")
            print("[INFO] Live preview started.")
        except Exception as e:
            messagebox.showerror("Stream Error", f"Cannot start streaming:\n{e}")

    def stop_live_preview(self):
        self.stop_thread = True
        if self.is_streaming and self.cam:
            try:
                if self.cam.IsStreaming():
                    self.cam.EndAcquisition()
            except Exception:
                pass
            self.is_streaming = False

        self.btn_live.config(text="▶ Start Live Preview")
        self.btn_seq_snap.config(state=tk.NORMAL)
        self.res_combo.config(state="readonly")
        self.status_var.set("Live Preview Stopped")
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass

    def _stream_worker(self):
        while not self.stop_thread and self.is_streaming and self.cam:
            try:
                image_result = self.cam.GetNextImage(1500)
                if not image_result.IsIncomplete():
                    img_data = image_result.GetNDArray()
                    
                    with self.frame_lock:
                        self.latest_frame = img_data.copy()
                        self.frame_count += 1
                        
                    now = time.time()
                    elapsed = now - self.fps_start_time
                    if elapsed >= 0.5:
                        self.display_fps = self.frame_count / elapsed
                        self.frame_count = 0
                        self.fps_start_time = now

                image_result.Release()
            except Exception as e:
                # Log any streaming timeouts
                time.sleep(0.005)

    def _render_loop(self):
        """Runs safely on the Tkinter Main Thread to render the latest camera frame"""
        frame_to_render = None
        with self.frame_lock:
            if self.latest_frame is not None:
                frame_to_render = self.latest_frame
                self.latest_frame = None  # Consume frame

        if frame_to_render is not None:
            # Show in OpenCV High-Speed Window if checked
            if self.use_opencv_window.get():
                cv2.imshow("GS3 Camera High-Speed View", frame_to_render)
                cv2.waitKey(1)

            # Render on Tkinter Canvas with High-Quality Resampling
            self._render_canvas(frame_to_render, self.display_fps)

        # Schedule next render in ~16 ms (~60 FPS UI refresh)
        self.root.after(16, self._render_loop)

    def _render_canvas(self, gray_img, fps):
        canvas_w = self.canvas.winfo_width()
        canvas_h = self.canvas.winfo_height()
        if canvas_w < 50 or canvas_h < 50:
            canvas_w = 700
            canvas_h = 500

        img_h, img_w = gray_img.shape
        scale = min(canvas_w / img_w, canvas_h / img_h)
        new_w, new_h = max(1, int(img_w * scale)), max(1, int(img_h * scale))

        # Use INTER_AREA for downsampling (no pixelated jagged artifacts)
        interp = cv2.INTER_AREA if scale < 1.0 else cv2.INTER_LINEAR
        resized = cv2.resize(gray_img, (new_w, new_h), interpolation=interp)
        
        pil_img = Image.fromarray(resized)
        tk_img = ImageTk.PhotoImage(image=pil_img)

        # Keep strong reference directly on canvas object
        self.canvas.image = tk_img

        pos_x = (canvas_w - new_w) // 2
        pos_y = (canvas_h - new_h) // 2

        self.canvas.coords(self.image_on_canvas, pos_x, pos_y)
        self.canvas.itemconfig(self.image_on_canvas, image=tk_img)
        self.canvas.itemconfig(self.fps_overlay, text=f"FPS: {fps:.1f}")
        self.canvas.itemconfig(self.res_overlay, text=f"Res: {img_w}x{img_h}")
        self.canvas.tag_raise(self.fps_overlay)
        self.canvas.tag_raise(self.res_overlay)

    def capture_dual_sequence(self):
        """Captures Inner Ring Frame -> Outer Ring Frame using Software Trigger & Serial"""
        if not self.cam:
            return
        threading.Thread(target=self._dual_sequence_worker, daemon=True).start()

    def _dual_sequence_worker(self):
        try:
            self.status_var.set("Running Dual-Ring Sequence Capture...")
            nodemap = self.cam.GetNodeMap()

            # Set Software Trigger Mode
            node_trigger_mode = PySpin.CEnumerationPtr(nodemap.GetNode("TriggerMode"))
            node_trigger_mode.SetIntValue(node_trigger_mode.GetEntryByName("Off").GetValue())

            node_trigger_source = PySpin.CEnumerationPtr(nodemap.GetNode("TriggerSource"))
            node_trigger_source.SetIntValue(node_trigger_source.GetEntryByName("Software").GetValue())

            node_trigger_mode.SetIntValue(node_trigger_mode.GetEntryByName("On").GetValue())

            self.cam.BeginAcquisition()
            node_software_trigger = PySpin.CCommandPtr(nodemap.GetNode("TriggerSoftware"))

            # Step 1: Turn ON Inner LED (Pin 4) -> Wait -> Shoot -> Turn OFF
            self.send_led_cmd("1")
            time.sleep(0.08)  # allow LED to settle
            node_software_trigger.Execute()
            img_inner = self.cam.GetNextImage(2000)
            inner_arr = img_inner.GetNDArray().copy()
            img_inner.Release()
            self.send_led_cmd("0")

            # Step 2: Turn ON Outer LED (Pin 5) -> Wait -> Shoot -> Turn OFF
            self.send_led_cmd("2")
            time.sleep(0.08)
            node_software_trigger.Execute()
            img_outer = self.cam.GetNextImage(2000)
            outer_arr = img_outer.GetNDArray().copy()
            img_outer.Release()
            self.send_led_cmd("0")

            self.cam.EndAcquisition()
            node_trigger_mode.SetIntValue(node_trigger_mode.GetEntryByName("Off").GetValue())

            # Calculate Absolute Difference Map (Proof of Bright/Dark Pupil synchronization)
            diff_arr = cv2.absdiff(inner_arr, outer_arr)
            # Enhance difference contrast for clear pupil visibility
            diff_enhanced = cv2.normalize(diff_arr, None, 0, 255, cv2.NORM_MINMAX)

            # Put text labels on each panel
            h, w = inner_arr.shape
            panel_inner = inner_arr.copy()
            panel_outer = outer_arr.copy()
            panel_diff = diff_enhanced.copy()

            cv2.putText(panel_inner, "1. INNER (Bright)", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, 255, 2)
            cv2.putText(panel_outer, "2. OUTER (Dark)", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, 255, 2)
            cv2.putText(panel_diff, "3. DIFF (|Inner-Outer|)", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, 255, 2)

            # Combine 3 panels horizontally
            combined = np.hstack((panel_inner, panel_outer, panel_diff))
            cv2.imwrite("eye_inner.png", inner_arr)
            cv2.imwrite("eye_outer.png", outer_arr)
            cv2.imwrite("eye_diff.png", diff_arr)
            
            with self.frame_lock:
                self.latest_frame = combined

            self.status_var.set("✅ Dual-Ring Captured! Check Inner, Outer, and Diff on screen.")
            print("[INFO] Dual-Ring sequence captured and saved to eye_inner.png, eye_outer.png, eye_diff.png")

        except Exception as e:
            self.status_var.set(f"Sequence Error: {e}")

    def on_closing(self):
        self.stop_thread = True
        if self.serial_conn and self.serial_conn.is_open:
            try:
                self.serial_conn.write(b"0\n")
                self.serial_conn.close()
            except Exception:
                pass
        self.disconnect_camera()
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = EyeTrackerApp(root)
    root.protocol("WM_DELETE_WINDOW", app.on_closing)
    root.mainloop()
