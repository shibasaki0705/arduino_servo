import tkinter as tk
from tkinter import ttk, messagebox
from datetime import datetime
import json
from pathlib import Path
import time

try:
    import serial
    import serial.tools.list_ports
    from serial import SerialException
except ImportError:
    serial = None
    SerialException = Exception


class CombinedMotorGUI:
    SERVO_BAUD_RATE = 9600
    LINEAR_BAUD_RATE = 9600

    DISPLAY_CENTER_ANGLE = 90
    MIN_ANGLE = 60
    MAX_ANGLE = 120
    SERVO_CENTER_ANGLE = 132
    ANGLE_OFFSET = SERVO_CENTER_ANGLE - DISPLAY_CENTER_ANGLE
    DEFAULT_PRESET_ANGLES = [60, 70, 80, 90, 100, 110, 120]
    PRESET_CONFIG_PATH = Path(__file__).with_name("servo_angle_presets.json")

    def __init__(self, root):
        self.root = root
        self.root.title("サーボ・リニアステージ制御（Arduino 1台）")
        self.root.geometry("1280x720")
        self.root.minsize(1050, 620)

        # サーボ用
        self.serial_connection = None
        self.port_var = tk.StringVar(value="COM3")
        self.connection_status_var = tk.StringVar(value="未接続")
        self.current_angle = tk.IntVar(value=self.DISPLAY_CENTER_ANGLE)
        self.slider_angle = self.DISPLAY_CENTER_ANGLE
        self.last_sent_angle = self.DISPLAY_CENTER_ANGLE
        self.preset_angles = self.load_preset_angles()

        # リニアステージ用
        self.linear_status_var = tk.StringVar(value="停止中")
        self.speed_var = tk.IntVar(value=4000)
        self.target_steps_var = tk.StringVar(value="100")
        self.current_linear_command = "S"
        self.origin_status_var = tk.StringVar(value="原点未確認")
        self.position_status_var = tk.StringVar(value="原点から：-- step")
        self.sensor_status_var = tk.StringVar(value="センサ：不明")
        self.serial_poll_job = None

        self.build_ui()
        self.refresh_ports()
        self.update_angle_display(self.DISPLAY_CENTER_ANGLE)

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.bind("<F11>", self.toggle_fullscreen)
        self.root.bind("<Escape>", self.exit_fullscreen)

        # 最大化して起動（Windows）
        try:
            self.root.state("zoomed")
        except tk.TclError:
            pass

    def build_ui(self):
        style = ttk.Style()
        style.configure("Title.TLabel", font=("Yu Gothic UI", 20, "bold"))
        style.configure("Section.TLabel", font=("Yu Gothic UI", 15, "bold"))
        style.configure("Angle.TLabel", font=("Yu Gothic UI", 28, "bold"))
        style.configure("Big.TButton", font=("Yu Gothic UI", 13, "bold"), padding=10)
        style.configure("Preset.TButton", font=("Yu Gothic UI", 10, "bold"), padding=4)

        outer = ttk.Frame(self.root, padding=12)
        outer.pack(fill="both", expand=True)
        outer.columnconfigure(0, weight=1)
        outer.columnconfigure(1, weight=1)
        outer.rowconfigure(1, weight=1)

        title_row = ttk.Frame(outer)
        title_row.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 10))
        title_row.columnconfigure(0, weight=1)

        ttk.Label(
            title_row,
            text="モータ統合制御パネル（Arduino 1台）",
            style="Title.TLabel"
        ).grid(row=0, column=0)

        ttk.Button(
            title_row,
            text="全画面切替（F11）",
            command=self.toggle_fullscreen
        ).grid(row=0, column=1, padx=(10, 0))

        servo_panel = ttk.LabelFrame(outer, text="サーボモータ制御", padding=14)
        servo_panel.grid(row=1, column=0, padx=(0, 7), sticky="nsew")
        servo_panel.columnconfigure(0, weight=1)
        servo_panel.rowconfigure(4, weight=1)

        linear_panel = ttk.LabelFrame(outer, text="リニアステージ制御", padding=14)
        linear_panel.grid(row=1, column=1, padx=(7, 0), sticky="nsew")
        linear_panel.columnconfigure(0, weight=1)
        linear_panel.rowconfigure(3, weight=1)

        self.build_servo_panel(servo_panel)
        self.build_linear_panel(linear_panel)

    # ---------------- サーボ側 ----------------
    def build_servo_panel(self, parent):
        summary = ttk.LabelFrame(parent, text="角度・Arduino接続", padding=10)
        summary.grid(row=0, column=0, sticky="ew", pady=(0, 10))
        summary.columnconfigure(0, weight=1)
        summary.columnconfigure(1, weight=1)

        angle_area = ttk.Frame(summary)
        angle_area.grid(row=0, column=0, rowspan=2, sticky="nsew", padx=(0, 10))

        self.angle_display = ttk.Label(
            angle_area,
            text="90°\n中央",
            style="Angle.TLabel",
            anchor="center",
            justify="center"
        )
        self.angle_display.pack(fill="both", expand=True)

        self.actual_angle_display = ttk.Label(
            angle_area,
            text="Arduino送信値：132°",
            anchor="center"
        )
        self.actual_angle_display.pack(fill="x", pady=(4, 0))

        connect_area = ttk.Frame(summary)
        connect_area.grid(row=0, column=1, rowspan=2, sticky="nsew")
        connect_area.columnconfigure(1, weight=1)

        ttk.Label(connect_area, text="COMポート").grid(row=0, column=0, padx=(0, 7), pady=4)
        self.servo_port_combo = ttk.Combobox(
            connect_area,
            textvariable=self.port_var,
            state="readonly",
            width=12
        )
        self.servo_port_combo.grid(row=0, column=1, sticky="ew", pady=4)

        ttk.Button(connect_area, text="更新", command=self.refresh_ports).grid(
            row=0, column=2, padx=(7, 0), pady=4
        )

        button_row = ttk.Frame(connect_area)
        button_row.grid(row=1, column=0, columnspan=3, pady=(6, 2))
        ttk.Button(button_row, text="接続", command=self.connect_arduino).pack(side="left", padx=3)
        ttk.Button(button_row, text="切断", command=self.disconnect_arduino).pack(side="left", padx=3)

        ttk.Label(
            connect_area,
            textvariable=self.connection_status_var,
            font=("Yu Gothic UI", 10, "bold"),
            anchor="center"
        ).grid(row=2, column=0, columnspan=3, sticky="ew", pady=(5, 0))

        self.preset_frame = ttk.LabelFrame(parent, text="角度ボタン", padding=8)
        self.preset_frame.grid(row=1, column=0, sticky="ew", pady=(0, 10))
        for col in range(4):
            self.preset_frame.columnconfigure(col, weight=1)

        self.render_preset_buttons()

        slider_frame = ttk.LabelFrame(
            parent,
            text="角度調整（スライダーを離したときに送信）",
            padding=10
        )
        slider_frame.grid(row=2, column=0, sticky="ew", pady=(0, 10))

        self.angle_slider = ttk.Scale(
            slider_frame,
            from_=self.MIN_ANGLE,
            to=self.MAX_ANGLE,
            orient="horizontal",
            command=self.on_slider_move
        )
        self.angle_slider.set(self.DISPLAY_CENTER_ANGLE)
        self.angle_slider.pack(fill="x", padx=5, pady=(5, 2))
        self.angle_slider.bind("<ButtonRelease-1>", self.on_slider_release)

        labels = ttk.Frame(slider_frame)
        labels.pack(fill="x")
        ttk.Label(labels, text="左 −30°\n60°", justify="left").pack(side="left")
        ttk.Label(labels, text="中央\n90°", justify="center").pack(side="left", expand=True)
        ttk.Label(labels, text="右 +30°\n120°", justify="right").pack(side="right")

        ttk.Label(
            parent,
            text="角度はGUI上のボタンまたはスライダーで調整してください。",
            anchor="center"
        ).grid(row=3, column=0, sticky="ew", pady=(0, 8))

        log_frame = ttk.LabelFrame(parent, text="サーボ操作ログ", padding=8)
        log_frame.grid(row=4, column=0, sticky="nsew")

        self.log_text = tk.Text(
            log_frame,
            height=6,
            state="disabled",
            font=("Consolas", 9),
            wrap="word"
        )
        self.log_text.pack(side="left", fill="both", expand=True)

        scrollbar = ttk.Scrollbar(log_frame, orient="vertical", command=self.log_text.yview)
        scrollbar.pack(side="right", fill="y")
        self.log_text.configure(yscrollcommand=scrollbar.set)

    def load_preset_angles(self):
        try:
            saved = json.loads(self.PRESET_CONFIG_PATH.read_text(encoding="utf-8"))
            if not isinstance(saved, list):
                raise ValueError("プリセット設定がリストではありません")
            angles = []
            for value in saved:
                if isinstance(value, bool) or not isinstance(value, int):
                    raise ValueError("角度が整数ではありません")
                if not self.MIN_ANGLE <= value <= self.MAX_ANGLE:
                    raise ValueError("角度が範囲外です")
                angles.append(value)
            return sorted(set(angles))
        except FileNotFoundError:
            return list(self.DEFAULT_PRESET_ANGLES)
        except (OSError, ValueError, TypeError, json.JSONDecodeError):
            return list(self.DEFAULT_PRESET_ANGLES)

    def save_preset_angles(self):
        try:
            self.PRESET_CONFIG_PATH.write_text(
                json.dumps(self.preset_angles, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8"
            )
            return True
        except OSError as error:
            messagebox.showerror("保存エラー", f"角度ボタン設定を保存できません。\n\n{error}")
            return False

    def render_preset_buttons(self):
        for widget in self.preset_frame.winfo_children():
            widget.destroy()

        ttk.Button(
            self.preset_frame,
            text="ボタン管理...",
            command=self.open_preset_manager
        ).grid(row=0, column=0, columnspan=4, sticky="e", padx=3, pady=(0, 4))

        for index, angle in enumerate(self.preset_angles):
            ttk.Button(
                self.preset_frame,
                text=f"{angle}°\n{self.angle_position_text(angle)}",
                command=lambda value=angle: self.set_angle(value),
                style="Preset.TButton"
            ).grid(
                row=1 + index // 4,
                column=index % 4,
                padx=3,
                pady=3,
                sticky="ew"
            )

    def open_preset_manager(self):
        dialog = tk.Toplevel(self.root)
        dialog.title("角度ボタン管理")
        dialog.resizable(False, False)
        dialog.transient(self.root)
        dialog.grab_set()

        content = ttk.Frame(dialog, padding=14)
        content.pack(fill="both", expand=True)

        ttk.Label(
            content,
            text="追加・削除する角度（60～120°）",
            font=("Yu Gothic UI", 11, "bold")
        ).grid(row=0, column=0, columnspan=3, sticky="w", pady=(0, 8))

        angle_var = tk.StringVar(value=str(self.DISPLAY_CENTER_ANGLE))
        angle_input = ttk.Spinbox(
            content,
            textvariable=angle_var,
            from_=self.MIN_ANGLE,
            to=self.MAX_ANGLE,
            increment=1,
            width=10,
            justify="right"
        )
        angle_input.grid(row=1, column=0, sticky="ew", padx=(0, 6))
        ttk.Label(content, text="°").grid(row=1, column=1, padx=(0, 8))

        preset_list = tk.Listbox(content, height=10, width=28, exportselection=False)
        preset_list.grid(row=2, column=0, columnspan=3, sticky="nsew", pady=10)

        def refresh_list():
            preset_list.delete(0, tk.END)
            for angle in self.preset_angles:
                preset_list.insert(tk.END, f"{angle}°  {self.angle_position_text(angle)}")

        def add_angle():
            try:
                angle = int(angle_var.get().strip())
            except ValueError:
                messagebox.showwarning("入力エラー", "角度を整数で入力してください。", parent=dialog)
                return
            if not self.MIN_ANGLE <= angle <= self.MAX_ANGLE:
                messagebox.showwarning(
                    "入力エラー",
                    f"角度は{self.MIN_ANGLE}～{self.MAX_ANGLE}°で入力してください。",
                    parent=dialog
                )
                return
            if angle in self.preset_angles:
                messagebox.showinfo("確認", f"{angle}°のボタンはすでにあります。", parent=dialog)
                return

            self.preset_angles.append(angle)
            self.preset_angles.sort()
            self.save_preset_angles()
            self.render_preset_buttons()
            refresh_list()

        def delete_selected():
            selection = preset_list.curselection()
            if not selection:
                messagebox.showwarning("確認", "削除する角度を一覧から選択してください。", parent=dialog)
                return
            angle = self.preset_angles[selection[0]]
            self.preset_angles.remove(angle)
            self.save_preset_angles()
            self.render_preset_buttons()
            refresh_list()

        ttk.Button(content, text="追加", command=add_angle).grid(row=1, column=2, sticky="ew")
        ttk.Button(content, text="選択した角度を削除", command=delete_selected).grid(
            row=3, column=0, columnspan=2, sticky="ew", padx=(0, 6)
        )
        ttk.Button(content, text="閉じる", command=dialog.destroy).grid(
            row=3, column=2, sticky="ew"
        )

        refresh_list()
        angle_input.focus_set()
        dialog.bind("<Return>", lambda event: add_angle())
        dialog.bind("<Escape>", lambda event: dialog.destroy())

    def connect_arduino(self):
        if serial is None:
            self.show_pyserial_error()
            return

        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("確認", "ArduinoのCOMポートを選択してください。")
            return

        self.disconnect_arduino(add_log=False)

        try:
            self.serial_connection = serial.Serial(
                port,
                self.SERVO_BAUD_RATE,
                timeout=1
            )
            time.sleep(2)
            self.serial_connection.reset_input_buffer()
            # Arduinoは接続時のリセットでサーボを中央へ戻す。
            self.last_sent_angle = self.DISPLAY_CENTER_ANGLE
            self.current_angle.set(self.DISPLAY_CENTER_ANGLE)
            self.slider_angle = self.DISPLAY_CENTER_ANGLE
            self.angle_slider.set(self.DISPLAY_CENTER_ANGLE)
            self.update_angle_display(self.DISPLAY_CENTER_ANGLE)
            self.connection_status_var.set(f"{port} に接続済み")
            self.linear_status_var.set("停止中")
            self.add_log(f"{port} に接続しました")
            self.send_common_command("S", show_error=False)
            self.send_speed()
            self.send_common_command("H", show_error=False)
            self.start_serial_polling()
        except SerialException as error:
            self.serial_connection = None
            self.connection_status_var.set("接続失敗")
            messagebox.showerror(
                "接続エラー",
                f"{port} に接続できませんでした。\\n\\n{error}\\n\\n"
                "Arduino IDEのシリアルモニタを閉じてください。"
            )

    def disconnect_arduino(self, add_log=True):
        if self.serial_connection is not None:
            try:
                if self.serial_connection.is_open:
                    self.serial_connection.write(b"S\n")
                    self.serial_connection.close()
            except SerialException:
                pass

        self.serial_connection = None
        self.current_linear_command = "S"
        if self.serial_poll_job is not None:
            try:
                self.root.after_cancel(self.serial_poll_job)
            except tk.TclError:
                pass
            self.serial_poll_job = None
        self.origin_status_var.set("原点未確認")
        self.sensor_status_var.set("センサ状態：不明")
        self.connection_status_var.set("未接続")
        self.linear_status_var.set("停止中")

        if add_log:
            self.add_log("接続を切断しました")

    def send_common_command(self, command, show_error=True):
        if self.serial_connection is None or not self.serial_connection.is_open:
            if show_error:
                messagebox.showwarning("未接続", "先にArduinoへ接続してください。")
            return False

        try:
            self.serial_connection.write(f"{command}\n".encode("utf-8"))
            return True
        except SerialException as error:
            if show_error:
                messagebox.showerror("通信エラー", str(error))
            self.disconnect_arduino(add_log=False)
            return False

    def display_to_servo_angle(self, display_angle):
        return int(display_angle) + self.ANGLE_OFFSET

    def angle_position_text(self, angle):
        difference = int(angle) - self.DISPLAY_CENTER_ANGLE
        if difference == 0:
            return "中央"
        if difference < 0:
            return f"左へ{abs(difference)}°"
        return f"右へ{difference}°"

    def set_angle(self, angle):
        angle = max(self.MIN_ANGLE, min(self.MAX_ANGLE, int(angle)))
        previous_angle = self.last_sent_angle
        self.current_angle.set(angle)
        self.slider_angle = angle
        self.angle_slider.set(angle)
        self.update_angle_display(angle)
        if self.send_angle(angle):
            self.last_sent_angle = angle
            self.move_linear_for_angle_change(previous_angle, angle)

    @staticmethod
    def calibrated_steps_for_degrees(degrees):
        """校正値を区間線形補間し、30度を超える差は30度単位で積算する。"""
        degrees = abs(int(degrees))
        full_ranges, remainder = divmod(degrees, 30)
        steps = full_ranges * 1026

        calibration = ((0, 0), (10, 358), (20, 700), (30, 1026))
        for (degree_low, step_low), (degree_high, step_high) in zip(
            calibration, calibration[1:]
        ):
            if degree_low <= remainder <= degree_high:
                ratio = (remainder - degree_low) / (degree_high - degree_low)
                steps += round(step_low + ratio * (step_high - step_low))
                break
        return steps

    def move_linear_for_angle_change(self, previous_angle, new_angle):
        angle_change = new_angle - previous_angle
        if angle_change == 0:
            return

        steps = self.calibrated_steps_for_degrees(angle_change)
        # 左（角度減少）は原点から離れる正方向、右は原点へ戻る負方向。
        relative_steps = steps if angle_change < 0 else -steps
        if self.send_common_command(f"M{relative_steps}", show_error=False):
            self.current_linear_command = "T"
            self.linear_status_var.set("角度連動中")
            direction_text = "原点から離れる" if relative_steps > 0 else "原点へ戻る"
            self.add_log(
                f"角度連動：{abs(angle_change)}°、{direction_text}方向へ{steps} step"
            )

    def update_angle_display(self, angle):
        position = self.angle_position_text(angle)
        servo_angle = self.display_to_servo_angle(angle)
        self.angle_display.config(text=f"{angle}°\n{position}")
        self.actual_angle_display.config(text=f"Arduino送信値：{servo_angle}°")

    def send_angle(self, angle):
        servo_angle = self.display_to_servo_angle(angle)
        position = self.angle_position_text(angle)

        if self.serial_connection is None or not self.serial_connection.is_open:
            self.add_log(
                f"表示{angle}°（{position}／送信値{servo_angle}°）：未接続のため未送信"
            )
            return False

        try:
            self.serial_connection.write(f"A{servo_angle}\n".encode("utf-8"))
            self.add_log(f"表示{angle}°（{position}）→ Arduinoへ{servo_angle}°を送信")
            return True
        except SerialException as error:
            self.connection_status_var.set("通信エラー")
            messagebox.showerror("サーボ通信エラー", str(error))
            self.disconnect_arduino(add_log=False)
            return False

    def on_slider_move(self, value):
        angle = round(float(value))
        self.slider_angle = angle
        self.current_angle.set(angle)
        self.update_angle_display(angle)

    def on_slider_release(self, event=None):
        self.set_angle(self.slider_angle)

    def decrease_angle(self, event=None):
        self.set_angle(self.current_angle.get() - 1)

    def increase_angle(self, event=None):
        self.set_angle(self.current_angle.get() + 1)

    def add_log(self, message):
        now = datetime.now().strftime("%H:%M:%S")
        self.log_text.configure(state="normal")
        self.log_text.insert(tk.END, f"[{now}] {message}\n")
        self.log_text.see(tk.END)
        self.log_text.configure(state="disabled")

    # ---------------- リニアステージ側 ----------------
    def build_linear_panel(self, parent):
        connection_info = ttk.LabelFrame(parent, text="Arduino接続", padding=10)
        connection_info.grid(row=0, column=0, sticky="ew", pady=(0, 10))
        ttk.Label(
            connection_info,
            text="左側の共通接続から、サーボとリニアステージを1台のArduinoへ接続します。",
            anchor="center",
            justify="center"
        ).pack(fill="x")

        homing_row = ttk.Frame(connection_info)
        homing_row.pack(fill="x", pady=(8, 0))
        homing_row.columnconfigure(1, weight=1)
        homing_row.columnconfigure(2, weight=1)

        ttk.Label(
            homing_row,
            text="原点合わせ：",
            font=("Yu Gothic UI", 11, "bold")
        ).grid(row=0, column=0, padx=(0, 8))

        self.homing_backward_button = ttk.Button(
            homing_row,
            text="← 押している間だけ移動",
            style="Big.TButton"
        )
        self.homing_backward_button.grid(row=0, column=1, sticky="ew", padx=4)

        self.homing_forward_button = ttk.Button(
            homing_row,
            text="押している間だけ移動 →",
            style="Big.TButton"
        )
        self.homing_forward_button.grid(row=0, column=2, sticky="ew", padx=4)

        self.homing_backward_button.bind(
            "<ButtonPress-1>", lambda event: self.start_motor("B")
        )
        self.homing_forward_button.bind(
            "<ButtonPress-1>", lambda event: self.start_motor("F")
        )
        self.homing_backward_button.bind(
            "<ButtonRelease-1>", lambda event: self.stop_motor()
        )
        self.homing_forward_button.bind(
            "<ButtonRelease-1>", lambda event: self.stop_motor()
        )

        speed_frame = ttk.LabelFrame(parent, text="速度", padding=10)
        speed_frame.grid(row=1, column=0, sticky="ew", pady=(0, 10))

        ttk.Label(speed_frame, text="ステップ間隔（小さいほど速い）").pack(anchor="w")

        self.speed_scale = ttk.Scale(
            speed_frame,
            from_=10000,
            to=1000,
            orient="horizontal",
            command=self.on_speed_change
        )
        self.speed_scale.set(self.speed_var.get())
        self.speed_scale.pack(fill="x", pady=(8, 2))

        self.speed_label = ttk.Label(speed_frame, text=f"{self.speed_var.get()} µs")
        self.speed_label.pack(anchor="center")

        target_frame = ttk.LabelFrame(parent, text="指定ステップ移動", padding=10)
        target_frame.grid(row=2, column=0, sticky="ew", pady=(0, 10))
        target_frame.columnconfigure(1, weight=1)

        ttk.Label(target_frame, text="移動量：").grid(row=0, column=0, padx=(0, 6))
        ttk.Spinbox(
            target_frame,
            textvariable=self.target_steps_var,
            from_=1,
            to=4000,
            increment=1,
            width=12,
            justify="right",
            font=("Yu Gothic UI", 14, "bold")
        ).grid(row=0, column=1, sticky="ew", padx=(0, 6))
        ttk.Label(target_frame, text="step").grid(row=0, column=2, padx=(0, 12))
        ttk.Button(
            target_frame,
            text="原点へ戻る",
            command=lambda: self.move_target_steps(-1)
        ).grid(row=0, column=3, padx=4)
        ttk.Button(
            target_frame,
            text="原点から離れる",
            command=lambda: self.move_target_steps(1)
        ).grid(row=0, column=4, padx=4)

        control_frame = ttk.LabelFrame(parent, text="手動操作", padding=15)
        control_frame.grid(row=3, column=0, sticky="nsew")
        control_frame.columnconfigure(0, weight=1)
        control_frame.rowconfigure(0, weight=1)

        button_row = ttk.Frame(control_frame)
        button_row.grid(row=0, column=0)

        self.backward_button = ttk.Button(
            button_row,
            text="← 後退",
            width=12,
            style="Big.TButton"
        )
        self.backward_button.grid(row=0, column=0, padx=8, pady=12)

        self.stop_button = ttk.Button(
            button_row,
            text="■ 停止",
            command=self.stop_motor,
            width=12,
            style="Big.TButton"
        )
        self.stop_button.grid(row=0, column=1, padx=8, pady=12)

        self.forward_button = ttk.Button(
            button_row,
            text="前進 →",
            width=12,
            style="Big.TButton"
        )
        self.forward_button.grid(row=0, column=2, padx=8, pady=12)

        self.backward_button.bind("<ButtonPress-1>", lambda event: self.start_motor("B"))
        self.forward_button.bind("<ButtonPress-1>", lambda event: self.start_motor("F"))
        self.backward_button.bind("<ButtonRelease-1>", lambda event: self.stop_motor())
        self.forward_button.bind("<ButtonRelease-1>", lambda event: self.stop_motor())

        # ボタンを離した時だけ停止する。
        # 画面内の表示文字が変わってボタン位置がわずかに動いた場合、
        # <Leave> で停止すると押している途中でも解除されるため使用しない。
        self.root.bind_all("<ButtonRelease-1>", self.on_any_mouse_release, add="+")

        ttk.Label(
            control_frame,
            text="前進・後退ボタンを押している間だけ動きます。\n"
                 "ボタンからマウスが外れた場合も自動停止します。",
            anchor="center",
            justify="center"
        ).grid(row=1, column=0, pady=(10, 0))

        safety_frame = ttk.LabelFrame(parent, text="現在の動作", padding=12)
        safety_frame.grid(row=4, column=0, sticky="nsew", pady=(10, 0))
        safety_frame.rowconfigure(0, weight=1)
        safety_frame.columnconfigure(0, weight=2)
        safety_frame.columnconfigure(1, weight=3)

        # 左側：現在の動作を大きく表示
        ttk.Label(
            safety_frame,
            textvariable=self.linear_status_var,
            font=("Yu Gothic UI", 28, "bold"),
            anchor="center",
            justify="center"
        ).grid(
            row=0,
            column=0,
            rowspan=4,
            sticky="nsew",
            padx=(10, 20),
            pady=10
        )

        # 右側：原点・センサ状態を縦に表示
        ttk.Label(
            safety_frame,
            textvariable=self.origin_status_var,
            font=("Yu Gothic UI", 14, "bold"),
            anchor="w",
            justify="left"
        ).grid(row=0, column=1, sticky="sw", padx=(10, 10), pady=(10, 4))

        ttk.Label(
            safety_frame,
            textvariable=self.position_status_var,
            font=("Yu Gothic UI", 24, "bold"),
            anchor="w",
            justify="left"
        ).grid(row=1, column=1, sticky="w", padx=(10, 10), pady=4)

        ttk.Label(
            safety_frame,
            textvariable=self.sensor_status_var,
            font=("Yu Gothic UI", 24, "bold"),
            anchor="w",
            justify="left"
        ).grid(row=2, column=1, sticky="w", padx=(10, 10), pady=4)

        ttk.Label(
            safety_frame,
            text="遮光中：原点側は禁止\n通光中：両方向へ移動可能",
            anchor="w",
            justify="left",
            wraplength=360
        ).grid(row=3, column=1, sticky="nw", padx=(10, 10), pady=(4, 10))

    def refresh_ports(self):
        if serial is None:
            return

        ports = [port.device for port in serial.tools.list_ports.comports()]
        self.servo_port_combo["values"] = ports

        if ports:
            if self.port_var.get() not in ports:
                self.port_var.set(ports[0])
        else:
            self.port_var.set("")

    def start_motor(self, command):
        if command not in ("F", "B"):
            return

        if not self.serial_connection or not self.serial_connection.is_open:
            messagebox.showwarning("未接続", "先にリニアステージ用Arduinoへ接続してください。")
            return

        self.current_linear_command = command
        if self.send_common_command(command):
            self.linear_status_var.set("前進中" if command == "F" else "後退中")

    def move_target_steps(self, direction):
        if not self.serial_connection or not self.serial_connection.is_open:
            messagebox.showwarning("未接続", "先にArduinoへ接続してください。")
            return

        try:
            steps = int(self.target_steps_var.get().strip())
        except ValueError:
            messagebox.showwarning("入力エラー", "ステップ数を整数で入力してください。")
            return

        if steps <= 0 or steps > 4000:
            messagebox.showwarning(
                "入力エラー",
                "ステップ数は1～4000の範囲で入力してください。"
            )
            return

        relative_steps = steps if direction > 0 else -steps
        if self.send_common_command(f"M{relative_steps}"):
            self.current_linear_command = "T"
            self.linear_status_var.set("指定移動中")

    def stop_motor(self):
        if self.current_linear_command != "S":
            self.current_linear_command = "S"
            self.send_common_command("S", show_error=False)
            self.linear_status_var.set("停止中")

    def on_any_mouse_release(self, event=None):
        """前進・後退操作中なら、マウスを離した場所に関係なく停止する。"""
        if self.current_linear_command in ("F", "B"):
            self.stop_motor()

    def on_speed_change(self, value):
        interval = int(float(value))
        self.speed_var.set(interval)
        self.speed_label.config(text=f"{interval} µs")

        if self.serial_connection and self.serial_connection.is_open:
            self.send_speed()

    def send_speed(self):
        interval = self.speed_var.get()
        self.send_common_command(f"V{interval}", show_error=False)

    def start_serial_polling(self):
        if self.serial_poll_job is None:
            self.serial_poll_job = self.root.after(50, self.poll_serial_messages)

    def poll_serial_messages(self):
        self.serial_poll_job = None

        if not self.serial_connection or not self.serial_connection.is_open:
            return

        try:
            while self.serial_connection.in_waiting > 0:
                message = self.serial_connection.readline().decode("utf-8", errors="replace").strip()
                if message:
                    self.handle_arduino_message(message)
        except SerialException as error:
            self.connection_status_var.set("通信エラー")
            messagebox.showerror("通信エラー", str(error))
            self.disconnect_arduino(add_log=False)
            return

        self.serial_poll_job = self.root.after(50, self.poll_serial_messages)

    def handle_arduino_message(self, message):
        if message == "ORIGIN:SET":
            self.origin_status_var.set("原点確定済み")
            self.linear_status_var.set("原点停止")
            self.current_linear_command = "S"
        elif message == "ORIGIN:NOT_SET":
            self.origin_status_var.set("原点未確定")
            self.position_status_var.set("原点から：-- step")
        elif message.startswith("POSITION:"):
            try:
                steps = int(message.split(":", 1)[1])
                self.position_status_var.set(f"原点から：{steps:,} step")
            except ValueError:
                pass
        elif message == "SENSOR:HOME=BLOCKED":
            self.sensor_status_var.set("遮光中（オン）")
        elif message == "SENSOR:HOME=CLEAR":
            self.sensor_status_var.set("通光中（オフ）")
        elif message == "MOVE_DENIED:ORIGIN_NOT_SET":
            self.current_linear_command = "S"
            self.linear_status_var.set("方向禁止")
        elif message == "MOVE_DENIED:HOME_LIMIT":
            self.current_linear_command = "S"
            self.linear_status_var.set("原点停止")
        elif message == "MOVE_DENIED:RANGE_LIMIT":
            self.current_linear_command = "S"
            self.linear_status_var.set("4000 stepで停止")
        elif message in ("HOME_LIMIT:STOP", "RANGE_LIMIT:STOP"):
            self.current_linear_command = "S"
            self.linear_status_var.set("端で停止")
        elif message.startswith("EMERGENCY_STOP:"):
            self.current_linear_command = "S"
            self.linear_status_var.set("安全停止")
        elif message == "MOVE_COMPLETE":
            self.current_linear_command = "S"
            self.linear_status_var.set("移動完了")

        if message.startswith(("ORIGIN:", "SENSOR:", "TARGET_MOVE:", "MOVE_COMPLETE", "MOVE_DENIED:", "HOME_LIMIT:", "RANGE_LIMIT:", "EMERGENCY_STOP:", "WARNING:")):
            self.add_log(f"Arduino: {message}")

    # ---------------- 共通 ----------------
    def show_pyserial_error(self):
        messagebox.showerror(
            "ライブラリエラー",
            "pyserialがインストールされていません。\n\n"
            "コマンドプロンプトで次を実行してください：\n"
            "py -m pip install pyserial"
        )

    def toggle_fullscreen(self, event=None):
        current = bool(self.root.attributes("-fullscreen"))
        self.root.attributes("-fullscreen", not current)

    def exit_fullscreen(self, event=None):
        self.root.attributes("-fullscreen", False)

    def on_close(self):
        self.stop_motor()
        self.disconnect_arduino(add_log=False)
        self.root.destroy()


def main():
    root = tk.Tk()
    CombinedMotorGUI(root)
    root.mainloop()


if __name__ == "__main__":
    main()
