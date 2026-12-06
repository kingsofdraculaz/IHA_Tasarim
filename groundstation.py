import tkinter as tk
from tkinter import ttk, messagebox
import serial
import serial.tools.list_ports
import pygame

# ==========================================
# CRSF PROTOCOL MATH (ExpressLRS Standard)
# ==========================================
def crsf_crc8(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0xD5) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc

def pack_crsf_rc_channels(channels_us: list) -> bytes:
    """Packs 16 channels (1000-2000us) into a 26-byte CRSF frame."""
    bits = 0
    for i in range(16):
        us = channels_us[i] if i < len(channels_us) else 1500
        val = int(round((us - 1500) * 819.2 / 500.0 + 992))
        val = max(172, min(1811, val))
        bits |= (val & 0x7FF) << (11 * i)

    payload = bits.to_bytes(22, byteorder='little')
    frame_type = b'\x16'  # CRSF_FRAMETYPE_RC_CHANNELS_PACKED
    crc = crsf_crc8(frame_type + payload)
    return b'\xEE\x18' + frame_type + payload + bytes([crc])


# ==========================================
# MAIN GROUND CONTROL STATION GUI
# ==========================================
class UAVGroundStation:
    def __init__(self, root):
        self.root = root
        self.root.title("Felinus Minimus UAV - ELRS Ground Control Station")
        self.root.geometry("640x580")
        self.root.configure(bg="#181824")

        self.ser = None
        self.joystick = None
        self.is_connected = False

        # 16 RC Channels in microseconds
        # CH1: Roll, CH2: Pitch, CH3: Throttle, CH4: Yaw (LT/RT), CH5: Arm, CH6: Mode
        self.channels = [1500, 1500, 1000, 1500, 1000, 1000] + [1500] * 10

        self.armed = False
        self.flight_mode = "MANUAL (ANGLE)"
        self.cruise_throttle = 1000
        self.deadzone = 0.08
        self.prev_buttons = {}

        pygame.init()
        pygame.joystick.init()

        self.build_ui()
        self.refresh_ports()
        self.check_controller()
        self.update_loop()

    def build_ui(self):
        style = ttk.Style()
        style.theme_use('clam')
        style.configure("TProgressbar", thickness=22, troughcolor="#282838", background="#00d2ff")

        # --- TOP BAR: SERIAL CONNECTION ---
        conn_frame = tk.LabelFrame(self.root, text=" 1. ESP32 ELRS TX Connection ", fg="#00d2ff", bg="#181824", font=("Segoe UI", 10, "bold"), padx=10, pady=8)
        conn_frame.pack(fill="x", padx=15, pady=10)

        tk.Label(conn_frame, text="COM Port:", fg="white", bg="#181824").pack(side="left", padx=5)
        self.port_combo = ttk.Combobox(conn_frame, width=15, state="readonly")
        self.port_combo.pack(side="left", padx=5)

        tk.Label(conn_frame, text="Baud:", fg="white", bg="#181824").pack(side="left", padx=5)
        self.baud_combo = ttk.Combobox(conn_frame, values=["420000", "400000", "115200"], width=10, state="readonly")
        self.baud_combo.set("420000")
        self.baud_combo.pack(side="left", padx=5)

        tk.Button(conn_frame, text="Refresh", command=self.refresh_ports, bg="#323248", fg="white", relief="flat").pack(side="left", padx=5)
        self.conn_btn = tk.Button(conn_frame, text="CONNECT TX", command=self.toggle_serial, bg="#00b894", fg="white", font=("Segoe UI", 9, "bold"), width=14, relief="flat")
        self.conn_btn.pack(side="right", padx=5)

        # --- CONTROLLER STATUS ---
        self.joy_label = tk.Label(self.root, text="🎮 Searching for Xbox Controller...", fg="#fdcb6e", bg="#181824", font=("Segoe UI", 10, "bold"))
        self.joy_label.pack(pady=2)

        # --- CHANNEL BARS ---
        bars_frame = tk.LabelFrame(self.root, text=" 2. Live RC Channels (CRSF Output) ", fg="#00d2ff", bg="#181824", font=("Segoe UI", 10, "bold"), padx=15, pady=10)
        bars_frame.pack(fill="x", padx=15, pady=8)

        self.bar_widgets = {}
        channel_names = [
            ("CH1 - Roll (Right Stick X)", 0),
            ("CH2 - Pitch (Right Stick Y)", 1),
            ("CH3 - Throttle (Left Stick UP + LB/RB)", 2),
            ("CH4 - Rudder / Yaw (LT Left / RT Right)", 3)
        ]

        for label_text, idx in channel_names:
            row = tk.Frame(bars_frame, bg="#181824")
            row.pack(fill="x", pady=4)
            tk.Label(row, text=label_text, fg="#dcdde1", bg="#181824", width=32, anchor="w", font=("Segoe UI", 9)).pack(side="left")
            bar = ttk.Progressbar(row, orient="horizontal", length=210, mode="determinate", maximum=1000)
            bar.pack(side="left", padx=10)
            val_lbl = tk.Label(row, text="1500 µs", fg="#00d2ff", bg="#181824", width=10, font=("Consolas", 10, "bold"))
            val_lbl.pack(side="left")
            self.bar_widgets[idx] = (bar, val_lbl)

        # --- ARM & FLIGHT MODES ---
        mode_frame = tk.LabelFrame(self.root, text=" 3. Flight Mode & Arming (Click or Use Xbox Buttons) ", fg="#00d2ff", bg="#181824", font=("Segoe UI", 10, "bold"), padx=15, pady=10)
        mode_frame.pack(fill="x", padx=15, pady=8)

        self.arm_btn = tk.Button(mode_frame, text="DISARMED (Press START or Click to Arm)", command=self.toggle_arm, bg="#d63031", fg="white", font=("Segoe UI", 11, "bold"), pady=6, relief="flat")
        self.arm_btn.pack(fill="x", pady=6)

        btn_row = tk.Frame(mode_frame, bg="#181824")
        btn_row.pack(fill="x", pady=6)

        self.btn_manual = tk.Button(btn_row, text="[A] MANUAL / ANGLE\n(1000 µs)", command=lambda: self.set_mode(1000, "MANUAL (ANGLE)"), bg="#0984e3", fg="white", font=("Segoe UI", 9, "bold"), width=20, pady=6, relief="flat")
        self.btn_manual.pack(side="left", expand=True, padx=3)

        self.btn_loiter = tk.Button(btn_row, text="[X] LOITER / RTH\n(1500 µs)", command=lambda: self.set_mode(1500, "LOITER / RTH"), bg="#323248", fg="white", font=("Segoe UI", 9, "bold"), width=20, pady=6, relief="flat")
        self.btn_loiter.pack(side="left", expand=True, padx=3)

        self.btn_auto = tk.Button(btn_row, text="[Y] AUTONOMOUS WP\n(2000 µs)", command=lambda: self.set_mode(2000, "AUTONOMOUS MISSION"), bg="#323248", fg="white", font=("Segoe UI", 9, "bold"), width=20, pady=6, relief="flat")
        self.btn_auto.pack(side="left", expand=True, padx=3)

        # --- CONTROLS CHEAT SHEET ---
        help_text = (
            "🎮 XBOX CONTROLS:  Right Stick = Roll/Pitch  |  LT / RT = Rudder (Yaw)  |  Left Stick UP = Manual Throttle\n"
            "🔒 CRUISE THROTTLE:  Tap [RB] +5% Cruise  |  Tap [LB] -5% Cruise  |  Press [B] = Instant 0% Throttle Cut"
        )
        tk.Label(self.root, text=help_text, fg="#8888a0", bg="#181824", font=("Segoe UI", 8), justify="center").pack(pady=5)

    def refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo['values'] = ports
        if ports:
            self.port_combo.set(ports[0])

    def toggle_serial(self):
        if not self.is_connected:
            port = self.port_combo.get()
            baud = int(self.baud_combo.get())
            if not port:
                messagebox.showwarning("No Port", "Select your ESP32 COM port first!")
                return
            try:
                self.ser = serial.Serial(port, baud, timeout=0)
                self.is_connected = True
                self.conn_btn.config(text="DISCONNECT", bg="#d63031")
            except Exception as e:
                messagebox.showerror("Connection Error", f"Could not open {port}:\n{e}")
        else:
            self.is_connected = False
            if self.ser:
                self.ser.close()
            self.conn_btn.config(text="CONNECT TX", bg="#00b894")

    def check_controller(self):
        pygame.event.pump()
        if pygame.joystick.get_count() > 0 and self.joystick is None:
            self.joystick = pygame.joystick.Joystick(0)
            self.joystick.init()
            self.joy_label.config(text=f"🎮 Connected: {self.joystick.get_name()}", fg="#00b894")
        elif pygame.joystick.get_count() == 0:
            self.joystick = None
            self.joy_label.config(text="🎮 No Xbox Controller Detected (Plug in via USB/Bluetooth)", fg="#fdcb6e")
        self.root.after(2000, self.check_controller)

    def apply_deadzone(self, val):
        return 0.0 if abs(val) < self.deadzone else val

    def toggle_arm(self):
        self.armed = not self.armed
        if self.armed:
            self.channels[4] = 2000
            self.arm_btn.config(text="⚠️ ARMED - MOTOR LIVE (Press START or Click to Disarm)", bg="#00b894")
        else:
            self.channels[4] = 1000
            self.cruise_throttle = 1000
            self.arm_btn.config(text="DISARMED (Press START or Click to Arm)", bg="#d63031")

    def set_mode(self, us_val, mode_name):
        self.channels[5] = us_val
        self.flight_mode = mode_name
        self.btn_manual.config(bg="#0984e3" if us_val == 1000 else "#323248")
        self.btn_loiter.config(bg="#e17055" if us_val == 1500 else "#323248")
        self.btn_auto.config(bg="#6c5ce7" if us_val == 2000 else "#323248")

    def button_just_pressed(self, btn_idx):
        if not self.joystick or btn_idx >= self.joystick.get_numbuttons():
            return False
        current = self.joystick.get_button(btn_idx)
        prev = self.prev_buttons.get(btn_idx, 0)
        self.prev_buttons[btn_idx] = current
        return current == 1 and prev == 0

    def update_loop(self):
        pygame.event.pump()

        if self.joystick:
            try:
                # Standard Windows SDL2 Xbox Controller Axes:
                # Axis 1: Left Stick Y (-1.0 is UP, +1.0 is DOWN) -> Manual Throttle
                # Axis 2: Right Stick X (-1.0 Left, +1.0 Right)   -> Roll
                # Axis 3: Right Stick Y (-1.0 UP, +1.0 DOWN)      -> Pitch
                # Axis 4: Left Trigger (LT: -1.0 released to +1.0 pulled) -> Rudder Left
                # Axis 5: Right Trigger (RT: -1.0 released to +1.0 pulled) -> Rudder Right
                num_axes = self.joystick.get_numaxes()

                left_y_raw = self.apply_deadzone(self.joystick.get_axis(1)) if num_axes > 1 else 0.0
                roll_raw = self.apply_deadzone(self.joystick.get_axis(2)) if num_axes > 2 else 0.0
                pitch_raw = -self.apply_deadzone(self.joystick.get_axis(3)) if num_axes > 3 else 0.0
                lt_raw = self.joystick.get_axis(4) if num_axes > 4 else -1.0
                rt_raw = self.joystick.get_axis(5) if num_axes > 5 else -1.0

                # 1. Roll & Pitch (Right Stick) -> 1000..2000us
                self.channels[0] = int(1500 + roll_raw * 500)
                self.channels[1] = int(1500 + pitch_raw * 500)

                # 2. Rudder / Yaw (LT & RT Triggers combined) -> 1000..2000us
                lt_norm = max(0.0, (lt_raw + 1.0) / 2.0)  # 0.0 to 1.0
                rt_norm = max(0.0, (rt_raw + 1.0) / 2.0)  # 0.0 to 1.0
                yaw_combined = rt_norm - lt_norm          # -1.0 (Full Left) to +1.0 (Full Right)
                self.channels[3] = int(1500 + yaw_combined * 500)

                # 3. Manual Throttle (Pushing Left Stick UP) -> 1000..2000us
                # Since pushing UP on Left Stick produces negative values (0.0 to -1.0):
                stick_up = max(0.0, -left_y_raw)
                stick_throttle = int(1000 + stick_up * 1000)

                # Buttons:
                # 0 = A (Manual), 1 = B (Throttle Cut), 2 = X (Loiter/RTH), 3 = Y (Autonomous)
                # 4 = LB (-5% Cruise), 5 = RB (+5% Cruise), 7 = Start (Arm Toggle)
                if self.button_just_pressed(0):
                    self.set_mode(1000, "MANUAL (ANGLE)")
                if self.button_just_pressed(2):
                    self.set_mode(1500, "LOITER / RTH")
                if self.button_just_pressed(3):
                    self.set_mode(2000, "AUTONOMOUS MISSION")
                if self.button_just_pressed(1):  # B Button = Instant Throttle Cut
                    self.cruise_throttle = 1000
                if self.button_just_pressed(4):  # LB = Decrease Cruise Throttle
                    self.cruise_throttle = max(1000, self.cruise_throttle - 50)
                if self.button_just_pressed(5):  # RB = Increase Cruise Throttle
                    self.cruise_throttle = min(2000, self.cruise_throttle + 50)
                if self.button_just_pressed(7):  # Start Button = Arm/Disarm
                    self.toggle_arm()

                # Final Throttle is whichever is higher: Cruise Throttle or Left Stick UP
                self.channels[2] = max(self.cruise_throttle, stick_throttle) if self.armed else 1000

            except Exception:
                pass

        # Update GUI Progress Bars
        for idx in range(4):
            us_val = self.channels[idx]
            bar, lbl = self.bar_widgets[idx]
            bar['value'] = us_val - 1000
            lbl.config(text=f"{us_val} µs")

        # Send CRSF Packet over Serial at 100Hz
        if self.is_connected and self.ser and self.ser.is_open:
            try:
                packet = pack_crsf_rc_channels(self.channels)
                self.ser.write(packet)
            except Exception:
                self.toggle_serial()

        self.root.after(10, self.update_loop)


if __name__ == "__main__":
    root = tk.Tk()
    app = UAVGroundStation(root)
    root.mainloop()