# ==============================================================================
# PROGRAM KONTROL ROBOT DELTA (GUI + DETEKSI HAILO)
# Versi Gabungan (1.0)
# ==============================================================================

# --- Impor untuk GUI (Tkinter) ---
from __future__ import annotations
import tkinter as tk
from tkinter import simpledialog, messagebox
from typing import Dict, List, Tuple
import os
import math
import time
import sys
from pathlib import Path 

import csv                             # ADDED: csv import for CSV logging. (FIX)
from datetime import datetime         # ADDED: datetime for timestamps. (FIX)

# --- Impor untuk Serial, Threading, dan Queue ---
import serial
import threading
import queue # Penting untuk transfer video antar thread

# --- Impor untuk Kamera dan Gambar (GUI) ---
try:
    from PIL import Image, ImageTk
    PIL_AVAILABLE = True
except ImportError:
    PIL_AVAILABLE = False

try:
    import cv2
    CAMERA_AVAILABLE = True
except ImportError:
    CAMERA_AVAILABLE = False
    
# --- Impor untuk Deteksi Hailo AI (GStreamer) ---
try:
    import gi
    gi.require_version('Gst', '1.0')
    from gi.repository import Gst, GLib
    import hailo
    import numpy as np
    from hailo_apps_infra.hailo_rpi_common import (
        get_caps_from_pad,
        get_numpy_from_buffer,
        app_callback_class,
    )
    from hailo_apps_infra import hailo_rpi_common
    from hailo_apps_infra.detection_pipeline import GStreamerDetectionApp
    from hailo_apps_infra.gstreamer_app import disable_qos
    HAILO_AVAILABLE = True
except ImportError as e:
    print(f"[ERROR HAILO] Gagal mengimpor pustaka Hailo/GStreamer: {e}")
    print("Fitur deteksi AI tidak akan berfungsi.")
    HAILO_AVAILABLE = False

# ==============================================================================
# PENGATURAN GLOBAL
# ==============================================================================
# !!! PENTING: Ubah eeini sesuai dengan port Arduino Anda
SERIAL_PORT = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'  # Untuk Linux/Mac. Gunakan 'COM3' (atau COM lain) untuk Windows
SERIAL_BAUDRATE = 115200
# ==============================================================================
# KELAS DAN FUNGSI DARI DETEKSI HAILO
# (Ditempatkan di luar kelas GUI agar mudah diakses oleh GStreamer)
# ==============================================================================

if HAILO_AVAILABLE:
    # 1. Kelas Kustom untuk Menyimpan Data Pengguna (untuk Hailo)
    class user_app_callback_class(app_callback_class):
        def __init__(self):
            super().__init__()
            self.ser = None              # Objek koneksi serial (dibagikan dari GUI)
            self.previous_state = None   # Status terakhir ('E', 'F', 'R')
            self.frame_queue = None      # Queue untuk mengirim frame video ke GUI
            self.gstreamer_loop = None   # Referensi ke GLib MainLoop

    # 2. Fungsi Callback Deteksi (Jantung Logika Deteksi)
    # Pastikan variabel global ini ada atau definisikan di dalam fungsi
    FRAME_SKIP_COUNTER = 0 

    def app_callback(pad, info, user_data):
        """
        MODIFIKASI ANTI-FREEZE:
        1. Frame Skipping: Hanya kirim 1 frame setiap 3 frame.
        2. Pre-Resize: Kecilkan gambar SEBELUM masuk antrian.
        3. Logika Deteksi: Tetap berjalan di SETIAP frame.
        """
        global FRAME_SKIP_COUNTER
        
        buffer = info.get_buffer()
        if buffer is None:
            return Gst.PadProbeReturn.OK

        # =========================================================
        # BAGIAN 1: VIDEO (DIOPTIMALKAN)
        # =========================================================
        try:
            FRAME_SKIP_COUNTER += 1
            
            # HANYA kirim ke GUI jika ini adalah frame ke-3 (mengurangi beban 66%)
            if FRAME_SKIP_COUNTER % 3 == 0:
                
                format, width, height = get_caps_from_pad(pad)
                if format and width and height:
                    frame = get_numpy_from_buffer(buffer, format, width, height)
                    
                    # Cek apakah antrian Penuh?
                    if user_data.frame_queue:
                        # Jika Penuh, BUANG frame lama biar tidak macet (Anti-Lag)
                        if user_data.frame_queue.full():
                            try:
                                user_data.frame_queue.get_nowait() # Buang 1
                            except queue.Empty:
                                pass

                        # Resize DINI (Optimasi Berat)
                        # Ubah ukuran ke 320x240 (atau ukuran kecil lainnya) DI SINI
                        # Ini jauh lebih ringan daripada mengirim HD frame ke GUI
                        frame_bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                        frame_small = cv2.resize(frame_bgr, (320, 240), interpolation=cv2.INTER_NEAREST)
                        
                        # Masukkan frame kecil ke antrian
                        user_data.frame_queue.put_nowait(frame_small)
                        
            # Reset counter biar tidak overflow (opsional, python handle angka besar)
            if FRAME_SKIP_COUNTER > 1000:
                FRAME_SKIP_COUNTER = 0

        except Exception as e:
            pass
        # --- AKHIR MODIFIKASI ---

        # Dapatkan semua hasil deteksi dari buffer
        roi = hailo.get_roi_from_buffer(buffer)
        detections = roi.get_objects_typed(hailo.HAILO_DETECTION)

        empty_count = 0
        fill_count = 0
        result_count = 0
        
        for detection in detections:
            label = detection.get_label().lower() # Pastikan lowercase
            if label == "empty":
                empty_count += 1
            elif label == "fill":
                fill_count += 1
            elif label == "result":
                result_count += 1
                
        current_state = None

        # Aturan 1: Kondisi "Fill"
        if fill_count == 2 and empty_count == 0 and result_count == 0:
            current_state = 'F'
            print("Status Meja: FILL (Siap Cetak)")

        # Aturan 2: Kondisi "Result"
        elif (result_count == 2 and empty_count == 0 and fill_count == 0):
            current_state = 'R'
            print("Status Meja: RESULT (Selesai/Siap Ambil)")
            
        # Aturan 3: Kondisi "Empty"
        elif (empty_count == 2 and fill_count == 0 and result_count == 0):
            current_state = 'E'
            print("Status Meja: EMPTY (Palet Kosong)")

        # Aturan 4: Default / Transisi -> (MODIFIKASI: Diubah ke 'E' agar lebih aman)
        else:
            current_state = None # Default aman adalah 'Empty' / 'Tidak Siap'
            print("Status Meja: TRANSISI (Belum Siap)")

        # Kirim perintah ke Arduino HANYA JIKA status berubah
        if current_state and current_state != user_data.previous_state:
            if user_data.ser and user_data.ser.is_open:
                try:
                    command_to_send = current_state.encode('utf-8')
                    user_data.ser.write(command_to_send)
                    user_data.previous_state = current_state
                    print(f">>> STATUS BERUBAH! Perintah '{current_state}' dikirim ke Arduino. <<<")
                except Exception as e:
                    print(f"Gagal mengirim data serial (dari callback): {e}")
            else:
                print("Peringatan (callback): Koneksi serial tidak tersedia.")
                
        return Gst.PadProbeReturn.OK

# ==============================================================================
# KELAS APLIKASI GUI UTAMA
# ==============================================================================

class RobotControllerApp:
    # ... (Konstanta Kategori tetap sama) ...
    CATEGORIES: Dict[str, List[str]] = {
        "Speed": ["Low", "Mid", "High"],
        "Component": ["Sockliner", "Heelpatch", "Tongue"],
    }
    
    # ... (Variabel Class-level tetap sama) ...
    robot_berjalan: bool = False
    current_kategori: str | None = None
    selected_categories: List[str] = []
    ordered_categories: List[str] = []
    manual_counter: int = 0
    stop_timer_id: str | None = None
    update_timer_id: str | None = None 
    input_handler: TerminalInputHandler | None = None
    csv_log_timer_id: str | None = None
    pick_mode_active: bool = False

    def __init__(self, master: tk.Tk):
        self.master = master
        master.title("Robot Delta - Controller (v2.0 Gabungan)")
        master.configure(bg="#f0f8ff")
        master.geometry("1543x863") 
        master.resizable(True, True)
        
        # --- Variabel Modifikasi untuk Penggabungan ---
        self.arduino: serial.Serial | None = None
        self.current_tk_image = None
        
        # Inisialisasi untuk Hailo
        self.hailo_app = None             # Objek GStreamerDetectionApp
        self.hailo_user_data = None       # Objek user_app_callback_class
        self.hailo_thread = None          # Objek Thread untuk deteksi
        self.gstreamer_loop = None      # Objek GLib.MainLoop
        self.frame_queue = queue.Queue(maxsize=1) # Antrian video

        self.serial_thread = None
        self.serial_stop_event = threading.Event()
        
        # <<< MODIFIKASI UTAMA: CSV logging related - Gunakan nama file unik
        self.csv_lock = threading.Lock()
        self.csv_buffer: List[List[str]] = [] # NEW: Buffer to hold log entries when file is locked
        
        base_dir = Path(__file__).resolve().parent 
        log_dir = os.path.join(base_dir, "log_robot") # Nama folder log Anda

        # 2. Buat folder log jika belum ada
        try:
            os.makedirs(log_dir, exist_ok=True) # exist_ok=True mencegah error jika folder sudah ada
            print(f"[CSV] Folder log dipastikan ada di: {log_dir}")
        except Exception as e:
            print(f"[CSV ERROR] Gagal membuat folder log: {e}")
            # Jika gagal, kembali simpan di folder saat ini
            log_dir = os.getcwd()

        # Buat nama file unik berdasarkan timestamp saat ini
        timestamp_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_path = os.path.join(log_dir, f"robot_delta_data_{timestamp_str}.csv")
                
        # Inisialisasi CSV (buat header jika belum ada)
        self.init_csv()
        # Log aplikasi start
        self.log_csv(event="app_start", speed="", component="", state="IDLE", detail=f"Application launched. Logging to {os.path.basename(self.csv_path)}")
        # >>> MODIFIKASI SELESAI
        
        self.setup_icon()
        self.create_widgets() 
        
        # Hubungkan ke Arduino
        self.initialize_serial()
        
        # Siapkan aplikasi Hailo (tapi jangan jalankan)
        # if HAILO_AVAILABLE:
        #     self.initialize_hailo_app()
        # else:
        #     self.camera_label.config(text="[ERROR] Pustaka Hailo AI tidak ditemukan.", 
        #                              fg="red", bg="black", font=("Arial", 12))

        # Siapkan aplikasi Hailo (tapi jangan jalankan)
        if not HAILO_AVAILABLE:
            self.camera_label.config(text="[ERROR] Pustaka Hailo AI tidak ditemukan.", 
                                    fg="red", bg="black", font=("Arial", 12))
        # Mulai loop pembaruan GUI
        self.update_status_labels()
        self.update_camera_feed() # Ini sekarang akan membaca dari frame_queue
        self.update_digital_display()

        master.protocol("WM_DELETE_WINDOW", self.on_closing)
        
        # Terminal input (jika masih diperlukan)
        self.input_handler = TerminalInputHandler(self)
        self.input_handler.start()
        self.log_csv_periodic()

    def initialize_serial(self):
        """Mencoba terhubung ke port serial Arduino (HANYA SEKALI)."""
        try:
            self.arduino = serial.Serial(SERIAL_PORT, SERIAL_BAUDRATE, timeout=1)
            print(f"[SERIAL] Berhasil terhubung ke {SERIAL_PORT} @ {SERIAL_BAUDRATE} baud.")
            # time.sleep(2) 

            self.serial_stop_event.clear() 
            self.serial_thread = threading.Thread(target=self.serial_reader_thread, daemon=True)
            self.serial_thread.start()

        except serial.SerialException as e:
            print(f"[SERIAL ERROR] Gagal terhubung ke {SERIAL_PORT}: {e}")
            print("[SERIAL] Aplikasi berjalan dalam mode simulasi (tanpa Arduino).")
            self.arduino = None

    def initialize_hailo_app(self):
        """
        MODIFIKASI: Sekarang membuat instance baru setiap kali dipanggil
        dan mengembalikan status sukses (True/False).
        """
        if not HAILO_AVAILABLE:
            return False

        print("[HAILO] Menginisialisasi aplikasi GStreamer...")
        # Pengaturan environment (diambil dari detection.py)
        try:
            project_root = Path(__file__).resolve().parent.parent
            env_file     = project_root / "setup_env.sh"
            os.environ["HAILO_ENV_FILE"] = str(env_file)
        except Exception:
            print("[HAILO] Peringatan: Gagal mengatur .env file. Lanjutkan...")

        # 1. Buat instance data pengguna BARU
        self.hailo_user_data = user_app_callback_class()

        # 2. Bagikan sumber daya
        self.hailo_user_data.ser = self.arduino         # Bagikan koneksi serial
        self.hailo_user_data.frame_queue = self.frame_queue # Bagikan antrian video

        # 3. Buat aplikasi GStreamer BARU
        try:
            # PENTING: app_callback adalah fungsi global (tanpa 'self.')
            self.hailo_app = GStreamerDetectionApp(app_callback, self.hailo_user_data)
            print("[HAILO] Aplikasi GStreamer berhasil dibuat.")
            return True # <-- Sukses
        except Exception as e:
            print(f"[HAILO ERROR] Gagal membuat GStreamerDetectionApp: {e}")
            self.hailo_app = None
            self.hailo_user_data = None # Pastikan dibersihkan
            self.camera_label.config(text=f"[HAILO ERROR] {e}", fg="red", bg="black")
            return False # <-- Gagal

    def send_serial_command(self, command: str):
        """Mengirim satu karakter perintah ke Arduino (thread-safe)."""
        if self.arduino and self.arduino.is_open:
            try:
                self.arduino.write(command.encode('utf-8')) 
                print(f"[SERIAL] Perintah terkirim: '{command}'")
            except serial.SerialException as e:
                print(f"[SERIAL ERROR] Gagal mengirim perintah '{command}': {e}")
        else:
            print(f"[SERIAL SIM] (Tidak terhubung) Perintah: '{command}'")

  # [MODIFIKASI BARU] Fungsi untuk thread pembaca serial
    def serial_reader_thread(self):
        """
        Berjalan di thread terpisah, HANYA untuk mendengarkan data dari Arduino.
        Ini akan menangkap semua balasan "ACK", "NACK", dan "DONE".
        """
        print("[SERIAL_READER] Thread pembaca serial dimulai.")
        while not self.serial_stop_event.is_set():
            if not self.arduino or not self.arduino.is_open:
                # Tunggu jika koneksi terputus atau belum siap
                time.sleep(0.5)
                continue
            
            try:
                # readline() akan memblokir sampai baris baru ('\n') diterima
                line_bytes = self.arduino.readline()
                
                if line_bytes:
                    decoded_line = line_bytes.decode('utf-8').strip()
                if decoded_line:
                    # Cetak balasan dari Arduino ke terminal Python
                    print(f"[ARDUINO SAYS]: {decoded_line}")
                    
                    # CONTOH MASA DEPAN:
                    # if "NACK:" in decoded_line:
                    #   self.status_label.config(text=f"Error Arduino: {decoded_line}")
                    
            except serial.SerialException:
                print("[SERIAL_READER] Error: Koneksi serial terputus. Menutup thread.")
                break # Keluar dari loop while
            except Exception as e:
                # Tangani error lain (misal: decode error) jika thread belum dihentikan
                if not self.serial_stop_event.is_set():
                    print(f"[SERIAL_READER] Error aneh: {e}")
                    time.sleep(0.1)

        print("[SERIAL_READER] Thread pembaca serial berhenti.")
    # >>> AKHIR MODIFIKASI
     
     # <<< MODIFIKASI: Fungsi CSV logging dengan Log Buffer
    def init_csv(self):
        """Buat file CSV jika belum ada, tulis header."""
        try:
            # Karena nama file unik, ini selalu membuat file baru
            with open(self.csv_path, mode='w', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow(["timestamp", "event", "speed", "component", "accounting", "state", "detail"])
            print(f"[CSV] Created new CSV: {os.path.basename(self.csv_path)}")
        except Exception as e:
            # Jika ada masalah izin, set path ke None untuk mencegah logging lebih lanjut
            print(f"[CSV ERROR] init_csv: Gagal membuat file log: {e}")
            self.csv_path = None

    def log_csv(self, event: str, speed: str, component: str, state: str, detail: str = ""):
        """
        Log a single line to CSV. 
        If PermissionError, buffers the data. Flushes buffer on successful write.
        """
        if not self.csv_path:
            return

        # Prepare the current row
        current_row = [datetime.now().isoformat(timespec='seconds'), event, speed, component, str(self.manual_counter), state, detail]
        
        # Use lock for thread safety
        with self.csv_lock:
            
            # 1. ADD TO BUFFER IF IT'S ALREADY BLOCKED
            if self.csv_buffer:
                self.csv_buffer.append(current_row)
            
            # 2. DETERMINE ROWS TO WRITE
            # If buffer is empty, try to write the current row immediately.
            # If buffer is NOT empty, try to write the entire buffer (which already includes the current row).
            rows_to_write_now = self.csv_buffer if self.csv_buffer else [current_row]

            max_retries = 3 
            retry_delay = 0.2
            
            for attempt in range(max_retries):
                try:
                    # Attempt to open the file (this is where the PermissionError will happen)
                    with open(self.csv_path, mode='a', newline='', encoding='utf-8') as f:
                        writer = csv.writer(f)
                        
                        # Write all rows (buffered + current)
                        for row in rows_to_write_now:
                            writer.writerow(row)

                    # 3. SUCCESS (FLUSH BUFFER)
                    if self.csv_buffer:
                        # Success means all buffered rows were written. Clear the buffer.
                        self.csv_buffer.clear()
                        # Clean up terminal warning line
                        sys.stdout.write("\r" + " " * 80 + "\r") 
                        sys.stdout.flush()
                        
                    return

                except PermissionError as e:
                    # 4. FAILURE (START/CONTINUE BUFFERING)
                    
                    if not self.csv_buffer:
                         # This is the first failure for this row (and buffer was empty), start buffering
                         self.csv_buffer.append(current_row)

                    # Print a non-cluttering warning about buffering
                    sys.stdout.write(f"\r[CSV WARNING] File Locked! Buffering data... (Buffer size: {len(self.csv_buffer)})")
                    sys.stdout.flush()

                    if attempt < max_retries - 1:
                        # Wait a little and retry the buffer flush
                        time.sleep(retry_delay) 
                    else:
                        # Final attempt failed. The data is now safe in the buffer.
                        if self.csv_buffer:
                             sys.stdout.write(f"\r[CSV WARNING] File still locked. {len(self.csv_buffer)} events buffered. Close file viewer!\n")
                             sys.stdout.flush()
                        return
                except Exception as e:
                    # Catch other file-related errors
                    print(f"[CSV ERROR] log_csv: General error: {e}")
                    # If this happens, ensure the current row is in the buffer if it's not already
                    if current_row not in self.csv_buffer:
                        self.csv_buffer.append(current_row)
                    return
    # >>> MODIFIKASI SELESAI
 
    
    def setup_icon(self):
        ikon_path = "/home/orin/superbot_ws/src/superbot_core/superbot.png"
        if os.path.exists(ikon_path):
            try:
                icon = tk.PhotoImage(file=ikon_path)
                self.master.iconphoto(True, icon)
            except Exception as e:
                print(f"[!] Gagal memuat ikon: {e}")

    def create_widgets(self):
        # 1. Main Title
        #tk.Label(self.master, text="Robot Delta Controller",
                   #  font=("Helvetica", 16, "bold"), bg="#f0f8ff", fg="#2f4f4f").pack(pady=(10, 5))

        # 2. Main Control Frame (Speed, Status, Component)
        main_robot_frame = tk.Frame(self.master, bg="#f0f8ff")
        main_robot_frame.pack(padx=10, pady=5)
        
        # --- Column 0: Speed Control ---
        self.create_category_controls(main_robot_frame, 0, "Speed", "Speed Control of Delta Robot", 
                                      "Select Speed", "#4682b4")
        
        # --- Column 1: Status Display & Accounting Sockliner ---
        status_listbox_container = tk.Frame(main_robot_frame, bg="#f0f8ff")
        status_listbox_container.grid(row=0, column=1, padx=5, pady=5, sticky="n")

        # Status View Frame (Top of Column 1)
        speed_status_frame = tk.LabelFrame(status_listbox_container, text="Delta Robot Status", 
                                           font=("Arial", 12, "bold"), bg="#f0f8ff", fg="#2f4f4f", padx=10, pady=5, labelanchor="n")
        speed_status_frame.pack(pady=5, padx=5, fill="both", expand=True) 

        tk.Label(speed_status_frame, text="Robot State:", font=("Arial", 11), bg="#f0f8ff", fg="#2f4f4f").grid(row=0, column=0, sticky="w", padx=5, pady=2)
        self.speed_status_label = tk.Label(speed_status_frame, text="IDLE", font=("Arial", 11, "bold"), bg="#f0f8ff", fg="#32cd32")
        self.speed_status_label.grid(row=0, column=1, sticky="e", padx=5, pady=2)
        
        # Accounting Sockliner Frame (Center of Column 1)
        digital_display_frame = tk.LabelFrame(status_listbox_container, text="Accounting Component", font=("Arial", 12, "bold"), bg="#f0f8ff", fg="#2f4f4f",labelanchor="n")
        digital_display_frame.pack(pady=5, padx=5, fill="both", expand=True) 
        
        # Digital Display Label
        self.digital_display_label = tk.Label(digital_display_frame, text="0000", font=("Consolas", 40, "bold"), 
                                             bg=digital_display_frame['bg'], fg="#020202", 
                                             padx=5, pady=10, relief=tk.SUNKEN, width=6)
        self.digital_display_label.pack(expand=True, fill="both")
        
        # --- Column 2: Component Control ---
        self.create_category_controls(main_robot_frame, 2, "Component", "Component Model of Machine", 
                                      "Select Component Model", "#4682b4")
        
        # 3. Camera View (Positioned above buttons)
        camera_frame = tk.LabelFrame(self.master, text="Live View", font=("Arial", 13, "bold"), bg="#f0f8ff", fg="#2f4f4f", 
                                     width=300, height=200, padx=5, pady=5, labelanchor="n")
        camera_frame.pack(pady=(10, 5), padx=10) # Removed fill="x" to limit its size

        camera_frame.pack_propagate(False)
        
        # *** MODIFIKASI: Mengatur width yang lebih kecil (misal: 20) untuk tampilan default ***
        self.camera_label = tk.Label(camera_frame, text="Initializing Camera...", font=("Arial", 14, "bold"), 
                                   bg="black", fg="white") # Lebar 20 karakter, Tinggi 10 baris
        self.camera_label.pack(expand=True, fill="both")

        # 4. Control Buttons
        robot_button_frame = tk.Frame(self.master, bg="#f0f8ff")
        robot_button_frame.pack(pady=(7, 8))

        self.btn_go = tk.Button(robot_button_frame, text="Start", width=10, font=("Arial", 12, "bold"), bg="#32cd32", fg="white", command=self.start_robot)
        self.btn_go.grid(row=0, column=0, padx=5)
        
        tk.Button(robot_button_frame, text="Stop", width=10, font=("Arial", 12, "bold"), bg="#ff8c00", fg="white", command=self.kembali_ke_awal).grid(row=0, column=1, padx=5) 
        tk.Button(robot_button_frame, text="Reset", width=10, font=("Arial", 12, "bold"), bg="#B22222", fg="white", command=self.reset_counter_and_queues).grid(row=0, column=2, padx=5)
        # Menggunakan Checkbutton dengan style 'Toolbutton' agar terlihat seperti tombol
        self.pick_mode_var = tk.IntVar(value=0) # 0 = Off, 1 = On
        
        self.btn_pick_mode = tk.Checkbutton(robot_button_frame, text="Pick Mode: OFF", 
                                           variable=self.pick_mode_var, 
                                           indicatoron=False, # Ini membuatnya terlihat seperti tombol biasa
                                           font=("Arial", 12, "bold"),
                                           bg="#808080", fg="white", selectcolor="#4169E1", # Abu saat mati, Biru Royal saat aktif
                                           width=14,
                                           command=self.toggle_pick_mode,
                                           state=tk.DISABLED) # Default disabled sampai robot Start
        self.btn_pick_mode.grid(row=0, column=3, padx=5)
     
     #   tk.Button(robot_button_frame, text="Initial", width=10, font=("Arial", 12, "bold"), bg="#808080", fg="white", command=self.kembali_ke_initial).grid(row=0, column=3, padx=5) 
     #   tk.Button(robot_button_frame, text="Exit", width=10, font=("Arial", 12, "bold"), bg="#FF5A5A", fg="white", command=self.on_closing).grid(row=0, column=4, padx=5)
        tk.Button(robot_button_frame, text="Shutdown", width=10, font=("Arial", 12, "bold"), bg="#8B0000", fg="white", command=self.shutdown_raspberry_pi).grid(row=0, column=5, padx=5)


        self.status_label = tk.Label(self.master, text="Select speed and component model, then press start.", font=("Arial", 12, "italic"), bg="#f0f8ff", fg="green")
        self.status_label.pack(pady=(5, 8))
        
    def create_category_controls(self, parent_frame, column_index, type_key, frame_text, default_text, color):
        """Creates the Speed or Component control panel."""
        kategori_frame = tk.Frame(parent_frame, bg="#f0f8ff")
        kategori_frame.grid(row=0, column=column_index, padx=5, pady=5, sticky="n")

        # OptionMenu Frame
        menu_frame = tk.LabelFrame(kategori_frame, text=frame_text, font=("Arial", 13, "bold"),
                                   bg="#f0f8ff", fg="#2f4f4f", labelanchor="n", padx=8, pady=4, width=190)
        menu_frame.grid(row=0, column=0, padx=4, pady=4, sticky="n")

        # OptionMenu
        options = [default_text] + self.CATEGORIES[type_key]
        var = tk.StringVar(menu_frame)
        var.set(options[0])

        handler = self.speed_selected_handler if type_key == "Speed" else self.Component_selected_handler
        options_menu = tk.OptionMenu(menu_frame, var, *options, command=handler)
        options_menu.config(width=25, font=("Arial", 10, "bold"), bg=color, fg="white")
        options_menu.pack(pady=10, padx=5)

        # Store var for later reset
        if type_key == "Component":
            self.Component_selected_var = var
        else:
            self.speed_selected_var = var

        # Listbox Frame
        listbox_frame = tk.LabelFrame(kategori_frame, text=f"Input {type_key}", 
                                      font=("Arial", 11, "bold"), bg="#f0f8ff", fg="#2f4f4f", padx=5, pady=2, labelanchor="n")
        listbox_frame.grid(row=1, column=0, padx=4, pady=4, sticky="n")

        listbox = tk.Listbox(listbox_frame, width=29, height=1, font=("Arial", 11), justify="center") 
        listbox.pack(expand=True, fill="both")
        
        # Store listbox for later use
        if type_key == "Component":
            self.listbox_Component_goals = listbox
            listbox.bind('<<ListboxSelect>>', lambda evt: self.listbox_speed_goals.selection_clear(0, tk.END))
        else:
            self.listbox_speed_goals = listbox
            listbox.bind('<<ListboxSelect>>', lambda evt: self.listbox_Component_goals.selection_clear(0, tk.END))

        # Remove Button
        tk.Button(kategori_frame, text=f"Remove {type_key}", width=23, font=("Arial", 12, "bold"),
                   bg="#ff4500", fg="white", padx=5, pady=3,
                   command=lambda k=type_key: self.hapus_kategori(k)).grid(row=2, column=0, pady=10)

    # --- Utility Functions (Sisanya tidak berubah) ---
    # ... [kirim_goal, Component_selected_handler, speed_selected_handler, hapus_kategori] ...
    
    def kirim_goal(self, type: str, value: str, replace_existing: bool = False):
        """Adds a goal to the queue and the appropriate listbox.
             If replace_existing is True, all current goals of the same type are removed first.
        """
        kategori_key = f"{type}_{value}"
        
        if type in self.CATEGORIES and value in self.CATEGORIES[type]:
            
            if replace_existing:
                # Find and remove existing goals of this type
                goals_to_remove = [item for item in self.selected_categories if item.startswith(f"{type}_")]
                
                # Remove from internal list
                for goal in goals_to_remove:
                    self.selected_categories.remove(goal)
                    if goal in self.ordered_categories: 
                        self.ordered_categories.remove(goal)
                
                # Clear the corresponding listbox (visually)
                target_listbox = self.listbox_speed_goals if type == "Speed" else self.listbox_Component_goals
                target_listbox.delete(0, tk.END)
                
                # if goals_to_remove:
                #     robot_commander.info(f"Replaced existing {type} goal(s).")

            if kategori_key not in self.selected_categories:
                self.selected_categories.append(kategori_key)
                
                listbox_display = f"[{type}] {value}"
                
                target_listbox = self.listbox_speed_goals if type == "Speed" else self.listbox_Component_goals
                target_listbox.insert(tk.END, listbox_display)
                
                self.status_label.config(text=f"'{listbox_display}' has been added to the queue.")
            else:
                self.status_label.config(text=f"'{kategori_key.replace('_', ' ')}' is already in the queue.")
        else:
            self.status_label.config(text="Invalid category.")

    def Component_selected_handler(self, Component_value: str):
        """Handles Component selection, replacing any existing Component target."""
        if Component_value != "Select Component Model":
            self.kirim_goal("Component", Component_value, replace_existing=True) 
            self.Component_selected_var.set("Select Component Model")
            
    def speed_selected_handler(self, speed_value: str):
        """Handles Speed selection, replacing any existing Speed target."""
        if speed_value != "Select Speed":
            self.kirim_goal("Speed", speed_value, replace_existing=True)
            self.speed_selected_var.set("Select Speed")

    def hapus_kategori(self, type_key: str | None = None):
        """Removes a selected goal from the queue and the listbox."""
        listbox_speed = self.listbox_speed_goals
        listbox_Component = self.listbox_Component_goals
        
        selected_speed_index = listbox_speed.curselection()
        selected_Component_index = listbox_Component.curselection()

        listbox_to_use = None
        selected_index = None
        
        if type_key == "Speed" and selected_speed_index:
            listbox_to_use = listbox_speed
            selected_index = selected_speed_index[0]
        elif type_key == "Component" and selected_Component_index:
            listbox_to_use = listbox_Component
            selected_index = selected_Component_index[0]
        elif not type_key: 
            if selected_speed_index:
                listbox_to_use = listbox_speed
                selected_index = selected_speed_index[0]
            elif selected_Component_index:
                listbox_to_use = listbox_Component
                selected_index = selected_Component_index[0]
        
        if not listbox_to_use:
            self.status_label.config(text="Please select a category to remove.")
            return

        listbox_item = listbox_to_use.get(selected_index)
        
        kategori_to_remove = listbox_item.replace('[Speed]', 'Speed').replace('[Component]', 'Component').replace(' ', '_')
        
        if kategori_to_remove in self.selected_categories:
            self.selected_categories.remove(kategori_to_remove)
            
            # Also remove from ordered_categories if present
            if kategori_to_remove in self.ordered_categories:
                self.ordered_categories.remove(kategori_to_remove)
        
        listbox_to_use.delete(selected_index)
        
        # Clear selection on the other listbox
        (listbox_Component if listbox_to_use is listbox_speed else listbox_speed).selection_clear(0, tk.END)
        self.status_label.config(text=f"'{listbox_item}' has been removed from the queue.")

    # ... (Fungsi setup_icon dan create_widgets tidak berubah) ...
    # ... (Salin-tempel fungsi setup_icon, create_widgets, create_category_controls, ...
    # ... kirim_goal, Component_selected_handler, speed_selected_handler, hapus_kategori ...
    # ... dari skrip GUI.py Anda ke sini) ...
    
    # --- FUNGSI KONTROL ROBOT YANG DIMODIFIKASI ---

    # <<< MODIFIKASI: Fungsi untuk logging berkala
    def log_csv_periodic(self):
        """
        Logs current state to CSV every second, regardless of robot state.
        """
        # Ambil nilai terakhir yang dipilih (jika ada)
        speed_goal_list = [item for item in self.selected_categories if item.startswith("Speed_")]
        Component_goal_list = [item for item in self.selected_categories if item.startswith("Component_")]
        speed_val = speed_goal_list[0].split('_')[1] if speed_goal_list else ""
        comp_val = Component_goal_list[0].split('_')[1] if Component_goal_list else ""
        
        # Tentukan status saat ini
        current_state = "RUNNING" if self.robot_berjalan else "IDLE"

        # Log the current state
        self.log_csv(event="periodic_status", 
                     speed=speed_val, 
                     component=comp_val, 
                     state=current_state, 
                     detail="Update")

        # Schedule the next log in 1000ms (1 second). 
        self.csv_log_timer_id = self.master.after(1000, self.log_csv_periodic)
    # >>> MODIFIKASI SELESAI

    # --- Robot Control Logic (MODIFIED) ---


    def toggle_pick_mode(self):
        """
        Dijalankan saat tombol Pick Mode ditekan.
        Hanya berfungsi jika robot sedang RUNNING.
        """
        # Pengaman ganda: Jika robot TIDAK berjalan, paksa ke OFF dan return
        if not self.robot_berjalan:
            self.pick_mode_var.set(0) # Reset visual ke off
            self.btn_pick_mode.config(text="Pick Mode: OFF", bg="#808080")
            print("[PICK MODE] Dibatalkan: Robot harus START dulu.")
            return

        is_on = self.pick_mode_var.get() == 1
        
        if is_on:
            # Kondisi ON: Kirim 'P'
            self.btn_pick_mode.config(text="Pick Mode: ON", bg="#4169E1") # Biru
            self.send_serial_command('P')
            self.pick_mode_active = True
            print("[PICK MODE] ON -> Mengirim command 'P'")
            self.log_csv(event="pick_mode", speed="", component="", state="RUNNING", detail="ON (Sent P)")
        else:
            # Kondisi OFF: Kirim 'S' (Hanya jika robot sedang jalan)
            self.btn_pick_mode.config(text="Pick Mode: OFF", bg="#808080") # Abu
            if self.robot_berjalan:
                self.send_serial_command('G')
                print("[PICK MODE] OFF -> Mengirim command 'S'")
                self.log_csv(event="pick_mode", speed="", component="", state="RUNNING", detail="OFF (Sent S)")
            
            self.pick_mode_active = False

    def start_robot(self):
        """
        MODIFIKASI: Memulai thread deteksi Hailo AI.
        Mengirim 'G' command via serial.
        """
        if self.robot_berjalan:
            self.status_label.config(text="Robot is currently RUNNING. Press Stop to halt.")
            return

        # if not HAILO_AVAILABLE or not self.hailo_app:
        #     self.status_label.config(text="[ERROR] Deteksi Hailo AI tidak siap.")
        #     return
        
        has_speed = any(item.startswith("Speed_") for item in self.selected_categories)
        has_Component = any(item.startswith("Component_") for item in self.selected_categories)

        # 1. Input Validation Check
        if not has_speed and not has_Component:
            self.status_label.config(text="Select speed and component model first.")
            return
        elif not has_speed:
            self.status_label.config(text="Select speed first.")
            return
        elif not has_Component:
            self.status_label.config(text="Select component model first.")
            return
            
        # 2. Setup the initial queue for the 10-second run
        if not self.ordered_categories:
            speed_goal = next(item for item in self.selected_categories if item.startswith("Speed_"))
            Component_goal = next(item for item in self.selected_categories if item.startswith("Component_"))
            # In this scenario, we just need *a* goal to run for 10 seconds. Let's use the Component goal as the primary target for the duration.
            self.ordered_categories = [Component_goal] # Only the Component target is needed for the run duration
            
            self.listbox_speed_goals.selection_clear(0, tk.END)
            self.listbox_Component_goals.selection_clear(0, tk.END)

        if not self.ordered_categories: 
            self.status_label.config(text="Error in internal queue. Please reset.")
            return

        self.current_kategori = self.ordered_categories[0] 

        # 3. Highlight the current goal (Component) and the chosen speed
        Component_type, Component_value = self.current_kategori.split('_')
        speed_goal = next(item for item in self.selected_categories if item.startswith("Speed_"))
        speed_type, speed_value = speed_goal.split('_')
        
        Component_display_text = f"[{Component_type}] {Component_value}"
        speed_display_text = f"[{speed_type}] {speed_value}"

        # Highlight Component
        for i in range(self.listbox_Component_goals.size()):
            if self.listbox_Component_goals.get(i) == Component_display_text:
                self.listbox_Component_goals.selection_set(i)
                break
        # Highlight Speed
        for i in range(self.listbox_speed_goals.size()):
            if self.listbox_speed_goals.get(i) == speed_display_text:
                self.listbox_speed_goals.selection_set(i)
                break
        
        self.status_label.config(text=f"Robot RUNNING to target '{self.current_kategori.replace('_', ' ')}' with Speed {speed_value}...")

        print("[HAILO] Membuat instance GStreamerDetectionApp baru...")
        if not self.initialize_hailo_app(): # Panggil "pembangun"
            print("[HAILO ERROR] Gagal membuat instance Hailo App.")
            self.status_label.config(text="[ERROR] Gagal memulai Hailo.")
            self.robot_berjalan = False # Pastikan tetap 'false'
            self.btn_go.config(text="Start", bg="#32cd32", state=tk.NORMAL)
            return

        # 4. Kirim Perintah Start ke Arduino
        print("\n[RUNNING] Memulai pipeline deteksi Hailo...")
        self.send_serial_command('G')

        # 5. Set state & disable button
        self.robot_berjalan = True
        self.camera_label.config(image="", text="Initializing...", bg="black", fg="white")
        self.btn_go.config(text="Start", bg="#808080", state=tk.DISABLED)
        self.update_status_labels()
        
         # <<< MODIFIKASI: Aktifkan tombol Pick Mode saat START >>>
        self.btn_pick_mode.config(state=tk.NORMAL) 
        # Reset ke OFF saat start baru
        self.pick_mode_var.set(0)
        self.btn_pick_mode.config(text="Pick Mode: OFF", bg="#808080")
        self.pick_mode_active = False
        # >>>
        
        self.update_status_labels()

        # Buat dan mulai thread deteksi
        if not self.hailo_thread or not self.hailo_thread.is_alive():
            print("[THREAD] Membuat thread deteksi baru...")
            self.hailo_thread = threading.Thread(target=self.run_hailo_pipeline, daemon=True)
            self.hailo_thread.start()
        
        self.status_label.config(text="Deteksi AI (Hailo) AKTIF.")
        # Logika timer 10 detik yang lama DIHAPUS karena digantikan deteksi live

        self.log_csv(event="start", speed=speed_value, component=Component_value, state="RUNNING", detail="")


    def run_hailo_pipeline(self):
        """
        Fungsi ini berjalan di THREAD LATAR BELAKANG.
        Fungsi ini SEKARANG menyalin logika setup dari gstreamer_app.py
        untuk memastikan callback terpasang dengan benar.
        """
        if not self.hailo_app:
            print("[THREAD ERROR] Objek Hailo App tidak ada.")
            return

        print("[THREAD] Memulai pipeline manual...")
        try:
            # Buat shortcut ke app
            app = self.hailo_app
            
            # 1. Buat GLib MainLoop (kita kontrol ini)
            self.gstreamer_loop = GLib.MainLoop()
            self.hailo_user_data.gstreamer_loop = self.gstreamer_loop 

            # 2. Setup Bus (disalin dari gstreamer_app.py)
            bus = app.pipeline.get_bus()
            bus.add_signal_watch()
            # Hubungkan bus ke loop kita, BUKAN loop internal app
            bus.connect("message", app.bus_call, self.gstreamer_loop)

            # 3. PASANG PROBE (Logika "paksa" kita)
            # Kita MENGABAIKAN app.options_menu.disable_callback karena GUI kita memerlukannya.
            print("[PROBE] Mencari 'hailo_display' untuk melampirkan callback...")
            hailo_display_sink = app.pipeline.get_by_name("hailo_display")
            
            if hailo_display_sink is None:
                print("[PROBE ERROR] Gagal menemukan 'hailo_display'. Video GUI tidak akan berfungsi.")
            else:
                sink_pad = hailo_display_sink.get_static_pad("sink")
                if not sink_pad:
                    print("[PROBE ERROR] Gagal mendapatkan 'sink' pad dari 'hailo_display'.")
                else:
                    sink_pad.add_probe(Gst.PadProbeType.BUFFER, app_callback, self.hailo_user_data)
                    print("[PROBE SUCCESS] Berhasil melampirkan app_callback ke 'hailo_display' sink pad.")

            # 4. Nonaktifkan QoS (disalin dari gstreamer_app.py)
            if 'disable_qos' in globals():
                print("[THREAD] Menonaktifkan QoS...")
                disable_qos(app.pipeline)
            else:
                print("[THREAD WARNING] Fungsi 'disable_qos' tidak ditemukan.")

            # 5. Tangani RPi Camera jika sumbernya 'rpi' (disalin dari gstreamer_app.py)
            if app.source_type == "rpi":
                # Kita perlu mengimpor picamera_thread juga
                # Untuk saat ini, asumsikan Anda menggunakan USB (sesuai argumen Anda)
                # Jika Anda menggunakan kamera RPi, kita perlu impor tambahan
                print("[THREAD] Sumber 'rpi' terdeteksi, tetapi penanganan thread picam dilewati (jika Anda menggunakan USB, ini normal).")
                # Jika Anda BENAR-BENAR menggunakan kamera RPi, kita perlu impor 'picamera_thread'
                # dan menambahkannya di sini.

            # 6. Set state ke PAUSED untuk inisialisasi (disalin dari gstreamer_app.py)
            app.pipeline.set_state(Gst.State.PAUSED)

            # 7. Set latency (disalin dari gstreamer_app.py)
            new_latency = app.pipeline_latency * Gst.MSECOND
            app.pipeline.set_latency(new_latency)

            # 8. Set state ke PLAYING (disalin dari gstreamer_app.py)
            app.pipeline.set_state(Gst.State.PLAYING)
            print("[THREAD] Pipeline PLAYING. Menjalankan GLib loop...")

            # 9. Jalankan loop yang kita kontrol
            self.gstreamer_loop.run()

        except Exception as e:
            print(f"[THREAD ERROR] Error di GStreamer loop: {e}")
        finally:
            # Cleanup
            if self.hailo_app and hasattr(self.hailo_app, 'pipeline'):
                 self.hailo_app.pipeline.set_state(Gst.State.NULL)
            print("[THREAD] GStreamer pipeline dihentikan.")
            self.gstreamer_loop = None

    def kembali_ke_awal(self):
        """
        MODIFIKASI: Menghentikan robot, thread deteksi,
        membersihkan layar, DAN menghancurkan objek Hailo.
        """

        # 1. Kirim perintah Stop ke Arduino SEGERA
        self.send_serial_command('S')

        self.robot_berjalan = False
        
         # <<< MODIFIKASI: Matikan tombol Pick Mode saat STOP >>>
        self.btn_pick_mode.config(state=tk.DISABLED)
        # Visual reset ke OFF (tapi tidak kirim command 'S' lagi karena sudah dikirim di baris atas)
        self.pick_mode_var.set(0)
        self.btn_pick_mode.config(text="Pick Mode: OFF", bg="#808080")
        self.pick_mode_active = False
        # >>>
        # 1b. Bersihkan frame "zombie" yang mungkin tersisa di queue
        while not self.frame_queue.empty():
            try:
                self.frame_queue.get_nowait()
            except queue.Empty:
                break
        
        # 1c. SEKARANG baru update label. Ini tidak akan ditimpa lagi.
        try:
            self.camera_label.config(image="", text="STOPPED", bg="black", fg="white")
            self.current_tk_image = None
        except Exception:
            pass # GUI mungkin sudah ditutup
        # --- AKHIR MODIFIKASI BARU ---

        # 2. Hentikan GStreamer Loop (jika berjalan)
        if hasattr(self, 'gstreamer_loop') and self.gstreamer_loop and self.gstreamer_loop.is_running():
            print("[STOP] Mengirim sinyal berhenti ke GStreamer loop...")
            self.gstreamer_loop.quit()
        
        # 3. Tunggu thread-nya selesai (dengan timeout)
        if self.hailo_thread and self.hailo_thread.is_alive():
            print("[STOP] Menunggu thread deteksi untuk join...")
            self.hailo_thread.join(timeout=2.0)
            if self.hailo_thread.is_alive():
                print("[STOP WARNING] Thread deteksi gagal berhenti (timeout).")
        self.hailo_thread = None
        
        # --- HANCURKAN OBJEK HAILO ---
        self.hailo_app = None
        self.hailo_user_data = None
        print("[STOP] Objek Hailo telah dibersihkan (None).")
        
        # 4. Hentikan timer dummy (jika ada)
        if self.stop_timer_id is not None:
            self.master.after_cancel(self.stop_timer_id)
            self.stop_timer_id = None
        if self.update_timer_id is not None:
            self.master.after_cancel(self.update_timer_id)
            self.update_timer_id = None
            
        sys.stdout.write(f"\r[TIMER] Stopped manually.                      \n")
        sys.stdout.flush()
        
        # ... (Log CSV) ...
        speed_goal_list = [item for item in self.selected_categories if item.startswith("Speed_")]
        Component_goal_list = [item for item in self.selected_categories if item.startswith("Component_")]
        speed_val = speed_goal_list[0].split('_')[1] if speed_goal_list else ""
        comp_val = Component_goal_list[0].split('_')[1] if Component_goal_list else ""
        self.log_csv(event="stop", speed=speed_val, component=comp_val, state="IDLE", detail="Manual stop")

        # 5. Reset status GUI
        # self.robot_berjalan = False  <-- (Tidak apa-apa ada duplikat, sudah kita pindah ke atas)
        self.current_kategori = None
        self.ordered_categories = []
        
        self.listbox_speed_goals.selection_clear(0, tk.END)
        self.listbox_Component_goals.selection_clear(0, tk.END)
        
        self.btn_go.config(text="Start", bg="#32cd32", state=tk.NORMAL)
        self.status_label.config(text="Robot stop. Deteksi AI dinonaktifkan.")
        self.update_status_labels() # akan memperbarui status visual

    def reset_counter_and_queues(self):
        """Clears all queues and resets the manual counter. Status -> IDLE."""
        self.kembali_ke_awal() 
        self.selected_categories.clear()
        self.listbox_speed_goals.delete(0, tk.END)
        self.listbox_Component_goals.delete(0, tk.END)
        self.manual_counter = 0
        self.update_digital_display()
        self.status_label.config(text="Robot has been reset.")

    def kembali_ke_initial(self):
        """
        MODIFIKASI: Hanya mengirim perintah 'I'. Tidak mengganggu deteksi.
        Mengirim 'I' command via serial.
        """
        # Jangan panggil kembali_ke_awal() agar deteksi tetap berjalan
        self.send_serial_command('I')
        self.status_label.config(text="Robot moving to initial position.")
        
        # Logika timer simulasi 5 detik DIHAPUS agar tidak bentrok
        # Gerakan 'Initial' sekarang dikelola penuh oleh Arduino
        if not self.robot_berjalan:
            self.status_label.config(text="Robot moving to initial position. (Deteksi IDLE)")
        else:
            self.status_label.config(text="Robot moving to initial position. (Deteksi AKTIF)")

        # Log initial command to CSV
        self.log_csv(event="initial", speed="3", component="", state="RUNNING", detail="Going to initial pose")
       
        self.status_label.config(text="Robot moving to initial position.")
        self.btn_go.config(text="Start", bg="#32cd32") 
        self.update_status_labels()

    # --- Fungsi Counter dan Status (Tidak berubah) ---
    # ... (Salin-tempel fungsi update_counter, update_digital_display, update_status_labels ...
    # ... dari skrip GUI.py Anda ke sini) ...

    def update_counter(self, amount: int):
        """Updates the manual counter based on the exact integer input from the terminal."""
        
        if amount < 0:
            print("Ignoring negative input.")
            return

        self.manual_counter = min(9999, self.manual_counter + amount)
        self.update_digital_display()
        print(f"Counter updated: +{amount} -> Total: {self.manual_counter}")
        self.log_csv(event="accounting_update", speed="", component="", state=("RUNNING" if self.robot_berjalan else "IDLE"), detail=f"+{amount}")


    def update_digital_display(self):
        """Updates the digital display with the manual counter value."""
        display_val = f"{self.manual_counter:04d}"
        self.digital_display_label.config(text=display_val)
        
    def update_status_labels(self):
        """Updates the robot status labels only."""
        IDLE_COLOR = "#ff670f"
        ACTIVE_COLOR = "#01ff01" 
        
        new_color = IDLE_COLOR
        new_status_text = "IDLE"

        if self.robot_berjalan:
            new_color = ACTIVE_COLOR
            new_status_text = "RUNNING"
        
        self.speed_status_label.config(text=new_status_text, fg=new_color)
        
        if self.master.winfo_exists():
            self.master.after(100, self.update_status_labels)


    # --- FUNGSI KAMERA YANG DIMODIFIKASI ---

    # def initialize_camera(self):
    #     """
    #     MODIFIKASI: Fungsi ini sekarang tidak melakukan apa-apa.
    #     Inisialisasi kamera ditangani oleh GStreamer/Hailo.
    #     """
    #     print("[CAMERA] Inisialisasi kamera CV2 dilewati. Menunggu feed dari Hailo.")
    #     pass # Hapus semua logika cv2.VideoCapture(0)

    def update_camera_feed(self):
        """
        MODIFIKASI TOTAL: Hanya mencoba membaca queue JIKA self.robot_berjalan True.
        """
        if not self.master.winfo_exists():
            return

        # HANYA coba baca queue JIKA robot sedang berjalan
        if self.robot_berjalan:
            try:
                # Ambil frame (yang sudah kecil dari app_callback)
                frame_bgr = self.frame_queue.get_nowait()
                
                # Konversi warna
                cv2image = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
                
                # Langsung tampilkan (karena sudah di-resize di callback)
                # Jika ingin dipaskan ke lebar label, gunakan resize ringan:
                img_pil = Image.fromarray(cv2image)
                
                # Opsional: Resize lagi HANYA jika perlu menyesuaikan widget
                # img_pil = img_pil.resize((target_width, target_height)) 
                
                img_tk = ImageTk.PhotoImage(image=img_pil)
                self.camera_label.config(image=img_tk, text="") 
                self.current_tk_image = img_tk
            
            except queue.Empty:
                pass 
            except Exception as e:
                print(f"GUI Error: {e}")

        # SELALU JADWALKAN pembaruan berikutnya (tidak peduli robot berjalan/tidak)
        self.master.after(33, self.update_camera_feed) 

    def shutdown_raspberry_pi(self):
        """
        Langkah 1: Logika utama tombol Shutdown.
        Memeriksa status robot sebelum memulai timer shutdown.
        """
        if self.robot_berjalan:
            # Gagal: Robot masih berjalan, tampilkan peringatan
            messagebox.showwarning("Tidak Dapat Mematikan", 
                                   "Robot masih berjalan (RUNNING).\n\n"
                                   "Harap tekan STOP terlebih dahulu sebelum mematikan.",
                                   parent=self.master)
            print("[SHUTDOWN] Dibatalkan: Robot masih berjalan.")
        else:
            # Sukses: Robot sudah IDLE, lanjutkan ke pop-up konfirmasi
            print("[SHUTDOWN] Robot IDLE. Memulai timer konfirmasi...")
            self.show_shutdown_confirmation()

    def show_shutdown_confirmation(self):
        """
        Langkah 2: Membuat pop-up Toplevel (jendela baru) untuk konfirmasi.
        """
        # Buat jendela pop-up baru
        self.shutdown_window = tk.Toplevel(self.master)
        self.shutdown_window.title("Konfirmasi Shutdown")
        
        # Atur agar pop-up ini selalu di atas
        self.shutdown_window.transient(self.master)
        self.shutdown_window.grab_set()
        
        # Atur agar tombol 'X' di pop-up membatalkan shutdown
        self.shutdown_window.protocol("WM_DELETE_WINDOW", self.cancel_shutdown)

        # Inisialisasi variabel timer
        self.shutdown_countdown = 10  # Waktu hitung mundur
        self.shutdown_timer_id = None # Untuk menyimpan ID timer 'after'

        # Buat label untuk menampilkan hitung mundur
        self.shutdown_label = tk.Label(self.shutdown_window, 
                                        text=f"Mematikan Raspberry Pi dalam {self.shutdown_countdown} detik...",
                                        font=("Arial", 14), 
                                        padx=20, pady=20)
        self.shutdown_label.pack()

        # Buat tombol "Cancel"
        cancel_button = tk.Button(self.shutdown_window, 
                                  text="Batalkan Shutdown", 
                                  command=self.cancel_shutdown, 
                                  font=("Arial", 12, "bold"), 
                                  bg="#32cd32", fg="white")
        cancel_button.pack(pady=10, padx=20, fill="x")

        # Mulai hitung mundur
        self.update_shutdown_countdown()

    def update_shutdown_countdown(self):
        """
        Langkah 3: Fungsi yang dipanggil setiap detik untuk memperbarui timer.
        """
        if self.shutdown_countdown > 0:
            # Jika masih > 0, perbarui label dan jadwalkan panggilan berikutnya
            self.shutdown_label.config(text=f"Mematikan Raspberry Pi dalam {self.shutdown_countdown} detik...")
            self.shutdown_countdown -= 1
            self.shutdown_timer_id = self.master.after(1000, self.update_shutdown_countdown)
        
        else:
            # --- MODIFIKASI DIMULAI DI SINI ---
            
            # 1. Beri tahu pengguna bahwa proses cleanup dimulai
            self.shutdown_label.config(text="Membersihkan aplikasi...", fg="blue")
            print("[SHUTDOWN] Timer selesai. Menjalankan cleanup aplikasi...")

            # 2. Panggil fungsi cleanup 'Exit' kita
            #    Ini akan menghentikan thread (jika ada), menutup serial, 
            #    dan menghancurkan jendela GUI.
            try:
                # Kita panggil on_closing TANPA menekan tombol 'S' (karena robot sudah stop)
                # dan TANPA menghancurkan jendela GUI (agar kita bisa lihat)
                
                # Panggil fungsi inti dari on_closing secara manual:
                if self.hailo_thread and self.hailo_thread.is_alive():
                    # Ini seharusnya tidak terjadi, tapi untuk keamanan
                    self.kembali_ke_awal() 
                
                if self.input_handler:
                    self.input_handler.stop()
                    sys.stdout.write("\r\n") 
                    sys.stdout.flush()
                
                if self.arduino and self.arduino.is_open:
                    self.arduino.close()
                    print("[SERIAL] Serial connection closed.")
                
                # Hancurkan jendela pop-up
                self.shutdown_window.destroy()

            except Exception as e:
                print(f"[SHUTDOWN] Error saat cleanup: {e}")

            # 3. Jalankan perintah shutdown
            print("[SHUTDOWN] Cleanup selesai. Menjalankan perintah shutdown OS...")
            os.system("sudo shutdown -h now")
            
            # Hancurkan jendela utama (jika masih ada)
            self.master.destroy()
            # --- AKHIR MODIFIKASI ---

    def cancel_shutdown(self):
        """
        Langkah 4: Dipanggil oleh tombol "Cancel" atau tombol 'X' di pop-up.
        """
        # Batalkan timer 'after' yang sedang berjalan
        if self.shutdown_timer_id:
            self.master.after_cancel(self.shutdown_timer_id)
            self.shutdown_timer_id = None
            
        print("[SHUTDOWN] Shutdown dibatalkan oleh pengguna.")
        
        # Hancurkan jendela pop-up
        try:
            self.shutdown_window.destroy()
        except tk.TclError:
            pass # Jendela mungkin sudah ditutup

    # --- AKHIR FUNGSI BARU ---


    def on_closing(self):
        """Membersihkan semua resource saat menutup jendela."""
        print("\nShutting down application...") 
        
        # 1. Hentikan GStreamer/Hailo thread
        self.kembali_ke_awal()
        
        # 2. Hentikan terminal input thread
        if self.input_handler:
            self.input_handler.stop()
            sys.stdout.write("\r\n") 
            sys.stdout.flush()
        
        # 3. Tutup port serial
        if self.arduino and self.arduino.is_open:
            self.arduino.close()
            print("[SERIAL] Serial connection closed.")
        
        # 4. Hancurkan jendela GUI
        self.master.destroy()

# ==============================================================================
# KELAS & TITIK AWAL EKSEKUSI (Diambil dari GUI.py)
# ==============================================================================

# ... (Salin-tempel kelas TerminalInputHandler dari GUI.py ke sini) ...
# --- (Kelas TerminalInputHandler tidak berubah) ---

class TerminalInputHandler(threading.Thread):
    """Handles terminal input in a non-blocking way."""
    def __init__(self, app_instance):
        super().__init__(daemon=True)
        self.app = app_instance
        self.stop_event = threading.Event()
        print("\n--- Terminal Input Ready ---")
        print("Enter any positive integer (e.g., '1', '5') to add that value to the counter.")
        print("Enter 'exit' or 'quit' to close the app.")
        print("---------------------------\n")

    def run(self):
        while not self.stop_event.is_set():
            sys.stdout.write("Input (integer value): ")
            sys.stdout.flush()
            
            try:
                user_input = sys.stdin.readline().strip() 
                
                if user_input.lower() in ('exit', 'quit'):
                    if self.app.master.winfo_exists():
                        self.app.master.after(0, self.app.on_closing)
                    break 
                
                try:
                    amount_to_add = int(user_input)
                    if amount_to_add < 0:
                        print("Input must be a positive integer.")
                        continue
                    if self.app.master.winfo_exists():
                        self.app.master.after(0, self.app.update_counter, amount_to_add)
                except ValueError:
                    if user_input:
                        print("Invalid input. Please enter an integer (or 'exit'/'quit').")
            except Exception:
                if not self.stop_event.is_set() and self.app.master.winfo_exists():
                    print("Input thread error, stopping.")
                break
    
    def stop(self):
        self.stop_event.set()


if __name__ == "__main__":
    # Peringatan jika ada pustaka yang hilang
    if not PIL_AVAILABLE:
        print("[WARNING] Pillow (PIL) not found. Cannot display camera feed.")
    if not CAMERA_AVAILABLE:
        print("[WARNING] OpenCV (cv2) not found. Cannot display camera feed.")
    if not HAILO_AVAILABLE:
        print("[WARNING] Pustaka Hailo AI/GStreamer tidak ditemukan. Fitur deteksi AI akan dinonaktifkan.")
        
    # Salin-tempel fungsi-fungsi yang dibutuhkan oleh GUI.py
    # (setup_icon, create_widgets, create_category_controls, kirim_goal, 
    # Component_selected_handler, speed_selected_handler, hapus_kategori,
    # update_counter, update_digital_display, update_status_labels)
    #
    # PENTING: Karena kita telah memindahkannya ke dalam kelas RobotControllerApp,
    # kita tidak perlu menyalinnya lagi di sini.
        
    print("Memulai aplikasi Robot Controller...")
    root = tk.Tk()
    app = RobotControllerApp(root)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        print("Keyboard interrupt diterima.")
        app.on_closing()