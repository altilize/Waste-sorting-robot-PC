'''
    Waste Sorting Robot - R2C BIMA JUARA 2026
    Authored by
    Moses Jaguar Ersaptiarso (622023006)
'''

import cv2
import time
import serial
import time

from global_utils import *
from data_logging import DataLogger
from computer_vision import YOLOInference


class RobotBrain:
    def __init__(self, port, baudrate):
        try:
            self.ser = serial.Serial(port, baudrate, timeout=1)
            self.ser.flush()
            print(f"Terhubung ke {port} di {baudrate} baud.")
        except serial.SerialException as e:
            print(f"Error: Tidak dapat membuka port serial {port}. {e}")
            exit()
            
        self.robot_state = 0
        self.sensor_data = {
            'pos_x': 0.0, 'pos_y': 0.0, 'heading': 0.0,
            'lidar1': 0.0, 'lidar2': 0.0
        }
        self.last_command_sent = ""
        self.reset_robot()


    def send_command(self, command):
        if command != self.last_command_sent:
            self.ser.write(f"{command}\n".encode('utf-8'))
            self.last_command_sent = command

    def update_sensor_data(self):
        self.send_command("?")
        try:
            line = self.ser.readline().decode('utf-8').strip()
            if line.startswith('D '):
                parts = line.split(' ')
                if len(parts) == 6:
                    self.sensor_data['pos_x'] = int(parts[1])
                    self.sensor_data['pos_y'] = int(parts[2])
                    self.sensor_data['heading'] = float(parts[3])
                    self.sensor_data['lidar1'] = float(parts[4])
                    self.sensor_data['lidar2'] = float(parts[5])
                    return True
        except Exception as e:
            print(f"Error membaca serial: {e}")
        return False

    def reset_robot(self):
        print("Mengirim perintah RESET...")
        self.send_command("RES")
        start_time = time.time()
        while time.time() - start_time < 3.0: 
            line = self.ser.readline().decode('utf-8').strip()
            if "SUDAH RESET!" in line:
                print("Robot telah di-reset.")
                self.sensor_data['pos_x'] = 0.0
                self.sensor_data['pos_y'] = 0.0
                self.robot_state = 0
                return
        print("Peringatan: Tidak menerima konfirmasi 'SUDAH RESET!' dari robot.")
        self.robot_state = 0

    def start_mission(self, start_state=1):
        """
        Memulai misi. Perhatikan, semua kode logging HILANG dari sini.
        Fungsi ini sekarang bersih.
        """
        if self.robot_state == 0:
            try:
                target_state = int(start_state)
                if not (1 <= target_state <= 6):
                    print(f"Error: State tidak valid: {target_state}. Harus antara 1 dan 6.")
                    return False
                
                print(f"Misi dimulai! Masuk State {target_state}.")
                self.robot_state = target_state
                if target_state in [3, 5, 6]:
                     print(f"PERINGATAN: Memulai di state {target_state} tanpa reset odometry otomatis.")
                return True
            except ValueError:
                print(f"Error: Input state tidak valid: '{start_state}'. Harap masukkan angka.")
                return False
        else:
            print("Misi sudah berjalan. Hentikan dulu (Ctrl+C) untuk memulai lagi.")
            return False

    def stop_mission(self):
        print("Misi dihentikan. Robot berhenti.")
        self.robot_state = 0
        self.send_command("M 0 0 0")

    def calculate_movement(self):
        # (Fungsi ini TIDAK BERUBAH SAMA SEKALI)
        pos_x = self.sensor_data['pos_x']
        pos_y = self.sensor_data['pos_y']
        heading = self.sensor_data['heading']
        lidar1 = self.sensor_data['lidar1']
        lidar2 = self.sensor_data['lidar2']
        x, y, z = 0, 0, 0 
        if self.robot_state == 0: pass 
        elif self.robot_state == 1:
            x, y, z = 0, 200, 0
            if pos_y >= POS_Y_TARGET_STATE_1: self.robot_state = 2; print("...")
        elif self.robot_state == 2:
            error = TARGET_HEADING_STATE_2 - heading
            if abs(error) <= TOLERANSI_HEADING_STATE_2:
                x, y, z = 0, 0, 0; self.reset_robot(); self.robot_state = 3; print("...")
            else:
                x, y = 0, 0; z = calculate_p_speed(error, KP_HEADING_STATE_2, MIN_SPEED_HEADING_STATE_2, MAX_SPEED_HEADING_STATE_2)
        elif self.robot_state == 3:
            x, z = 0, 0
            y = calculate_p_speed(min(lidar1, lidar2) - TARGET_JARAK_LIDAR_STATE_3, 0.5, 20, 100)
            if lidar1 <= TARGET_JARAK_LIDAR_STATE_3 or lidar2 <= TARGET_JARAK_LIDAR_STATE_3:
                y = 0; self.robot_state = 4; print("...")
        elif self.robot_state == 4:
            diff = lidar1 - lidar2
            if abs(diff) <= TOLERANSI_SEIMBANG_STATE_4:
                x, y, z = 0, 0, 0; self.reset_robot(); self.robot_state = 5; print("...")
            else:
                x, y = 0, 0; z = calculate_p_speed(diff, KP_BAL_STATE_4, MIN_SPEED_BAL_STATE_4, MAX_SPEED_BAL_STATE_4)
        elif self.robot_state == 5:
            error_x = POS_X_TARGET_STATE_5 - pos_x
            if abs(error_x) <= TOLERANSI_X_STATE_5_6:
                x = 0; self.robot_state = 6; print("...")
            else:
                x = calculate_p_speed(error_x, KP_X_STATE_5_6, MIN_SPEED_X_STATE_5_6, MAX_SPEED_X_STATE_5_6)
            distError = ((lidar1 + lidar2) / 2.0) - TARGET_JARAK_STATE_5_6
            balError = lidar1 - lidar2
            y = calculate_p_speed(distError, KP_DIST_STATE_5_6, MIN_CORRECTION_SPEED_Y_STATE_5_6, MAX_CORRECTION_SPEED_Y_STATE_5_6) if abs(distError) > TOLERANSI_JARAK_STATE_5_6 else 0
            z = calculate_p_speed(balError, KP_BAL_STATE_5_6, MIN_CORRECTION_SPEED_Z_STATE_5_6, MAX_CORRECTION_SPEED_Z_STATE_5_6) if abs(balError) > TOLERANSI_SEIMBANG_STATE_5_6 else 0
        elif self.robot_state == 6:
            error_x = POS_X_TARGET_STATE_6 - pos_x
            if abs(error_x) <= TOLERANSI_X_STATE_5_6:
                x = 0; self.robot_state = 5; print("...")
            else:
                x = calculate_p_speed(error_x, KP_X_STATE_5_6, MIN_SPEED_X_STATE_5_6, MAX_SPEED_X_STATE_5_6)
            distError = ((lidar1 + lidar2) / 2.0) - TARGET_JARAK_STATE_5_6
            balError = lidar1 - lidar2
            y = calculate_p_speed(distError, KP_DIST_STATE_5_6, MIN_CORRECTION_SPEED_Y_STATE_5_6, MAX_CORRECTION_SPEED_Y_STATE_5_6) if abs(distError) > TOLERANSI_JARAK_STATE_5_6 else 0
            z = calculate_p_speed(balError, KP_BAL_STATE_5_6, MIN_CORRECTION_SPEED_Z_STATE_5_6, MAX_CORRECTION_SPEED_Z_STATE_5_6) if abs(balError) > TOLERANSI_SEIMBANG_STATE_5_6 else 0
        self.send_command(f"M {int(x)} {int(y)} {int(z)}")


# ===================================================================
#           MAIN LOOP
# ===================================================================

if __name__ == "__main__":
    # --- Inisialisasi Semua Komponen ---
    print("Inisialisasi komponen...")
    brain = RobotBrain(SERIAL_PORT, BAUD_RATE)
    logger = DataLogger()
    
    # Inisialisasi Webcam
    cap = cv2.VideoCapture(0) # '0' adalah ID webcam. Ganti jika perlu (misal: 1, 2)
    if not cap.isOpened():
        print("Error: Tidak bisa membuka kamera.")
        exit()
        
    # --- PENGATURAN AI ---
    # 1. Tentukan path ke model .onnx Anda
    MODEL_PATH = "best.onnx" # Anda bilang model Anda bernama ini
    
    # 2. (WAJIB) Tentukan 9 nama kelas Anda
    #    URUTAN HARUS SAMA PERSIS DENGAN FILE data.yaml SAAT TRAINING
    CLASS_NAMES = [
        "nama_kelas_0", 
        "nama_kelas_1", 
        "nama_kelas_2", 
        "nama_kelas_3",
        "nama_kelas_4",
        "nama_kelas_5",
        "nama_kelas_6",
        "nama_kelas_7",
        "nama_kelas_8"
    ] # <--- TODO: GANTI INI DENGAN 9 NAMA KELAS ANDA
    
    # Verifikasi jumlah kelas
    if len(CLASS_NAMES) != 9:
        print(f"Error: Model Anda memiliki 9 kelas (output shape 13),")
        print(f"       tapi Anda hanya mendaftarkan {len(CLASS_NAMES)} nama di CLASS_NAMES.")
        exit()

    # 3. Inisialisasi Thread AI
    ai_thread = YOLOInference(
        onnx_model_path=MODEL_PATH,
        class_list=CLASS_NAMES,
        input_shape=(640, 640) # Sesuai hasil tes Anda
    )
    ai_thread.start() # AI mulai 'berpikir' di background
    # --------------------------
    
    print("Inisialisasi Selesai.")
    
    # Tampilkan menu 'g' / 'q'
    print("---------------------------------")
    print("  Kontrol Robot Sederhana  ")
    print("  g [state] = Mulai Misi (cth: 'g' atau 'g 3')")
    print("  q         = Keluar Program")
    print("---------------------------------")

    # Loop tunggu perintah 'g'
    while True:
        cmd_input = input("Perintah (g [state] / q): ").strip().lower()
        parts = cmd_input.split()
        if not parts: continue
        command = parts[0]

        if command == 'g':
            start_state = 1
            if len(parts) > 1:
                start_state = parts[1]
                
            if brain.start_mission(start_state): 
                logger.start_new_session() # Beritahu logger untuk buat header
                print("Misi berjalan... Tekan 'q' di jendela AI atau Ctrl+C untuk berhenti.")
                break 
        
        elif command == 'q':
            brain.stop_mission()
            if brain.ser.is_open: brain.ser.close()
            logger.close()
            print("Program selesai."); exit()
        else:
            print(f"Perintah tidak dikenal: '{cmd_input}'")
            
    # --- Loop Utama Robot ---
    try:
        while True:
            # 1. Ambil Gambar dari Kamera
            ret, frame = cap.read()
            if not ret:
                print("Error: Gagal mengambil frame."); break
                
            # 2. Beri gambar ke Thread AI (proses cepat, tidak 'blocking')
            ai_thread.update_frame(frame)

            # 3. Update Robot (Sensor, dll)
            if not brain.update_sensor_data():
                time.sleep(0.01); continue 

            # 4. Ambil Hasil Deteksi Terakhir (proses cepat)
            ai_results = ai_thread.get_latest_results()
            
            # --- Di sinilah Anda menghubungkan AI ke Robot ---
            if ai_results: # Jika AI mendeteksi sesuatu
                # Ambil deteksi pertama (misalnya)
                deteksi_pertama = ai_results[0]
                nama_objek = deteksi_pertama["class"]
                box = deteksi_pertama["box"]
                
                # Cetak ke konsol (selain print status di bawah)
                # print(f"AI melihat: {nama_objek}") # Hapus '\r' agar tidak bentrok
                
                # TODO: Tambahkan logika motion Anda di sini
                # if brain.robot_state == 0 and nama_objek == 'plastik':
                #    # TODO: Hitung (x,y) target dari 'box'
                #    # brain.set_target(x_target, y_target)
                #    # brain.start_mission(state_ambil_sampah)
                #    pass
            
            # 5. Hitung Gerakan Robot (Loop state machine Anda)
            brain.calculate_movement()
            
            # 6. Log dan Cetak Status
            if brain.robot_state != 0:
                # Buat string status
                status_message = (
                    f"State: {brain.robot_state} | "
                    f"Pos(X,Y): ({brain.sensor_data['pos_x']:.0f}, {brain.sensor_data['pos_y']:.0f}) | "
                    f"Head: {brain.sensor_data['heading']:.2f} | "
                    f"Lidar: ({brain.sensor_data['lidar1']:.0f}, {brain.sensor_data['lidar2']:.0f}) | "
                    f"Cmd: {brain.last_command_sent}"
                )
                # Cetak ke konsol
                print(status_message, end='\r')
                
                # Kirim data ke logger
                logger.log_data(
                    brain.robot_state, 
                    brain.sensor_data, 
                    brain.last_command_sent
                )
            
            # 7. Tampilkan Jendela (Untuk debug AI)
            debug_frame = frame.copy()
            for res in ai_results:
                l, t, w, h = res['box']
                cv2.rectangle(debug_frame, (l, t), (l + w, t + h), (0, 255, 0), 2)
                cv2.putText(debug_frame, f"{res['class']}: {res['confidence']:.2f}", 
                            (l, t - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
            
            cv2.imshow('Deteksi AI', debug_frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break # Beri cara untuk keluar loop

            # 8. Delay
            # Kita tidak perlu time.sleep(0.02) karena cv2.waitKey(1)
            # sudah memberi jeda 1ms, yang membuat loop berjalan secepat mungkin.

    except KeyboardInterrupt:
        print("\nKeluar (Ctrl+C). Menghentikan robot...")
    except Exception as e:
        print(f"\nError fatal di loop utama: {e}")
    finally:
        # --- Matikan Semua Komponen dengan Rapi ---
        print("\nMematikan semua komponen...")
        ai_thread.stop()        # Beri sinyal AI untuk berhenti
        ai_thread.join()        # Tunggu thread AI selesai
        cap.release()           # Matikan kamera
        cv2.destroyAllWindows() # Tutup jendela CV
        brain.stop_mission()
        logger.close()
        if brain.ser.is_open:
            brain.ser.close()
        print("Program dihentikan dengan aman.")