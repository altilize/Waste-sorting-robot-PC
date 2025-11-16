import logging
import os
from datetime import datetime

class DataLogger:
    def __init__(self):
        """
        Menginisialisasi logger, membuat folder, 
        dan menyiapkan penghitung sesi.
        """
        self.session_counter = 0
        self.logger = logging.getLogger("RobotLogger")
        self.logger.setLevel(logging.DEBUG)
        self.log_handler = None
        
        self.LOG_DIR = "logging"
        os.makedirs(self.LOG_DIR, exist_ok=True)

    def _setup_file_handler(self):
        """
        Memeriksa file log hari ini. Jika file log 
        berbeda (misal ganti hari), ia akan membuat handler baru.
        """
        today_str = datetime.now().strftime("%Y-%m-%d")
        log_file = os.path.join(self.LOG_DIR, f"{today_str}.log")
        log_file_abs = os.path.abspath(log_file)

        # Cek apakah handler sudah ada & sesuai dgn file hari ini
        current_handler_path = self.log_handler.baseFilename if self.log_handler else None
        
        if current_handler_path != log_file_abs:
            # Jika ganti hari atau handler belum ada, buat baru
            if self.log_handler:
                self.logger.removeHandler(self.log_handler)
            
            self.log_handler = logging.FileHandler(log_file)
            # Format: 13:30:05 - [Pesan Log]
            formatter = logging.Formatter('%(asctime)s - %(message)s', datefmt='%H:%M:%S')
            self.log_handler.setFormatter(formatter)
            self.log_handler.setLevel(logging.DEBUG)
            self.logger.addHandler(self.log_handler)
        
        return today_str

    def start_new_session(self):
        """
        Menulis header sesi baru ke file log.
        Dipanggil setiap kali tombol 'g' ditekan.
        """
        today_str = self._setup_file_handler() # Pastikan file handler siap
        
        self.logger.info("") # Baris kosong
        self.logger.info(f"--- Start Trial BIMA (File: {today_str}.log) ---")
        self.logger.info("=" * (60 + len(str(self.session_counter)) + len(today_str)))

    def log_data(self, state, sensor_data, last_command):
        """
        Merekam satu baris data robot ke file log.
        """
        if state == 0: # Jangan log jika sedang idle
            return
            
        log_message = (
            f"State: {state} | "
            f"Pos(X,Y): ({sensor_data['pos_x']:.0f}, {sensor_data['pos_y']:.0f}) | "
            f"Head: {sensor_data['heading']:.2f} | "
            f"Lidar: ({sensor_data['lidar1']:.0f}, {sensor_data['lidar2']:.0f}) | "
            f"Cmd: {last_command}"
        )
        self.logger.debug(log_message)

    def log_info(self, message):
        """Merekam pesan info umum (cth: 'ditutup')"""
        self.logger.info(message)

    def close(self):
        """Menutup handler logging."""
        self.log_info("--- SESI LOGGING DITUTUP ---")
        logging.shutdown()