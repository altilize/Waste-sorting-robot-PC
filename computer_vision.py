# File: ai_vision.py

import cv2
import threading
import time
import numpy as np

class YOLOInference(threading.Thread):
    def __init__(self, onnx_model_path, class_list, input_shape=(640, 640), conf_thresh=0.5, nms_thresh=0.45):
        """
        Inisialisasi thread AI.
        
        Args:
            onnx_model_path (str): Path ke file .onnx
            class_list (list): List nama kelas. (HARUS 9 KELAS UNTUK MODEL ANDA)
            input_shape (tuple): Ukuran input model (lebar, tinggi).
            conf_thresh (float): Ambang batas kepercayaan minimum.
            nms_thresh (float): Ambang batas untuk Non-Maximal Suppression.
        """
        super().__init__()
        self.daemon = True # Thread akan mati otomatis saat main program selesai
        
        # --- Pengaturan Model ---
        self.net = cv2.dnn.readNetFromONNX(onnx_model_path)
        self.CLASSES = class_list
        self.NUM_CLASSES = len(class_list)
        self.INPUT_WIDTH, self.INPUT_HEIGHT = input_shape
        self.CONF_THRESHOLD = conf_thresh
        self.NMS_THRESHOLD = nms_thresh
        
        print(f"Model ONNX dimuat dari: {onnx_model_path}")
        print(f"Jumlah Kelas: {self.NUM_CLASSES}. Daftar: {self.CLASSES}")
        
        # --- Pengaturan Thread ---
        self.lock = threading.Lock()
        self.latest_frame = None
        self.latest_results = [] # Hasil deteksi (list of dicts)
        self.is_running = True

    def update_frame(self, frame):
        """Dipanggil oleh Main Thread untuk memberi frame baru."""
        with self.lock:
            self.latest_frame = frame

    def get_latest_results(self):
        """Dipanggil oleh Main Thread untuk mengambil hasil deteksi."""
        with self.lock:
            return self.latest_results

    def stop(self):
        """Memberi sinyal agar thread berhenti."""
        self.is_running = False

    def _pre_process(self, frame):
        """
        Mengubah frame OpenCV menjadi 'blob' yang siap diumpankan ke model.
        """
        # Dapatkan tinggi dan lebar frame asli
        self.frame_height, self.frame_width = frame.shape[:2]
        
        # Konversi gambar ke format 'blob'
        blob = cv2.dnn.blobFromImage(frame, 1/255.0, (self.INPUT_WIDTH, self.INPUT_HEIGHT), swapRB=True, crop=False)
        return blob

    def _post_process(self, outputs):
        """
        Menerjemahkan output mentah model [1, 13, 8400] menjadi
        kotak deteksi, skor, dan ID kelas.
        """
        
        # Transpose output dari [1, 13, 8400] -> [1, 8400, 13]
        try:
            outputs = np.transpose(np.squeeze(outputs[0]), (1, 0)) # -> (8400, 13)
        except Exception as e:
            print(f"Error saat transpose output: {e}. Shape: {outputs[0].shape}")
            return []

        boxes = []
        confidences = []
        class_ids = []

        # Faktor skala untuk mengembalikan koordinat ke ukuran frame asli
        x_factor = self.frame_width / self.INPUT_WIDTH
        y_factor = self.frame_height / self.INPUT_HEIGHT

        # Loop melalui semua 8400 deteksi
        for row in outputs:
            # Kolom 4 s/d akhir adalah skor kelas (total 9 kelas)
            scores = row[4:] 
            class_id = np.argmax(scores)
            confidence = scores[class_id]
            
            if confidence > self.CONF_THRESHOLD:
                # Kolom 0-3 adalah [center_x, center_y, width, height]
                cx, cy, w, h = row[0:4]
                
                # Ubah ke koordinat (left, top, width, height)
                left = int((cx - 0.5 * w) * x_factor)
                top = int((cy - 0.5 * h) * y_factor)
                width = int(w * x_factor)
                height = int(h * x_factor) # (Sengaja x_factor agar proporsional)
                
                boxes.append([left, top, width, height])
                confidences.append(float(confidence))
                class_ids.append(class_id)
                
        # Terapkan Non-Maximal Suppression (NMS)
        indices = cv2.dnn.NMSBoxes(boxes, confidences, self.CONF_THRESHOLD, self.NMS_THRESHOLD)
        
        results = []
        if len(indices) > 0:
            for i in indices.flatten():
                box = boxes[i]
                conf = confidences[i]
                cls_id = class_ids[i]
                
                results.append({
                    "class": self.CLASSES[cls_id],
                    "confidence": conf,
                    "box": box  # [left, top, width, height]
                })
                
        return results

    def run(self):
        """Fungsi ini berjalan otomatis di 'Worker Thread' setelah .start()"""
        print("Thread AI Vision dimulai...")
        
        while self.is_running:
            frame_to_process = None
            
            # 1. Ambil frame terbaru (jika ada)
            with self.lock:
                if self.latest_frame is not None:
                    frame_to_process = self.latest_frame.copy()
                    self.latest_frame = None # Kosongkan agar tidak diproses 2x
            
            if frame_to_process is not None:
                # 2. Pre-process
                blob = self._pre_process(frame_to_process)
                
                # 3. Jalankan Inferensi (Ini bagian 'lambat')
                self.net.setInput(blob)
                outputs = self.net.forward()
                
                # 4. Post-process
                results = self._post_process(outputs)
                
                # 5. Simpan hasil terbaru
                with self.lock:
                    self.latest_results = results
            else:
                # Jika tidak ada frame, tidur sebentar
                time.sleep(0.01)
        
        print("Thread AI Vision berhenti.")