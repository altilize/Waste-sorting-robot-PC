# ----------------- Utils Function ----------------- #
def constrain(val, min_val, max_val):
    return min(max_val, max(min_val, val))

def calculate_p_speed(error, kp, min_speed, max_speed):
    speed = kp * error
    speed = constrain(speed, -max_speed, max_speed)
    
    # Terapkan kecepatan minimum agar motor pasti berputar
    if abs(speed) < min_speed:
        speed = min_speed if speed > 0 else -min_speed
        
    return speed


# ----------------- Konfigurasi Serial ----------------- #
SERIAL_PORT = '/dev/ttyACM1'  
BAUD_RATE = 11500

# -------------- Konstanta State -------------- #
# State 1   
POS_Y_TARGET_STATE_1 = 600

# State 2
TARGET_HEADING_STATE_2 = -88.0
KP_HEADING_STATE_2 = 1.8
TOLERANSI_HEADING_STATE_2 = 1.0
MAX_SPEED_HEADING_STATE_2 = 180
MIN_SPEED_HEADING_STATE_2 = 40

# State 3
TARGET_JARAK_LIDAR_STATE_3 = 160.0

# State 4 (Penyeimbang)
TOLERANSI_SEIMBANG_STATE_4 = 12.0
KP_BAL_STATE_4 = 1.5
MAX_SPEED_BAL_STATE_4 = 80
MIN_SPEED_BAL_STATE_4 = 35

# State 5 & 6 (Geser)
TARGET_JARAK_STATE_5_6 = 150.0

# --- Tuning Gerakan Mulus ---
TOLERANSI_SEIMBANG_STATE_5_6 = 15.0
TOLERANSI_JARAK_STATE_5_6 = 15.0
KP_DIST_STATE_5_6 = 0.8
KP_BAL_STATE_5_6 = 0.6
MIN_CORRECTION_SPEED_Y_STATE_5_6 = 15
MIN_CORRECTION_SPEED_Z_STATE_5_6 = 18
MAX_CORRECTION_SPEED_Y_STATE_5_6 = 20
MAX_CORRECTION_SPEED_Z_STATE_5_6 = 40

# --- P-Controller untuk Gerakan X ---
KP_X_STATE_5_6 = 1.0
MAX_SPEED_X_STATE_5_6 = 150
MIN_SPEED_X_STATE_5_6 = 80
TOLERANSI_X_STATE_5_6 = 10.0
# ------------------------------------

POS_X_TARGET_STATE_5 = 200 # Target geser kanan
POS_X_TARGET_STATE_6 = 0   # Target geser kiri