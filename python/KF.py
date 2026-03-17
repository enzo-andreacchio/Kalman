import redis
import sys
import time
import numpy as np
import json

# --- Redis Configuration ---
SENSED_FORCE_KEY = "sai::sensors::panda::sensed_force_sensor" 
SENSED_MOMENT_KEY = "sai::sensors::panda::sensed_moment_sensor"
CONTACT_POSITION_ESTIMATE_SENSOR_KEY = "sai::sensors::panda::contact_position_estimate_sensor"
COVARIANCE_MATRIX_TRACE_KEY = "sai::sensors::panda::contact_position_estimate_covariance_trace"

# --- Filter Tuning ---
# Anisotropic Process Noise (Q)
# Assuming the saw blade is aligned with the X-axis of the sensor frame.
# We expect high movement in X (sliding), but virtually no movement in Y or Z.
Q_X = 1e-2  # High noise: allows rapid tracking along the blade
Q_Y = 1e-5  # Low noise: blade thickness
Q_Z = 1e-2  # High noise: normal direction
Q_COV = np.diag([Q_X, Q_Y, Q_Z])

# Measurement Noise (R) base value
R_COV = np.eye(3) * 2e-2  

# Initial Estimate Covariance (P)
P_INIT = np.eye(3) * 1.0

# Nominal TCP
X_INIT = np.array([0.0, 0.0, 0.15]) 

class ContactPointKalmanFilter:
    def __init__(self):
        self.x = X_INIT 
        self.P = P_INIT

    def predict(self):
        self.P += Q_COV

    def update(self, f_s, tau_s):
        norm_f = np.linalg.norm(f_s)
        
        # Dynamic R: scales up when force is low to reduce noise trust
        dynamic_R = R_COV + np.eye(3) * (1.0 / (norm_f + 1e-6)) * 0.1
        
        # Cnstruction of the H matrix 
        fx, fy, fz = f_s
        H = np.array([
            [0.0,  fz, -fy],
            [-fz, 0.0,  fx],
            [ fy, -fx, 0.0]
        ])

        # Measurement Residual
        tau_expected = np.cross(self.x, f_s)
        y = tau_s - tau_expected

        # Innovation Covariance (S)
        S = H @ self.P @ H.T + dynamic_R

        # Optimal Kalman Gain
        try:
            K = self.P @ H.T @ np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return 

        # Update State estimate
        self.x = self.x + K @ y

        # Update Covariance (Joseph Form using dynamic_R)
        I = np.eye(3)
        IKH = I - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ dynamic_R @ K.T
        self.P = (self.P + self.P.T) / 2.0  # Enforce symmetry

    def get_state(self):
        return self.x
        
    def get_trace(self):
        return np.trace(self.P)

# --- Redis Helpers ---
def get_sensor_data_atomic(r):
    """Fetches F/T data atomically to prevent time-tearing between reads."""
    values = r.mget([SENSED_FORCE_KEY, SENSED_MOMENT_KEY])
    if values[0] is None or values[1] is None:
        return None, None
    return np.array(json.loads(values[0])), np.array(json.loads(values[1]))

def set_array(r, key, array):
    r.set(key, json.dumps(array.tolist()))

def set_float(r, key, value):
    r.set(key, str(value))

# --- Main Loop ---
def main():
    try:
        r = redis.Redis(decode_responses=False)
        r.ping()
        print("Connected to Redis.")
    except redis.exceptions.ConnectionError:
        print("Redis connection failed.")
        sys.exit()

    kf = ContactPointKalmanFilter()
    print("Filter running. Ready for dynamic tasks.")

    loop_rate = 200 # Hz
    loop_period = 1.0 / loop_rate

    try:
        while True:
            start_time = time.perf_counter()
            
            # Atomic read prevents mismatched F/T vectors
            fs_sensor, ms_sensor = get_sensor_data_atomic(r)

            if fs_sensor is not None and ms_sensor is not None:
                norm_f = np.linalg.norm(fs_sensor)
                
                # Only run filter during distinct contact
                if norm_f > 1.0: 
                    kf.predict()
                    kf.update(fs_sensor, ms_sensor)
                    
                    # Publish estimates to Redis
                    set_array(r, CONTACT_POSITION_ESTIMATE_SENSOR_KEY, kf.get_state())
                    set_float(r, COVARIANCE_MATRIX_TRACE_KEY, kf.get_trace())

            # Enforce strict loop timing
            elapsed = time.perf_counter() - start_time
            sleep_time = loop_period - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

    except KeyboardInterrupt:
        print("\n Shutting down...")

if __name__ == "__main__":
    main()