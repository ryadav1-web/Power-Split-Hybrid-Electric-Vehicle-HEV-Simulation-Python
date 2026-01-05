# Supervisory_controller_psd.py
import math
import numpy as np
from Engine_model import wot_torque

# Global to maintain state (though the new logic is primarily threshold-based)
PreviousMode = 1 

def supervisory_controller(
    SOC, throttle, Traction_adhesion_max,
    vehicle_speed, engine_speed_rpm, motor_speed_rpm,
    SOC_high=0.70,  # User requested 70%
    SOC_low=0.50    # User requested 50%
):
    global PreviousMode
    # Planetary Gear ratios (Ns: Sun/MG1, Nr: Ring/Engine)
    Ns, Nr = 30, 78
    
    # Capability limits
    Te_max = wot_torque(engine_speed_rpm)
    Tm_max = 280.0 # MG2 peak torque
    
    # Conversions and local variables
    v_mps = float(vehicle_speed)
    thr = float(np.clip(throttle, 0.0, 1.0))
    # 15 mph conversion: 15 * 0.44704 = 6.7056 m/s
    speed_threshold_mps = 15 * 0.44704 
    
    # --- 1. Dynamic SOC-based Split Factor (Alpha) ---
    # Adjusting interpolation to match your new 50%-70% range
    alpha = np.interp(SOC, [SOC_low, SOC_high], [0.9, 0.1])
    
    # --- 2. Mode Selection Logic (User Specified) ---
    # Priority 1: Speed-based EV check (Startup/Low Speed)
    if v_mps < speed_threshold_mps:
        Mode = 1 # Always EV if < 15 mph
    else:
        # Priority 2: SOC-based checks if speed >= 15 mph
        if SOC > SOC_high:
            Mode = 1 # Always EV if SOC > 70%
        elif SOC_low <= SOC <= SOC_high:
            Mode = 2 # HEV if SOC is between 50% and 70%
        else:
            Mode = 3 # Always Engine if SOC < 50%

    PreviousMode = Mode

    # --- 3. Torque Allocation ---
    if Mode == 1: # Pure EV Mode
        eng_on, clutch = 0, 1
        Te_req = 0.0
        Tm1_req = 0.0
        Tm2_req = thr * Tm_max
        
    elif Mode == 2: # HEV Mode (Power Split)
        eng_on, clutch = 1, 2
        # Engine provides torque based on SOC (alpha)
        Te_req = alpha * Te_max * thr 
        # MG1 provides reaction torque to sun gear
        Tm1_req = Te_req * (Ns / Nr) 
        # MG2 provides remainder of tractive effort
        Tm2_req = (1.0 - alpha) * Tm_max * thr
        
    else: # Mode 3: Engine-Dominant Mode
        eng_on, clutch = 1, 3
        # Direct mechanical path; engine handles the bulk load
        Te_req = 0.8 * Te_max * thr
        #Tm1_req = Te_req * (Ns / Nr)
        #Tm2_req = 0.1 * Tm_max * thr # Small electric assist
        Tm1_req = 0.0
        Tm2_req = 0.0

    return Tm2_req, Te_req, clutch, Mode, eng_on, Tm1_req