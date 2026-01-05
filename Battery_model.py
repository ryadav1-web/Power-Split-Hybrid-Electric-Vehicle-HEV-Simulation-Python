import numpy as np
import math

# Battery pack configuration
battery_nominal_voltage = 360.0      # V
battery_capacity_Ah = 75.0            # Ah
battery_max_current = 350.0           # A
TPIM_efficiency = 0.94                # Inverter efficiency

# OCV vs SOC lookup table
soc_table = np.array([0.0, 0.05, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0])
ocv_table = np.array([300, 320, 335, 350, 360, 370, 380, 390, 400, 410, 418, 420])

def battery_ocv(soc):
    # Ensure soc is a single float before interpolation
    soc_val = float(soc) if isinstance(soc, (float, int)) else float(soc[0])
    soc_val = np.clip(soc_val, 0.0, 1.0)
    return float(np.interp(soc_val, soc_table, ocv_table))

def battery_soc_calculation(Total_Power_W, SOC, dt=0.01):
    """
    Calculates SOC based on total electrical power (MG1 + MG2).
    """
    # 1. Total power demand from battery
    Battery_Power = Total_Power_W / TPIM_efficiency
    
    # 2. Get OCV
    OCV = battery_ocv(SOC)
    
    # 3. Calculate Current (I = P/V)
    # Using internal resistance (0.08 ohms) if needed, otherwise simple P/V
    R_int = 0.08
    # Quadratic solution for I: P = V_term * I = (OCV - I*R)*I => R*I^2 - OCV*I + P = 0
    discriminant = OCV**2 - 4 * R_int * Battery_Power
    if discriminant < 0: # Power request too high
        Battery_Current = battery_max_current
    else:
        Battery_Current = (OCV - math.sqrt(discriminant)) / (2 * R_int)
    
    Battery_Current = np.clip(Battery_Current, -battery_max_current, battery_max_current)
    
    # 4. Update SOC (Coulomb Counting)
    SOC_new = SOC - (Battery_Current * dt) / (battery_capacity_Ah * 3600)
    
    return float(SOC_new), float(Battery_Current), float(OCV - Battery_Current * R_int)