# Gear teeth configuration
Ns = 30  # Sun (MG1)
Nr = 78  # Ring (Engine)
FD_ratio = 3.6

def transmission_logic(Ws, Wr, T_mg1, T_mg2, T_engine, Clutch_position):
    """
    Calculates total torque at the wheels.
    Clutch 1: EV (Engine off/disconnected)
    Clutch 2: HEV (All active)
    Clutch 3: Engine-only (MG1 inactive)
    """
    eta = 0.97
    
    # 1. Kinematics: Carrier (Output) speed
    Wc = (Nr * Wr + Ns * Ws) / (Nr + Ns)
    
    # 2. Gating input torques based on Clutch Position
    Tr = T_engine if Clutch_position in [2, 3] else 0.0
    Ts = T_mg1 if Clutch_position in [1, 2] else 0.0
    
    # 3. Torque Ratios (Mechanical Advantage)
    R_sun = (Ns + Nr) / float(Ns)
    R_ring = (Ns + Nr) / float(Nr)
    
    # Internal torque delivered to carrier from Sun and Ring
    T_internal = (Ts * R_sun + Tr * R_ring) * eta
    
    # MG2 is coupled directly to the output shaft (Carrier)
    T_carrier_total = T_internal + T_mg2
    
    # Final wheel torque after Final Drive
    T_wheel = T_carrier_total * FD_ratio
    
    return Wc, T_carrier_total, T_wheel