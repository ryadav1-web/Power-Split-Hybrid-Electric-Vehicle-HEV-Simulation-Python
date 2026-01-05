import numpy as np
import matplotlib.pyplot as plt
import math

# ============================================================
# Engine + Controller Demo (Torque-map based + simple PI trim)
# Adds: BSFC-based fuel flow rate (with sanity checks)
#
# Added: Easy torque test cases (select by name)
#
# Map orientation:
#   Torque_map rows = TR_axis, cols = RPM_axis
#   BSFC_map  rows = TR_axis, cols = RPM_axis
# Therefore lookup uses:
#   x_axis = RPM_axis, y_axis = TR_axis, z_map = {Torque_map, BSFC_map}
# ============================================================

# --------------------------
# User settings / globals
# --------------------------
Engine_ON_Command = True
Kp = 0.01
Ki = 0.005
integral_error = 0.0

delta_time = 0.001
J = 0.1
B = 0.02        # viscous friction Nm/(rad/s)
T_c = 5.0       # coulomb friction Nm
T_load = 10.0   # accessory load Nm (constant demo)
tau_torque = 0.15  # torque response time constant (s)

# --------------------------
# Axes
# --------------------------
TR_axis = np.array(
    [0.08, 0.16, 0.24, 0.32, 0.40, 0.48, 0.56, 0.64, 0.72, 0.80, 0.88, 0.96, 1.00],
    dtype=float
)
RPM_axis = np.array(
    [600, 1200, 1600, 2000, 2400, 2800, 3200, 3600, 4000, 4800, 6000, 6400, 6800],
    dtype=float
)

# --------------------------
# Torque map (13x13): rows=TR, cols=RPM
# --------------------------
Torque_map = np.array([
    [16.0, 16.0, 16.0, 16.0, 16.0, 17.1, 17.1, 18.2, 18.2, 18.2, 15.4, 5.2, 4.1],
    [30.8, 30.8, 30.8, 30.8, 31.9, 33.1, 34.2, 35.3, 37.6, 36.5, 31.8, 21.9, 17.5],
    [46.7, 46.7, 46.7, 46.7, 47.9, 50.2, 51.3, 53.6, 55.9, 54.7, 47.2, 37.6, 30.0],
    [61.6, 61.6, 61.6, 62.7, 65.0, 67.3, 68.4, 70.7, 74.1, 73.0, 62.7, 53.2, 42.4],
    [77.5, 77.5, 77.5, 77.5, 80.9, 83.2, 86.6, 88.9, 93.5, 91.2, 79.2, 70.0, 55.9],
    [93.5, 93.5, 93.5, 93.5, 96.9, 100.3, 103.7, 107.2, 111.7, 109.4, 94.5, 85.7, 68.4],
    [108.3, 108.3, 108.3, 109.4, 112.9, 116.3, 120.8, 124.3, 130.0, 126.5, 111.0, 102.4, 81.7],
    [124.3, 124.3, 124.3, 124.3, 128.8, 133.4, 137.9, 142.5, 149.3, 144.8, 126.5, 118.0, 94.1],
    [139.1, 139.1, 139.1, 140.2, 144.8, 150.5, 155.0, 159.6, 167.6, 163.0, 141.9, 133.7, 106.7],
    [155.0, 155.0, 155.0, 156.2, 161.9, 166.4, 172.1, 177.8, 185.8, 181.3, 158.4, 150.5, 120.1],
    [171.0, 171.0, 171.0, 171.0, 177.8, 183.5, 189.2, 196.1, 205.2, 199.5, 173.8, 166.1, 132.5],
    [185.8, 185.8, 185.8, 187.0, 193.8, 200.6, 206.3, 213.2, 223.4, 217.7, 189.2, 181.8, 145.1],
    [193.8, 193.8, 193.8, 194.9, 201.8, 208.6, 215.5, 222.3, 232.6, 226.9, 197.4, 188.0, 150.0],
], dtype=float)

# --------------------------
# BSFC map (13x13): rows=TR, cols=RPM
# --------------------------
BSFC_map = np.array([
    [820.00, 760.6, 731.3, 753.9, 797.4, 832.8, 861.8, 886.6, 907.9, 932.7, 970.04, 999.04, 999.04],
    [740.29, 690.6, 550.9, 554.4, 585.0, 600.1, 615.4, 628.9, 650.5, 700.5, 750.07, 820.07, 820.07],
    [650.83, 550.5, 410.3, 398.7, 399.5, 400.2, 408.6, 412.2, 432.0, 566.2, 617.49, 657.49, 657.49],
    [543.42, 410.3, 315.2, 301.7, 302.3, 280.4, 303.7, 300.1, 317.6, 354.8, 450.67, 550.67, 550.67],
    [411.70, 355.7, 260.6, 243.3, 258.6, 251.0, 249.5, 257.1, 262.8, 320.9, 388.06, 428.06, 428.06],
    [369.26, 275.6, 230.9, 220.4, 218.4, 229.8, 235.9, 244.8, 252.1, 303.7, 361.13, 411.13, 411.13],
    [349.18, 268.6, 220.0, 210.7, 210.7, 215.9, 222.2, 233.4, 241.9, 297.8, 356.67, 408.67, 408.67],
    [356.03, 238.1, 212.2, 206.8, 208.5, 213.3, 221.6, 230.9, 240.9, 297.6, 332.71, 402.71, 402.71],
    [345.44, 225.0, 204.5, 200.7, 204.4, 210.5, 218.9, 230.8, 248.0, 295.6, 336.82, 406.82, 406.82],
    [340.00, 215.4, 203.3, 195.1, 199.6, 205.5, 218.5, 229.9, 249.0, 293.7, 345.74, 405.74, 405.74],
    [350.38, 229.5, 205.7, 201.0, 203.6, 210.6, 220.1, 228.9, 250.2, 318.1, 355.31, 407.31, 407.31],
    [368.99, 244.5, 228.0, 216.1, 219.5, 223.4, 231.2, 245.9, 281.6, 320.4, 441.14, 481.14, 481.14],
    [407.67, 268.6, 250.6, 245.0, 246.0, 248.2, 252.4, 269.9, 303.5, 400.7, 591.48, 600.48, 600.48],
], dtype=float)

# --------------------------
# Safety checks on map dimensions
# --------------------------
assert Torque_map.shape == (len(TR_axis), len(RPM_axis)), "Torque_map shape mismatch"
assert BSFC_map.shape == (len(TR_axis), len(RPM_axis)), "BSFC_map shape mismatch"

# ============================================================
# 2D Bilinear Lookup (z_map[y_index, x_index])
# ============================================================
def lookup2d_bilinear(x_axis, y_axis, z_map, x, y):
    x = float(np.clip(x, x_axis[0], x_axis[-1]))
    y = float(np.clip(y, y_axis[0], y_axis[-1]))

    ix = int(np.clip(np.searchsorted(x_axis, x) - 1, 0, len(x_axis) - 2))
    iy = int(np.clip(np.searchsorted(y_axis, y) - 1, 0, len(y_axis) - 2))

    x0, x1 = x_axis[ix], x_axis[ix + 1]
    y0, y1 = y_axis[iy], y_axis[iy + 1]

    z00 = z_map[iy, ix]
    z10 = z_map[iy, ix + 1]
    z01 = z_map[iy + 1, ix]
    z11 = z_map[iy + 1, ix + 1]

    tx = 0.0 if x1 == x0 else (x - x0) / (x1 - x0)
    ty = 0.0 if y1 == y0 else (y - y0) / (y1 - y0)

    z0 = z00 + tx * (z10 - z00)
    z1 = z01 + tx * (z11 - z01)
    return z0 + ty * (z1 - z0)

# ============================================================
# WOT torque at current RPM (TR = 1.0)
# ============================================================
def wot_torque(engine_speed_rpm: float) -> float:
    rpm = float(np.clip(engine_speed_rpm, RPM_axis[0], RPM_axis[-1]))
    tr_wot = TR_axis[-1]  # 1.0
    return float(lookup2d_bilinear(RPM_axis, TR_axis, Torque_map, rpm, tr_wot))

# WOT Power
def wot_power_kW(engine_speed_rpm: float) -> float:
    rpm = float(np.clip(engine_speed_rpm, RPM_axis[0], RPM_axis[-1]))
    tr_wot = TR_axis[-1]  # 1.0
    wot_torque = float(lookup2d_bilinear(RPM_axis, TR_axis, Torque_map, rpm, tr_wot))
    wot_power = wot_torque * 2 * math.pi * rpm /(60*1000)
    return wot_power

# ============================================================
# Torque controller: map-based feedforward + PI trim
# ============================================================
def engine_torque_controller(engine_on: bool, torque_request_nm: float, engine_speed_rpm: float) -> float:
    global integral_error

    if not engine_on:
        integral_error = 0.0
        return 0.0

    # Idle / no-positive-request handling
    if torque_request_nm <= 0.0:
        rpm_idle = RPM_axis[0]
        tr_idle = TR_axis[0]
        torque_ff = float(lookup2d_bilinear(RPM_axis, TR_axis, Torque_map, rpm_idle, tr_idle))
        integral_error = 0.0
        return float(max(0.0, torque_ff))

    # Positive request: estimate TR required based on WOT torque at current rpm
    wot = max(wot_torque(engine_speed_rpm), 1e-6)
    tr_new = float(np.clip(torque_request_nm / wot, TR_axis[0], TR_axis[-1]))
    torque_ff = float(lookup2d_bilinear(RPM_axis, TR_axis, Torque_map, engine_speed_rpm, tr_new))

    # PI trim around feedforward
    error = torque_request_nm - torque_ff
    integral_error += error * delta_time
    torque_pi = Kp * error + Ki * integral_error

    torque_cmd = max(0.0, torque_ff + torque_pi)
    return float(torque_cmd)

# ============================================================
# Engine rotational dynamics (rad/s)
# ============================================================
def engine_rotational_dynamics(omega_radps: float, torque_cmd: float, engine_act_torque: float):
    # First-order actuator lag from torque_cmd -> engine_act_torque
    a = min(delta_time / tau_torque, 1.0)
    engine_act_torque = engine_act_torque + a * (torque_cmd - engine_act_torque)

    # Friction model + accessory load
    coulomb = 0.0 if abs(omega_radps) < 1e-3 else np.sign(omega_radps)
    t_fric = B * omega_radps + T_c * coulomb

    # Net torque accelerates inertia
    t_net = engine_act_torque - T_load - t_fric
    alpha = t_net / J
    omega_radps = max(0.0, omega_radps + alpha * delta_time)

    return omega_radps, engine_act_torque

# ============================================================
# BSFC-based fuel flow
# mdot[g/s] = BSFC[g/kWh] * P[kW] / 3600
#
# Includes:
# - power threshold to avoid nonsense BSFC at near-zero power
# - idle fuel model when p_kw < threshold
# ============================================================
def fuel_flow_from_bsfc(engine_speed_rpm: float,
                        torque_act_nm: float,
                        pkw_threshold: float = 2.0,
                        idle_fuel_gps: float = 0.35):  # ~0.35 g/s typical warm idle (rough)
    rpm = float(np.clip(engine_speed_rpm, RPM_axis[0], RPM_axis[-1]))

    twot = max(wot_torque(rpm), 1e-6)
    tr_oper = float(np.clip(torque_act_nm / twot, TR_axis[0], TR_axis[-1]))

    bsfc_g_per_kwh = float(lookup2d_bilinear(RPM_axis, TR_axis, BSFC_map, rpm, tr_oper))

    omega = rpm * 2.0 * np.pi / 60.0
    p_kw = (torque_act_nm * omega) / 1000.0

    if p_kw < pkw_threshold:
        mdot_gps = idle_fuel_gps if Engine_ON_Command else 0.0
    else:
        mdot_gps = bsfc_g_per_kwh * p_kw / 3600.0

    return bsfc_g_per_kwh, mdot_gps, tr_oper, p_kw


# ============================================================
# NEW SECTION (vehicle plug-and-play step)
# Paste from here onward if you already have the file above.
# ============================================================

# Keep actuator torque as a state for vehicle integration
engine_act_torque_state = 0.0

def reset_engine_states(torque_act_nm: float = 0.0, integrator: float = 0.0):
    """
    Call once at sim start (or whenever you want to re-init).
    """
    global engine_act_torque_state, integral_error
    engine_act_torque_state = float(torque_act_nm)
    integral_error = float(integrator)

def engine_step_vehicle(torque_request_nm: float,
                        engine_speed_rpm: float,
                        dt: float,
                        engine_on: bool = True,
                        enable_dfco: bool = True,
                        dfco_rpm_min: float = 1200.0,
                        dfco_torque_req_max: float = 0.0,
                        pkw_threshold: float = 2.0,
                        idle_fuel_gps: float = 0.35):
    """
    One simulation step for VEHICLE integration.

    Vehicle provides:
      - engine_speed_rpm (from vehicle speed + gear ratios)
      - torque_request_nm (from your driver/controller)
      - dt (vehicle timestep)

    This function returns:
      - actual engine torque (with torque lag)
      - fuel flow (with optional DFCO)
      - BSFC, power, TR for logging/diagnostics
    """
    global engine_act_torque_state, delta_time

    # Make your PI integrator use the vehicle timestep
    delta_time = float(dt)

    # 1) Controller -> torque command
    torque_cmd = engine_torque_controller(
        engine_on=engine_on,
        torque_request_nm=torque_request_nm,
        engine_speed_rpm=engine_speed_rpm
    )

    # 2) Actuator lag (same lag behavior as your rotational dynamics function)
    a = min(dt / max(tau_torque, 1e-6), 1.0)
    engine_act_torque_state = engine_act_torque_state + a * (torque_cmd - engine_act_torque_state)

    # 3) DFCO logic (simple version; easy to extend later with brake/coast conditions)
    dfco_active = False
    if enable_dfco and engine_on:
        if (engine_speed_rpm >= dfco_rpm_min) and (torque_request_nm <= dfco_torque_req_max):
            dfco_active = True

    # 4) Fuel calculation
    if dfco_active:
        bsfc = 0.0
        fuel_gps = 0.0
        omega = float(engine_speed_rpm) * 2.0 * np.pi / 60.0
        p_kw = float(engine_act_torque_state * omega / 1000.0)
        twot = wot_torque(engine_speed_rpm)
        tr_oper = float(np.clip(engine_act_torque_state / max(twot, 1e-6), TR_axis[0], TR_axis[-1]))
    else:
        bsfc, fuel_gps, tr_oper, p_kw = fuel_flow_from_bsfc(
            engine_speed_rpm=engine_speed_rpm,
            torque_act_nm=engine_act_torque_state,
            pkw_threshold=pkw_threshold,
            idle_fuel_gps=idle_fuel_gps
        )

    return {
        "torque_cmd_nm": float(torque_cmd),
        "torque_act_nm": float(engine_act_torque_state),
        "fuel_gps": float(fuel_gps),
        "bsfc": float(bsfc),
        "p_kw": float(p_kw),
        "tr_oper": float(tr_oper),
        "wot_nm": float(wot_torque(engine_speed_rpm)),
        "dfco_active": bool(dfco_active),
    }

# Add to Engine_model.py

def get_ool_lookup():
    """
    Scans the BSFC and Torque maps to find the best RPM/Torque 
    combination for every power level.
    """
    power_points = np.linspace(5, 100, 20) # 5kW to 100kW
    ool_data = []

    for p_target in power_points:
        best_bsfc = float('inf')
        best_rpm = 1200.0
        best_torque = 20.0

        # Iterate through the maps to find the minimum BSFC for this power
        for i_tr, tr in enumerate(TR_axis):
            for i_rpm, rpm in enumerate(RPM_axis):
                torque = Torque_map[i_tr, i_rpm]
                power = (torque * rpm * 2 * math.pi) / (60 * 1000) # kW
                
                # If this point is close to our target power
                if abs(power - p_target) < (p_target * 0.1): 
                    bsfc = BSFC_map[i_tr, i_rpm]
                    if bsfc < best_bsfc:
                        best_bsfc = bsfc
                        best_rpm = rpm
                        best_torque = torque
        
        ool_data.append((p_target, best_rpm, best_torque))
    
    return np.array(ool_data)

# Pre-calculate the OOL table
OOL_TABLE = get_ool_lookup()

def get_optimal_rpm(power_req_kw):
    """Returns the most efficient RPM for a given power request."""
    return float(np.interp(power_req_kw, OOL_TABLE[:, 0], OOL_TABLE[:, 1]))
