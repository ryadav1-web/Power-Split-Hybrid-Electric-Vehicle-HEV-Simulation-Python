import math
import matplotlib.pyplot as plt
import numpy as np

import vehicle_model_psd as vm
from drive_cycle import load_drive_cycle, get_vref_interpolated
from driver_controller import driver_command, delta_time
from Battery_model import battery_soc_calculation
from Supervisory_controller_psd import supervisory_controller
from transmission import transmission_logic, Ns, Nr, FD_ratio
# --- NEW IMPORT ---
from Engine_model import get_optimal_rpm, fuel_flow_from_bsfc

def willis_sun_speed(Wc_radps: float, Wr_radps: float) -> float:
    """Standard Willis equation for PSD sun gear speed (MG1)."""
    return (((Nr + Ns) * Wc_radps) - (Nr * Wr_radps)) / float(Ns)

def rpm_from_radps(w: float) -> float:
    return float(w) * 60.0 / (2.0 * math.pi)

def radps_from_rpm(rpm: float) -> float:
    return float(rpm) * 2.0 * math.pi / 60.0

def run_simulation(cycle_name: str = "HWFET"):
    sim_time = float(delta_time)
    time_list, speed_list = load_drive_cycle(cycle_name)
    
    # Initial States
    veh_speed = 0.0
    SOC = 0.4  # Starting SOC in the middle of the 50-70 range
    Wr = 0.0    # Engine/Ring speed (rad/s)
    time_curr = 0.0
    tau_engine_speed = 0.4  # Engine RPM response time constant

    # --- Energy Tracking Variables ---
    total_fuel_mass_g = 0.0
    total_batt_energy_j = 0.0  # Joules (Watt-seconds)
    total_distance_m = 0.0

    # Result Logging
    res = {
        "t": [], "v": [], "v_ref": [], "SOC": [], "Mode": [],
        "We": [], "Wm1": [], "Wm2": [],
        "Te": [], "Tm1": [], "Tm2": [],
        "Pe": [], "Pm1": [], "Pm2": [], "Pwheel": [], "fuel_flow": []
    }

    while time_curr < time_list[-1]:
        v_ref = get_vref_interpolated(time_curr, time_list, speed_list)
        thr, brk = driver_command(veh_speed, v_ref)

        # 1. Kinematics (Carrier speed based on wheels)
        Wc = (veh_speed / vm.wheel_radius) * FD_ratio
        Ws = willis_sun_speed(Wc, Wr)

        # 2. Controller
        Tm2_req, Te_req, clutch_pos, mode, eng_on, Tm1_req = supervisory_controller(
            SOC, thr, (vm.mu * vm.mass * vm.g), 
            veh_speed, rpm_from_radps(Wr), rpm_from_radps(Ws)
        )

        # --- 3. Engine RPM Target (BSFC Optimized) ---
        target_rpm = 0.0
        if mode == 2:
            # Estimate engine power demand (kW) to find optimal RPM
            Wr_est = max(Wr, radps_from_rpm(1000))
            P_eng_req_kw = (Te_req * Wr_est) / 1000.0
            
            # Lookup the most efficient RPM for this power level
            target_rpm = get_optimal_rpm(P_eng_req_kw)
            target_rpm = np.clip(target_rpm, 1100.0, 4500.0)
            
        elif mode == 3:
            target_rpm = rpm_from_radps(Wc * (Nr + Ns) / float(Nr))

        # Smooth the engine speed transition (Actuator Dynamics)
        Wr_target = radps_from_rpm(target_rpm)
        Wr += (Wr_target - Wr) * (sim_time / tau_engine_speed)
        
        # Recalculate component speeds
        Wc = (veh_speed / vm.wheel_radius) * FD_ratio
        Ws = willis_sun_speed(Wc, Wr)

        # 4. Transmission & Physics Update
        _, _, Twheel = transmission_logic(Ws, Wr, Tm1_req, Tm2_req, Te_req, clutch_pos)
        acc = vm.acceleration_from_wheel_torque(veh_speed, 0.0, Twheel, brk)
        veh_speed = max(0.0, veh_speed + acc * sim_time)

        # --- Energy & Fuel Analysis ---
        # 1. Fuel consumption (g/s)
        if eng_on == 1:
            _, fuel_gps, _, _ = fuel_flow_from_bsfc(rpm_from_radps(Wr), Te_req)
            total_fuel_mass_g += fuel_gps * sim_time
        else:
            fuel_gps = 0.0

        # 2. Battery and Energy (P_elec = MG1 + MG2)
        P_elec_total = (Tm1_req * Ws) + (Tm2_req * Wc)
        total_batt_energy_j += P_elec_total * sim_time
        
        # 3. Distance Tracking
        total_distance_m += veh_speed * sim_time

        SOC, _, _ = battery_soc_calculation(P_elec_total, SOC, dt=sim_time)

        # Log Data
        res["t"].append(time_curr)
        res["v"].append(veh_speed)
        res["v_ref"].append(v_ref)
        res["SOC"].append(SOC)
        res["Mode"].append(mode)
        res["We"].append(rpm_from_radps(Wr))
        res["Wm1"].append(rpm_from_radps(Ws))
        res["Wm2"].append(rpm_from_radps(Wc))
        res["Te"].append(Te_req)
        res["Tm1"].append(Tm1_req)
        res["Tm2"].append(Tm2_req)
        res["Pe"].append(Te_req * Wr / 1000.0)
        res["Pm1"].append(Tm1_req * Ws / 1000.0)
        res["Pm2"].append(Tm2_req * Wc / 1000.0)
        res["Pwheel"].append(Twheel * (veh_speed / vm.wheel_radius) / 1000.0)
        res["fuel_flow"].append(fuel_gps)

        time_curr += sim_time

    return res, total_fuel_mass_g, total_batt_energy_j, total_distance_m

def perform_energy_analysis(fuel_g, batt_j, dist_m):
    """Calculates and prints energy efficiency metrics."""
    # Constants
    GAS_LHV_KWH_KG = 12.0       # Energy in 1kg of gasoline (Lower Heating Value)
    GAS_DENSITY_KG_L = 0.74     # kg per Liter
    MPGE_KWH_GAL = 33.7         # EPA standard kWh per gallon equivalent
    L_TO_GAL = 0.264172         # Liters to US Gallons
    
    # Distance conversions
    dist_km = dist_m / 1000.0
    dist_miles = dist_m / 1609.34
    
    # 1. Engine Energy (Fuel)
    fuel_kg = fuel_g / 1000.0
    fuel_energy_kwh = fuel_kg * GAS_LHV_KWH_KG
    fuel_liters = fuel_kg / GAS_DENSITY_KG_L
    fuel_gallons = fuel_liters * L_TO_GAL
    
    # 2. Battery Energy (Net Electrical)
    batt_energy_kwh = batt_j / 3600000.0  # Convert Joules to kWh
    
    # 3. Total Combined Energy
    total_energy_kwh = fuel_energy_kwh + batt_energy_kwh
    
    # 4. Metrics
    kwh_100km = (total_energy_kwh / (dist_km/100.0)) if dist_km > 0 else 0
    mpge = dist_miles / (total_energy_kwh / MPGE_KWH_GAL) if total_energy_kwh > 0 else 0
    
    print("\n" + "="*40)
    print("         ENERGY ANALYSIS SUMMARY")
    print("="*40)
    print(f"Total Distance:      {dist_miles:.2f} miles ({dist_km:.2f} km)")
    print(f"Fuel Consumed:       {fuel_g:.2f} g ({fuel_gallons:.4f} gal)")
    print(f"Engine Energy:       {fuel_energy_kwh:.3f} kWh")
    print(f"Battery Energy:      {batt_energy_kwh:.3f} kWh (Net)")
    print(f"Total Energy used:   {total_energy_kwh:.3f} kWh")
    print("-" * 40)
    print(f"Efficiency:          {kwh_100km:.2f} kWh/100km")
    print(f"Fuel Economy:        {mpge:.2f} MPGe")
    print("="*40)

def plot_all_results(res):
    t = res["t"]
    
    # Figure 1: Speed Tracking
    plt.figure(figsize=(10, 5))
    plt.plot(t, res["v"], label="Actual", color="blue", linewidth=1.5)
    plt.plot(t, res["v_ref"], "--", label="Target", color="red", alpha=0.6)
    plt.title("Vehicle Speed Tracking ($m/s$)")
    plt.ylabel("Speed ($m/s$)")
    plt.legend(); plt.grid(True)

    # Figure 2: Component RPMs
    plt.figure(figsize=(10, 5))
    plt.plot(t, res["We"], label="Engine (Ring)")
    plt.plot(t, res["Wm1"], label="MG1 (Sun)")
    plt.plot(t, res["Wm2"], label="MG2 (Carrier)", linestyle="--")
    plt.title("Powertrain Component Speeds ($RPM$)")
    plt.ylabel("$RPM$")
    plt.legend(); plt.grid(True)

    # Figure 3: Torque Requests
    plt.figure(figsize=(10, 5))
    plt.plot(t, res["Te"], label="Engine Torque")
    plt.plot(t, res["Tm1"], label="MG1 Reaction Torque")
    plt.plot(t, res["Tm2"], label="MG2 Tractive Torque")
    plt.title("Torque Requests ($Nm$)")
    plt.ylabel("Torque ($Nm$)")
    plt.legend(); plt.grid(True)

    # Figure 4: Power Flow
    plt.figure(figsize=(10, 5))
    pe = np.array(res["Pe"])
    pm1 = np.array(res["Pm1"])
    pm2 = np.array(res["Pm2"])
    plt.plot(t, pe, label="Engine Power")
    plt.plot(t, pm1 + pm2, label="Battery Power (Total Elec)", color="green")
    plt.title("Power Distribution ($kW$)")
    plt.ylabel("Power ($kW$)")
    plt.legend(); plt.grid(True)

    # Figure 5: SOC and Mode
    fig, ax1 = plt.subplots(figsize=(10, 5))
    ax1.plot(t, np.array(res["SOC"]) * 100, color='blue', label="SOC %", linewidth=2)
    ax1.set_ylabel("SOC %")
    ax1.set_ylim(0, 100); ax1.grid(True)
    
    ax2 = ax1.twinx()
    ax2.step(t, res["Mode"], color='green', label="Mode", where='post', linewidth=1.5)
    ax2.set_ylabel("Mode (1:EV, 2:HEV, 3: Engine only)")
    ax2.set_yticks([1, 2, 3])
    
    plt.title("Battery SOC and Operating Mode")
    plt.tight_layout()

    # Figure 6: Fuel Flow
    plt.figure(figsize=(10, 5))
    plt.plot(t, res["fuel_flow"], color="orange", label="Fuel Flow (g/s)")
    plt.title("Fuel Consumption Rate")
    plt.ylabel("g/s")
    plt.legend(); plt.grid(True)
    
    plt.show()

if __name__ == "__main__":
    # Ensure cycle file is present or choose another supported name
    results, fuel_g, batt_j, dist_m = run_simulation("HWFET")
    perform_energy_analysis(fuel_g, batt_j, dist_m)
    plot_all_results(results)