# Power-Split Hybrid Electric Vehicle (HEV) Simulation – Python

This repository contains a **system-level simulation of a Power-Split Hybrid Electric Vehicle (HEV)** implemented in Python.  
The model is inspired by planetary gear–based hybrid architectures (PSD) and is intended for **learning, experimentation, and algorithm development**.

The emphasis is on **energy flow understanding, supervisory control logic, and component interaction**, rather than high-fidelity production calibration.

---

## Key Features

- Power-Split Device (planetary gear) based hybrid architecture
- Three operating modes:
  - **Mode 1 – EV**
  - **Mode 2 – HEV (Engine + Motor)**
  - **Mode 3 – Engine-only**
- SOC-based supervisory controller
- BSFC-based fuel consumption model
- Battery SOC tracking using power-based coulomb counting
- Drive-cycle-based simulation (UDDS, HWFET, US06, etc.)
- Energy analysis including:
  - Fuel consumption
  - Battery energy usage
  - kWh/100 km
  - MPGe
- Modular, extensible code structure

---

## Repository Structure

```
.
├── simulation_psd.py              # Main simulation loop
├── Supervisory_controller_psd.py  # Mode selection & torque split logic
├── transmission.py                # Planetary gear (PSD) kinematics & torque flow
├── Engine_model.py                # Engine torque maps, BSFC, fuel model
├── Battery_model.py               # Battery SOC & electrical model
├── motor_curve.py                 # Motor torque-speed characteristics
├── vehicle_model_psd.py           # Longitudinal vehicle dynamics
├── driver_controller.py           # PI-based driver (speed tracking)
├── drive_cycle.py                 # Drive cycle loading & interpolation
├── torq_calc.py                   # Traction / adhesion limits
└── README.md
```

---

## Simulation Overview

1. **Drive cycle** provides target vehicle speed  
2. **Driver controller** computes throttle and brake commands  
3. **Supervisory controller**:
   - Selects operating mode based on SOC and vehicle speed
   - Allocates torque between engine, MG1, and MG2  
4. **Engine model**:
   - Generates torque and fuel flow using torque maps and BSFC  
5. **Transmission (PSD)**:
   - Couples engine, MG1, and MG2 via planetary gear relations  
6. **Vehicle model**:
   - Computes acceleration and vehicle speed  
7. **Battery model**:
   - Updates SOC based on electrical power demand  
8. **Energy analysis**:
   - Computes fuel energy, battery energy, total energy, and MPGe  

---

## Operating Modes

| Mode | Description |
|-----|-------------|
| 1 | EV-only operation (engine off) |
| 2 | Hybrid operation with SOC-based power split |
| 3 | Engine-dominant operation (electric assist simplified) |

> **Note**  
> Electrical losses and motor drag effects in Engine-only mode are intentionally simplified for clarity and will be refined in future iterations.

---

## How to Run

### 1. Install dependencies
```bash
pip install numpy matplotlib openpyxl
```

### 2. Run the simulation
```bash
python simulation_psd.py
```

By default, the simulation runs on the **HWFET** drive cycle.

To change the drive cycle:
```python
results, fuel_g, batt_j, dist_m = run_simulation("UDDS")
```

Supported cycles include:
- UDDS
- HWFET
- US06


---

## Outputs

- Vehicle speed vs drive cycle
- Engine, MG1, and MG2 speeds
- Torque distribution across powertrain components
- Power flow (engine vs electric)
- Battery SOC trajectory
- Fuel flow rate
- Terminal energy summary printed to console

Example:
```
ENERGY ANALYSIS SUMMARY
Total Distance:      XX miles
Fuel Consumed:       XX g
Engine Energy:       XX kWh
Battery Energy:      XX kWh
Total Energy Used:   XX kWh
Fuel Economy:        XX MPGe
```

---

## Design Philosophy

- System-level clarity over excessive detail
- Physics-based but intentionally simplified
- Clean separation of components
- Designed to be easily extended with:
  - Regenerative braking
  - Motor/inverter efficiency maps
  - Thermal models
  - Advanced energy management strategies (ECMS, MPC)

---

## Intended Audience

- Students learning hybrid vehicle architectures
- Engineers transitioning into electrified powertrains
- Control engineers prototyping supervisory logic
- Anyone interested in HEV energy flow and PSD behavior

---

## Limitations & Future Work

Current limitations:
- Simplified inverter and motor loss modeling
- No explicit regenerative braking strategy
- No thermal modeling

Planned enhancements:
- Regenerative braking logic
- ECMS-based energy management
- Motor/inverter efficiency maps
- Battery thermal dynamics

---

## Disclaimer

This project is for **educational and demonstration purposes only**.  
It does **not** represent production-level vehicle software and should not be used for real-world vehicle control.

---

## Author

Developed by **Rajeshwar Yadav**  
- Email : ryadav1@mtu.edu
- Focus: Electrified powertrains, powertrain controls, and system-level modeling
