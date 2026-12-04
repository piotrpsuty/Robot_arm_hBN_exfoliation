# Automated Wet Exfoliation of 2D materials

Control software and 3D-printable CAD hardware for automating the wet exfoliation of hexagonal 2D materials such as Boron Nitride (hBN) using a **Dobot Magician** robotic arm .

## Repository Structure

```text
Robot_arm_hBN_exfoliation/
├── exfoliation_ui.py          # Web control interface & multi-sample automation controller
├── test_demo.py               # Standalone CLI demo script for a single exfoliation cycle
├── test_commands.ipynb        # Jupyter notebook for interactive pose & gripper testing
└── CAD_design/
    ├── connector.py           # Parametric build123d script for pneumatic/tubing connectors
    ├── connector_exports/     # Generated STEP & STL connector variants
    └── Holder/
        └── ZPS-podstawka.stl  # 3D-printable holder/base stand (Kacper)
```

## Prerequisites & Environment Setup

The robot control software runs on **Linux (Ubuntu)**, **Windows**, and **macOS** using Python 3.10+.

### 1. Serial Port Setup (Linux / Ubuntu)
By default, Ubuntu restricts access to USB serial ports. Grant your user account access by adding it to the `dialout` group:

```bash
sudo usermod -a -G dialout $USER
```
> **Important:** Log out and log back in (or reboot) for group permission changes to take effect.

Connect the Dobot Magician via USB, power it on, and verify its serial port (typically `/dev/ttyUSB0` on Linux or `COM3` on Windows):
```bash
ls /dev/ttyUSB*
```

### 2. Create the Virtual Environment
Clone this repository and create an isolated Python virtual environment:

```bash
git clone https://github.com/piotrpsuty/Robot_arm_hBN_exfoliation.git
cd Robot_arm_hBN_exfoliation

python3 -m venv .venv
source .venv/bin/activate  # On Windows: .venv\Scripts\activate
```

### 3. Install Dependencies

**Robot Control & Web UI** (uses Python's built-in HTTP server — no extra web framework needed):
```bash
pip install pydobot pyserial
```

**Parametric CAD Generation** *(optional, required only to modify/regenerate models in `CAD_design/connector.py`)*:
```bash
pip install build123d ocp_vscode
```

---

## Usage

### Web Control Interface (Recommended)
Activate your virtual environment and start the web dashboard:

```bash
python exfoliation_ui.py
```

Optional CLI flags:
```bash
python exfoliation_ui.py --host 127.0.0.1 --port 8080 --no-browser
```

This launches a local control interface at `http://127.0.0.1:8080` featuring:
- **Hardware & Simulation Modes:** Auto-detects serial ports across Linux/Windows/macOS using a resilient `RobustDobot` serial wrapper, or runs in **Simulation Mode** to preview sequences without hardware connected.
- **Configurable Dipping Parameters:**
  - Dipping speed & acceleration (`mm/s`, `mm/s²`)
  - Dipping rotation angle ($\Delta R$)
  - Liquid surface height ($Z_{\text{surface}}$) and immersion depth ($\Delta Z_{\text{dip}}$)
  - Submerged hold/dwell time and number of dip cycles per sample
- **Multi-Sample Queue:** Add, enable/disable, and sequence multiple sample pickup/return coordinates next to the dipping station, or capture coordinates directly from the Dobot's live pose.
- **$J_1$ Gripper Angle Compensation:** Automatically compensates Cartesian $R = \theta_{\text{servo}} + \operatorname{atan2}(Y, X)$ so the physical 4th-axis gripper servo ($J_4$) maintains a constant orientation during horizontal $(X, Y)$ travel and rotates strictly in place.
- **Manual Controls & Safety Abort:** Jog to Home or above any sample slot, toggle the pneumatic gripper, inspect live pose/logs, and safely abort an active run (automatically lifting the arm to `safe_z`).

### Standalone CLI Demo
To run a minimal single-position dipping sequence from the terminal (ensure `/dev/ttyUSB0` matches your port):
```bash
python test_demo.py
```

> **Note:** Make sure no other process (such as an active kernel in `test_commands.ipynb` or DobotStudio) is holding the serial port before connecting.

---

## Automated Wet Exfoliation Sequence

For each enabled sample in the queue, `exfoliation_ui.py` executes the following steps:

1. **Initialize:** Move to the home/dipping station at safe clearance height (`safe_z`), level the gripper servo (`home_r`), and ensure the gripper is open.
2. **Sample Pickup:** Translate horizontally at `safe_z` above the sample slot, lower vertically to the sample height, and actuate the pneumatic gripper.
3. **Transfer to Bath:** Lift vertically to `safe_z` and translate to the dipping station while keeping the physical gripper angle locked.
4. **Orient & Approach:** Rotate the gripper in place to the target dipping angle (`home_r + dip_angle`) and descend at normal speed to the liquid surface ($Z_{\text{surface}}$).
5. **Controlled Immersion:** Slowly immerse the sample to $Z_{\text{surface}} - \Delta Z_{\text{dip}}$ at `dip_speed`, hold for `hold_time` (if configured), and withdraw at `dip_speed` for the configured number of `dip_cycles`.
6. **Reset & Return:** Ascend to `safe_z`, level the gripper back to `home_r`, return the processed sample to its slot, release the gripper, and proceed to the next sample before parking at the home position.

---

## CAD Hardware (`CAD_design/`)

Custom 3D-printable fixtures and pneumatic connectors are located in `CAD_design/`:

- **`Holder/ZPS-podstawka.stl`** — Base stand / holder ready for slicing and 3D printing.
- **`connector.py`** — Parametric [`build123d`](https://github.com/gumyr/build123d) script that generates stepped/barbed tubing connectors on a rounded rectangular base with an internal through-bore. Running the script exports `.stl` (for 3D printing) and `.step` (for CAD assemblies) files for all presets (`default`, `thin`, `wide`, `very_wide`) into `CAD_design/connector_exports/`:
  ```bash
  python CAD_design/connector.py
  ```
  If [`ocp_vscode`](https://github.com/bernhard-42/vscode-ocp-cad-viewer) is installed in VS Code, running `connector.py` also previews the generated 3D part interactively.

---

## References
- [`pydobot` Documentation](https://github.com/luismesas/pydobot)
- [`build123d` Documentation](https://build123d.readthedocs.io/)

## Roadmap
- [x] Initial Dobot serial communication and environment setup
- [x] Standalone dipping demonstration script (`test_demo.py`)
- [x] Web UI for wet exfoliation parameter control, simulation mode, and multi-sample pickup/return routine (`exfoliation_ui.py`)
- [ ] Parametric CAD design and 3D printing of holder models (`CAD_design/`)
