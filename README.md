<div align="center">

# RS-Studio

**Open-Source Multi-Joint Commissioning & Control Studio for RobStride (RS00 / RS06) Actuators**

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Python](https://img.shields.io/badge/Python-3.10%2B-green.svg)](https://www.python.org/)
[![Platform](https://img.shields.io/badge/Platform-Windows%20%7C%20Linux%20%7C%20Jetson-orange.svg)](#supported-deployment-environments)
[![CAN](https://img.shields.io/badge/Bus-CAN%202.0B%20(1%20Mbps)-purple.svg)](#hardware--adapters)
[![Tests](https://github.com/hexiuwan-cloud/RS-Studio/actions/workflows/ci.yml/badge.svg)](https://github.com/hexiuwan-cloud/RS-Studio/actions/workflows/ci.yml)

[English](README.md) · [简体中文](README_zh.md) · [User Manual / 使用说明书](MANUAL.md) · [Safety & Disclaimer / 免责声明](DISCLAIMER.md)

</div>

---

> [!CAUTION]
> **Safety First**: RobStride quasi-direct-drive actuators deliver high peak torque (RS06 up to **36 N·m**, RS00 up to **14 N·m**). Misconfigured CAN IDs, motor models, or gains can cause sudden high-speed motion and physical injury. Read [DISCLAIMER.md](DISCLAIMER.md) carefully before powering on hardware.

---

## Overview

**RS-Studio** is a lightweight, zero-bloat, cross-platform desktop studio for commissioning, tuning, teaching, and testing **RobStride (灵足时代) RS00 / RS06** robotic joint actuators over standard **CAN 2.0B** adapters (no vendor-locked USB-serial dongle required).

Built purely with **Python + Tkinter + `python-can`** (no Qt / matplotlib / Pinocchio runtime overhead), it runs natively on **Windows**, **Ubuntu Desktop**, and **NVIDIA Jetson (ARM64)**, and can be packaged into a standalone Windows executable.

## Key Features

- **100 Hz Real-Time Multi-Joint MIT Control**
  - Dedicated background 100 Hz TX loop (`timeBeginPeriod(1)` + `perf_counter()` on Windows) isolated from GUI redraws.
  - Per-joint manual-verified scaling (`RS00`: ±33 rad/s, ±14 N·m, Kp ≤ 500, Kd ≤ 5; `RS06`: ±50 rad/s, ±36 N·m, Kp ≤ 5000, Kd ≤ 100).
  - Switching active joint **keeps all other enabled joints holding in place**.
- **Hardware-Validated Safety Architecture**
  - **Pre-streaming anti-jerk enable**: streams current position for 120 ms before enabling, then monitors the 0.9 s trajectory to distinguish normal gravity sag (auto-aligned) from jerk/runaway (immediate disable).
  - **Multi-turn angle wrapping** (`wrap_pos` to `±4π`) prevents 16-bit truncation runaway.
  - **Drag-only slider**: track clicks are blocked; only thumb dragging moves the actuator.
  - **Non-invasive**: never silently overwrites Flash `limit_torque` / `limit_spd`.
- **Smooth Minimum-Jerk Homing & Mechanical Zeroing**
  - Synchronized quintic polynomial homing (`0.05 ~ 1.5 rad/s` cap) with one-click cancel and top-priority E-STOP.
- **Action Memory (Teach & Playback)**
  - Record multi-joint poses (manual backdriving or MIT jogging), configure per-pose dwell & speed, persist to `poses.json`, import/export JSON, and replay smoothly.
- **Repeatability Precision Test**
  - Automated `A → B (settle & multi-frame average) → A` cycling for `N` rounds, live statistics (`Mean`, `Bias`, `Range`, `±Half-Range`, `σ`, `3σ`), and one-click UTF-8-BOM **CSV report export**.
- **Zero-Dependency Analytical Gravity Compensation**
  - Built-in analytical URDF solver (`gravity_model.py`, matches `dV/dq` to `< 1e-9 N·m`) supporting `velocity_lock` (auto-lock when released) and `basic` compliant hand-guiding, with mutual-exclusion guards and automatic gain restoration on stop/E-STOP/exit.
- **CAN ID Setup & Duplicate Conflict Detection**
  - Repeated UID probing detects multiple factory-default `ID=127` actuators before allowing CAN ID writes (`1~126`, immediate effect).
- **4-Language Live UI, Full Parameter Memory & Built-in Error Reporter**
  - Instant switching between **中文 / English / 日本語 / 한국어** without restart.
  - Auto-saves all UI settings (`settings.json`), per-joint model/UID/`Kp`/`Kd`/feedforward (`joints.json`), and taught poses (`poses.json`).
  - Built-in **Report Issue / Export Diagnostics** button captures OS/Python/CAN status, 6-axis telemetry & Type-21 fault codes, recent logs, and unhandled tracebacks into `.txt` or GitHub Issue Markdown.

---

## Supported Deployment Environments

| Platform | Architecture | OS / Runtime | Python | CAN Backend | Adapter / Driver |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Windows PC** | x86_64 | Windows 10 / 11 | 3.10 – 3.14 (or standalone `.exe`) | `pcan` (`PCAN_USBBUS1`) / `gs_usb` | PEAK PCAN-USB (`PCANBasic.dll`) / candleLight (`WinUSB`) |
| **Linux Desktop** | x86_64 | Ubuntu 20.04 / 22.04 / 24.04 | 3.10+ + `python3-tk` | `socketcan` (`can0` / `can1`) | Kernel `peak_usb` / `gs_usb` / `slcan` |
| **NVIDIA Jetson** | ARM64 (`aarch64`) | JetPack 5 / 6 (Ubuntu 20.04 / 22.04) | 3.10+ + `python3-tk` | `socketcan` (`can1` for USB-CAN, `can0` for onboard `mttcan`) | PEAK `peak-linux-driver` (`netdev`) or `gs_usb` |

### Hardware & Adapters
- **Supported Actuators**: RobStride `RS00`, `RS06` (CAN 2.0B Extended 29-bit ID, **1 Mbps**).
- **Default 6-Axis Topology** (editable per joint in UI or `joints.json`):
  - `ID 1 (J1)`: `RS00` | `ID 2 (J2)`: `RS06` | `ID 3 (J3)`: `RS06` | `ID 4 (J4)`: `RS00` | `ID 5 (J5)`: `RS00` | `ID 6 (J6)`: `RS00`
- **Physical Bus Requirements**: 48 V DC power supply (check motor voltage limits), twisted CAN_H/CAN_L with common GND, and **120 Ω termination resistors** at both ends of the bus (~60 Ω measured across CAN_H–CAN_L when powered off).

---

## Quick Start

### 1. Windows (Source)

```powershell
git clone https://github.com/hexiuwan-cloud/RS-Studio.git
cd RS-Studio
python -m venv .venv
.\.venv\Scripts\activate
pip install -r requirements.txt
# Place PCANBasic.dll in lib\PCANBasic.dll (or install PEAK PCAN-Basic driver)
python rs_studio.py
```

Build standalone Windows executable (`--onedir`):
```bat
build_exe.bat
```

### 2. Linux / NVIDIA Jetson (SocketCAN)

```bash
git clone https://github.com/hexiuwan-cloud/RS-Studio.git
cd RS-Studio
bash setup_jetson.sh
```

Bring up SocketCAN at 1 Mbps (replace `can0` with `can1` if onboard `mttcan` occupies `can0`):
```bash
sudo ip link set can1 down 2>/dev/null || true
sudo ip link set can1 type can bitrate 1000000
sudo ip link set can1 up
./run_jetson.sh
```

> **Jetson + PCAN-USB Note**: Some JetPack 5.15 Tegra kernels omit `peak_usb.ko`. Compile PEAK's official `peak-linux-driver` with `make -C driver NET=NETDEV_SUPPORT` so PCAN-USB enumerates as `can1`.

### 3. Run Offline Mock-Bus Unit Tests (No Hardware Needed)

```bash
python test_studio.py
```

---

## Brief User Guide

For the full step-by-step manual and fault code table, see **[MANUAL.md](MANUAL.md)**.

1. **Connect & Scan**: Select interface (`pcan` on Windows / `socketcan` on Linux), channel (`PCAN_USBBUS1` or `can1`), bitrate `1000000` → click **Connect CAN** → **Scan Bus**.
2. **Assign Unique IDs First**: Factory actuators ship with `ID=127`. Connect **one motor at a time**, open **CAN ID Setup**, click **Read UID & Check Duplicates**, then write `1~126`.
3. **Verify Models**: Select each joint on the left and confirm `RS00` vs `RS06` (wrong model causes 2.6× torque scaling error!).
4. **Enable Safely**: Click **▶▶ Start All (Hold)**; review the log for `OK` / `sag` (auto-aligned) / `jerk` (auto-disabled).
5. **Control / Home / Teach / Test**:
   - **MIT Control**: Drag slider thumb (track clicks blocked), use step buttons, set mechanical zero, or click **🏠 Slow Home All**.
   - **Action Memory**: Record poses and replay smoothly.
   - **Repeatability**: Set Points A & B, run `N` cycles, and export CSV.
   - **Gravity Comp**: Enable `velocity_lock` or `basic` after all 6 axes are active; click **Stop & Hold Pose** before switching back to position control.
6. **Emergency Stop**: Click red **⛔ E-STOP Disable All** at any time to immediately halt trajectories and disable all actuators.

---

## Project Structure

```text
RS-Studio/
├── rs_studio.py          # Main Tkinter 7-tab desktop studio & exception reporter
├── rs_driver.py          # RobStride CAN 29-bit protocol, 100 Hz TX loop, persistence & diagnostics
├── gravity_model.py      # Zero-dependency analytical URDF gravity & EE Jacobian solver
├── i18n.py               # 4-language live translations (zh / en / ja / ko)
├── test_studio.py        # Offline mock-bus unit test suite (11 tests)
├── joints.example.json   # Example per-joint topology & MIT gains configuration
├── setup_jetson.sh       # One-click Ubuntu / NVIDIA Jetson installer
├── build_exe.bat         # Windows PyInstaller (--onedir) build script
├── requirements.txt      # Python dependencies
├── MANUAL.md             # Concise bilingual user manual & troubleshooting guide
├── DISCLAIMER.md         # Safety warning & legal disclaimer
└── LICENSE               # MIT License
```

---

## Disclaimer

This software is provided **"AS IS"** under the MIT License without warranty of any kind. You are solely responsible for hardware safety, mechanical limits, emergency-stop hardware, and verifying actuator models and parameters before energizing motors. See [DISCLAIMER.md](DISCLAIMER.md) for full terms.
