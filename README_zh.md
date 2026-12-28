<div align="center">

# RS-Studio

**灵足时代（RobStride）RS00 / RS06 多关节电机开源调试上位机**

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Python](https://img.shields.io/badge/Python-3.10%2B-green.svg)](https://www.python.org/)
[![Platform](https://img.shields.io/badge/Platform-Windows%20%7C%20Linux%20%7C%20Jetson-orange.svg)](#可部署环境说明)
[![CAN](https://img.shields.io/badge/Bus-CAN%202.0B%20(1%20Mbps)-purple.svg)](#硬件与总线要求)
[![Tests](https://github.com/hexiuwan-cloud/RS-Studio/actions/workflows/ci.yml/badge.svg)](https://github.com/hexiuwan-cloud/RS-Studio/actions/workflows/ci.yml)

[English](README.md) · [简体中文](README_zh.md) · [使用说明书](MANUAL.md) · [安全与免责声明](DISCLAIMER.md)

</div>

---

> [!CAUTION]
> **安全警示**：灵足时代准直驱关节电机输出力矩大（RS06 峰值 **36 N·m**，RS00 峰值 **14 N·m**）。CAN ID 冲突、型号选错或增益过大都可能导致机械臂高速甩动与人身/设备伤害。上电前请务必完整阅读 [DISCLAIMER.md](DISCLAIMER.md) 与 [MANUAL.md](MANUAL.md)。

---

## 项目简介

**RS-Studio** 是一款轻量、跨平台、零臃肿的开源 **RobStride（灵足时代）RS00 / RS06** 多关节电机调试上位机，直接使用标准 **CAN 2.0B** 分析仪（无需绑定官方私有串口模块）。

项目基于纯 **Python + Tkinter + `python-can`** 构建（无 Qt / matplotlib / Pinocchio 重依赖），可直接部署在 **Windows**、**Ubuntu 桌面端** 和 **NVIDIA Jetson（ARM64）** 上运行，也支持打包成 Windows 独立 `.exe`。

## 核心功能

- **100 Hz 独立线程实时 MIT 控制**
  - Windows 下自动调用 `timeBeginPeriod(1)` + `perf_counter()`，独立后台线程 100 Hz 准时发帧，不受界面重绘卡顿影响。
  - 严格按官方手册分型号编解码（`RS00`: ±33 rad/s, ±14 N·m, Kp ≤ 500, Kd ≤ 5；`RS06`: ±50 rad/s, ±36 N·m, Kp ≤ 5000, Kd ≤ 100）。
  - 左侧切换控制关节时，**其余已使能关节保持原位不失能**。
- **真机验证过的安全架构**
  - **预流帧防窜动使能**：使能前先以当前位置预流 120 ms MIT 帧，使能后监测 0.9 s 轨迹，自动区分正常重力下沉（自动对齐基准）与异常窜动/跑飞（立即失能）。
  - **多圈角度折算**（`wrap_pos` 至 `±4π`），防止 16 位截断导致电机狂转过压。
  - **滑块防误触**：点击滑块轨道空白处被拦截，仅支持按住把手拖动。
  - **绝不静默改写电机 Flash 限幅**（`limit_torque` / `limit_spd`）。
- **缓慢回零与机械零位标定**
  - 采用 **Minimum-Jerk（五次多项式）** 轨迹全臂同步缓慢回零（可调速度 `0.05 ~ 1.5 rad/s`，起止速度与加速度均为 0），支持随时取消或急停；支持单轴/全轴设机械零位。
- **动作记忆（示教与回放）**
  - 支持失能手掰或使能微调后记录多组 6 轴姿态，支持停留时间/速度编辑、JSON 导入导出与多轮循环平滑回放。
- **重复定位精度测试**
  - 自动执行 `N` 轮 `A → B（稳定等待 + 多帧均值采样）→ A` 往返测试，实时统计均值、准确度偏差、极差、`±半极差`、`σ`、`3σ`，一键导出 Excel 兼容 **CSV 报告**。
- **零依赖解析动力学重力补偿**
  - 内置纯标准库 URDF 动力学求解器（`gravity_model.py`，与势能梯度 $\partial V/\partial q$ 误差 `< 1e-9 N·m`），支持 `velocity_lock`（松手锁位/轻推跟随）与 `basic` 柔顺拖动，具备运动互斥保护与急停/关窗自动恢复增益防泄漏机制。
- **CAN ID 修改与同号检测**
  - 连续多次 ping 统计 UID 数量，防止多颗出厂默认 `ID=127` 电机同挂总线改号导致全被改重或 CAN bus-off。
- **四国语言实时切换、全参数记忆与一键报告错误**
  - 顶部实时切换 **中文 / English / 日本語 / 한국어**（无需重启）。
  - 自动持久化全局设置（`settings.json`）、各关节型号/UID/`Kp`/`Kd`/前馈（`joints.json`）与动作点位（`poses.json`）。
  - 内置 **报告错误 / 导出诊断** 功能与全局异常捕获钩子，一键生成包含系统环境、CAN 状态、6 轴故障位与类型 21 故障码、日志与 Traceback 的 `.txt` 报告或 GitHub Issue Markdown。

---

## 可部署环境说明

| 部署平台 | CPU 架构 | 操作系统 | Python 环境 | CAN 后端与通道 | 适配器 / 驱动说明 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Windows 电脑** | x86_64 | Windows 10 / 11 | Python 3.10 ~ 3.14（或直接运行打包 exe） | `pcan` (`PCAN_USBBUS1`) / `gs_usb` | PEAK PCAN-USB（需 PEAK 驱动与 `PCANBasic.dll`）或 candleLight（WinUSB） |
| **Linux 桌面 / 工控机** | x86_64 | Ubuntu 20.04 / 22.04 / 24.04 | Python 3.10+ 及 `python3-tk` | `socketcan` (`can0` / `can1`) | Linux 内核 `peak_usb` / `gs_usb` / `slcan` |
| **NVIDIA Jetson** | ARM64 (`aarch64`) | JetPack 5 / 6（Ubuntu 20.04 / 22.04） | Python 3.10+ 及 `python3-tk` | `socketcan`（外接 USB-CAN 通常为 `can1`，板载 `mttcan` 占 `can0`） | PEAK 官方 `peak-linux-driver`（`NET=NETDEV_SUPPORT`）或 `gs_usb` |

### 硬件与总线要求
- **支持电机**：灵足时代 `RS00`、`RS06`（CAN 2.0B 29 位扩展帧，**1 Mbps**）。
- **默认 6 轴拓扑**（可在界面或 `joints.json` 自由修改）：`J1/J4/J5/J6 = RS00`，`J2/J3 = RS06`（ID `1~6`）。
- **总线物理层**：48 V 供电、CAN_H / CAN_L 双绞线与共地、总线两端接 **120 Ω 终端电阻**（断电测量 CAN_H 与 CAN_L 间约 60 Ω）。

---

## 快速部署与运行

### 1. Windows 源码运行 / 打包

```powershell
git clone https://github.com/hexiuwan-cloud/RS-Studio.git
cd RS-Studio
python -m venv .venv
.\.venv\Scripts\activate
pip install -r requirements.txt
# 将 PCANBasic.dll 放入 lib\PCANBasic.dll（或安装 PEAK 官方驱动）
python rs_studio.py
```

一键打包独立 exe（`--onedir` 模式，避免单文件临时目录权限问题）：
```bat
build_exe.bat
```

### 2. Linux / NVIDIA Jetson 一键部署

```bash
git clone https://github.com/hexiuwan-cloud/RS-Studio.git
cd RS-Studio
bash setup_jetson.sh
```

拉起 SocketCAN（若 Jetson 板载 `mttcan` 占用 `can0`，外接 USB-CAN 请用 `can1`）：
```bash
sudo ip link set can1 down 2>/dev/null || true
sudo ip link set can1 type can bitrate 1000000
sudo ip link set can1 up
./run_jetson.sh
```

### 3. 运行无硬件单元测试

```bash
python test_studio.py
```

---

## 简明使用流程

详细图文步骤与故障排查请参阅 **[MANUAL.md](MANUAL.md)**：

1. **连接与扫描**：选好接口（Windows 选 `pcan` / `PCAN_USBBUS1`；Jetson 选 `socketcan` / `can1`），波特率 `1000000` → 点 **连接 CAN** → **扫描总线**。
2. **首次改独立 ID**：出厂电机默认全为 `ID=127`，**必须一次只接一颗**，在 **编号 / 改 ID** 页先点 **读取 UID 并检测同号冲突**，确认仅 1 颗后再写入 `1~126`。
3. **核对电机型号**：逐个选中关节核对 `RS00` / `RS06`（选错型号会导致力矩被放大/缩小 2.6 倍）。
4. **安全使能**：点顶部 **▶▶ 全部启动（保位）**，观察日志确认各轴为「稳住」或「静态下沉（已自动对齐）」。
5. **开始调试**：拖动滑块把手 / 缓慢回零 / 动作记忆示教 / 重复定位精度测试 / 重力补偿拖动示教；遇到异常随时按红色 **⛔ 全部急停失能**，并可点底部 **报告错误 / 导出诊断** 保存现场信息。

---

## 免责声明与许可

本项目基于 [MIT License](LICENSE) 开源，按「现状」提供，不附带任何明示或暗示的担保。使用者需自行承担硬件接线、机械限位、硬件急停以及真机调试过程中的全部安全责任，详见 [DISCLAIMER.md](DISCLAIMER.md)。
