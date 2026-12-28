#!/usr/bin/env bash
# Jetson (Ubuntu / JetPack) 一键安装与启动配置脚本
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
echo "=== RS Studio Jetson 部署脚本 ==="
echo "工作目录: $DIR"

# 1. 安装系统依赖 (Tkinter + SocketCAN 工具 + CJK 字体)
sudo apt-get update
sudo apt-get install -y python3-tk python3-venv python3-pip can-utils fonts-noto-cjk

# 2. 创建独立虚拟环境并安装 python-can
if [ ! -d "$DIR/.venv" ]; then
    python3 -m venv "$DIR/.venv"
fi
"$DIR/.venv/bin/pip" install --upgrade pip
"$DIR/.venv/bin/pip" install -r "$DIR/requirements.txt"

# 3. 尝试加载 peak_usb / gs_usb 内核模块并启动 can0 (1 Mbps)
sudo modprobe can || true
sudo modprobe can_raw || true
sudo modprobe peak_usb || true
sudo modprobe gs_usb || true

if ip link show can0 >/dev/null 2>&1; then
    echo "检测到 can0，正在配置为 1 Mbps..."
    sudo ip link set can0 down || true
    sudo ip link set can0 type can bitrate 1000000
    sudo ip link set can0 up
    ip -details link show can0
else
    echo "[提示] 当前未检测到 can0（插上 USB-CAN 适配器后再运行一次 bringup_can0.sh 即可）"
fi

# 4. 生成便捷启动脚本与桌面快捷方式
cat > "$DIR/bringup_can0.sh" << 'EOF'
#!/usr/bin/env bash
set -e
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ip -details link show can0
EOF
chmod +x "$DIR/bringup_can0.sh"

cat > "$DIR/run_jetson.sh" << EOF
#!/usr/bin/env bash
cd "$DIR"
exec "$DIR/.venv/bin/python" "$DIR/rs_studio.py" "\$@"
EOF
chmod +x "$DIR/run_jetson.sh"

DESKTOP_DIR="${HOME}/Desktop"
if [ -d "$DESKTOP_DIR" ]; then
    cat > "$DESKTOP_DIR/RS_Studio.desktop" << EOF
[Desktop Entry]
Type=Application
Name=RS Studio
Comment=RobStride 6-Axis Motor Studio
Exec=$DIR/run_jetson.sh
Path=$DIR
Terminal=false
Categories=Utility;Development;
EOF
    chmod +x "$DESKTOP_DIR/RS_Studio.desktop"
    echo "已创建桌面快捷方式: $DESKTOP_DIR/RS_Studio.desktop"
fi

# 5. 运行无硬件单元测试验证
"$DIR/.venv/bin/python" "$DIR/test_studio.py"
echo "=== 部署完成！运行 $DIR/run_jetson.sh 或双击桌面 RS Studio 即可启动 ==="
