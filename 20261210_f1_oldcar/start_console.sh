#!/bin/bash
# 開啟車輛控制台 GUI。第一次或改過程式後加 --build 重新編譯。
#   ./start_console.sh [--build]
# 用 SSH 連進來時要用 ssh -X（或 -Y）才開得了視窗；沒有螢幕就改用：
#   ros2 launch car_relocalize use_map.launch.py speed_to_erpm_gain:=<這台車的值>
# 也可以雙擊同一層的「F1TENTH控制台」啟動器（編譯方式見 src/car_console/launcher/launcher.c）。
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$WS" || exit 1
# 從啟動器 / 捷徑（沒有終端）開啟時，把輸出存到 log 方便除錯
if [ ! -t 1 ]; then
    mkdir -p "$HOME/.cache"
    exec >>"$HOME/.cache/car_console.log" 2>&1
    echo "===== $(date) ====="
fi
# 從啟動器開啟時不會讀 ~/.bashrc，ROS_DOMAIN_ID 等設定會不見（會跟另一台車不在同一個 ROS 設定）
# 這裡只抓 ~/.bashrc 裡這幾個變數的 export，跟終端保持一致
for var in ROS_DOMAIN_ID ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION; do
    if [ -z "${!var}" ] && [ -f "$HOME/.bashrc" ]; then
        val=$(grep -E "^[[:space:]]*export[[:space:]]+$var=" "$HOME/.bashrc" | tail -1 | sed -E "s/^[^=]*=//; s/^[\"']//; s/[\"'][[:space:]]*$//")
        [ -n "$val" ] && export "$var=$val"
    fi
done
source /opt/ros/humble/setup.bash
if [ "$1" = "--build" ] || [ ! -f install/car_console/share/car_console/package.xml ] || [ ! -f install/car_lead/share/car_lead/package.xml ]; then
    echo "編譯中（第一次約 2 分鐘）…"
    colcon build --symlink-install || { echo "✘ 編譯失敗"; exit 1; }
fi
source install/setup.bash
if [ -z "$DISPLAY" ] && [ -z "$WAYLAND_DISPLAY" ]; then
    echo "✘ 沒有螢幕（DISPLAY 是空的）。SSH 要用 'ssh -X 使用者@車子IP' 連線，或接螢幕 / 遠端桌面。"
    echo "  不需要畫面的做法： ros2 launch car_relocalize use_map.launch.py speed_to_erpm_gain:=4614.0"
    exit 1
fi
python3 -c "import PyQt5" 2>/dev/null || { echo "✘ 缺少 PyQt5： sudo apt install python3-pyqt5"; exit 1; }
python3 -c "import serial" 2>/dev/null || { echo "✘ 缺少 pyserial： pip3 install --user pyserial"; exit 1; }
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}（兩台車要不同）"
export CAR_WS="$WS"
exec ros2 run car_console car_console
