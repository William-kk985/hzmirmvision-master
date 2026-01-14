#!/bin/bash
# ============================================================================
# VNC 服务器配置脚本 (共享当前桌面)
# 适用于 Ubuntu 22.04
# 使用 x11vnc 共享实际桌面，支持 RealVNC Viewer
# ============================================================================

set -e

RED='\033[0;31m'
GREEN='\033[0;32m'
CYAN='\033[0;36m'
YELLOW='\033[1;33m'
NC='\033[0m'

VNC_PORT=5900
VNC_PASSWORD="hzmir25"

echo -e "${CYAN}======================================${NC}"
echo -e "${CYAN}  VNC 服务器配置脚本${NC}"
echo -e "${CYAN}======================================${NC}"

if [ "$EUID" -ne 0 ]; then
    SUDO="sudo"
else
    SUDO=""
fi

# 安装依赖
install_vnc() {
    echo -e "${CYAN}[1/5] 安装 x11vnc...${NC}"
    $SUDO apt update
    $SUDO apt install -y x11vnc net-tools
    echo -e "${GREEN}[OK] x11vnc 安装完成${NC}"
}

# 禁用 Wayland，启用 X11
disable_wayland() {
    echo -e "${CYAN}[2/5] 配置 X11 (禁用 Wayland)...${NC}"
    
    if grep -q "^#WaylandEnable=false" /etc/gdm3/custom.conf 2>/dev/null; then
        $SUDO sed -i 's/^#WaylandEnable=false/WaylandEnable=false/' /etc/gdm3/custom.conf
        echo -e "${YELLOW}[!] 已禁用 Wayland，需要重启生效${NC}"
        NEED_REBOOT=true
    elif grep -q "^WaylandEnable=false" /etc/gdm3/custom.conf 2>/dev/null; then
        echo -e "${GREEN}[OK] Wayland 已禁用${NC}"
    else
        echo "WaylandEnable=false" | $SUDO tee -a /etc/gdm3/custom.conf
        echo -e "${YELLOW}[!] 已禁用 Wayland，需要重启生效${NC}"
        NEED_REBOOT=true
    fi
}

# 配置 VNC 密码
setup_password() {
    echo -e "${CYAN}[3/5] 配置 VNC 密码...${NC}"
    mkdir -p ~/.vnc
    x11vnc -storepasswd "$VNC_PASSWORD" ~/.vnc/passwd
    chmod 600 ~/.vnc/passwd
    echo -e "${GREEN}[OK] VNC 密码已设置: $VNC_PASSWORD${NC}"
}

# 创建 systemd 服务 (开机自启动)
setup_service() {
    echo -e "${CYAN}[4/5] 配置开机自启动服务...${NC}"
    
    # 创建系统级 systemd 服务
    $SUDO tee /etc/systemd/system/x11vnc.service > /dev/null << EOF
[Unit]
Description=x11vnc VNC Server for X11 display
After=display-manager.service network.target
Requires=display-manager.service

[Service]
Type=simple
ExecStart=/usr/bin/x11vnc -display :0 -auth guess -forever -loop -noxdamage -repeat -rfbauth /home/$USER/.vnc/passwd -rfbport $VNC_PORT -shared -noxrecord -noxfixes
ExecStop=/usr/bin/killall x11vnc
Restart=on-failure
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF

    $SUDO systemctl daemon-reload
    $SUDO systemctl enable x11vnc.service
    echo -e "${GREEN}[OK] 开机自启动已配置${NC}"
}

# 配置防火墙
setup_firewall() {
    echo -e "${CYAN}[5/5] 配置防火墙...${NC}"
    $SUDO ufw allow $VNC_PORT/tcp 2>/dev/null || true
    echo -e "${GREEN}[OK] 防火墙规则已添加${NC}"
}

# 启动 VNC
start_vnc() {
    # 检查是否在 X11 下运行
    if [ "$XDG_SESSION_TYPE" = "wayland" ]; then
        echo -e "${RED}[Error] 当前是 Wayland 会话，x11vnc 无法工作${NC}"
        echo -e "${YELLOW}请注销后在登录界面选择 'Ubuntu on Xorg' 重新登录${NC}"
        echo -e "${YELLOW}或者重启电脑后会自动使用 X11${NC}"
        return 1
    fi
    
    echo -e "${CYAN}[*] 启动 x11vnc 服务...${NC}"
    $SUDO systemctl start x11vnc.service
    sleep 2
    show_status
}

# 停止 VNC
stop_vnc() {
    echo -e "${CYAN}[*] 停止 x11vnc 服务...${NC}"
    $SUDO systemctl stop x11vnc.service
    echo -e "${GREEN}[OK] VNC 已停止${NC}"
}

# 显示状态
show_status() {
    echo ""
    echo -e "${CYAN}[*] VNC 服务状态:${NC}"
    $SUDO systemctl status x11vnc.service --no-pager 2>/dev/null | head -10 || echo "服务未运行"
    
    LOCAL_IP=$(hostname -I | awk '{print $1}')
    echo ""
    echo -e "${GREEN}======================================${NC}"
    echo -e "${GREEN}  VNC 连接信息${NC}"
    echo -e "${GREEN}======================================${NC}"
    echo -e "${CYAN}  地址: ${YELLOW}${LOCAL_IP}:${VNC_PORT}${NC}"
    echo -e "${CYAN}  密码: ${YELLOW}${VNC_PASSWORD}${NC}"
    echo -e "${CYAN}  会话: ${YELLOW}${XDG_SESSION_TYPE:-unknown}${NC}"
    echo -e "${GREEN}======================================${NC}"
    echo ""
    echo -e "${CYAN}使用 RealVNC Viewer 连接: ${YELLOW}${LOCAL_IP}${NC}"
}

# 检查当前会话类型
check_session() {
    echo -e "${CYAN}[*] 当前会话类型: ${YELLOW}${XDG_SESSION_TYPE:-unknown}${NC}"
    if [ "$XDG_SESSION_TYPE" = "wayland" ]; then
        echo -e "${RED}[!] 当前是 Wayland 会话${NC}"
        echo -e "${YELLOW}    x11vnc 需要 X11 会话才能工作${NC}"
        echo -e "${YELLOW}    请注销后在登录界面选择 'Ubuntu on Xorg'${NC}"
        return 1
    else
        echo -e "${GREEN}[OK] 当前是 X11 会话，可以使用 VNC${NC}"
        return 0
    fi
}

# 主菜单
case "$1" in
    install)
        install_vnc
        disable_wayland
        setup_password
        setup_service
        setup_firewall
        echo ""
        if [ "$NEED_REBOOT" = "true" ]; then
            echo -e "${YELLOW}======================================${NC}"
            echo -e "${YELLOW}  请重启电脑完成配置!${NC}"
            echo -e "${YELLOW}  重启后 VNC 会自动启动${NC}"
            echo -e "${YELLOW}======================================${NC}"
            read -p "现在重启? (y/N): " do_reboot
            if [ "$do_reboot" = "y" ] || [ "$do_reboot" = "Y" ]; then
                $SUDO reboot
            fi
        else
            start_vnc
        fi
        ;;
    start)
        check_session && start_vnc
        ;;
    stop)
        stop_vnc
        ;;
    restart)
        stop_vnc
        sleep 1
        check_session && start_vnc
        ;;
    status)
        check_session
        show_status
        ;;
    enable)
        $SUDO systemctl enable x11vnc.service
        echo -e "${GREEN}[OK] 开机自启动已启用${NC}"
        ;;
    disable)
        $SUDO systemctl disable x11vnc.service
        echo -e "${GREEN}[OK] 开机自启动已禁用${NC}"
        ;;
    *)
        echo "用法: $0 {install|start|stop|restart|status|enable|disable}"
        echo ""
        echo "  install  - 完整安装并配置 VNC (需要重启)"
        echo "  start    - 启动 VNC 服务"
        echo "  stop     - 停止 VNC 服务"
        echo "  restart  - 重启 VNC 服务"
        echo "  status   - 查看 VNC 状态和连接信息"
        echo "  enable   - 启用开机自启动"
        echo "  disable  - 禁用开机自启动"
        exit 1
        ;;
esac
