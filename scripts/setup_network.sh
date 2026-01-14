#!/bin/bash
# ============================================================================
# HZMIR - MID-360 网络配置脚本
# 用于配置电脑网卡IP以连接 Livox MID-360
# ============================================================================

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
RED='\033[0;31m'
NC='\033[0m'

echo -e "${CYAN}╔══════════════════════════════════════════════╗${NC}"
echo -e "${CYAN}║  MID-360 网络配置                            ║${NC}"
echo -e "${CYAN}╚══════════════════════════════════════════════╝${NC}"
echo ""

# 显示当前网络接口
echo -e "${GREEN}[*] 当前网络接口:${NC}"
ip link show | grep -E "^[0-9]" | awk '{print "  " $2}'
echo ""

# 查找以太网接口
ETH_IF=$(ip link show | grep -E "eth|enp|eno" | head -1 | awk '{print $2}' | tr -d ':')

if [ -z "$ETH_IF" ]; then
    echo -e "${RED}[错误] 未找到以太网接口${NC}"
    echo -e "请手动配置网络"
    exit 1
fi

echo -e "${YELLOW}检测到以太网接口: $ETH_IF${NC}"
echo ""

# 配置IP
echo -e "${GREEN}[*] 配置 IP 地址为 192.168.1.50...${NC}"
sudo ip addr flush dev $ETH_IF
sudo ip addr add 192.168.1.50/24 dev $ETH_IF
sudo ip link set $ETH_IF up

echo ""
echo -e "${GREEN}[✓] 网络配置完成${NC}"
echo ""
echo -e "电脑 IP: ${CYAN}192.168.1.50${NC}"
echo -e "雷达 IP: ${CYAN}192.168.1.1${NC} (默认)"
echo ""

# 测试连接
echo -e "${GREEN}[*] 测试雷达连接...${NC}"
if ping -c 1 -W 2 192.168.1.1 &> /dev/null; then
    echo -e "${GREEN}[✓] 雷达连接正常!${NC}"
else
    echo -e "${YELLOW}[!] 无法 ping 通雷达，请检查:${NC}"
    echo -e "    1. 雷达是否已上电"
    echo -e "    2. 网线是否连接正确"
    echo -e "    3. 雷达IP是否为 192.168.1.1"
fi
