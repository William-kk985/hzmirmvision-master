#!/bin/bash
# 海康 MVS SDK 安装脚本
# 
# 使用方法:
# 1. 从海康官网下载 MVS: https://www.hikrobotics.com/cn/machinevision/service/download?module=0
#    选择 "机器视觉工业相机客户端MVS V2.1.2 (Linux)" 
# 2. 将下载的文件放到 third_party/MVS/ 目录
# 3. 运行此脚本: ./scripts/install_hikrobot_mvs.sh

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
MVS_DIR="$PROJECT_DIR/third_party/MVS"

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

echo -e "${GREEN}=== 海康 MVS SDK 安装脚本 ===${NC}"

# 检查是否有安装包
MVS_FILE=""
for f in "$MVS_DIR"/*.tar.gz "$MVS_DIR"/*.zip; do
    if [ -f "$f" ] && [ -s "$f" ]; then
        MVS_FILE="$f"
        break
    fi
done

if [ -z "$MVS_FILE" ]; then
    echo -e "${YELLOW}未找到 MVS 安装包!${NC}"
    echo ""
    echo "请按以下步骤操作:"
    echo "1. 打开浏览器访问: https://www.hikrobotics.com/cn/machinevision/service/download?module=0"
    echo "2. 下载 '机器视觉工业相机客户端MVS V2.1.2 (Linux)'"
    echo "3. 将下载的文件复制到: $MVS_DIR/"
    echo "4. 重新运行此脚本"
    echo ""
    echo -e "${YELLOW}或者使用以下命令直接安装到系统 (如果你有 .deb 包):${NC}"
    echo "  sudo dpkg -i MVS-xxx.deb"
    exit 1
fi

echo -e "${GREEN}找到安装包: $MVS_FILE${NC}"

# 解压
echo -e "${GREEN}解压中...${NC}"
if [[ "$MVS_FILE" == *.zip ]]; then
    unzip -q -o "$MVS_FILE" -d "$MVS_DIR/"
elif [[ "$MVS_FILE" == *.tar.gz ]]; then
    tar -xzf "$MVS_FILE" -C "$MVS_DIR/"
fi

# 查找解压后的目录
MVS_EXTRACTED=$(find "$MVS_DIR" -maxdepth 1 -type d -name "MVS*" | head -1)
if [ -z "$MVS_EXTRACTED" ]; then
    echo -e "${RED}解压失败或目录结构不对${NC}"
    exit 1
fi

echo -e "${GREEN}解压到: $MVS_EXTRACTED${NC}"

# 安装到系统
echo -e "${GREEN}安装到 /opt/MVS ...${NC}"
if [ -f "$MVS_EXTRACTED/setup.sh" ]; then
    sudo bash "$MVS_EXTRACTED/setup.sh"
elif [ -d "$MVS_EXTRACTED/opt/MVS" ]; then
    sudo cp -r "$MVS_EXTRACTED/opt/MVS" /opt/
elif [ -d "$MVS_EXTRACTED/lib" ]; then
    sudo mkdir -p /opt/MVS
    sudo cp -r "$MVS_EXTRACTED"/* /opt/MVS/
fi

# 设置权限
sudo chmod -R 755 /opt/MVS/

# 添加 udev 规则
echo -e "${GREEN}添加 USB 权限规则...${NC}"
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="2bdf", MODE="0666"' | sudo tee /etc/udev/rules.d/99-hikrobot.rules
sudo udevadm control --reload-rules
sudo udevadm trigger

# 设置环境变量
echo -e "${GREEN}设置环境变量...${NC}"
if ! grep -q "MVCAM_COMMON_RUNENV" ~/.bashrc; then
    echo '' >> ~/.bashrc
    echo '# HikRobot MVS SDK' >> ~/.bashrc
    echo 'export MVCAM_COMMON_RUNENV=/opt/MVS/lib' >> ~/.bashrc
    echo 'export LD_LIBRARY_PATH=/opt/MVS/lib/64:/opt/MVS/lib/32:$LD_LIBRARY_PATH' >> ~/.bashrc
fi

# 立即生效
export MVCAM_COMMON_RUNENV=/opt/MVS/lib
export LD_LIBRARY_PATH=/opt/MVS/lib/64:/opt/MVS/lib/32:$LD_LIBRARY_PATH

echo ""
echo -e "${GREEN}=== 安装完成! ===${NC}"
echo ""
echo "请运行以下命令使环境变量生效:"
echo -e "  ${YELLOW}source ~/.bashrc${NC}"
echo ""
echo "然后可以测试相机:"
echo -e "  ${YELLOW}/opt/MVS/bin/MVS${NC}  (图形界面)"
echo ""
echo "或直接运行哨兵模式:"
echo -e "  ${YELLOW}./run.sh${NC}"
