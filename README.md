# xiazixua ESP32 Watch Gateway

基于 ESP32 的多功能固件项目手表网关设备，支持手表联网、BLE广播、WiFi抓包、网络测速和空中(OTA)升级。

## 项目地址

https://github.com/xiazixua/esp32/

## 功能概览

| 项目模式 | 功能说明 |
|---------|---------|
| 项目1 - 手表网关 | 为小米手表/手环提供WiFi联网桥接，蓝牙连接手表，HTTP代理上网 |
| 项目2 - BLE广播 | BLE蓝牙广播模式 |
| 项目3 - WiFi抓包 | WiFi握手包抓取 |
| 项目4 - 手环上网（已废弃） | 小米手环上网桥接，因连接问题已标记废弃 |
| 项目5 - 网络测速 | WiFi连接 + 上行/下行测速 + Ping连通性测试 |
| 空中升级 | 固件OTA升级，支持自动回滚保护 |

## 硬件要求

- ESP32 开发板（推荐 uPesy ESP32 Wroom，4MB Flash）
- 可选：LED指示灯（板载LED)
- BOOT按键（用于长按强制重置）

## 刷写说明

### 首次刷写（需要电脑）

使用 esptool.py 或 PlatformIO 刷写三个文件：

```bash
# 刷写分区表
esptool.py --chip esp32 --port /dev/ttyUSB0 write_flash 0x8000 partitions_v15.bin

# 刷写bootloader
esptool.py --chip esp32 --port /dev/ttyUSB0 write_flash 0x1000 bootloader_v15.bin

# 刷写固件
esptool.py --chip esp32 --port /dev/ttyUSB0 write_flash 0x10000 xiazixua-ESP32-Watch-Gateway-v15.bin
```

Windows 用户请将 `/dev/ttyUSB0` 替换为 自己esp32设备端口

### 后续升级（OTA空中升级）

首次刷写完成后，后续升级可通过WiFi进行：

1. 切换到「空中升级」模式
2. 浏览器访问 `192.168.4.1`
3. 上传 firmware.bin 文件
4. 点击升级，LED闪烁中
5. 完成后LED常亮2秒，自动重启

**自动回滚保护**：如果新固件启动失败，设备会自动恢复到上一个正常固件。

## 使用方法

### 初始配置

1. 上电后ESP32会创建WiFi热点 `Vela-Bridge`
2. 手机连接该热点（密码 `12345678`）
3. 浏览器访问 `192.168.4.1`
4. 搜索选择家庭WiFi并输入密码
5. 输入手表AuthKey（如使用项目1）
6. 保存配置，ESP32自动重启并连接WiFi

### 长按BOOT强制重置

在任何项目模式下，长按BOOT键15秒，设备会强制切回项目1（手表网关模式）并进入配网状态。

## 技术规格

- **芯片**: ESP32 (Xtensa dual-core 240MHz)
- **Flash**: 4MB
- **分区表**: OTA双分区（支持A/B固件回滚）
- **WiFi**: 802.11 b/g/n（AP+STA同时模式）
- **蓝牙**: Bluetooth Classic (SPP) + BLE
- **Web服务**: 内置HTTP服务器，手机浏览器直接访问
- **固件大小**: 约1.66MB（占用分区81.7%）
- **内存占用**: 约82KB（占用25.3%）

## 编译方法

```bash
# 安装PlatformIO
pip install platformio

# 编译
platformio run -e upesy_wroom_lowmem_idf

# 固件输出路径
.pio/build/upesy_wroom_lowmem_idf/firmware.bin
```

## 项目结构

```
source/
├── platformio.ini          # PlatformIO配置
├── partitions_ota.csv       # OTA双分区表
├── sdkconfig.upesy_wroom_lowmem_idf  # ESP-IDF配置
└── src/
    └── main.cpp             # 主固件源码（含所有项目模式）
```

## 关于作者

-作者：xiazixua
-B站主页：https://m.bilibili.com/space/2132666053
-酷安主页：https://www.coolapk.com/u/21850863?from=qr

## 许可证

本项目基于 Hoshino-ESP32-Watch-Gateway 开源项目修改。

