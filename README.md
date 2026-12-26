# ESP32 Watch Gateway

ESP32 Bluetooth Classic SPP + Wi-Fi NAPT 智能手表/手环网络网关（Fork 自 [xiazixua/esp32](https://github.com/xiazixua/esp32)，上游源于 [Wanfeng-MI/Hoshino-ESP32-Watch-Gateway](https://github.com/Wanfeng-MI/Hoshino-ESP32-Watch-Gateway)）。

本仓库已将上游打包在压缩包中的源码解压整理为标准的 PlatformIO / ESP-IDF 项目结构，并修复了自动重连与恢复出厂相关的若干 Bug。

---

## 本 Fork 主要改动

相比上游 `源码.zip`（对应作者 v33 说明版本）：

1. **规范化开源目录结构**
   - 移除根目录的 `源码.zip` / `源码v31.zip`（历史版本仍保留在 Git 提交记录中）
   - 将源码解压至仓库根目录，符合标准 PlatformIO / ESP-IDF 结构，并补齐 `.gitignore`
   - 更新 `CMakeLists.txt` 项目名为 `esp32_watch_gateway`
2. **「10 分钟无连接自动恢复出厂」改为可选开关（默认关闭）**
   - 新增 NVS 配置项 `auto_reset`（默认 `false`），`handleStatus()` 暴露 `autoFactoryReset` 字段
   - 配网页面新增勾选框，加载时通过 `/setup/status` 同步当前状态，保存时随 `/setup` 提交
   - 仅在用户显式开启且未暂停重连时才会执行超时清配置（同时重置 `project=1`）
3. **修复若干 Bug**
   - 修复正常桥接持续运行超过 10 分钟后断开，因 `gLastSuccessMs` 未更新而立即误清所有配网数据的严重 Bug（新增 `gWatchConnected` 并在认证成功时及 `loop()` 中持续刷新时间戳，统一使用无符号差值防止 `millis()` 溢出）
   - 修复 Wi-Fi 与手表重连共用 `gLastConnectAttemptMs` 互相抢占冷却时间的问题（拆分为独立计时器与失败计数，且桥接启动当拍跳过 `WiFi.begin()` 以避免抢占 BT 初始化堆内存）
   - 修复 `setup()` 开头提前清除 `force_setup` 导致后续无法进入 SoftAP 配网模式的问题（新增 `gForceSetupPending`）
   - 断连重试调用 `WiFi.disconnect(false, false)`，不擦除 SDK 凭证
4. **实现真正的阶梯退避重连**
   - 未连接时按 **`3s → 5s → 10s → 30s → 60s`** 阶梯退避，封顶后保持 **`60s`** 间隔持续重试
   - 已统一应用到 `loop()` 手表重连、`loop()` Wi-Fi 重连以及桥接运行中的 `serviceWatchInternetUplink()` Wi-Fi 重试，连接成功后各自归零
5. **固定构建工具链版本**
   - 在 `platformio.ini` 中锁定 `platform = espressif32 @ 6.8.1`（对应 `ESP-IDF 4.4.7` + `Arduino-ESP32 2.0.17`，与作者原版固件一致）
   - 默认环境 `upesy_wroom_lowmem_idf` 锁定 `platformio/tool-cmake @ 3.30.2`（通用 ARM64 二进制，解决 Apple Silicon 上旧版 CMake `Bad CPU type` 问题）

---

## 功能模式

| 模式 | 说明 |
|------|------|
| 项目 1 - 手表网关 | Bluetooth Classic SPP + Wi-Fi STA + lwIP NAPT，为手表提供联网桥接 |
| 项目 2 - BLE 广播 | EvilAppleJuice BLE 广播测试模式 |
| 项目 3 - Wi-Fi 抓包 | Wi-Fi 混杂模式抓包与 PCAP 导出 |
| 项目 4 - 手环上网（已废弃） | 小米手环联网桥接实验代码，因 BT/Wi-Fi 冲突已被原作者标记废弃 |
| 项目 5 - 网络测速 | Wi-Fi 上行/下行测速与 Ping 连通性测试 |
| 空中升级 (OTA) | A/B 双分区 OTA 固件升级，支持自动回滚保护 |

---

## 硬件要求

- **开发板**：ESP32 经典双核（推荐 ESP32-WROOM-32 / uPesy ESP32 Wroom，4MB Flash，无 PSRAM）
- **蓝牙**：需支持 Bluetooth Classic SPP（ESP32-C3 等仅 BLE 芯片不适用）
- **板载 LED**：`GPIO2`（根据连接状态与流量速率动态闪烁）
- **BOOT 按键**：`GPIO0`（长按 10 秒切回项目 1 并进入配网）
- **OLED（可选）**：SSD1306 128×64 I2C（`SDA=GPIO21`, `SCL=GPIO22`, 地址 `0x3C`）

---

## 编译与烧录

### 环境说明

- 本项目依赖 **ESP-IDF 4.4.7**（`espressif32 @ 6.8.1`）。
- 若使用 Apple Silicon macOS 且系统默认 Python 版本过高（如 Python 3.15 移除了 `sre_constants` 会导致 `pyparsing 2.3.1` 报错），建议使用 **Python 3.9–3.11** 虚拟环境安装 PlatformIO（`pip install "platformio<6.2"`）。

### 编译

```bash
pio run -e upesy_wroom_lowmem_idf
```

构建产物位于 `.pio/build/upesy_wroom_lowmem_idf/`：
- `bootloader.bin` → `0x1000`
- `partitions.bin` → `0x8000`
- `ota_data_initial.bin` → `0xd000`
- `firmware.bin` → `0x10000`

### 烧录

```bash
# 通过 PlatformIO 直接烧录（替换为你的实际串口）
pio run -e upesy_wroom_lowmem_idf -t upload --upload-port /dev/cu.usbserial-XXXX
```

> 首次从其他分区表（如 `huge_app.csv`）切换到 `partitions_ota.csv` 时，建议先擦除整片 Flash。

---

## 使用说明

1. 首次启动（或未配网）时，ESP32 会开启热点 **`Vela-Bridge`**（默认密码 `12345678`）。
2. 连接热点后浏览器访问 `http://192.168.4.1`。
3. 扫描并选择家庭 Wi-Fi，输入密码；扫描并选择手表蓝牙设备，填入 32 位 AuthKey。
4. 按需勾选「10 分钟无连接自动恢复出厂」（**默认关闭**）。
5. 点击「保存并连接」，设备自动重启进入工作模式。

---

## 项目结构

```text
.
├── CMakeLists.txt
├── platformio.ini
├── partitions_ota.csv                # 4MB Flash A/B OTA 分区表（默认环境）
├── huge_app.csv                      # 备用分区表
├── sdkconfig.upesy_wroom_lowmem_idf  # ESP-IDF 低内存配置（4MB + OTA 回滚）
└── src/
    ├── CMakeLists.txt
    ├── main.cpp                      # 主程序
    ├── devices.cpp
    ├── devices.hpp
    └── lwip_napt_override.h
```

---

## 来源与致谢

- 上游仓库：[xiazixua/esp32](https://github.com/xiazixua/esp32)（作者：xiazixua）
- 更早开源基础：[Wanfeng-MI/Hoshino-ESP32-Watch-Gateway](https://github.com/Wanfeng-MI/Hoshino-ESP32-Watch-Gateway)
- 上游仓库未附带独立的 `LICENSE` 文件，本 Fork 不额外添加或更改许可证声明。
