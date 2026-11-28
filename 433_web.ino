#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ELECHOUSE_CC1101_SRC_DRV.h>
#include "driver/rmt_rx.h"

// ======================================================
// 引脚配置 (ESP32-C6 SuperMini)
// ======================================================
#define SCK_PIN   1
#define MISO_PIN  3
#define MOSI_PIN  2
#define CSN_PIN   0

#define GDO0_PIN  14
#define GDO2_PIN  20

#define LED_PIN   15
#define BOOT_PIN  9

// ======================================================
// CC1101 寄存器与 RF
// ======================================================
#define IOCFG0    0x02
#define PKTCTRL0  0x08
#define MDMCFG2   0x12

#define RF_FREQUENCY_MHZ 433.92
#define CC1101_DATA_RATE 38.4
#define CC1101_RX_BW     270

// ======================================================
// EV1527 参数与容量
// ======================================================
#define MAX_KEYS          20     // 存储码数上限：20 个
#define KEY_NAME_LEN      24     // 按键别名缓冲区（含结尾 \0，支持更多中文字符）
#define DEFAULT_T_US      300
#define REPEAT_COUNT      12
#define TX_FRAME_GAP_US   3000
#define LEARN_TIMEOUT_MS  30000  // 录入模式超时自动退出（30秒）

#define RMT_RESOLUTION_HZ 1000000
#define RMT_MAX_PULSE_US  20000
#define RMT_SYMBOL_COUNT  48     // ESP32-C6 单 block 容量限制为 48

#define MIN_DATA_PULSES   40     // 24bit EV1527 (至少 48 个脉冲)
#define T_MIN_US          150
#define T_MAX_US          600

#define T_MIN_RATIO       0.55f
#define T_MAX_RATIO       1.45f
#define THREE_T_MIN_RATIO 2.0f
#define THREE_T_MAX_RATIO 4.5f

// ======================================================
// NVS Flash 存储
// ======================================================
Preferences prefs;
const char *NVS_NAMESPACE = "ev1527_v2";

struct RemoteKey {
    bool valid;
    uint32_t code;           // 24-bit EV1527 码
    uint32_t T;              // 脉宽 T (us)
    char name[KEY_NAME_LEN]; // 按键别名
};

RemoteKey keys[MAX_KEYS];

// ======================================================
// 模式定义
// ======================================================
enum WorkMode {
    MODE_TX,    // 发射模式（默认，关闭监听）
    MODE_LEARN  // 录入模式（仅在此模式开启监听）
};

WorkMode currentMode = MODE_TX;
int learnTarget = -1;
uint32_t learnStartMs = 0;

// LED 状态计时器（非阻塞）
uint32_t lastLedBlinkTime = 0;
uint32_t ledSuccessUntil = 0;
bool ledState = false;

// ======================================================
// Web Server & AP 配置
// ======================================================
WebServer server(80);
const char *AP_SSID = "EV1527_Remote_C6";
const char *AP_PASS = "12345678";

// ======================================================
// RMT 变量
// ======================================================
rmt_channel_handle_t rxChannel = nullptr;
bool rmtEnabled = false;
volatile bool rmtFrameReady = false;
volatile size_t rmtReceivedSymbols = 0;
volatile bool rmtReceiving = false;
rmt_symbol_word_t rmtSymbols[RMT_SYMBOL_COUNT];

#define MAX_PULSES 256
uint32_t pulseDuration[MAX_PULSES];
uint8_t pulseLevel[MAX_PULSES];
uint16_t pulseCount = 0;

// BOOT 按键
bool bootWasDown = false;
uint32_t bootDownStart = 0;
const uint32_t BOOT_LONG_PRESS_MS = 2000;

// 前置声明
void enterRx();
void stopRx();
void startRmtReceive();
void saveKeyToNvs(int index);
void transmitKey(int index);
void startLearnMode(int targetKey);

// ======================================================
// 工具函数：边界校验、UTF-8 安全截断与 JSON 转义
// ======================================================
bool isValidKeyIndex(int index) {
    return index >= 0 && index < MAX_KEYS;
}

void copyNameUtf8Safe(char *dst, size_t dstSize, const String &src) {
    if (dstSize == 0) return;
    size_t copyLen = src.length();
    if (copyLen >= dstSize) {
        copyLen = dstSize - 1;
    }
    memcpy(dst, src.c_str(), copyLen);
    dst[copyLen] = '\0';

    // 如果截断落在 UTF-8 多字节字符中间，回退到上一个完整字符边界
    while (copyLen > 0) {
        uint8_t last = (uint8_t)dst[copyLen - 1];
        if ((last & 0x80) == 0) {
            break; // ASCII 字符，完整
        }
        // 向前找到首字节
        size_t i = copyLen;
        while (i > 0 && ((uint8_t)dst[i - 1] & 0xC0) == 0x80) {
            i--;
        }
        if (i == 0) {
            copyLen = 0;
            break;
        }
        uint8_t lead = (uint8_t)dst[i - 1];
        size_t expected = 0;
        if ((lead & 0xE0) == 0xC0) expected = 2;
        else if ((lead & 0xF0) == 0xE0) expected = 3;
        else if ((lead & 0xF8) == 0xF0) expected = 4;

        size_t actual = copyLen - (i - 1);
        if (expected != 0 && actual == expected) {
            break; // 该 UTF-8 字符完整
        }
        copyLen = i - 1; // 丢弃不完整字符
    }
    dst[copyLen] = '\0';
}

bool parseHexCode24(const String &raw, uint32_t &outCode) {
    String s = raw;
    s.trim();
    if (s.startsWith("0x") || s.startsWith("0X")) {
        s = s.substring(2);
    }
    if (s.length() == 0 || s.length() > 6) return false;
    for (unsigned int i = 0; i < s.length(); i++) {
        if (!isxdigit((unsigned char)s[i])) return false;
    }
    outCode = strtoul(s.c_str(), nullptr, 16) & 0xFFFFFFu;
    return true;
}

String jsonEscape(const char *src) {
    String out;
    if (!src) return out;
    for (const char *p = src; *p; p++) {
        unsigned char c = (unsigned char)*p;
        switch (c) {
            case '\"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20) {
                    char buf[7];
                    snprintf(buf, sizeof(buf), "\\u%04x", c);
                    out += buf;
                } else {
                    out += (char)c;
                }
        }
    }
    return out;
}

// ======================================================
// NVS 读写
// ======================================================
void loadKeys() {
    prefs.begin(NVS_NAMESPACE, true);
    for (int i = 0; i < MAX_KEYS; i++) {
        char kVal[8], kCode[8], kT[8], kName[8];
        snprintf(kVal, sizeof(kVal), "v%d", i);
        snprintf(kCode, sizeof(kCode), "c%d", i);
        snprintf(kT, sizeof(kT), "t%d", i);
        snprintf(kName, sizeof(kName), "n%d", i);

        keys[i].valid = prefs.getBool(kVal, false);
        keys[i].code  = prefs.getUInt(kCode, 0) & 0xFFFFFFu;
        keys[i].T     = prefs.getUInt(kT, DEFAULT_T_US);

        String n = prefs.getString(kName, "");
        if (n.length() > 0) {
            copyNameUtf8Safe(keys[i].name, sizeof(keys[i].name), n);
        } else {
            snprintf(keys[i].name, sizeof(keys[i].name), "KEY %d", i);
        }

        if (keys[i].T < T_MIN_US || keys[i].T > T_MAX_US) keys[i].T = DEFAULT_T_US;
    }
    prefs.end();
}

void saveKeyToNvs(int index) {
    if (!isValidKeyIndex(index)) return;
    prefs.begin(NVS_NAMESPACE, false);

    char kVal[8], kCode[8], kT[8], kName[8];
    snprintf(kVal, sizeof(kVal), "v%d", index);
    snprintf(kCode, sizeof(kCode), "c%d", index);
    snprintf(kT, sizeof(kT), "t%d", index);
    snprintf(kName, sizeof(kName), "n%d", index);

    prefs.putBool(kVal, keys[index].valid);
    prefs.putUInt(kCode, keys[index].code);
    prefs.putUInt(kT, keys[index].T);
    prefs.putString(kName, keys[index].name);

    prefs.end();
}

void deleteKeyFromNvs(int index) {
    if (!isValidKeyIndex(index)) return;
    keys[index].valid = false;
    keys[index].code = 0;
    keys[index].T = DEFAULT_T_US;
    snprintf(keys[index].name, sizeof(keys[index].name), "KEY %d", index);

    saveKeyToNvs(index);
}

// ======================================================
// Web HTML 界面
// ======================================================
const char HTML_INDEX[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
<title>433MHz 智能遥控器</title>
<style>
  :root {
    --bg-color: #f2f2f7;
    --card-bg: #ffffff;
    --primary-color: #007aff;
    --success-color: #34c759;
    --warning-color: #ff9500;
    --danger-color: #ff3b30;
    --text-primary: #1c1c1e;
    --text-secondary: #8e8e93;
    --border-color: #e5e5ea;
  }

  * { box-sizing: border-box; margin: 0; padding: 0; -webkit-tap-highlight-color: transparent; }
  body { font-family: -apple-system, BlinkMacSystemFont, "SF Pro Text", "Helvetica Neue", Arial, sans-serif; background-color: var(--bg-color); color: var(--text-primary); padding: 16px; padding-bottom: 40px; }

  .header { text-align: center; margin-bottom: 16px; margin-top: 8px; }
  .header h1 { font-size: 22px; font-weight: 700; color: var(--text-primary); }

  .status-bar {
    background: var(--card-bg);
    border-radius: 12px;
    padding: 12px 16px;
    display: flex;
    align-items: center;
    justify-content: space-between;
    box-shadow: 0 2px 8px rgba(0,0,0,0.04);
    margin-bottom: 20px;
  }
  .status-dot { width: 10px; height: 10px; border-radius: 50%; background: var(--success-color); display: inline-block; margin-right: 6px; }
  .status-text { font-size: 14px; font-weight: 500; color: var(--text-secondary); }

  .grid-container { display: grid; grid-template-columns: repeat(auto-fill, minmax(300px, 1fr)); gap: 14px; }

  .key-card {
    background: var(--card-bg);
    border-radius: 16px;
    padding: 16px;
    box-shadow: 0 2px 10px rgba(0,0,0,0.05);
    display: flex;
    flex-direction: column;
    justify-content: space-between;
    transition: transform 0.15s ease, box-shadow 0.15s ease;
  }
  .key-card:active { transform: scale(0.98); }

  .card-top { display: flex; justify-content: space-between; align-items: center; margin-bottom: 12px; }
  .key-badge { background: #e5f1ff; color: var(--primary-color); font-size: 12px; font-weight: 600; padding: 4px 8px; border-radius: 6px; }
  .key-status { font-size: 12px; font-weight: 600; padding: 4px 8px; border-radius: 6px; }
  .status-valid { background: #e6f9ed; color: var(--success-color); }
  .status-empty { background: #f2f2f7; color: var(--text-secondary); }

  .input-group { margin-bottom: 8px; display: flex; align-items: center; }
  .input-group label { width: 64px; font-size: 13px; color: var(--text-secondary); }
  .input-group input {
    flex: 1;
    border: 1px solid var(--border-color);
    border-radius: 8px;
    padding: 6px 10px;
    font-size: 14px;
    outline: none;
    background: #fafafa;
    transition: border-color 0.2s;
  }
  .input-group input:focus { border-color: var(--primary-color); background: #fff; }

  .card-actions { display: flex; gap: 8px; margin-top: 12px; }
  .btn {
    flex: 1;
    border: none;
    border-radius: 10px;
    padding: 10px 0;
    font-size: 14px;
    font-weight: 600;
    cursor: pointer;
    transition: opacity 0.2s;
    display: flex;
    align-items: center;
    justify-content: center;
  }
  .btn:active { opacity: 0.7; }
  .btn-send { background: var(--primary-color); color: #fff; flex: 2; }
  .btn-learn { background: var(--warning-color); color: #fff; }
  .btn-save { background: var(--success-color); color: #fff; }
  .btn-del { background: #fff0f0; color: var(--danger-color); border: 1px solid #ffe0e0; }
</style>
</head>
<body>

  <div class="header">
    <h1>433MHz 智能遥控</h1>
  </div>

  <div class="status-bar">
    <div>
      <span class="status-dot" id="statusDot"></span>
      <span class="status-text" id="status">系统准备就绪</span>
    </div>
  </div>

  <div class="grid-container" id="keyGrid"></div>

<script>
let wasLearning = false;

function loadKeys() {
  fetch('/api/list').then(res => res.json()).then(data => {
    let grid = document.getElementById('keyGrid');
    grid.innerHTML = '';
    data.forEach((k, i) => {
      let card = document.createElement('div');
      card.className = 'key-card';
      card.innerHTML = `
        <div>
          <div class="card-top">
            <span class="key-badge">KEY ${i}</span>
            <span class="key-status ${k.valid ? 'status-valid' : 'status-empty'}">
              ${k.valid ? '已录入' : '未录入'}
            </span>
          </div>

          <div class="input-group">
            <label>名称</label>
            <input type="text" id="name_${i}" placeholder="如: 客厅灯">
          </div>

          <div class="input-group">
            <label>HEX码</label>
            <input type="text" id="code_${i}" placeholder="如: F91224">
          </div>

          <div class="input-group">
            <label>脉宽(us)</label>
            <input type="number" id="t_${i}" min="150" max="600">
          </div>
        </div>

        <div class="card-actions">
          <button class="btn btn-send" onclick="sendKey(${i})">发射</button>
          <button class="btn btn-learn" onclick="learnKey(${i})">学习</button>
          <button class="btn btn-save" onclick="saveKey(${i})">保存</button>
          <button class="btn btn-del" onclick="delKey(${i})">删除</button>
        </div>
      `;
      grid.appendChild(card);
      document.getElementById(`name_${i}`).value = k.name;
      document.getElementById(`code_${i}`).value = k.code;
      document.getElementById(`t_${i}`).value = k.T;
    });
  }).catch(() => setStatus('加载配置失败', true));
}

function setStatus(msg, isWarning = false) {
  document.getElementById('status').innerText = msg;
  document.getElementById('statusDot').style.background = isWarning ? 'var(--warning-color)' : 'var(--success-color)';
}

function postForm(url, params) {
  return fetch(url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
    body: new URLSearchParams(params).toString()
  });
}

function sendKey(i) {
  postForm('/api/send', { id: i }).then(res => res.text()).then(msg => setStatus(msg));
}

function learnKey(i) {
  wasLearning = true;
  postForm('/api/learn', { id: i }).then(res => res.text()).then(msg => setStatus(msg, true));
}

function saveKey(i) {
  let name = document.getElementById(`name_${i}`).value;
  let code = document.getElementById(`code_${i}`).value;
  let T = document.getElementById(`t_${i}`).value;
  postForm('/api/save', { id: i, name: name, code: code, T: T }).then(res => res.text()).then(msg => {
    setStatus(msg);
    loadKeys();
  });
}

function delKey(i) {
  if (confirm(`确定删除 KEY ${i} 的配置吗?`)) {
    postForm('/api/delete', { id: i }).then(res => res.text()).then(msg => {
      setStatus(msg);
      loadKeys();
    });
  }
}

setInterval(() => {
  fetch('/api/status').then(res => res.text()).then(status => {
    if (status !== "OK") {
      wasLearning = true;
      setStatus(status, true);
    } else if (wasLearning) {
      wasLearning = false;
      setStatus('系统准备就绪');
      loadKeys();
    }
  });
}, 1500);

loadKeys();
</script>
</body>
</html>
)rawliteral";

// ======================================================
// Web Server 路由处理
// ======================================================
static bool parseValidatedId(int &outId) {
    if (!server.hasArg("id")) {
        server.send(400, "text/plain", "缺少参数 id");
        return false;
    }
    String raw = server.arg("id");
    raw.trim();
    if (raw.length() == 0) {
        server.send(400, "text/plain", "无效的 id");
        return false;
    }
    for (unsigned int i = 0; i < raw.length(); i++) {
        if (!isdigit((unsigned char)raw[i])) {
            server.send(400, "text/plain", "无效的 id");
            return false;
        }
    }
    int id = raw.toInt();
    if (!isValidKeyIndex(id)) {
        server.send(400, "text/plain", "按键 id 超出范围 (0-19)");
        return false;
    }
    outId = id;
    return true;
}

void setupWebServer() {
    server.on("/", HTTP_GET, []() {
        server.send(200, "text/html", HTML_INDEX);
    });

    server.on("/api/list", HTTP_GET, []() {
        String json = "[";
        for (int i = 0; i < MAX_KEYS; i++) {
            char codeHex[8];
            snprintf(codeHex, sizeof(codeHex), "%06X", keys[i].code & 0xFFFFFFu);
            json += "{";
            json += "\"name\":\"" + jsonEscape(keys[i].name) + "\",";
            json += "\"code\":\"" + String(codeHex) + "\",";
            json += "\"T\":" + String(keys[i].T) + ",";
            json += "\"valid\":" + String(keys[i].valid ? "true" : "false");
            json += "}";
            if (i < MAX_KEYS - 1) json += ",";
        }
        json += "]";
        server.send(200, "application/json", json);
    });

    server.on("/api/send", HTTP_POST, []() {
        int id = -1;
        if (!parseValidatedId(id)) return;
        if (!keys[id].valid) {
            server.send(400, "text/plain", "KEY " + String(id) + " 尚未录入");
            return;
        }
        transmitKey(id);
        server.send(200, "text/plain", "发射 KEY " + String(id) + " 完成");
    });

    server.on("/api/learn", HTTP_POST, []() {
        int id = -1;
        if (!parseValidatedId(id)) return;
        startLearnMode(id);
        server.send(200, "text/plain", "进入录入模式 (KEY " + String(id) + ")，请按下遥控器...");
    });

    server.on("/api/save", HTTP_POST, []() {
        int id = -1;
        if (!parseValidatedId(id)) return;
        if (!server.hasArg("code") || !server.hasArg("T")) {
            server.send(400, "text/plain", "缺少 code 或 T 参数");
            return;
        }
        uint32_t code = 0;
        if (!parseHexCode24(server.arg("code"), code)) {
            server.send(400, "text/plain", "HEX 码格式错误（需 1-6 位十六进制）");
            return;
        }
        uint32_t T = (uint32_t)server.arg("T").toInt();
        String name = server.arg("name");
        name.trim();

        keys[id].valid = true;
        keys[id].code = code;
        keys[id].T = (T >= T_MIN_US && T <= T_MAX_US) ? T : DEFAULT_T_US;
        if (name.length() > 0) {
            copyNameUtf8Safe(keys[id].name, sizeof(keys[id].name), name);
        } else {
            snprintf(keys[id].name, sizeof(keys[id].name), "KEY %d", id);
        }

        saveKeyToNvs(id);
        server.send(200, "text/plain", "KEY " + String(id) + " 保存成功");
    });

    server.on("/api/delete", HTTP_POST, []() {
        int id = -1;
        if (!parseValidatedId(id)) return;
        deleteKeyFromNvs(id);
        server.send(200, "text/plain", "KEY " + String(id) + " 已删除");
    });

    server.on("/api/status", HTTP_GET, []() {
        if (currentMode == MODE_LEARN) {
            server.send(200, "text/plain", "正在录入 KEY " + String(learnTarget) + "，请按遥控器...");
        } else {
            server.send(200, "text/plain", "OK");
        }
    });

    server.begin();
    Serial.println("HTTP WebServer 启动成功");
}

// ======================================================
// RMT & EV1527 编解码逻辑
// ======================================================
static bool IRAM_ATTR onRmtReceive(rmt_channel_handle_t channel, const rmt_rx_done_event_data_t *edata, void *user_data) {
    if (edata == nullptr) return false;
    rmtReceivedSymbols = edata->num_symbols;
    rmtFrameReady = true;
    rmtReceiving = false;
    return false;
}

bool setupRMT() {
    rmt_rx_channel_config_t rxConfig = {};
    rxConfig.gpio_num = (gpio_num_t)GDO0_PIN;
    rxConfig.clk_src = RMT_CLK_SRC_DEFAULT;
    rxConfig.resolution_hz = RMT_RESOLUTION_HZ;
    rxConfig.mem_block_symbols = RMT_SYMBOL_COUNT;

    if (rmt_new_rx_channel(&rxConfig, &rxChannel) != ESP_OK) return false;

    rmt_rx_event_callbacks_t callbacks = {};
    callbacks.on_recv_done = onRmtReceive;
    if (rmt_rx_register_event_callbacks(rxChannel, &callbacks, nullptr) != ESP_OK) return false;

    if (rmt_enable(rxChannel) != ESP_OK) return false;
    rmtEnabled = true;
    return true;
}

void startRmtReceive() {
    if (rxChannel == nullptr || rmtReceiving) return;
    if (!rmtEnabled) {
        if (rmt_enable(rxChannel) != ESP_OK) return;
        rmtEnabled = true;
    }
    rmtFrameReady = false;
    rmtReceivedSymbols = 0;
    rmtReceiving = true;

    rmt_receive_config_t receiveConfig = {};
    receiveConfig.signal_range_min_ns = 0;
    receiveConfig.signal_range_max_ns = RMT_MAX_PULSE_US * 1000;

    if (rmt_receive(rxChannel, rmtSymbols, sizeof(rmtSymbols), &receiveConfig) != ESP_OK) {
        rmtReceiving = false;
    }
}

void convertRmtFrame() {
    pulseCount = 0;
    size_t count = (rmtReceivedSymbols > RMT_SYMBOL_COUNT) ? RMT_SYMBOL_COUNT : rmtReceivedSymbols;

    for (size_t i = 0; i < count; i++) {
        rmt_symbol_word_t &s = rmtSymbols[i];
        if (s.duration0 > 0 && pulseCount < MAX_PULSES) {
            pulseLevel[pulseCount] = s.level0;
            pulseDuration[pulseCount++] = s.duration0;
        }
        if (s.duration1 > 0 && pulseCount < MAX_PULSES) {
            pulseLevel[pulseCount] = s.level1;
            pulseDuration[pulseCount++] = s.duration1;
        }
    }
}

uint32_t median(uint32_t *data, int count) {
    if (count <= 0) return 0;
    for (int i = 0; i < count - 1; i++) {
        for (int j = i + 1; j < count; j++) {
            if (data[j] < data[i]) {
                uint32_t t = data[i]; data[i] = data[j]; data[j] = t;
            }
        }
    }
    return data[count / 2];
}

bool isShortPulse(uint32_t val, uint32_t T) { return (val >= T * T_MIN_RATIO && val <= T * T_MAX_RATIO); }
bool isLongPulse(uint32_t val, uint32_t T)  { return (val >= T * THREE_T_MIN_RATIO && val <= T * THREE_T_MAX_RATIO); }

bool estimateEV1527T(uint32_t &outT) {
    if (pulseCount < MIN_DATA_PULSES) return false;
    uint32_t candidates[MAX_PULSES];
    int candidateCount = 0;

    for (int i = 0; i < pulseCount; i++) {
        uint32_t d = pulseDuration[i];
        if (d >= T_MIN_US && d <= T_MAX_US) {
            if (candidateCount < MAX_PULSES) candidates[candidateCount++] = d;
        }
    }
    if (candidateCount < 4) return false;

    uint32_t T = median(candidates, candidateCount);
    if (T < T_MIN_US || T > T_MAX_US) return false;

    int validPairs = 0;
    for (int i = 0; i + 1 < pulseCount; i++) {
        if ((isShortPulse(pulseDuration[i], T) && isLongPulse(pulseDuration[i+1], T)) ||
            (isLongPulse(pulseDuration[i], T) && isShortPulse(pulseDuration[i+1], T))) {
            validPairs++;
        }
    }
    if (validPairs < 10) return false;
    outT = T;
    return true;
}

bool decodeEV1527(uint32_t &outCode, uint32_t &outT) {
    outCode = 0; outT = 0;
    if (pulseCount < MIN_DATA_PULSES) return false;

    uint32_t T = 0;
    if (!estimateEV1527T(T)) return false;

    for (int start = 0; start + 48 <= pulseCount; start++) {
        uint32_t value = 0;
        int validBits = 0;

        for (int bit = 0; bit < 24; bit++) {
            int index = start + bit * 2;
            if (index + 1 >= pulseCount) break;

            uint32_t a = pulseDuration[index];
            uint32_t b = pulseDuration[index + 1];

            bool is0 = isShortPulse(a, T) && isLongPulse(b, T);
            bool is1 = isLongPulse(a, T) && isShortPulse(b, T);

            if (!is0 && !is1) break;

            value <<= 1;
            if (is1) value |= 1;
            validBits++;
        }

        if (validBits >= 24) {
            outCode = value;
            outT = T;
            return true;
        }
    }
    return false;
}

// 处理一帧 RMT 信号
void handleRmtFrame() {
    if (!rmtFrameReady) return;
    rmtFrameReady = false;

    if (currentMode != MODE_LEARN || !isValidKeyIndex(learnTarget)) {
        return;
    }

    convertRmtFrame();
    if (pulseCount < MIN_DATA_PULSES) {
        startRmtReceive();
        return;
    }

    uint32_t code = 0, T = 0;
    if (decodeEV1527(code, T)) {
        Serial.printf("捕获 EV1527 -> 0x%06X (T=%dus)\n", code, T);

        keys[learnTarget].valid = true;
        keys[learnTarget].code = code;
        keys[learnTarget].T = T;
        saveKeyToNvs(learnTarget);

        Serial.printf("成功录入并保存到 KEY %d!\n", learnTarget);

        // 关闭接收，使用非阻塞常亮 1 秒指示成功
        stopRx();
        digitalWrite(LED_PIN, HIGH);
        ledSuccessUntil = millis() + 1000;

        currentMode = MODE_TX;
        learnTarget = -1;
        Serial.println("录入完成，自动切回发射模式（已关闭监听）");
        return;
    }
    startRmtReceive();
}

// ======================================================
// CC1101 模式控制
// ======================================================
void enterRx() {
    ELECHOUSE_cc1101.SetRx();
    pinMode(GDO0_PIN, INPUT);
    delayMicroseconds(100);
    startRmtReceive();
}

void stopRx() {
    if (rxChannel != nullptr && rmtEnabled) {
        rmt_disable(rxChannel);
        rmtEnabled = false;
    }
    rmtReceiving = false;
    rmtFrameReady = false;
    ELECHOUSE_cc1101.setSidle();
}

void startLearnMode(int targetKey) {
    if (!isValidKeyIndex(targetKey)) return;
    stopRx(); // 先清理上一次挂起的接收状态
    currentMode = MODE_LEARN;
    learnTarget = targetKey;
    learnStartMs = millis();
    lastLedBlinkTime = millis();
    ledState = false;
    ledSuccessUntil = 0;
    enterRx();
    Serial.printf("进入 KEY %d 录入模式，开启无线监听...\n", targetKey);
}

void handleLearnTimeout() {
    if (currentMode == MODE_LEARN && (millis() - learnStartMs >= LEARN_TIMEOUT_MS)) {
        stopRx();
        digitalWrite(LED_PIN, LOW);
        currentMode = MODE_TX;
        learnTarget = -1;
        Serial.println("录入超时，已自动退出录入模式并关闭监听");
    }
}

void rfHigh() { digitalWrite(GDO0_PIN, HIGH); }
void rfLow()  { digitalWrite(GDO0_PIN, LOW); }

void sendBit(uint8_t bit, uint32_t T) {
    if (bit == 0) {
        rfHigh(); delayMicroseconds(T);
        rfLow();  delayMicroseconds(T * 3);
    } else {
        rfHigh(); delayMicroseconds(T * 3);
        rfLow();  delayMicroseconds(T);
    }
}

void sendSync(uint32_t T) {
    rfHigh(); delayMicroseconds(T);
    rfLow();  delayMicroseconds(T * 31);
}

void sendCode(uint32_t code, uint32_t T) {
    for (int i = 23; i >= 0; i--) {
        sendBit((code >> i) & 1, T);
    }
    sendSync(T);
}

void transmitKey(int index) {
    if (!isValidKeyIndex(index) || !keys[index].valid) {
        Serial.printf("KEY %d 未录入，取消发送\n", index);
        return;
    }

    Serial.printf("正在发射 KEY %d: 0x%06X, T=%dus...\n", index, keys[index].code, keys[index].T);

    if (currentMode == MODE_LEARN) {
        currentMode = MODE_TX;
        learnTarget = -1;
    }
    stopRx(); // 发射时确保关闭 RX

    digitalWrite(LED_PIN, HIGH);

    pinMode(GDO0_PIN, OUTPUT);
    rfLow();
    ELECHOUSE_cc1101.SetTx();
    delayMicroseconds(100);

    for (int i = 0; i < REPEAT_COUNT; i++) {
        sendCode(keys[index].code, keys[index].T);
        delayMicroseconds(TX_FRAME_GAP_US);
    }

    rfLow();
    delay(50);

    digitalWrite(LED_PIN, LOW);
    ELECHOUSE_cc1101.setSidle();
    Serial.println("发射完成！");
}

void setupCC1101() {
    SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CSN_PIN);
    ELECHOUSE_cc1101.setSpiPin(SCK_PIN, MISO_PIN, MOSI_PIN, CSN_PIN);
    ELECHOUSE_cc1101.setGDO(GDO0_PIN, GDO2_PIN);
    ELECHOUSE_cc1101.Init();

    ELECHOUSE_cc1101.setMHZ(RF_FREQUENCY_MHZ);
    ELECHOUSE_cc1101.setModulation(2); // OOK
    ELECHOUSE_cc1101.setRxBW(CC1101_RX_BW);
    ELECHOUSE_cc1101.setDRate(CC1101_DATA_RATE);

    ELECHOUSE_cc1101.SpiWriteReg(IOCFG0, 0x0D);
    ELECHOUSE_cc1101.SpiWriteReg(PKTCTRL0, 0x32);
    ELECHOUSE_cc1101.SpiWriteReg(MDMCFG2, 0x30);

    ELECHOUSE_cc1101.setSidle();
}

// ======================================================
// 按键与 LED 状态处理
// ======================================================
void handleBoot() {
    bool down = (digitalRead(BOOT_PIN) == LOW);

    if (down && !bootWasDown) {
        bootWasDown = true;
        bootDownStart = millis();
    }

    if (down && bootWasDown && currentMode != MODE_LEARN) {
        if (millis() - bootDownStart >= BOOT_LONG_PRESS_MS) {
            bootWasDown = false;
            startLearnMode(0);
        }
    }

    if (!down && bootWasDown) {
        bootWasDown = false;
        uint32_t pressDuration = millis() - bootDownStart;

        if (currentMode != MODE_LEARN) {
            if (pressDuration < BOOT_LONG_PRESS_MS && pressDuration > 50) {
                Serial.println("\n检测到 BOOT 短按！发射 KEY0...");
                transmitKey(0);
            }
        } else {
            Serial.println("\n[当前处于录入模式]，短按发射指令已忽略。");
        }
    }
}

void handleLedStatus() {
    if (ledSuccessUntil != 0) {
        if ((int32_t)(millis() - ledSuccessUntil) >= 0) {
            ledSuccessUntil = 0;
            digitalWrite(LED_PIN, LOW);
        }
        return;
    }

    if (currentMode == MODE_LEARN) {
        if (millis() - lastLedBlinkTime >= 200) {
            lastLedBlinkTime = millis();
            ledState = !ledState;
            digitalWrite(LED_PIN, ledState ? HIGH : LOW);
        }
    }
}

// ======================================================
// Arduino 主逻辑
// ======================================================
void setup() {
    Serial.begin(115200);
    delay(1000);

    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
    pinMode(BOOT_PIN, INPUT_PULLUP);

    Serial.println("\n======================================");
    Serial.println(" ESP32-C6 + CC1101 EV1527 Web Server");
    Serial.println("======================================");

    loadKeys();
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.print("Wi-Fi AP 已开启: "); Serial.println(AP_SSID);
    Serial.print("控制台 IP: http://"); Serial.println(WiFi.softAPIP());

    setupWebServer();
    setupCC1101();

    if (!setupRMT()) {
        Serial.println("RMT 初始化失败！");
    }

    currentMode = MODE_TX;
    stopRx();

    Serial.println("系统初始化完毕，默认进入发射模式（监听处于关闭状态）");
}

void loop() {
    server.handleClient();
    handleBoot();
    handleLearnTimeout();
    handleLedStatus();
    handleRmtFrame();
}
