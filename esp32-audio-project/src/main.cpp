#include <Arduino.h>
#include <WiFi.h>
#include <WebSocketsClient.h> 
#include <ArduinoJson.h>      
#include "esp_wifi.h" 
#include "driver/i2s.h"

// --- 核心引脚配置 ---
#define I2S_BCLK  6   // 对应麦克风的 SCK 和 喇叭的 BCLK
#define I2S_LRC   7   // 对应麦克风的 WS  和 喇叭的 LRC
#define I2S_DOUT  4   // 对应喇叭的 DIN (ESP32输出)
#define MIC_DIN   5   // 对应麦克风的 SD (ESP32输入)

#define RAD_TO_DEG 57.2957795f

// --- 缓冲区优化 ---
#define MIC_READ_SIZE 512
#define SEND_THRESHOLD 4096
uint8_t audio_send_buf[SEND_THRESHOLD]; 
int buf_ptr = 0;

HardwareSerial STM32_Serial(1);

// --- 协议定义 ---
#pragma pack(push, 1)
struct Odometer_t {
    float x_world;
    float y_world;
    float yaw_world;
    float vx_body;
    float vy_body;
    float wz_body;
    float roll;
    float pitch;
    float height;
    uint8_t init_flag;
};
#pragma pack(pop)

Odometer_t stm32_odom;

// --- 网络配置 ---
const char* ssid = "2203";
const char* password = "Jzm05910592";
const char* ws_server = "192.168.0.17"; 
const uint16_t ws_port = 8000;

WebSocketsClient webSocket;
unsigned long lastWsSendTime = 0;

// --- 音频流与音量处理 ---
#define MIC_BUF_SIZE 512
int16_t mic_sample_buf[MIC_BUF_SIZE];
float current_mic_rms = 0;

// --- 报警控制变量 ---
unsigned long last_alarm_time = 0;
const int ALARM_COOLDOWN = 5000;
bool is_currently_falling = false;

// --- 改进版：带强制停止的频率合成函数 ---
void playTone(uint32_t freq, uint32_t duration_ms) {
    size_t bytes_written;
    uint32_t sample_rate = 16000;
    uint32_t num_samples = (sample_rate * duration_ms) / 1000;
    int16_t tone_buf[128];
    
    for (uint32_t i = 0; i < num_samples; i += 128) {
        uint32_t chunk = (num_samples - i < 128) ? (num_samples - i) : 128;
        for (uint32_t j = 0; j < chunk; j++) {
            tone_buf[j] = (sin(2.0 * PI * freq * (i + j) / sample_rate) > 0) ? 3000 : -3000;
        }
        i2s_write(I2S_NUM_0, tone_buf, chunk * sizeof(int16_t), &bytes_written, portMAX_DELAY);
    }
    
    // --- 关键：强制静音并清空 DMA 缓冲区，防止无限回响 ---
    int16_t silence[64] = {0};
    i2s_write(I2S_NUM_0, silence, sizeof(silence), &bytes_written, portMAX_DELAY);
    i2s_zero_dma_buffer(I2S_NUM_0); 
}

void playAlarmSound() {
    Serial.println(">>> 播放跌倒警告音 <<<");
    for(int i = 0; i < 6; i++) { 
        playTone(800, 150); 
        delay(50);
        playTone(500, 150); 
        delay(50);
    }
}

// --- 改进版：恢复音效持续时间约 1 秒 ---
void playConfirmSound() {
    Serial.println(">>> 播放恢复确认音 (1秒) <<<");
    playTone(1000, 300); // 响 0.3 秒
    delay(100);          // 停 0.1 秒
    playTone(1200, 500); // 响 0.5 秒
    delay(100);          // 缓冲
    // 此时硬件缓冲区已被 playTone 内部的 zero_dma_buffer 清空
}

// --- I2S 全双工手动配置 ---
void initI2SFullDuplex() {
    i2s_config_t i2s_config = {
        .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX | I2S_MODE_RX), 
        .sample_rate = 16000, 
        .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
        .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count = 16,
        .dma_buf_len = 256,
        .use_apll = false
    };

    i2s_pin_config_t pin_config = {
        .bck_io_num = I2S_BCLK,
        .ws_io_num = I2S_LRC,
        .data_out_num = I2S_DOUT,
        .data_in_num = MIC_DIN 
    };

    i2s_driver_install(I2S_NUM_0, &i2s_config, 0, NULL);
    i2s_set_pin(I2S_NUM_0, &pin_config);
}

void webSocketEvent(WStype_t type, uint8_t * payload, size_t length) {
    switch(type) {
        case WStype_DISCONNECTED: Serial.println("[WS] Disconnected!"); break;
        case WStype_CONNECTED:    Serial.println("[WS] Connected!");    break;
        case WStype_TEXT:         Serial.printf("[WS] Msg: %s\n", payload); break;
    }
}

void setup() {
    Serial.begin(921600); 
    STM32_Serial.begin(115200, SERIAL_8N1, 1, 0);

    WiFi.disconnect();
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid, password);
    while (WiFi.status() != WL_CONNECTED) { 
        delay(500); 
        Serial.print(".");
    }
    Serial.println("\nWiFi Connected!");
    esp_wifi_set_ps(WIFI_PS_NONE);
    
    i2s_driver_uninstall(I2S_NUM_0);
    initI2SFullDuplex();

    webSocket.begin(ws_server, ws_port, "/ws");
    webSocket.onEvent(webSocketEvent);
    webSocket.setReconnectInterval(5000);
}

void loop() {
    webSocket.loop();
    
    // --- 读取麦克风数据 ---
    size_t bytes_read = 0;
    i2s_read(I2S_NUM_0, mic_sample_buf, sizeof(mic_sample_buf), &bytes_read, 2 / portTICK_PERIOD_MS);
    
    if (bytes_read > 0 && webSocket.isConnected()) {
        int num_samples = bytes_read / 2;
        int gain = 6; 
        
        for (int i = 0; i < num_samples; i++) {
            int32_t amplified = (int32_t)mic_sample_buf[i] * gain;
            if (amplified > 32767) amplified = 32767;
            if (amplified < -32768) amplified = -32768;
            mic_sample_buf[i] = (int16_t)amplified;
        }
        
        long long sum = 0;
        for (int i = 0; i < num_samples; i++) {
            sum += (long long)mic_sample_buf[i] * mic_sample_buf[i];
        }
        current_mic_rms = sqrt(sum / num_samples);

        if (buf_ptr + bytes_read <= SEND_THRESHOLD) {
            memcpy(audio_send_buf + buf_ptr, mic_sample_buf, bytes_read);
            buf_ptr += bytes_read;
            if (buf_ptr >= SEND_THRESHOLD) {
                webSocket.sendBIN(audio_send_buf, buf_ptr);
                buf_ptr = 0;
            }
        } else {
            buf_ptr = 0;
        }
    }

    // --- 核心：串口数据解析 ---
    while (STM32_Serial.available() > 0) {
        if (STM32_Serial.peek() == 0x5A) {
            if (STM32_Serial.available() >= (2 + sizeof(Odometer_t))) {
                STM32_Serial.read(); // 0x5A
                if (STM32_Serial.read() == 0xA5) {
                    STM32_Serial.readBytes((uint8_t*)&stm32_odom, sizeof(Odometer_t));
                    float pitch_deg = stm32_odom.pitch * RAD_TO_DEG; 

                    unsigned long current_time = millis();
                    
                    if (abs(pitch_deg) > 44.0) {
                        if (!is_currently_falling && (current_time - last_alarm_time > ALARM_COOLDOWN)) {
                            is_currently_falling = true;
                            playAlarmSound(); 
                            last_alarm_time = current_time;
                        }
                    } 
                    else if (is_currently_falling) {
                        is_currently_falling = false;
                        playConfirmSound(); // 内部带强制停止逻辑
                        last_alarm_time = current_time;
                        
                        // 播放完后清空这段时间内堆积的串口数据，确保下次判断是最新的
                        while(STM32_Serial.available() > 0) { STM32_Serial.read(); }
                    }
                }
            } else {
                break; 
            }
        } else {
            STM32_Serial.read(); 
        }
    }
    
    // --- 核心：Web 数据转发逻辑 (20Hz) ---
    if (millis() - lastWsSendTime > 50) {
        lastWsSendTime = millis();
        if (webSocket.isConnected()) {
            StaticJsonDocument<512> doc;
            doc["x"] = stm32_odom.x_world;
            doc["y"] = stm32_odom.y_world;
            doc["yaw"] = stm32_odom.yaw_world * RAD_TO_DEG;
            doc["vx"] = stm32_odom.vx_body;
            doc["v_filter"] = stm32_odom.vx_body;
            doc["wz"] = stm32_odom.wz_body;
            doc["roll"] = stm32_odom.roll * RAD_TO_DEG;
            doc["pitch"] = stm32_odom.pitch * RAD_TO_DEG;
            doc["height"] = stm32_odom.height;
            doc["init"] = stm32_odom.init_flag;
            doc["mic"] = current_mic_rms;
            String output;
            serializeJson(doc, output);
            webSocket.sendTXT(output);
        }
    }
}