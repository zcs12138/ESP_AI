# ESP_AI — 穿戴式 AI 健身教练

ESP32-C5（主机）+ ESP32-C3（腕部节点）双核可穿戴健身训练系统，实时动作检测 + AI 语音反馈。

## 硬件

| 组件 | 型号 | 接口 |
|------|------|------|
| 主控 | ESP32-C5 (RISC-V, 240MHz, 8MB PSRAM) | — |
| 腰部 IMU | BMI270 | I2C (GPIO2/3, addr 0x68) |
| 地磁 | BMM350 | I2C (addr 0x14, 挂起) |
| 腕部节点 | ESP32-C3 + MPU6500 | ESP-NOW 无线 |
| 显示屏 | ST7789P3 (240×284) | 4-line SPI |
| 触摸 | CST816S | I2C (addr 0x15) |
| 扬声器 | PDM 喇叭 | GPIO 7 (SPK+), GPIO 8 (SPK-) |

## 软件架构

```
main/
├── main.c              # 主循环 (100Hz 传感器 → 融合 → 状态机 → UI/TTS)
├── imu_host.c          # 腰部 BMI270 驱动 (通过 board_manager 共享 I2C)
├── espnow_recv.c       # ESP-NOW 接收腕部数据
├── wifi_espnow_init.c  # WiFi + ESP-NOW 初始化
├── fusion.c / mahony.c # 姿态融合 (Mahony AHRS)
├── state_machine.c     # 8 种动作状态机 + 自动分类 + 计数
├── llm_client.c        # 豆包 LLM (AI 反馈文字)
├── tts_client.c        # 豆包 TTS V3 → WAV 解码 (AI 语音)
├── audio_out.c         # PDM 扬声器输出 (esp_codec_dev)
├── display.cpp         # LVGL 显示初始化
├── ui.cpp              # LVGL 界面 (3 页滑动: 动作选择 + 训练 + 传感器)
└── cn_font.c           # 中文字体 (lv_font_conv, BPP=2)
```

## 功能进度

| 功能 | 状态 | 说明 |
|------|------|------|
| 腰部 IMU 读取 | ✅ 完成 | BMI270, 100Hz, I2C 总线与触屏共享 |
| 腕部 ESP-NOW 数据 | ✅ 完成 | C3 → C5 无线传输 |
| 姿态融合 | ✅ 完成 | Mahony AHRS, 腰部+腕部双节点 |
| 动作检测/计数 | ✅ 完成 | 深蹲/弓步/仰卧起坐/跳跃/体侧屈/二头弯举/肩推/手臂前举 |
| LVGL 触屏界面 | ✅ 完成 | 3 页滑动, 滚轮选动作, 圆形开关按钮 |
| AI 文字反馈 (LLM) | ✅ 完成 | 豆包 doubao-seed-1.6-vision, 每 5 次触发 |
| 扬声器输出 | ✅ 完成 | PDM I2S, 16000Hz, 16-bit mono, MUL_2 缩放 |
| AI 语音反馈 (TTS) | ✅ 完成 | V3 unidirectional, WAV 格式, PSRAM 缓冲, 流式解码 |
| WiFi 凭证 | ✅ 完成 | 通过 sdkconfig 配置 (CONFIG_WIFI_SSID / CONFIG_WIFI_PASSWORD) |

## 支持的动作

深蹲 / 弓步 / 仰卧起坐 / 跳跃 / 体侧屈 / 二头弯举 / 肩推 / 手臂前举

## 编译 & 烧录

```bash
# 设置 ESP-IDF 环境
. ~/esp/esp-idf/export.sh

# 编译
idf.py build

# 烧录 + 监视
idf.py -p /dev/ttyUSB0 flash monitor
```

**注意**: 每次用 lv_font_conv 重新生成 `cn_font.c` 后，需删除文件中的 `const` 关键字（`const lv_font_t cn_font` → `lv_font_t cn_font`）。

## 凭证配置

### API Keys

复制模板并填入真实凭证：

```bash
cp main/app_secrets.h.template main/app_secrets.h
# 编辑 main/app_secrets.h 填入 LLM API Key / TTS AppID / TTS Token
```

`app_secrets.h` 已加入 `.gitignore`，不会被提交。

| 服务 | 获取地址 | 配置字段 |
|------|----------|----------|
| LLM API Key | Volcengine ARK | `APP_LLM_API_KEY` |
| TTS AppID + Token | Volcengine Speech 服务 | `APP_TTS_APPID` / `APP_TTS_ACCESS_TOKEN` |

### WiFi

在 `sdkconfig.defaults` 或 `menuconfig` 中配置：

```
CONFIG_WIFI_SSID="你的WiFi名"
CONFIG_WIFI_PASSWORD="你的WiFi密码"
```

## 已知注意事项

- **I2C 总线共享**: BMI270 + CST816S 触摸 + BMM350 共用 I2C0。`imu_host.c` 通过 `esp_board_manager_get_periph_handle` 获取 board_manager 创建的 I2C 句柄，避免双重初始化冲突。
- **PDM 音频**: `esp_codec_dev_open` 会将 PDM 缩放覆盖为 DIV_2 导致音量过低。`audio_out_init` 在之后重新配置为 MUL_2 并禁用/启用通道确保生效。
- **TTS 缓冲**: HTTP 响应累积在 PSRAM 中 (384KB)，足够容纳 30 字中文语音。WAV 格式确保 PCM 编解码无歧义。
- **LLM 缓冲区**: HTTP 响应缓冲 8KB，足够容纳 100 token 的 JSON 响应。
- **ESP32-C5 单核**: LLM/TTS 任务与主循环共享 CPU。LLM 优先级 3、TTS 优先级 2、主循环默认优先级。
