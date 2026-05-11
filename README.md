# ESP_AI - 双节点分布式穿戴健身训练系统

基于 ESP32-C5 + ESP32-C3 的双节点分布式穿戴健身训练系统，通过多传感器融合、边缘状态机分析和云端大模型反馈，实现智能化的健身动作指导。

## 系统特性

- **多传感器融合**: ESP-NOW 协议实时融合三路 IMU 数据（BMI270 + BMM350 + MPU6500），Mahony AHRS 双实例姿态解算
- **动作分阶段分析**: 边缘端状态机将动作拆解为阶段（如下蹲→最低点→起身），输出稳定性/对称性/连贯性多维评分
- **AI 实时纠错**: 检测到异常动作时上传云端豆包大模型，生成口语化纠错建议并通过扬声器播报
- **训练报告生成**: 训练结束后自动生成个性化训练报告
- **自定义动作**: 支持用户录制自定义动作，存储于本地 Flash 扩展识别范围
- **实时显示**: LVGL 驱动 LCD 屏实时显示动作评分与训练状态

## 硬件架构

### 腰部主机 - ESP32-C5 (ESP-SensairShuttle)

| 组件 | 型号 | 接口 |
|------|------|------|
| MCU | ESP32-C5, RISC-V 单核 240MHz | - |
| 六轴 IMU | BMI270 | I2C (SDA=GPIO2, SCL=GPIO3, addr=0x68) |
| 地磁传感器 | BMM350 | I2C (与 BMI270 共享总线) |
| LCD 显示屏 | ST7789P3, 240x284 | SPI (CS=GPIO25, DC=GPIO26, SCLK=GPIO24, MOSI=GPIO23) |
| 触摸屏 | CST816S | I2C (addr=0x15, 与 IMU 共享总线) |
| 扬声器 | PDM 输出 | I2S (GPIO10) |
| Flash | 2MB | - |

### 手腕子节点 - ESP32-C3

| 组件 | 型号 | 接口 |
|------|------|------|
| MCU | ESP32-C3, RISC-V 单核 160MHz | - |
| 六轴 IMU | MPU6500 | I2C (SDA=GPIO8, SCL=GPIO9, 400kHz) |
| Flash | 2MB | - |

## 软件架构

```
┌─────────────────────────────────────────────────────────┐
│                    云端 (火山引擎)                        │
│              豆包大模型 (200万 token 免费)                 │
└───────────────────────┬─────────────────────────────────┘
                        │ Wi-Fi 6 HTTPS
┌───────────────────────┴─────────────────────────────────┐
│                 腰部主机 (ESP32-C5)                       │
│  ┌──────────┐  ┌──────────┐  ┌──────────┐  ┌─────────┐ │
│  │ BMI270   │  │ BMM350   │  │ ESP-NOW  │  │ LVGL UI │ │
│  │ 6轴 IMU  │  │ 地磁     │  │ 接收     │  │ LCD显示 │ │
│  └────┬─────┘  └────┬─────┘  └────┬─────┘  └─────────┘ │
│       │              │              │                     │
│       └──────┬───────┘              │                     │
│              ▼                      ▼                     │
│       ┌──────────┐          ┌──────────┐                 │
│       │ Mahony   │          │ Mahony   │                 │
│       │ AHRS     │          │ AHRS     │                 │
│       │ (腰部)   │          │ (手腕)   │                 │
│       └────┬─────┘          └────┬─────┘                 │
│            │                     │                        │
│            └──────────┬──────────┘                        │
│                       ▼                                   │
│              ┌──────────────┐                            │
│              │  状态机分析   │                            │
│              │  动作分阶段   │                            │
│              │  评分引擎     │                            │
│              └──────┬───────┘                            │
│                     │                                     │
│              ┌──────▼───────┐                            │
│              │  LLM 客户端  │──→ 云端豆包大模型           │
│              └──────────────┘                            │
└─────────────────────────────────────────────────────────┘
                        │
                        │ ESP-NOW (2ms 延迟)
┌───────────────────────┴─────────────────────────────────┐
│                 手腕子节点 (ESP32-C3)                     │
│  ┌──────────┐                                            │
│  │ MPU6500  │──→ ESP-NOW 发送                           │
│  │ 6轴 IMU  │    (50Hz 采样)                             │
│  └──────────┘                                            │
└─────────────────────────────────────────────────────────┘
```

## 目录结构

```
ESP_AI/
├── HOST_C5_MAIN/                  # 腰部主机项目 (ESP32-C5)
│   ├── main/
│   │   ├── main.c                 # 入口，100Hz 主循环
│   │   ├── data_type.h            # 共享数据结构定义
│   │   ├── imu_host.c/h           # BMI270 驱动
│   │   ├── wifi_espnow_init.c/h   # WiFi + ESP-NOW 初始化
│   │   ├── espnow_recv.c/h        # ESP-NOW 数据接收
│   │   ├── mahony.c/h             # Mahony AHRS 姿态滤波器
│   │   ├── fusion.c/h             # 双实例传感器融合
│   │   ├── state_machine.c/h      # 深蹲状态机 (四阶段检测)
│   │   ├── gesture_recognize.c/h  # 手势识别
│   │   ├── llm_client.c/h         # 豆包大模型 HTTP 客户端
│   │   ├── display.cpp/h          # ST7789 LCD 显示驱动
│   │   ├── ui.cpp/h               # LVGL UI 界面
│   │   └── CMakeLists.txt         # 组件依赖配置
│   ├── sdkconfig                  # ESP-IDF 配置
│   └── CMakeLists.txt             # 项目配置
│
├── wrist_c3_node/                 # 手腕子节点项目 (ESP32-C3)
│   └── main/
│       ├── main.c                 # 入口，50Hz 采样+发送
│       ├── data_type.h            # 数据结构
│       ├── mpu6500.c/h            # MPU6500 驱动
│       └── espnow_send.c/h        # ESP-NOW 数据发送
│
└── examples/                      # 官方参考例程
    ├── factory_demo/              # LVGL UI + 传感器 demo
    └── gesture_recognition/       # TFLite Micro 手势识别
```

## 快速开始

### 环境准备

1. 安装 [ESP-IDF v5.5.2](https://docs.espressif.com/projects/esp-idf/en/latest/esp32c5/get-started/)
2. 克隆本仓库

### 编译烧录腰部主机 (ESP32-C5)

```bash
cd HOST_C5_MAIN
idf.py set-target esp32c5
idf.py menuconfig    # 配置 WiFi 密码和 API Key
idf.py build
idf.py -p COMx flash monitor
```

### 编译烧录手腕子节点 (ESP32-C3)

```bash
cd wrist_c3_node
idf.py set-target esp32c3
idf.py build
idf.py -p COMx flash monitor
```

### menuconfig 配置项

进入 `idf.py menuconfig` → **ESP_AI Configuration**：

| 配置项 | 说明 |
|--------|------|
| WiFi SSID | WiFi 网络名称 |
| WiFi Password | WiFi 密码 |
| LLM API Key | 火山引擎豆包大模型 API Key |

## 当前开发状态

### 已完成

- [x] ESP-NOW 双节点通信 (收发两端，2ms 延迟)
- [x] BMI270 + MPU6500 双 IMU 驱动
- [x] Mahony AHRS 姿态解算 + 双实例融合
- [x] 深蹲状态机 (四阶段检测 + 计数)
- [x] 豆包大模型集成 (逐次反馈 + 总结)

### 开发中

- [ ] LVGL 显示 UI (ST7789P3 240x284)
- [ ] 评分引擎 (score_t 结构体已定义)
- [ ] TTS 语音播报 (PDM 输出)
- [ ] 训练报告生成
- [ ] 自定义动作录制 / NVS 存储
- [ ] 边缘动作分类模型 (ESP-DL / TFLite)

## 已知问题

- MPU6500 驱动头文件与实现的 I2C API 不匹配 (`i2c_master.h` vs `i2c.h`)
- WiFi 密码和 API Key 硬编码在源码中 (待迁移至 NVS)
- `fusion.c` 的 `dt` 硬编码为 0.01，未使用实际计时
- LLM client 与主任务共享单核 (ESP32-C5 是单核 MCU)

## 参考资料

- [ESP-IDF 编程指南](https://docs.espressif.com/projects/esp-idf/en/latest/esp32c5/)
- [ESP32-C5 技术参考手册](https://www.espressif.com/sites/default/files/documentation/esp32-c5_technical_reference_manual_en.pdf)
- [LVGL 文档](https://docs.lvgl.io/)
- [火山引擎豆包大模型](https://www.volcengine.com/product/doubao)

## 许可证

本项目仅供学习和个人使用。
