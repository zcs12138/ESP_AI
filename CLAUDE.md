# ESP_AI - 双节点分布式穿戴健身训练系统

## 项目目标

基于 ESP32-C5 主控（ESP-SensairShuttle）+ 手腕 ESP32-C3 子节点，构建双节点分布式穿戴系统：
- ESP-NOW 协议实时融合三路传感器数据（BMI270 + BMM350 + MPU6500）
- 边缘端状态机将动作分阶段分析（如下蹲→最低点→起身），输出稳定性/对称性/连贯性多维评分
- 检测到异常时上传云端豆包大模型，生成情绪化口语纠错建议并通过扬声器实时播报
- 训练结束后自动生成个性化训练报告
- 支持用户自定义动作录制，存储于本地 Flash 扩展识别范围
- LVGL LCD 屏实时显示动作评分与训练状态

## 硬件架构

### 腰部主机 - ESP32-C5 (ESP-SensairShuttle)
- **MCU**: ESP32-C5, RISC-V, 单核 240MHz
- **IMU**: BMI270 六轴 (I2C: SDA=GPIO2, SCL=GPIO3, addr=0x68)
- **地磁**: BMM350 (与 BMI270 共享 I2C 总线)
- **显示**: ST7789P3 LCD, 240x284, 4-line SPI (CS=GPIO25, DC=GPIO26, SCLK=GPIO24, MOSI=GPIO23, PWR_CTRL=GPIO5)
- **触摸**: CST816S (I2C addr=0x15, 与 IMU 共享 I2C 总线)
- **音频**: PDM 输出 (I2S, GPIO10 speaker_n)
- **Flash**: 16MB, PSRAM: 8MB (ESP32-C5-WROOM-1 N16R8)

### 手腕子节点 - ESP32-C3
- **MCU**: ESP32-C3, RISC-V, 单核 160MHz
- **IMU**: MPU6500 六轴 (I2C: SDA=GPIO8, SCL=GPIO9, 400kHz)
- **Flash**: 2MB

## 软件架构

- **框架**: ESP-IDF v5.5.2 (C 语言)
- **通信**: ESP-NOW 点对点 (2ms 延迟)，Wi-Fi 6 HTTPS 上传云端
- **姿态解算**: Mahony AHRS 滤波器 (双实例: 腰部+手腕)
- **动作分析**: 状态机分阶段检测 + 多维评分
- **边缘 AI**: ESP-DL / TFLite Micro 动作分类
- **UI**: LVGL 驱动 ST7789P3 LCD
- **音频**: ESP-ADF TTS 语音播报
- **云端**: 火山引擎豆包大模型 (200 万 token 免费额度)
- **存储**: NVS Flash 存储自定义动作特征

## 目录结构

```
D:/ESP_AI/
  CLAUDE.md                    - 本文件
  HOST_C5_MAIN/                - 腰部主机项目 (ESP32-C5)
    main/
      main.c                   - 入口，100Hz 主循环
      data_type.h              - 共享数据结构
      imu_host.c/h             - BMI270 驱动
      wifi_espnow_init.c/h     - WiFi + ESP-NOW 初始化
      espnow_recv.c/h          - ESP-NOW 接收
      mahony.c/h               - Mahony AHRS 滤波器
      fusion.c/h               - 双实例传感器融合
      state_machine.c/h        - 深蹲状态机
      gesture_recognize.c/h    - 手势识别 (待定)
      llm_client.c/h           - 豆包大模型 HTTP 客户端
      display.c/h              - LVGL 显示模块 (待实现)
      scoring.c/h              - 评分引擎 (待实现)
      audio_tts.c/h            - TTS 语音播报 (待实现)
  wrist_c3_node/               - 手腕子节点项目 (ESP32-C3)
    main/
      main.c                   - 入口，50Hz 传感器读取+发送
      data_type.h              - 数据结构
      mpu6500.c/h              - MPU6500 驱动
      espnow_send.c/h          - ESP-NOW 发送
  examples/                    - 官方参考例程
    factory_demo/              - LVGL UI + 传感器 demo (ILI9341 初始化参考)
    gesture_recognition/       - TFLite Micro 手势识别参考
```

## 当前状态

### 已完成
- [x] ESP-NOW 双节点通信 (收发两端)
- [x] BMI270 + MPU6500 双 IMU 驱动
- [x] Mahony 姿态解算 + 双实例融合
- [x] 深蹲状态机 (四阶段检测 + 计数)
- [x] 豆包大模型集成 (逐次反馈 + 总结)

### 待实现
- [ ] 评分引擎 (score_t 结构体已定义，未计算填充)
- [ ] LVGL 显示 UI (ILI9341 240x284，参考 factory_demo)
- [ ] TTS 语音播报 (PDM 输出)
- [ ] 训练报告生成 (LLM 总结框架已有)
- [ ] 自定义动作录制 / NVS 存储
- [ ] 边缘动作分类模型 (ESP-DL / TFLite)

### 已知问题
- MPU6500 驱动头文件与实现的 I2C API 不匹配 (i2c_master.h vs i2c.h)
- WiFi 密码和 API Key 硬编码在源码中
- fusion.c 的 dt 硬编码为 0.01，未使用实际计时
- LLM client pinned to core 0，与主任务竞争 (ESP32-C5 是单核)

## 参考例程

- `examples/factory_demo/` — 完整 LVGL UI 框架，ILI9341 初始化，CST816S 触摸，BME690/BMM350/BMI270 demo app
  - 关键文件: `boards/esp_SensairShuttle/setup_device.c` (LCD 面板初始化)
  - 关键文件: `main/display.cpp` (LVGL 端口初始化)
  - 关键文件: `boards/esp_SensairShuttle/board_devices.yaml` (设备配置)
- `examples/gesture_recognition/` — TFLite Micro 模型，滑动窗口 200 采样点，Conv1D 3 分类
