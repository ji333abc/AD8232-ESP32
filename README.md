# AD8232-ESP32

仓库维护两套独立的 ESP-IDF v6.0.2 工程。两块板都用 ADS1115 采样、ST7789 显示，目标采样率为 360 点/秒。请根据芯片和 PCB 接线选择工程，两版固件不能混刷。

| 工程与接线说明 | AD8232 输入 | I²C SDA / SCL | UART0 TX / RX |
| --- | --- | --- | --- |
| [ESP32-C3](esp32c3/README.md) | OUT 对 GND，8 码/mV | GPIO10 / 8 | GPIO21 / 20 |
| [ESP32-S3FH4R2](esp32s3/README.md) | OUT − REFOUT，16 码/mV | GPIO21 / 20 | GPIO43 / 44 |

在 VS Code 中直接打开对应的芯片目录，或在 ESP-IDF PowerShell 中从仓库根目录任选一条命令构建。

```powershell
idf.py -C esp32c3 build
idf.py -C esp32s3 build
```

每个工程单独维护 `main/board_config.h`、`sdkconfig.defaults` 和 `build/`。热点密码按板保存在各自的 `main/ecg_wifi.local.h`，不随 Git 提交。缺少该文件时，固件仍可采集和显示，热点关闭。

S3 工程还包含[运动干扰处理说明](esp32s3/README.md#运动干扰与心率显示)、[信号处理测试](esp32s3/tests/test_pipeline.c)和[电脑采集工具](esp32s3/tools/capture_ecg.py)。本地采集记录保存在 `esp32s3/captures/`。
