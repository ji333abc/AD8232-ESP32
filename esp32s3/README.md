# ESP32-S3 · AD8232 单通道心电采集固件

现用固件为 **v0.4.1**，对应 2026-12-10 版 Schematic2 / Board2，目标芯片为 ESP32-S3FH4R2，目标采样率为 360 点/秒。上电默认进入 `SWEEP` 扫屏，短按 BOOT（U4）切换到 `SCOPE` 整帧显示，再按一次返回。两种模式均显示约 3 秒的波形。

## Wi-Fi 实时查看

需要用浏览器查看时，在 `esp32s3/main/` 创建 `ecg_wifi.local.h`，把自己的 WPA2 密码填入引号内。密码须为 8–63 个可打印 ASCII 字符，双引号和反斜杠需要按 C 字符串规则转义。

```c
#define ECG_WIFI_PASSWORD ""
```

该文件由 Git 忽略。没有这个文件时，板子照常采集和显示，热点保持关闭。烧录后连接板载热点 **`AD8232-ECG`**，再打开板载网页。手机提示此网络无互联网时，选择继续连接。[打开实时波形](http://192.168.4.1)

LCD 完成自检并准备好接收数据后，固件才启动采样定时器，随后启动热点。自检期间没有串口采样数据。双核配置下，采样任务和采样计时器运行在 Core 0，LCD 刷新和滤波运行在 Core 1。启用热点时，构建系统自动加载 `sdkconfig.wifi.defaults`，默认将 Wi-Fi 驱动、TCP/IP 和网页服务也放在 Core 1。

网页分别统计定时漏采、ADC 错误和显示队列丢点。屏幕与网页共用 50 Hz 陷波、35 Hz 低通和 0.25 Hz 的显示去基线。去尖峰需要查看后一个采样点，因此显示波形、信号状态和估算心率一起延迟一个采样点。超过 500 ms 没有收到新的滤波结果时，显示任务清空历史波形和心率，恢复采样后重新预热。网页以校正后的 0 mV 为中心自动调整纵轴量程。

## 运动干扰与心率显示

检测器会比较候选峰在滤波频带内的正向和负向幅度，排除以单向跳变为主的信号。对于能量低于近期参考值 70% 的候选峰，较小一侧至少要达到较大一侧的 40%，其余候选峰为 20%。这些是工程经验阈值。单通道波形无法可靠地区分所有运动伪差和心拍。

当斜率包络连续超过检测阈值的时间大于 175 ms，屏幕显示 `NOISY`，网页显示“信号干扰，暂停估算心率”，`/wave` 的信号状态为 `6`。波形继续更新，心率显示 `--`。检测器清空历史心拍间隔，暂停判峰 500 ms 后重新检测，收集到至少 3 个有效间隔才恢复心率。导联脱落、输入饱和和 ADC 错误仍有单独的状态。

## 编译与烧录

在 **ESP-IDF v6.0.2** 的 PowerShell 中，从仓库根目录执行。当前配置使用 4 MB Flash、40 MHz DIO，并关闭开机蜂鸣。

```powershell
Set-Location esp32s3
idf.py build
```

将 3.3 V USB-TTL 接到 H1。H1 的 1、2、3 脚依次为 GND、板端 TXD、板端 RXD，分别接转接器的 GND、RXD、TXD。关闭串口监视器，按住 **BOOT（U4）**，按一下 **RESET（U3）**，再松开 BOOT。将 `COMx` 换成实际端口后执行烧录。

```powershell
idf.py -p COMx -b 115200 flash
```

烧录完成后按一下 RESET（U3）启动。板载 USB-C 接到电池充电电路。[Espressif 下载模式说明](https://docs.espressif.com/projects/esptool/en/latest/esp32s3/advanced-topics/boot-mode-selection.html)

## 电脑采集和绘图

[capture_ecg.py](tools/capture_ecg.py) 保存波形全图、最近 2.5 秒放大图和 CSV。请用已安装 `matplotlib` 的 Python 运行采集命令，串口模式另外需要 `pyserial`。如果 ESP-IDF 的虚拟环境缺少这些依赖，可以直接用已安装依赖的系统 Python 运行脚本。默认录制 10 秒，输出到 `esp32s3/captures/`。

采集人体波形时，板子使用电池供电并断开 USB 和 USB-TTL。电脑连接 `AD8232-ECG` 热点后，在 `esp32s3` 目录运行以下命令。Wi-Fi 读取网页使用的滤波波形，并保留丢点造成的空缺。[ADI 人体连接隔离说明](https://wiki.analog.com/resources/eval/ad8232-evaluation-guide/a03321a)

```powershell
python tools/capture_ecg.py --wifi --seconds 10
```

台架串口测试时，断开人体电极，使用 3.3 V USB-TTL 连接 H1。编译并烧录串口版后，在 115200 波特率下采集。串口记录的是有符号原始码，时间轴按 360 点/秒生成。

```powershell
idf.py -B build_uart -D SDKCONFIG=build_uart/sdkconfig -D ECG_UART_OUTPUT=ON build
idf.py -B build_uart -p COM4 -b 115200 flash
python tools/capture_ecg.py --port COM4 --seconds 10
```

## ESP32-S3 接线

| 信号 | 接线 |
| --- | --- |
| AD8232 OUT / REFOUT | ADS1115 AIN0 / AIN1（差分采集 `OUT − REFOUT`，PGA ±2.048 V，62.5 µV/码） |
| ADS1115 SDA / SCL / RDY | GPIO21 / GPIO20 / GPIO19（地址 `0x48`，各通过 4.7 kΩ 上拉至 `3V3_D`，固件轮询转换状态） |
| AD8232 SDN / LOD+ / LOD− | GPIO11 / GPIO12 / GPIO13 |
| ST7789 SCK / MOSI / RST / DC / CS / BL | GPIO9 / GPIO8 / GPIO7 / GPIO6 / GPIO5 / GPIO4 |
| UART0 TX / RX | GPIO43 / GPIO44（H1） |
| BOOT / 蜂鸣器 | GPIO0 / GPIO10（低电平有效） |

ST7789 使用 320 × 240 横屏，接在 U11。U11 第 1、2 脚是 GND、`3V3_D`，第 3 至 8 脚依次对应表中的 SCK、MOSI、RST、DC、CS、BL。板级引脚、采样与显示参数见源码。[board_config.h](main/board_config.h)

串口输出原始码时，每 16 码对应 1 mV。网页 `/wave` 返回经过显示滤波和基线校正的采样码，响应头 `X-ECG-Codes-Per-mV` 提供换算比例。

## 回归测试

在 `esp32s3` 目录用电脑端 C11 编译器运行 [信号处理测试](tests/test_pipeline.c)。以下命令适用于装有 GCC 的 PowerShell，使用独立的主机编译器环境，避免调用 ESP-IDF 的交叉编译器。

```powershell
New-Item -ItemType Directory -Force build_host | Out-Null
gcc -std=c11 -Wall -Wextra -Werror -Imain tests/test_pipeline.c main/ecg_pipeline.c main/ecg_filter.c main/ecg_qrs.c -lm -o build_host/test_pipeline.exe
if ($LASTEXITCODE -eq 0) { ./build_host/test_pipeline.exe }
```

退出码 0 表示所有断言通过。测试覆盖 10 Hz 和 50 Hz 的稳态响应、单点尖峰、长间隔后的基线恢复、预热期短暂丢点、饱和保持、导联及 ADC 状态对齐，以及 72 BPM 模拟信号跨越 32 位序号回绕的情况。

运动干扰用例还覆盖正反极性下的周期性接触跳变、28 Hz 强干扰跨序号回绕、干扰后重新估算心率，以及较弱心拍提前出现、长短间隔交替的情况。

可用下面的独立构建验证无热点、模拟输入和串口诊断分支。台架运行时，预热后应看到约 72 BPM。检查串口的 `missed`、`errors` 和 `lcd_drops`，切换 SWEEP / SCOPE 后观察计数是否增加。模拟输入不经过 ADS1115，真实 I²C 时序需另行验证。

```powershell
idf.py -B build_sim -D SDKCONFIG=build_sim/sdkconfig -D ECG_SIMULATE=ON -D ECG_DIAGNOSTICS=ON -D ECG_WIFI=OFF -D ECG_UART_OUTPUT=ON build
```

### 公开加噪记录回放

使用 [PhysioNet MIT-BIH Noise Stress Test Database 1.0.0](https://physionet.org/content/nstdb/1.0.0/) 的 `118e12` 和 `119e12` 两条记录，每条的 `.hea`、`.dat`、`.atr` 三个文件放入 `esp32s3/tests/data/`。数据不随仓库提交。以下命令在 `esp32s3` 目录执行，需要电脑端 GCC 和装有 NumPy 的 Python。

```powershell
New-Item -ItemType Directory -Force build_host | Out-Null
gcc -std=c11 -O2 -shared -Imain tests/replay.c main/ecg_pipeline.c main/ecg_filter.c main/ecg_qrs.c -lm -o build_host/replay.dll
if ($LASTEXITCODE -eq 0) { python tests/replay_nstdb.py build_host/replay.dll tests/data }
```

各通道独立回放，原始样值乘以固定系数 16 后送入固件处理流程。按 360 Hz 采样序号取区间 `[3600, 649800)`，以标注前后 100 ms 为容差逐个匹配，每个检测峰和标注最多使用一次。下表为本次主机测试结果，前后分别指加入运动干扰处理前后。

| 记录 | 通道 | 误报（前 → 后） | 漏报（前 → 后） |
| --- | --- | ---: | ---: |
| 118e12 | MLII | 116 → 44 | 47 → 29 |
| 118e12 | V1 | 7 → 5 | 7 → 6 |
| 119e12 | MLII | 143 → 52 | 64 → 54 |
| 119e12 | V1 | 11 → 10 | 9 → 10 |

这些记录参与过算法调整，同一记录的两路共用心拍标注。结果只用于工程回归，不能推断实际佩戴时的准确率。强干扰仍可能造成误报或漏报。
