# ESP32-S3 · AD8232 单通道心电采集固件

固件 **v0.4.3** 适配 2026-12-10 版 Schematic2 / Board2，使用 ESP32-S3FH4R2 和 SW2、SW3 两个侧键。目标采样率为 360 点/秒。上电自检后自动开始 `SWEEP` 扫屏，每屏约 3 秒（1080 点）。

## 侧键操作

| 原理图按键 | 松开后的操作 |
| --- | --- |
| 上方 SW3（GPIO35） | 短按在 `SWEEP` 扫屏和 `SCROLL` 左滚之间切换。长按至少 1 秒再松开，上下翻转本机波形并显示 `INV`。再次长按复原。暂停时无效。 |
| 下方 SW2（GPIO34） | 短按冻结本机波形、状态和心率，显示 `PAUSED`。再短按一次恢复实时显示。 |

暂停期间采集、滤波、心率检测、网页和已启用的串口输出继续运行。恢复时，扫屏从左端开始新的一屏，滚动直接显示最近 3 秒。滚动模式取代原来的 `SCOPE` 触发整帧显示，最新点始终在右端。刷新目标为每 40 ms 一帧，实际速度受 SPI 传输量影响。

两键均低电平有效，每 10 ms 扫描一次，按下和松开均需稳定 30 ms。短按最长 800 ms，超过 800 ms 但不足 1 秒时不触发动作。SW2 长按无效，两键同时短按松开时优先处理 SW2。BOOT（U4）仅用于进入下载模式。

开机保持采样方向。翻转会重绘当前波形，保留扫屏位置和历史数据。网页的「上下翻转」按钮独立控制浏览器视图，纵轴刻度也随之反向。翻转不会改变串口原始码、`/wave` 返回的符号或心率检测结果。

## Wi-Fi 实时查看

需要用浏览器查看时，在 `esp32s3/main/` 创建 `ecg_wifi.local.h`，把自己的 WPA2 密码填入引号内。密码须为 8–63 个可打印 ASCII 字符，双引号和反斜杠需要按 C 字符串规则转义。

```c
#define ECG_WIFI_PASSWORD ""
```

该文件由 Git 忽略。没有这个文件时，板子照常采集和显示，热点保持关闭。烧录后连接板载热点 **`AD8232-ECG`**，再打开板载网页。手机提示此网络无互联网时，选择继续连接。[打开实时波形](http://192.168.4.1)

LCD 完成自检并准备好接收数据后，固件才启动采样定时器，随后启动热点。自检期间没有串口采样数据。双核配置下，采样任务和采样计时器运行在 Core 0，LCD 刷新和滤波运行在 Core 1。启用热点时，构建系统自动加载 `sdkconfig.wifi.defaults`，默认将热点初始化、Wi-Fi 驱动、TCP/IP 和网页服务放在 Core 1。热点信标间隔由 100 TU 调到 200 TU（204.8 ms），减少信标发送次数。扫描热点时可能需要多等一会儿。

网页分别统计定时漏采、ADC 错误和显示队列丢点。网页以校正后的 0 mV 为中心自动调整纵轴量程。

## 采样时序与显示基线

GPTimer 每 2777.8 µs 触发一次中断，唤醒采样任务，由任务读写 ADS1115。采样任务读取硬件计数器，把唤醒延迟计入本周期已用时间。如果上一笔转换还在进行，仅在本周期开始后的约 1178 µs 内、且上一笔启动距今小于 1600 µs 时追加读取就绪位，最多重读 10 次。达到任一上限时仍忙，保留原转换及其序号并跳过本次触发。等待上一笔转换超过 4500 µs 且 ADC 仍忙时报告超时。

心率检测使用 50 Hz 陷波和 35 Hz 低通后的信号。扫屏、滚动和网页再经过一级 50 Hz 陷波和[显示基线校正](main/ecg_baseline.c)。固件取以当前点为中心的 121 点中值，用 61 点滑动平均平滑中值，作为显示基线。

当序号仅缺 1 点，且缺口两侧各有 2 个连续有效点时，用这 4 个点作三次插值，让滤波器多运行一步，避免重置产生瞬态。估计值不写入串口、显示历史或心拍检测器。显示平滑窗口在缺点处临时使用两侧滤波值的均值，输出仍保留缺口。心拍检测器只在这种已补偿的单点缺口前后保留正在跟踪的候选心拍，峰标记只能落在真实采样点上。连续漏采、导联脱落、ADC 错误和饱和点不作这种补偿。

显示端比较局部陡变和周围的平均变化量，在 33 点和 3 点对称三角窗之间连续调整权重。平缓段多平滑，孤立陡变处少平滑，最后减去显示基线。窗口复用已有缓存，不增加等待时间，遇到无效点或未补偿的缺口就停止。平滑会改变部分细节和峰值，强干扰时仍可能漏检。查看未平滑的原始幅度请用串口记录。

基线校正需要后续 90 个采样点，加上去尖峰所需的 1 点，在 360 点/秒下共约 253 ms。波形、信号状态、心率和峰标记同步延迟，另有屏幕刷新和网络耗时。导联脱落、ADC 错误、输入饱和或有效样本间隔超过 50 ms 时，两侧分别估计基线，缺失位置留空。超过 500 ms 没有收到新的滤波结果时，显示任务清空历史和基线缓存，恢复采样后重新预热。

## 波形幅度与状态

LCD 右侧的 `X1`、`X4`、`X16` 表示[显示倍率](main/ecg_scale.h)。按 ADC 差分电压折算，每像素分别为 5、1.25、0.3125 mV。屏幕按最近 3 秒的波形峰值选择倍率，至少收集到 2 秒有效数据才放大。暂停时倍率随画面冻结。网页独立缩放，纵轴最小每格 5 mV。显示倍率不会改变原始采样、`/wave` 的码值或心率检测阈值。

实时模式下，若 LCD 已到 `X16` 且仍无心率，状态栏显示 `LOW SIGNAL`。放大会同时放大噪声。若出现 `INPUT CLIP`，说明原始码达到固件设置的 ±25600 码阈值。每次饱和后保留约 250 ms 警告，并重置心拍检测。反复饱和时即便波形可见，心率仍可能显示 `--`。可在断开人体电极后用台架心电模拟器检查输入幅度。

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

要核对漏点位置，使用同时开启原始输出和诊断的版本。

```powershell
idf.py -B build_diag -D SDKCONFIG=build_diag/sdkconfig -D ECG_UART_OUTPUT=ON -D ECG_DIAGNOSTICS=ON -D ECG_SIMULATE=OFF -D ECG_WIFI=ON build
```

诊断版启动时输出 `# boot app=0.4.3`。若串口相邻原始码的序号不连续，在后一条原始码之前输出类似 `# gap prev=123 next=125 missing=1` 的记录。采集脚本据此在 CSV 和图中留空。纯数字串口版没有序号，无法还原漏采时间。诊断行约每 2 秒输出一次。

| 字段 | 含义 |
| --- | --- |
| `missed` / `busy_skips` | 累计跳过的采样节拍，其中因 ADC 仍忙跳过的次数由 `busy_skips` 给出 |
| `ready_recoveries` | 追加状态读取时发现 ADC 已就绪的累计次数 |
| `max_wake_us` | 当前窗口内，采样任务读取硬件计数器时距最近一次定时器重载的最大时间。只反映周期内的延迟，整周期漏采另看 `missed` |
| `max_jitter_us` | 当前统计窗口内，相邻连续成功采样的触发时间间隔与 2778 µs 的最大绝对偏差。时间戳取自启动转换的 I²C 写入返回时刻 |
| `errors` / `drops` / `lcd_drops` | 累计 ADC 错误、串口队列丢点和显示队列丢点。串口缺口也可能来自 ADC 错误或串口队列丢点 |

若要检查热点与周期性漏采的关系，可用下列配置编译关闭热点的对照版，保留真实 ADC 和串口诊断。保持台架信号源、供电和接线一致，在启动稳定后各记录相同时间。比较 `missed`、`busy_skips` 和 `ready_recoveries` 的增量，并查看两项延迟的最大值。

```powershell
idf.py -B build_diag_nowifi -D SDKCONFIG=build_diag_nowifi/sdkconfig -D ECG_UART_OUTPUT=ON -D ECG_DIAGNOSTICS=ON -D ECG_SIMULATE=OFF -D ECG_WIFI=OFF build
```

## ESP32-S3 接线

| 信号 | 接线 |
| --- | --- |
| AD8232 OUT / REFOUT | ADS1115 AIN0 / AIN1（差分采集 `OUT − REFOUT`，PGA ±2.048 V，62.5 µV/码） |
| ADS1115 SDA / SCL / RDY | GPIO21 / GPIO20 / GPIO19（地址 `0x48`，各通过 4.7 kΩ 上拉至 `3V3_D`，固件轮询转换状态） |
| AD8232 SDN / LOD+ / LOD− | GPIO11 / GPIO12 / GPIO13 |
| ST7789 SCK / MOSI / RST / DC / CS / BL | GPIO9 / GPIO8 / GPIO7 / GPIO6 / GPIO5 / GPIO4 |
| UART0 TX / RX | GPIO43 / GPIO44（H1） |
| SW2 暂停 / SW3 模式 | GPIO34 / GPIO35（分别经 R27 / R26 的 10 kΩ 电阻上拉至 `3V3_D`，按下接地） |
| BOOT / 蜂鸣器 | GPIO0 / GPIO10（低电平有效） |

ST7789 使用 320 × 240 横屏，接在 U11。U11 第 1、2 脚是 GND、`3V3_D`，第 3 至 8 脚依次对应表中的 SCK、MOSI、RST、DC、CS、BL。板级引脚、采样与显示参数见源码。[board_config.h](main/board_config.h)

串口输出原始码时，每 16 码对应 1 mV。网页 `/wave` 返回经过显示滤波和基线校正的采样码，响应头 `X-ECG-Codes-Per-mV` 提供换算比例。

## 回归测试

在 `esp32s3` 目录用电脑端 C11 编译器运行[侧键测试](tests/test_buttons.c)、[信号处理测试](tests/test_pipeline.c)和[基线测试](tests/test_baseline.c)。以下命令适用于装有 GCC 的 PowerShell，使用独立的主机编译器环境，避免调用 ESP-IDF 的交叉编译器。

```powershell
New-Item -ItemType Directory -Force build_host | Out-Null
gcc -std=c11 -Wall -Wextra -Werror -Imain tests/test_buttons.c main/ecg_buttons.c -o build_host/test_buttons.exe
if ($LASTEXITCODE -eq 0) { ./build_host/test_buttons.exe }
gcc -std=c11 -Wall -Wextra -Werror -Imain tests/test_pipeline.c main/ecg_pipeline.c main/ecg_filter.c main/ecg_qrs.c -lm -o build_host/test_pipeline.exe
if ($LASTEXITCODE -eq 0) { ./build_host/test_pipeline.exe }
gcc -std=c11 -Wall -Wextra -Werror -Imain tests/test_baseline.c main/ecg_baseline.c main/ecg_pipeline.c main/ecg_filter.c main/ecg_qrs.c -lm -o build_host/test_baseline.exe
if ($LASTEXITCODE -eq 0) { ./build_host/test_baseline.exe }
```

退出码 0 表示所有断言通过。测试覆盖 10、35、49、50、51 Hz 的稳态响应、单点尖峰、长间隔后的基线恢复、预热期短暂丢点、饱和保持、导联及 ADC 状态对齐，以及 72 BPM 模拟信号跨越 32 位序号回绕的情况。针对 50 Hz 干扰的 36 种采样相位，在序号回绕时各跳过一个点，检查滤波瞬态和心拍输出。另在正反极性模拟波形上叠加 50 Hz 干扰，逐一跳过主峰附近 61 个不同位置的样本，检查每个周期的判峰次数、峰位置和心率。连续漏点和故障边界另行验证。

基线测试给正反极性的模拟波形叠加 0.3 Hz 漂移，检查平坦段离中心线的距离、主峰幅度和延迟。另用 30 Hz 波纹叠加窄脉冲，验证平滑能减小波纹并保留脉冲的方向与峰位置。不同直流偏置用于验证异常前后不互相影响。测试还覆盖显示倍率切换、连续触发输入饱和时停止报告心率，以及恢复模拟信号后重新检出 72 BPM。

运动干扰用例还覆盖正反极性下的周期性接触跳变、28 Hz 强干扰跨序号回绕、干扰后重新估算心率，以及较弱心拍提前出现、长短间隔交替的情况。

可用下面的独立构建验证无热点、模拟输入和串口诊断分支。台架运行时，预热后应看到约 72 BPM。用 SW3 切换两种模式，每种模式用 SW2 暂停 5 秒再恢复。暂停时检查屏幕保持原图、SW3 无效、串口仍有输出。观察串口的 `missed`、`errors` 和 `lcd_drops` 计数是否增加。模拟输入不经过 ADS1115，真实 I²C 时序需另行验证。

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
