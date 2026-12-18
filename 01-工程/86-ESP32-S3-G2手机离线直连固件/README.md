# 一氧化二氢 · ESP32-S3 离线小车

**1.6.64-g2-offline** 在手机热点里运行。手机浏览器直接打开车板返回的页面，负责绘图、靶位编辑、控制指令、分段计时显示和升级文件选择。车板负责实时巡线、传感器、执行器、参数持久化与固件写入。运行时无需公网、云账号、独立服务器或手机 App。

## 初次使用

1. 检查下方引脚表，架起驱动轮。手机开启 **2.4 GHz** 热点，名称为 `一氧化二氢`，密码为 `HuiJunzhuo`，使用 WPA2 或兼容模式。若手机只提供 5 GHz，请切到兼容模式。
2. 下载 [首次烧录镜像](https://github.com/HJZ0810/iot-practice-project-1-backup/releases/download/v1.6.64-g2-offline/G2-S3-first-install-0x0.bin)。用 USB 连接 ESP32-S3，在烧录工具中选择 ESP32-S3、DIO、80 MHz，写入地址 `0x0`。整片安装会覆盖前 0x3f2000 字节，包括原程序、分区表、参数和原控制码，请先备份。带有 Secure Boot 或 Flash 加密的板请遵循其已有签名与烧录流程。
3. 打开串口监视器，选择 **115200、8N1、UTF-8**，按复位。UART0 和原生 USB Serial/JTAG 均配置了输出。看到热点名称和密码后等车板取得 IP。
4. 把串口打印的完整 **Control** 链接复制到开热点的手机浏览器。保留 `http://` 和 `#key=` 后面的全部字符。页面右上角的板号应与串口一致。开始前确认转向、轮组、灰度和惯导状态。

命令行首次安装示例，端口请替换为当前板号对应的串口。在本工程目录执行。

```powershell
python -m esptool --chip esp32s3 --port COM5 write-flash 0x0 firmware/G2-S3-first-install-0x0.bin
```

串口格式示例，以下内容是占位符。

```text
SSID: 一氧化二氢
Password: HuiJunzhuo
Control  http://<本车IP>/?car=<板号>#key=<本车控制码>
Update   http://<本车IP>/?car=<板号>&update=1#key=<本车控制码>
```

## 手机升级

将 [应用固件](https://github.com/HJZ0810/iot-practice-project-1-backup/releases/download/v1.6.64-g2-offline/g2_offline.bin) 下载到手机。停车后打开 Update 链接或点击底部「升级」，选择新版本的 `g2_offline.bin`，核对板号和版本后确认。禁止上传首次安装镜像。升级期间保持供电和网络，浏览器将核对重启后的板号、版本、ELF 摘要和自检状态。相同镜像会被跳过。更换热点或重启后地址可能改变，可重新查看串口。

| 首次 USB 安装 | 后续手机升级 |
|---|---|
| `G2-S3-first-install-0x0.bin` | `g2_offline.bin` |
| 从 0x0 写入，覆盖 NVS | 写入备用应用分区，保留参数与控制码 |

本版使用直接 HTTP，控制码随串口链接分发。实训热点密码公开，不要复用于私人网络。只在可信热点内操作，勿把带控制码的完整链接、二维码或串口截图公开。每块板首次连接时独立生成随机控制码并保存在 NVS，车端检查板号与控制码。手机按站点和板号隔离标记与偏好。同一热点下每台车用自己的链接，切勿把含 NVS 的整片回读副本分发到其他板。若多部手机都知道相同链接，都可以操作该板。

若只有热点提示，检查大小写、频段和热点接入人数。若已打印 IP 但手机无法访问，请检查本地网络权限与热点隔离策略。不同手机同时开相同热点时，板子可能连到信号更好的另一部手机，建议在同一场地统一用一个热点，或重新编译修改 `main/setup_web.c` 中的热点配置。断网后控制页不能发出停车指令，保留车板 BOOT 停车，请确保实车可控。

## 板卡与接线

适用目标为双核 ESP32-S3，至少 4 MB Flash，支持 DIO 80 MHz，无需 PSRAM。普通 ESP32、C3、S2 等请勿刷入。沿用 G2 底板接线，开发板型号相同也要确认引脚可用。特别注意部分开发板将 GPIO38 接到板载灯，本工程将它作为电机 B2。板载 RGB 清零使用 GPIO21。

| 模块 | ESP32-S3 GPIO |
|---|---|
| BOOT | 0 |
| 八路灰度 LD / CLK / DATA | 1 / 2 / 4 |
| 左右编码器 EA / EB / EC / ED | 5 / 6 / 7 / 8 |
| 惯导 SDA / SCL | 9 / 10，地址 0x68 |
| 电机 A1 / A2 / B1 / B2 | 11 / 12 / 13 / 38 |
| 红外 UART1 TX / RX | 17 / 18，9600 8N1 |
| 转向舵机 / 云台 | 41 / 42 |

## 运行与构建

保留任务一无图循迹、任务二空白图标靶、第一与第三弯独立计距、70–89 速自动补偿、四项计时、手动控制和参数回读。移除公网配对、云控、服务器赛道库和云端历史。手机浏览器清除站点数据或更换车板 IP 后可能需要重标靶位。

Windows 推荐 ESP-IDF 6.1.1 PowerShell，在当前目录运行下列命令。构建脚本在英文路径暂存工程并生成两种镜像，不会访问串口。也可在英文路径运行 `idf.py set-target esp32s3` 和 `idf.py build`。页面源文件在 `web/dashboard.html`，CMake 自动压缩嵌入。

```powershell
./tools/build.ps1 -StagePath C:\g2-build
python tests/ota.py
python tests/browser.py ./screens
```

主机测试分别依赖 GCC、Python Playwright 与 Chromium。详见 [本次验证记录](docs/verification.md) 和 [文件校验值](firmware/SHA256SUMS.txt)。
