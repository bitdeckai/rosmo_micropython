# Rosmo MicroPython：Windows 部署指南

适用于按 [Rosmo 装机指南](https://rosmo-robot.github.io/build/) 搭好的 ESP32-S3 小车。**Rosmo 的 `.py` 文件不需要编译**：首次刷入 MicroPython 固件，之后通过 Thonny 上传代码。修改代码后只需重新上传改动的文件，不用重新刷固件。

要改用积木编程和安卓手柄，请看 [MicroBlocks 中文指南](../MicroBlocks/README.md)。

## 1. 连接 ESP32-S3

1. 先关闭电机供电，用支持数据传输的 USB 线连接开发板和电脑。
2. 打开 Windows「设备管理器 → 端口（COM 和 LPT）」，记下开发板的端口号。分不清时，拔插一次 USB，观察哪个端口消失又出现。
3. 打开 [Thonny](https://thonny.org/)，选择「工具 → 选项 → 解释器 → **MicroPython (ESP32)**」。ESP32-S3 也选这一项。选择实际 COM 口，点「确认」。
4. 在 Thonny 底部 Shell 输入 `import network`。如果无报错并回到 `>>>`，直接跳到第 3 节。

## 2. 仅首次需要：刷入 MicroPython 固件

使用项目自带的 ESP32-S3 Octal PSRAM 固件时，可直接按 [本地固件烧录说明](bin/README.md) 操作，完成后跳到第 3 节。

1. 从 [MicroPython ESP32-S3 固件页](https://micropython.org/download/ESP32_GENERIC_S3/) 下载与模块匹配的稳定版 `.bin`，不要选 `.app-bin` 或 `.uf2`。带 Octal PSRAM 的模块（如 `N8R8` 或 `N16R8`）选 `spiram-oct` 版。
2. 关闭 Thonny 或断开其串口连接。确保电脑已安装 Python 3，在固件下载目录打开 PowerShell。将命令中的 `COM18` 和 `firmware.bin` 换成实际端口号和文件名。

   **`erase-flash` 会清空板上的固件和文件；有需要保留的内容先备份。**

   ```powershell
   py -m pip install esptool
   py -m esptool --chip esp32s3 --port COM18 erase-flash
   py -m esptool --chip esp32s3 --port COM18 write-flash 0x0 ".\firmware.bin"
   ```

3. 如果卡在 `Connecting...`，按住 **BOOT**，短按 **RESET/EN**，再松开 **BOOT**，重新确认 COM 口后重试。
4. 刷写完成后短按 **RESET/EN** 正常启动，再按第 1 节连接 Thonny。

## 独立调试 Crazyflie UART2 v2（无需 Wi-Fi）

1. 断开电机动力电源。飞控 TX2 接 ESP32-S3 GPIO18（RosMo mikroBUS RX），双方共地，3.3 V 逻辑电平。不要将飞控 TX2 接到 USB 调试口。GPIO17 为 UART1 TX，单向调试不需要接线。
2. 在 Thonny「视图 → 文件」中，把 [共享解码器 uart2_protocol.py](../crazyflie_uart_position/crazyflie-firmware/examples/app_uart/micropython/uart2_protocol.py) 上传到设备根目录 `/`。只需这个依赖，不要用示例里的 `main.py` 覆盖网页入口。固件需要支持 `binascii.crc32`。
3. 在 Thonny 停止现有程序，打开本地 [RosMo_UART.py](./RosMo_UART.py)，按 **F5**，在底部 **Shell** 查看结果。每秒汇总一次遥测，GOTO 到达时立即显示。脚本不连接 Wi-Fi、不初始化电机。按 **Ctrl+C** 退出，重启恢复原来的网页服务。
4. 等待飞控启动约 2 秒。稳定后应接近 50 Hz、5100 B/s（无 GOTO 时）。有字节却无遥测时，确认飞控运行 [v2 固件](../crazyflie_uart_position/uart2_protocol.MD)。序号不连续也可能来自飞控重启，并非精确丢包数。

## 3. 配置 Wi-Fi 并上传代码

1. 在电脑上新建本地文件 `secrets.py`，用字符串变量 `WIFI_NAME` 和 `WIFI_PASS` 分别设置 **2.4 GHz Wi-Fi** 名称和密码。该文件不随仓库分发，不要公开或提交。
2. 在 Thonny 选择「视图 → 文件」。左上「此电脑」是本地文件，左下「MicroPython 设备」才是开发板上的文件。
3. 在左上选择项目根目录的所有 `.py` 文件，右键「上传到 /」。不需要上传 `__pycache__`、`images` 或文档，也不要修改板子已有的 `boot.py`。
4. 确认左下能看到 `micropyserver.py`、`secrets.py`、`RosMo_WebServer.py` 等文件。只运行电脑上的入口文件，不会自动把它的依赖传到板上。

## 4. 运行网页遥控

1. 把小车垫稳，确保车轮离地，再接通电机供电。
2. 在 Thonny 左下双击打开板子上的 [`RosMo_WebServer.py`](RosMo_WebServer.py)，按 **F5**。
3. Shell 打印 `Connected on 192.168.x.x` 后，用同一局域网内的手机或电脑访问 `http://实际IP/`。先低速验证转向和停止，再落地测试。当前网页遥控不使用编码器做闭环调速。
4. 手动运行成功后，如需开机自启，把入口脚本**另存为开发板根目录下的 `main.py`**，然后重启验证。如果之后修改入口脚本，也要更新板上的 `main.py`。

## 5. Lighthouse 地面导航：网页和 Crazyradio

将 [RosMo_Navigation.py](RosMo_Navigation.py)、[RosMo_WebServer.py](RosMo_WebServer.py)、[RosMo_WebInterface.py](RosMo_WebInterface.py)、[micropyserver.py](micropyserver.py) 和 [uart2_protocol.py](uart2_protocol.py) 上传到板子根目录，保留 `main.py` 中的 `import RosMo_WebServer`，重启。不要同时运行独立串口调试脚本。Wi-Fi 在后台连接，无需等待 IP 即可接收 Radio 指令。

首次测试先将 [RosMo_Navigation.py](RosMo_Navigation.py) 中的 `DRIVE_ENABLED` 设为 `False`，GOTO 只预览；**原手动方向按钮仍会驱动电机**。断开动力，先看 Shell 或网页中的 PREVIEW。飞控 +X 朝车左，车头航向为 Yaw − 90°，左转时航向应增大。手推车验证方向、剩余距离和停车。确认后才将开关改为 `True` 并重新上传、重启。先架空测试，再在空地短距离测试，随时可以切断动力。

`Stopped: no progress` 表示驱动模式下连续 5 秒无明显进展。`turning` 表示停车时在转向，航向绝对误差每改善 5° 计一次进展；`forward` 表示停车时在前进，首次进入前进阶段开始计时，之后剩余距离每减少 2 cm 计一次进展。反复切换动作本身不会重置计时。

- 网页：打开 `http://实际IP/`，输入世界坐标 X、Y（米），按 GOTO。STOP 取消目标，手动方向键接管。仅在可信局域网使用。
- Radio：退出 CFclient，从独立的 `bolt_py` 目录运行（替换实际 URI，首次发送前执行 `python -m pip install cflib`）：

```powershell
python .\swarm_goto.py --target radio://0/80/2M/E7E7E7E7E7 2 1 0 0
```

两路新目标替换旧目标，Radio 的 `--relative` 按世界轴增量计算。Radio ACK 只表示已转发，不是到达；发送端退出不会停车。只控制 XY，忽略 Z、最终 Yaw 和 duration，距离小于 5 cm 停车。遥测超时 250 ms、扩展板故障、翻倒/锁定、导航超时 30 s 或驱动时 5 s 无明显进展均取消导航。Wi-Fi 断网会取消网页目标，关闭网页不等于断网。当前没有避障，也无法仅凭 UART 数据持续到达确认 Lighthouse 基站仍可见。

## 6. Bitdeck Car Swarm Studio 集群模式

使用独立的 [RosMo_Swarm.py](RosMo_Swarm.py) 替代网页服务，不要同时运行。同步上传 [uart2_protocol.py](uart2_protocol.py) 和 [rosmo_radio.py](rosmo_radio.py)。按 MAC 识别时车端编号可相同；各 Bolt 的 Radio 地址必须不同。纯 Radio 另需 GPIO17 TX 接 Bolt RX2。先在断开电机动力、`drive=false` 的只读模式下验证通信。详见[上位机操作](../rosmo_swarm/README.md)、[UDP 与 Radio 协议](doc/swarm.txt)和[四轮接线与标定](doc/wheels.txt)。旧版引脚与 v0.9 图纸不同，必须逐车核实。

## 常见问题

| 现象 | 处理方法 |
| --- | --- |
| `No module named 'network'`，右下角显示「本地 Python3」 | 切换到 **MicroPython (ESP32)** 和实际 COM 口。`network` 由板上的固件提供，不需要 `pip` 安装。 |
| `no module named 'micropyserver'`，左下只有 `boot.py` | 把项目的 `.py` 文件上传到板子根目录，再运行。`micropyserver.py` 已包含在项目中。 |
| 自启时在 `micropyserver.py` 报 `'NoneType' object has no attribute 'close'` | 将修正后的 `micropyserver.py` 重新上传并覆盖板上的旧文件。用板子的 RESET 按钮重启（不要按 F5）；如果还有异常，查看新的完整报错。 |
| Thonny 找不到 COM 口或提示端口被占用 | 检查 USB 数据线和设备管理器；关掉正在占用同一串口的工具，再重连。 |
| 一直显示 `Waiting for Wi-Fi` | 检查 2.4 GHz Wi-Fi 名称和密码。改完记得重新上传 `secrets.py`，再重启运行。 |
| 打印了 IP，但网页打不开 | 确认浏览器使用 `http://`，手机或电脑与小车在同一局域网，访客网络没有隔离设备。不要把控制端口映射到公网。 |
