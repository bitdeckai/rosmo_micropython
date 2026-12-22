# ESP32-S3 烧录 MicroPython v1.29.0（Windows）

本目录的 [ESP32_GENERIC_S3-SPIRAM_OCT-20260824-v1.29.0.bin](ESP32_GENERIC_S3-SPIRAM_OCT-20260824-v1.29.0.bin) 是完整固件，适用于带 **Octal PSRAM** 的 ESP32-S3（如 N8R8、N16R8），从地址 **`0x0`** 写入。

## 1. 准备

关闭电机供电，用 USB 数据线连接开发板。关闭 Thonny 和其他占用串口的程序。在 Windows「设备管理器 → 端口（COM 和 LPT）」中确认端口号。

在本 `bin` 目录打开 PowerShell，确保已安装 Python 3，将 `COM18` 改为实际端口：

```powershell
python -m pip install --upgrade "esptool>=5,<6"
$port = "COM18"
```

## 2. 擦除并写入（二选一）

**擦除会删除板上的原固件、脚本和配置，请先备份。** 如果只是更新 Rosmo 的 Python 脚本，不需要擦除或烧录。

### 方法 A：双击脚本（推荐）

安装好 esptool 后，双击 [flash.bat](flash.bat)，无需设置 `$port`。请将 [flash.py](flash.py)、批处理和固件放在同一目录。

1. 脚本根据 USB 厂商识别候选串口。只有一个候选时自动选中；有多个或未匹配时，从列表中输入完整端口号（如 `COM19`）。
2. USB 厂商不能唯一确定开发板型号。核对端口和固件，确认无误后输入 `Y` 并回车，脚本会在一次连接中完成擦除和写入。直接回车取消。
3. 看到 `Flash complete` 后转到第 3 节。

### 方法 B：手动执行命令

```powershell
python -m esptool --chip esp32s3 --port $port erase-flash
```

确认擦除成功后，在同一个 PowerShell 窗口执行：

```powershell
python -m esptool --chip esp32s3 --port $port --baud 460800 write-flash 0x0 ".\ESP32_GENERIC_S3-SPIRAM_OCT-20260824-v1.29.0.bin"
```

- 卡在 `Connecting...`：按住 **BOOT**，短按 **RESET/EN**，再松开 **BOOT**。重新确认端口，如有变化则更新 `$port`，再重试失败的命令。
- 写入中断：将 `460800` 降为 `115200`，重新执行写入命令。

## 3. 验证

写入校验通过后，松开 **BOOT**，短按 **RESET/EN**。在 Thonny 中选择 **MicroPython (ESP32)** 和重启后的 COM 口，在 Shell 执行：

```python
import os
print(os.uname())
```

确认输出包含 `1.29.0` 和 `ESP32S3`（或 `ESP32-S3`）。固件不包含 Rosmo 脚本，接下来按 [中文部署指南第 3 节](../README.zh-CN.md#3-配置-wi-fi-并上传代码) 上传代码。
