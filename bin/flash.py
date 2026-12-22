import subprocess
import sys
from pathlib import Path

try:
    import esptool
    from serial.tools.list_ports import comports
except ImportError as exc:
    sys.exit(f'{exc}\nRun: python -m pip install --upgrade "esptool>=5,<6"')

FIRMWARE = Path(__file__).with_name("ESP32_GENERIC_S3-SPIRAM_OCT-20260824-v1.29.0.bin")
USB_VENDORS = {0x303A, 0x10C4, 0x1A86, 0x0403}  # Espressif, Silicon Labs, WCH, FTDI


def select_port():
    ports = {p.device.upper(): p for p in comports()}
    if not ports:
        sys.exit("No serial ports found. Check the USB cable.")
    for name, port in ports.items():
        print(f"{name}: {port.description}")
    candidates = [name for name, p in ports.items() if p.vid in USB_VENDORS]
    if len(candidates) == 1:
        print(f"Detected USB candidate: {candidates[0]}")
        return candidates[0]
    name = input("Enter the ESP32-S3 port (e.g. COM19): ").strip().upper()
    if name not in ports:
        sys.exit("Invalid port. Select a listed port.")
    return name


def main():
    if not esptool.__version__.startswith("5."):
        sys.exit('Run: python -m pip install --upgrade "esptool>=5,<6"')
    if not FIRMWARE.is_file():
        sys.exit(f"Firmware not found: {FIRMWARE}")
    port = select_port()
    print(f"Firmware: {FIRMWARE.name}")
    if input(f"Erase ALL data on {port} and flash ESP32-S3 Octal PSRAM? [y/N] ").strip().lower() != "y":
        sys.exit("Cancelled.")
    result = subprocess.run([
        sys.executable, "-m", "esptool", "--chip", "esp32s3", "--port", port,
        "--baud", "460800", "write-flash", "--erase-all", "0x0", str(FIRMWARE),
    ])
    if result.returncode:
        sys.exit("Flash failed. Check the port and USB cable, then retry in BOOT mode.")
    print("Flash complete. Release BOOT and press RESET.")


if __name__ == "__main__":
    main()
