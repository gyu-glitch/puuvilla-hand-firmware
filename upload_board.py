# -*- coding: utf-8 -*-
"""푸빌라 손 보드(ESP32-S3 DevKitC-1)에 bin 폴더의 펌웨어를 올리고, 켜진 뒤 설정 줄을 보여 줌.

- 보드의 USB 포트(네이티브 USB, Espressif 303A)를 자동으로 찾음. 통신선 변환기(CH343)는 건너뜀
- 저장 영역(nvs, 0x9000)은 건드리지 않음 -> 저장된 리더 출력 27 dBm 이 그대로 남음
- 올린 뒤 10초 동안 보드가 알려 주는 출력·칸·밝기 줄을 보여 줌
사용: python upload_board.py [COM포트]
"""
import subprocess
import sys
import time
from pathlib import Path

import serial
import serial.tools.list_ports

HERE = Path(__file__).resolve().parent
# --rc522 : RC522(NFC) 리더 판(bin_rc522). 없으면 M7E 판(bin)
RC522 = "--rc522" in sys.argv
if RC522:
    sys.argv.remove("--rc522")
BIN = HERE / ("bin_rc522" if RC522 else "bin")
APP = "hand_rc522.ino" if RC522 else "hand_bench_test.ino"
PARTS = [("0x0", APP + ".bootloader.bin"), ("0x8000", APP + ".partitions.bin"),
         ("0xe000", "boot_app0.bin"), ("0x10000", APP + ".bin")]


def find_port():
    cands = [p for p in serial.tools.list_ports.comports() if p.vid == 0x303A]
    if len(cands) == 1:
        return cands[0].device
    print("보드 USB 포트를 하나로 못 찾음. 지금 보이는 포트:")
    for p in serial.tools.list_ports.comports():
        print(f"  {p.device}  {p.description}  VID={p.vid and hex(p.vid)}")
    if not cands:
        print("-> 보드의 USB-C 중 'USB' 쪽(네이티브)을 이 PC 에 꽂았는지 확인. 브리지·시리얼 모니터는 끄기")
    else:
        print("-> 포트를 직접 주세요: 보드에_올리기.bat COM25")
    return None


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    if not port:
        return 1
    for _, f in PARTS:
        if not (BIN / f).exists():
            print("파일 없음:", BIN / f)
            return 1
    cmd = [sys.executable, "-m", "esptool", "--chip", "esp32s3", "--port", port, "--baud", "921600",
           "--before", "default_reset", "--after", "hard_reset", "write_flash",
           "--flash_mode", "dio", "--flash_freq", "80m", "--flash_size", "4MB"]
    for addr, f in PARTS:
        cmd += [addr, str(BIN / f)]
    print("올리는 포트:", port)
    if subprocess.call(cmd) != 0:
        print("[실패] 올리기 실패. 보드의 BOOT 버튼을 누른 채 RST 를 한 번 눌렀다 떼고 다시 실행해 보세요.")
        return 1

    print("\n올리기 끝. 보드가 다시 켜지는 것을 기다리는 중...")
    deadline = time.time() + 15
    s = None
    while time.time() < deadline and s is None:
        try:
            s = serial.Serial(port, 115200, timeout=0.3)
        except Exception:
            time.sleep(0.5)
    if s is None:
        print("보드 포트를 다시 못 엶. 올리기는 끝났으니 브리지로 확인하세요.")
        return 0
    time.sleep(0.5)
    s.write(b"h\n")
    end = time.time() + 10
    seen_power = None
    while time.time() < end:
        line = s.readline().decode("utf-8", "replace").strip()
        if not line:
            continue
        if RC522:
            if line.startswith("# RC522") or line.startswith("TAG_") or "지금" in line or "LED RMT" in line or "ERROR" in line:
                print("  보드:", line)
            continue
        if line.startswith("# POWER") or "지금" in line or "LED RMT" in line or "TEMPER" in line:
            print("  보드:", line)
        if line.startswith("# POWER BOOT") or line.startswith("# POWER STATE"):
            seen_power = line
    s.close()
    if RC522:
        print("\n위 'RC522 VERSION' 줄 확인: 0x91·0x92 = 정품, 0x82 = 11/3 에 잘 안 읽힌 종류, 응답 없음 = 3.3V·GND·SPI 선")
        print("태그를 대면 TAG_ON 줄이 떠야 함 (10초 안에 대 보면 위에 찍힘)")
        return 0
    ok27 = seen_power and (("power=27.00" in seen_power and "saved=yes" in seen_power)
                           or ("current=27.00" in seen_power and "saved=27.00" in seen_power))
    if ok27:
        print("\n확인: 리더 출력 27 dBm 저장된 값 그대로")
    elif seen_power:
        print("\n[주의] 리더 출력이 27 dBm 이 아님. 브리지 끄고 이 포트로 'p27' 을 보내 다시 저장해야 함")
    else:
        print("\n(켜질 때 줄을 놓침. 위 '지금:' 줄의 칸·밝기를 확인)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
