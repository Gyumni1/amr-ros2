import serial, time

PORT = '/dev/ttyUSB0'
STOP  = bytes([0xA5, 0x65])   # 스캔 정지
INFO  = bytes([0xA5, 0x90])   # 장치 정보 요청
START = bytes([0xA5, 0x60])   # 스캔 시작

for baud in [115200, 128000, 153600, 230400, 460800, 512000]:
    s = serial.Serial(PORT, baud, timeout=0.5)
    time.sleep(0.3)
    s.write(STOP); time.sleep(0.2); s.reset_input_buffer()

    s.write(INFO); time.sleep(0.5)
    info = s.read(64)

    s.write(START)
    start = time.time(); total = 0; head = b''
    while time.time() - start < 2:
        d = s.read(1024); total += len(d)
        if len(head) < 24: head += d
    s.write(STOP); time.sleep(0.2)
    s.close()

    print(f"{baud:>7} | 정보 응답 {len(info):>3} bytes: {info[:20].hex(' ')}")
    print(f"        | 스캔 데이터 {total:>6} bytes: {head[:24].hex(' ')}")
