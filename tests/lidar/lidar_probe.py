import serial, time

PORT = '/dev/ttyUSB0'
for baud in [115200, 128000, 150000, 153600, 230400]:
    s = serial.Serial(PORT, baud, timeout=0.1)
    time.sleep(0.3)
    s.reset_input_buffer()
    start = time.time()
    total = 0
    head = b''
    while time.time() - start < 2:
        data = s.read(1024)
        total += len(data)
        if len(head) < 32:
            head += data
    s.close()
    print(f"{baud:>7}: {total:>6} bytes  첫 데이터: {head[:32].hex(' ')}")
