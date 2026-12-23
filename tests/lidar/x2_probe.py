import serial, time

s = serial.Serial()
s.port = '/dev/ttyUSB0'
s.baudrate = 115200
s.timeout = 0.1

for dtr, rts in [(True, True), (True, False), (False, True), (False, False)]:
    s.dtr = dtr
    s.rts = rts
    s.open()
    print(f"[DTR={dtr}, RTS={rts}] 8초간 읽는 중... 지금 모터 상태를 봐주세요")
    start = time.time(); total = 0; head = b''
    while time.time() - start < 8:
        d = s.read(1024); total += len(d)
        if len(head) < 24: head += d
    s.close()
    print(f"   -> {total} bytes  첫 데이터: {head[:24].hex(' ')}")
    time.sleep(1)
