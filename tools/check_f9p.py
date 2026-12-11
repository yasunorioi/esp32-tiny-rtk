#!/usr/bin/env python3
"""F9Pの衛星捕捉・アンテナ状態を20秒監視する簡易チェッカ。
使い方: python3 tools/check_f9p.py [port]   (既定 /dev/ttyACM0, 38400bps)
"""
import serial, sys, time

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"


def ubx(c, m, p=b""):
    b = bytes([c, m]) + len(p).to_bytes(2, "little") + p
    a = x = 0
    for z in b:
        a = (a + z) & 0xFF
        x = (x + a) & 0xFF
    return b"\xb5\x62" + b + bytes([a, x])


def find(buf, c, m):
    i = buf.find(b"\xb5\x62" + bytes([c, m]))
    if i < 0:
        return None
    ln = int.from_bytes(buf[i + 4:i + 6], "little")
    return buf[i + 6:i + 6 + ln]


def main():
    s = serial.Serial(PORT, 38400, timeout=0.3)
    t0 = time.time()
    best = 0
    while time.time() - t0 < 20:
        s.reset_input_buffer()
        s.write(ubx(0x0A, 0x38))   # MON-RF
        s.write(ubx(0x01, 0x35))   # NAV-SAT
        time.sleep(0.9)
        buf = b""
        tt = time.time()
        while time.time() - tt < 1.6:
            buf += s.read(4096)
        el = int(time.time() - t0)
        rf = find(buf, 0x0A, 0x38)
        sat = find(buf, 0x01, 0x35)
        line = f"[t+{el:2d}s] "
        if rf:
            parts = []
            for k in range(rf[1]):
                o = 4 + 24 * k
                ast = {0: "init", 1: "?", 2: "OK", 3: "SHORT", 4: "OPEN"}.get(rf[o + 2], rf[o + 2])
                noise = int.from_bytes(rf[o + 12:o + 14], "little")
                agc = int.from_bytes(rf[o + 14:o + 16], "little")
                parts.append(f"blk{k}:ant={ast} noise={noise} agc={agc}")
            line += " | ".join(parts)
        if sat:
            n = sat[5]
            cn0 = sorted([sat[8 + 12 * k + 2] for k in range(n) if sat[8 + 12 * k + 2] > 0], reverse=True)
            best = max(best, len(cn0))
            line += f"\n         NAV-SAT numSV={n} tracked(CN0>0)={len(cn0)} topCN0={cn0[:12]}"
        print(line, flush=True)
        time.sleep(1.5)
    nmea = s.read(2048).decode("latin1", "ignore")
    s.close()
    gga = [l for l in nmea.splitlines() if "GGA" in l]
    print("\nlatest GGA:", gga[-1] if gga else "(none)")
    print(f"=== 20秒間の最大追尾衛星数: {best} ===")
    if best > 0:
        print(">> 衛星を捕捉！直結でOK = スプリッタ/給電経路が原因だった可能性大")
    else:
        print(">> まだ0衛星。空が見えていない or アンテナ/同軸不良の線")


if __name__ == "__main__":
    main()
