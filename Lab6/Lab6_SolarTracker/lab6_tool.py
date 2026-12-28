#!/usr/bin/env python3
"""LAB 6 - cong cu may tinh <-> ESP32 qua Serial (can: pip install pyserial)

  python lab6_tool.py ports                      liet ke cong COM
  python lab6_tool.py log  --port COM5           thu thap du lieu (~12 phut) -> CSV
  python lab6_tool.py send --port COM5           nap model_params.json xuong ESP32 + tu kiem tra
  python lab6_tool.py all  --port COM5           nap + kiem tra + 3 thi nghiem vong kin (~11 phut)
  python lab6_tool.py status --port COM5         xem mo hinh dang luu trong ESP32
"""
import argparse, datetime, json, os, random, sys, time
import serial
from serial.tools import list_ports

BAUD = 115200
T0 = time.time()

def checksum(body: str) -> int:
    cs = 0
    for ch in body.encode("ascii"):
        cs ^= ch
    return cs

class Link:
    def __init__(self, port, transcript):
        self.fh = open(transcript, "a", encoding="utf-8")
        try:
            self.s = serial.Serial(port, BAUD, timeout=0.2)
        except serial.SerialException as e:
            sys.exit(f"Khong mo duoc cong {port}: {e}\nHay DONG Serial Monitor/Arduino IDE dang giu cong, va kiem tra lai ten cong bang lenh: ports")
        self.buf = b""
        self.note(f"=== {datetime.datetime.now():%Y-%m-%d %H:%M:%S} mo cong {port} ===")
        time.sleep(2.5)                      # mo cong co the lam ESP32 tu reset
        self.s.reset_input_buffer()
        for _ in range(4):
            self.send("STOP")
            if self.wait(("ACK,STOP",), 2):
                break
        else:
            sys.exit("Khong thay ESP32 tra loi. Kiem tra: da nap firmware Lab6, dung cong COM, da DONG Serial Monitor.")

    def note(self, t):
        self.fh.write(t + "\n"); self.fh.flush()

    def line(self):
        chunk = self.s.read(self.s.in_waiting or 1)
        self.buf += chunk
        if b"\n" not in self.buf:
            return None
        l, self.buf = self.buf.split(b"\n", 1)
        return l.decode("ascii", "replace").strip()

    def send(self, t, quiet=False):
        self.note("PC -> ESP32: " + t)
        if not quiet: print("PC -> ESP32:", t if len(t) < 110 else t[:107] + "...")
        self.s.write((t + "\n").encode("ascii"))

    def wait(self, prefixes, timeout, quiet=False):
        end = time.time() + timeout
        while time.time() < end:
            l = self.line()
            if not l or l.startswith("DATA,"): continue
            self.note("ESP32 -> PC: " + l)
            if not quiet: print("ESP32 -> PC:", l)
            if l.startswith(prefixes): return l
        return None

def capture(link, cmd, out, idle_timeout=10):
    """Gui lenh, ghi moi dong DATA vao CSV cho toi khi nhan END."""
    link.send(cmd)
    r = link.wait(("ACK," + cmd, "NACK"), 5)
    if not r or r.startswith("NACK"): sys.exit(f"ESP32 tu choi lenh {cmd}: {r}")
    n = bad = 0; ncol = None; src = "?"; last = time.time(); t0 = time.time()
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        while True:
            l = link.line()
            if l is None:
                if time.time() - last > idle_timeout: sys.exit("Mat ket noi: qua lau khong co du lieu. File dang do: " + out)
                continue
            last = time.time()
            if l.startswith("INFO,source="): src = l.split("=", 1)[1]
            elif l.startswith("HEADER,"):
                h = l[7:]; ncol = h.count(",") + 1
                f.write(f"# source={src}; cmd={cmd}; logged_at={datetime.datetime.now():%Y-%m-%d %H:%M:%S}; board=ESP32 DevKit V1\n{h}\n")
            elif l.startswith("DATA,"):
                row = l[5:]
                if ncol and row.count(",") + 1 == ncol:
                    f.write(row + "\n"); n += 1
                    if n % 50 == 0:
                        v = row.split(",")
                        print(f"\r  {n} dong | t={int(v[0])/1000:6.1f}s | canh {v[12]} | ADC {v[1:5]} | pan {v[7]} tilt {v[8]}   ", end="", flush=True)
                else: bad += 1
            elif l.startswith("END,"):
                link.note("ESP32 -> PC: " + l); break
    print(f"\n  Xong: {n} dong hop le, {bad} dong hong, {time.time()-t0:.0f} s -> {out}")
    link.note(f"--- {cmd}: {n} dong hop le, {bad} dong hong -> {out}")

def predict(c, eP, eT, s):
    return (c[0]+c[1]*eP+c[2]*eT+c[3]*eP**3+c[4]*eP*s+c[5]*s,
            c[6]+c[7]*eP+c[8]*eT+c[9]*eT**3+c[10]*eT*s+c[11]*s)

def send_model(link, c, tag, tests=20):
    if len(c) != 12: sys.exit("model_params.json phai co dung 12 he so")
    body = "MODEL," + ",".join(f"{x:.6g}" for x in c)
    cs = checksum(body)
    print(f"\n[1] Thu goi tin hong (checksum sai) - ESP32 phai tu choi:")
    link.send(f"${body}*{cs ^ 0x01:02X}")
    r = link.wait(("ACK,MODEL", "NACK"), 5)
    if not r or not r.startswith("NACK,CHECKSUM"): sys.exit("LOI: ESP32 khong phat hien goi tin hong")
    print(f"[2] Nap mo hinh '{tag}':")
    t = time.time(); link.send(f"${body}*{cs:02X}")
    r = link.wait(("ACK,MODEL", "NACK"), 5)
    if not r or not r.startswith("ACK"): sys.exit("LOI: nap mo hinh that bai")
    ms = (time.time() - t) * 1000
    print(f"[3] So sanh suy luan ESP32 voi Python tren {tests} mau:")
    sent = [float(f"{x:.6g}") for x in c]
    rnd = random.Random(8); worst = 0
    for _ in range(tests):
        x = [round(rnd.uniform(-.35, .35), 4), round(rnd.uniform(-.35, .35), 4), round(rnd.uniform(.4, .95), 4)]
        link.send("PRED,%.4f,%.4f,%.4f" % tuple(x), quiet=True)
        r = link.wait(("PRED,", "NACK"), 3, quiet=True)
        if not r or r.startswith("NACK"): sys.exit(f"LOI suy luan: {r}")
        got = [float(v) for v in r.split(",")[1:3]]
        worst = max(worst, *(abs(a - b) for a, b in zip(got, predict(sent, *x))))
    ok = worst < 0.01
    msg = f"KET QUA {tag}: ACK sau {ms:.0f} ms | sai khac lon nhat ESP32-Python = {worst:.5f} us | {'DAT' if ok else 'KHONG DAT'}"
    print("  " + msg); link.note(msg)
    if not ok: sys.exit(1)

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["ports", "log", "send", "all", "status"])
    ap.add_argument("--port"); ap.add_argument("--params", default="model_params.json"); ap.add_argument("--out", default="results")
    a = ap.parse_args()
    ports = [p for p in list_ports.comports()]
    if a.cmd == "ports" or not a.port:
        for p in ports: print(p.device, "-", p.description)
        if not ports: print("Khong thay cong COM nao (kiem tra cap USB co day data, driver CP210x/CH340).")
        if a.cmd != "ports": sys.exit("Hay them --port <ten cong>")
        return
    os.makedirs(a.out, exist_ok=True)
    P = None
    if a.cmd in ("send", "all"):
        if not os.path.exists(a.params): sys.exit(f"Khong thay {a.params}: tai tu Colab ve va dat cung thu muc.")
        P = json.load(open(a.params, encoding="utf-8"))
    path = lambda n: os.path.join(a.out, n)
    link = Link(a.port, path("serial_transcript.txt"))
    if a.cmd == "log": capture(link, "DAQ", path("solar_tracker_daq.csv"))
    elif a.cmd == "status":
        link.send("STATUS"); link.wait(("COEF", "STATUS,model=NONE"), 3)
    elif a.cmd == "send": send_model(link, P["coef"], "ML")
    elif a.cmd == "all":
        print("\n===== Thi nghiem 1/3: PID goc ====="); capture(link, "EXP,PID", path("exp_pid.csv"))
        print("\n===== Thi nghiem 2/3: hoi quy 1 bien (doi chung) ====="); send_model(link, P["coef_simple"], "SIMPLE"); capture(link, "EXP,ML", path("exp_simple.csv"))
        print("\n===== Thi nghiem 3/3: mo hinh day du ====="); send_model(link, P["coef"], "ML"); capture(link, "EXP,ML", path("exp_ml.csv"))
        print("\nHOAN TAT. Mo hinh day du dang nam trong NVS cua ESP32. Cac file trong thu muc:", a.out)

if __name__ == "__main__":
    main()
