#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Имитатор платы гироскутера (для тестирования скрипта управления БЕЗ железа).

Слушает TCP-порт, парсит командные кадры (8 байт) от скрипта, проверяет
checksum, имитирует работу колёс и в ответ шлёт feedback-кадры (18 байт)
так же, как это делает плата (Src/main.c коммита 4f141cb):
  - speedL/speedR плавно стремятся к командам (имитация разгона), об/мин
  - batVoltage - фиксированное значение, например 3900 (39.00 В)
  - boardTemp - фиксированное значение, например 335 (33.5 °C)
  - cmdLed - 0
Формат кадров повторяет hoverserial.ino / main.c (little-endian).

Использование:
  python3 board_simulator.py [--port 8881] [--bat 3900] [--log recv.log]
Пример теста (2 терминала):
  терминал 1: python3 board_simulator.py --port 8881
  терминал 2: python3 hoverboard_ctl.py --host 127.0.0.1 --port 8881 --mode 2
"""

import argparse
import socket
import struct
import sys
import threading
import time

START_FRAME = 0xABCD
CMD_FMT = "<HhhH"
FB_FMT = "<HhhhhhhHH"
TIMER = 0.02          # период feedback, с (плата шлёт ~каждые 10 мс)
BAT_VOLTAGE = 3900    # 39.00 В
BOARD_TEMP = 335      # 33.5 °C


def clamp(v, lo, hi):
    return max(lo, min(hi, int(v)))


class BoardSim:
    def __init__(self, bat=BAT_VOLTAGE, temp=BOARD_TEMP, log=None):
        self.bat = bat
        self.temp = temp
        self.logfile = open(log, "a") if log else None
        self.cmdL = 0          # команда левого колеса (TANK: steer-поле)
        self.cmdR = 0          # команда правого колеса (TANK: speed-поле)
        self.speedL = 0
        self.speedR = 0

    def log(self, msg):
        print(msg)
        if self.logfile:
            self.logfile.write(msg + "\n")
            self.logfile.flush()

    def handle(self, conn, addr):
        self.log("Sim: подключился клиент %s" % (addr,))
        buf = b""
        stop = threading.Event()

        def sender():
            while not stop.is_set():
                # имитация разгона: скорость стремится к команде
                self.speedL = clamp(self.speedL + (1 if self.cmdL > self.speedL else -1 if self.cmdL < self.speedL else 0), -1000, 1000)
                self.speedR = clamp(self.speedR + (1 if self.cmdR > self.speedR else -1 if self.cmdR < self.speedR else 0), -1000, 1000)
                start = START_FRAME
                checksum = (start ^ (self.cmdL & 0xFFFF) ^ (self.cmdR & 0xFFFF)
                            ^ (self.speedR & 0xFFFF) ^ (self.speedL & 0xFFFF)
                            ^ (self.bat & 0xFFFF) ^ (self.temp & 0xFFFF) ^ 0) & 0xFFFF
                fb = struct.pack(FB_FMT, start, self.cmdL, self.cmdR, self.speedR,
                                 self.speedL, self.bat, self.temp, 0, checksum)
                try:
                    conn.sendall(fb)
                except OSError:
                    return
                time.sleep(TIMER)

        t = threading.Thread(target=sender, daemon=True)
        t.start()
        try:
            while True:
                data = conn.recv(4096)
                if not data:
                    break
                buf += data
                while len(buf) >= 8:
                    # синхронизация по 0xCD 0xAB
                    i = buf.find(b"\xcd\xab")
                    if i == -1:
                        buf = buf[-1:]
                        break
                    if len(buf) - i < 8:
                        buf = buf[i:]
                        break
                    frame = buf[i:i + 8]
                    buf = buf[i + 8:]
                    start, steer, speed, csum = struct.unpack(CMD_FMT, frame)
                    if start != START_FRAME:
                        self.log("Sim: неверный start 0x%04X, пропуск кадра" % start)
                        continue
                    expected = (START_FRAME ^ (steer & 0xFFFF) ^ (speed & 0xFFFF)) & 0xFFFF
                    if expected != csum:
                        self.log("Sim: ОШИБКА checksum (получен 0x%04X, ожидался 0x%04X)" % (csum, expected))
                        continue
                    # TANK_STEERING: steer-поле -> левое колесо, speed-поле -> правое
                    self.cmdL, self.cmdR = steer, speed
                    self.log("Sim: cmd: steer(left)=%4d  speed(right)=%4d  checksum OK" % (steer, speed))
        except OSError:
            pass
        finally:
            stop.set()
            self.log("Sim: клиент %s отключился" % (addr,))
            conn.close()

    def run(self, port):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", port))
        srv.listen(5)
        self.log("Sim: имитатор запущен на 127.0.0.1:%d (bat=%.2f В)" % (port, self.bat / 100.0))
        while True:
            conn, addr = srv.accept()
            threading.Thread(target=self.handle, args=(conn, addr), daemon=True).start()


def main():
    ap = argparse.ArgumentParser(description="Имитатор платы гироскутера")
    ap.add_argument("--port", type=int, default=8881)
    ap.add_argument("--bat", type=int, default=BAT_VOLTAGE, help="напряжение в сотых вольта")
    ap.add_argument("--temp", type=int, default=BOARD_TEMP, help="температура в десятых °C")
    ap.add_argument("--log", default=None, help="файл лога")
    args = ap.parse_args()
    BoardSim(args.bat, args.temp, args.log).run(args.port)


if __name__ == "__main__":
    main()
