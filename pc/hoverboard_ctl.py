#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Управление гироскутером (STM32F103 + hoverboard-firmware-hack-FOC, VARIANT_USART,
TANK_STEERING) через прозрачный мост ESP32 (Wi-Fi AP -> TCP :8881 -> UART 115200 8N1).

Схема:  ПК (TCP) --> ESP32 (UART) --> плата (USART3, PB10/PB11) --> 2 мотора
        ПК <-- (TCP) <-- (UART)     <-- плата (feedback, каждые ~10 мс)

Протокол (совпадает с Arduino/hoverserial/hoverserial.ino коммита 4f141cb):
  Команда (8 байт, little-endian):
    uint16 start = 0xABCD
    int16  steer   // поле "steer" кадра => ЛЕВОЕ колесо при TANK_STEERING (cmdL = steer)
    int16  speed   // поле "speed" кадра => ПРАВОЕ колесо при TANK_STEERING (cmdR = speed)
    uint16 checksum = start ^ steer ^ speed   (все поля как uint16)

  Feedback (18 байт, little-endian, из Src/main.c, TANK-режим выключенного микшера):
    uint16 start = 0xABCD
    int16  cmd1, cmd2            (input1/input2 cmd, диапазон -1000..1000)
    int16  speedR_meas, speedL_meas  (об/мин моторов)
    int16  batVoltage            (напряжение*100, напр. 3900 = 39.00 В)
    int16  boardTemp             (температура*10, напр. 358 = 35.8 °C)
    uint16 cmdLed
    uint16 checksum = XOR(start, cmd1, ..., cmdLed)  (все поля как uint16)

При TANK_STEERING (конфиг платы): cmdL = steer, cmdR = speed, микшер отключён,
поэтому поля кадра напрямую управляют колёсами (левое = steer, правое = speed).
Режим "газ+руль" (--drive car) микшируется уже на ПК по той же формуле, что
mixerFcn платы (Src/util.c): cmdL = speed + steer, cmdR = speed - steer.

Запуск (примеры):
  ./hoverboard_ctl.py --mode 1                      # только связь (нулевые команды + вывод feedback)
  ./hoverboard_ctl.py --mode 2                      # тест колёс (левое/правое/оба)
  ./hoverboard_ctl.py --mode 3 --drive tank         # клавиатура: W/S левое, I/K правое
  ./hoverboard_ctl.py --mode 3 --drive car          # клавиатура: W/S газ, A/D руль (микширует на ПК)
  ./hoverboard_ctl.py --host 192.168.4.1 --port 8881 --limit 120 --mode 2
"""

import argparse
import os
import select
import signal
import socket
import struct
import sys
import time

# ----------------------------- НАСТРОЙКИ ПО УМОЛЧАНИЮ -------------------------
DEFAULT_HOST = "192.168.4.1"   # IP точки доступа ESP32 (AP-режим)
DEFAULT_PORT = 8881            # TCP-порт COM1 моста (UART1 -> USART3 платы)
SEND_PERIOD = 0.02             # период отправки команд, с (20 мс)
COMMAND_SIZE = 8
FEEDBACK_SIZE = 18
START_FRAME = 0xABCD
KEY_RAMP_STEP = 40             # шаг изменения скорости по нажатию клавиши (termios-режим)

# Форматы структур (little-endian)
CMD_FMT = "<HhhH"       # start, steer, speed, checksum
FB_FMT = "<HhhhhhhHH"   # start, cmd1, cmd2, speedR_meas, speedL_meas, batVoltage, boardTemp, cmdLed, checksum

# ----------------------------- ПРОТОКОЛ -------------------------
def build_command(steer: int, speed: int) -> bytes:
    """Собирает командный кадр 8 байт."""
    steer_u = steer & 0xFFFF
    speed_u = speed & 0xFFFF
    checksum = (START_FRAME ^ steer_u ^ speed_u) & 0xFFFF
    return struct.pack(CMD_FMT, START_FRAME, steer, speed, checksum)


class FeedbackParser:
    """Потоковый разбор feedback-кадров 18 байт с синхронизацией по 0xCD 0xAB."""

    def __init__(self):
        self.buf = b""

    def feed(self, data: bytes) -> list:
        """Принимает порцию байт, возвращает список распознанных feedback."""

        self.buf += data
        out = []
        while True:
            i = self.buf.find(b"\xcd\xab")  # little-endian 0xABCD
            if i == -1:
                # сохранить последний байт на случай разрыва синхрослова между чтениями
                self.buf = self.buf[-1:]
                return out
            if len(self.buf) - i < FEEDBACK_SIZE:
                self.buf = self.buf[i:]
                return out
            frame = self.buf[i:i + FEEDBACK_SIZE]
            self.buf = self.buf[i + FEEDBACK_SIZE:]
            parsed = self._parse(frame)
            if parsed is not None:
                out.append(parsed)
        return out

    @staticmethod
    def _parse(frame: bytes) -> dict:
        if len(frame) != FEEDBACK_SIZE:
            return None
        (start, cmd1, cmd2, speed_r, speed_l, bat_mv,
         temp_x10, cmd_led, checksum) = struct.unpack(FB_FMT, frame)
        if start != START_FRAME:
            return None
        xor = (start ^ (cmd1 & 0xFFFF) ^ (cmd2 & 0xFFFF) ^ (speed_r & 0xFFFF)
               ^ (speed_l & 0xFFFF) ^ (bat_mv & 0xFFFF) ^ (temp_x10 & 0xFFFF)
               ^ cmd_led) & 0xFFFF
        if xor != checksum:
            return None
        return {
            "cmd1": cmd1,
            "cmd2": cmd2,
            "speedR": speed_r,        # об/мин, мотор правый (как в feedback платы)
            "speedL": speed_l,        # об/мин, мотор левый
            "batVoltage": bat_mv / 100.0,     # В
            "boardTemp": temp_x10 / 10.0,     # °C
            "cmdLed": cmd_led,
        }


# ----------------------------- СОКЕТ -------------------------
class HoverboardLink:
    """TCP-клиент к ESP32-мосту. После connect сокет переводится в
    неблокирующий режим: команды отправляются сразу, feedback вычитывается
    «сколько уже пришло», чтобы цикл управления держал период ~20 мс."""

    def __init__(self, host, port, connect_timeout=2.0):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(connect_timeout)     # таймаут только на connect
        self.sock.connect((host, port))
        self.sock.setblocking(False)              # дальше всё неблокирующее
        self.parser = FeedbackParser()

    def send(self, steer: int, speed: int):
        try:
            self.sock.sendall(build_command(int(steer), int(speed)))
        except (BlockingIOError, socket.timeout, OSError):
            pass    # кадр не ушёл (буфер полон) — следующий цикл повторит

    def send_zero(self):
        self.send(0, 0)

    def recv_feedback(self) -> list:
        """Неблокирующий приём: возвращает кадры, уже лежащие в буфере сокета."""
        frames = []
        while True:
            try:
                data = self.sock.recv(4096)
            except BlockingIOError:
                break                       # данных больше нет — выходим сразу
            except socket.timeout:
                break
            if not data:
                break
            frames += self.parser.feed(data)
        return frames

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass


def clip_wheel(v, limit):
    return max(-limit, min(limit, int(v)))


# ----------------------------- КЛАВИАТУРА -------------------------
class KeyReader:
    """Чтение клавиатуры. Если import pygame удался - использует pygame
    (плавное удержание клавиш), иначе - сырой ввод из терминала (по шагам)."""

    def __init__(self, force=None):
        self.backend = None
        self.fd = None
        self.old = None
        # приоритет — termios (настоящий терминал/pty): pygame требует
        # отдельное окно с фокусом, что в консольном сценарии мешает
        if force != "pygame" and sys.stdin.isatty():
            try:
                import termios
                import tty
                self.fd = sys.stdin.fileno()
                self.old = termios.tcgetattr(self.fd)
                tty.setraw(self.fd)
                self.backend = "termios"
            except Exception:
                self.fd = None
                self.old = None
        if self.backend is None:
            try:
                import pygame  # noqa: F401
                pygame.init()
                self.screen = pygame.display.set_mode((10, 10))
                pygame.display.set_caption("hoverboard_ctl")
                self.backend = "pygame"
            except Exception:
                self.backend = None

    def poll_held(self) -> set:
        """Возвращает множество нажатых клавиш (символы верхнего регистра)."""
        if self.backend == "pygame":
            import pygame
            pressed = set()
            for ev in pygame.event.get():
                pass
            keys = pygame.key.get_pressed()
            mapping = {pygame.K_w: "W", pygame.K_s: "S", pygame.K_a: "A",
                       pygame.K_d: "D", pygame.K_i: "I", pygame.K_k: "K",
                       pygame.K_q: "Q", pygame.K_SPACE: "SPACE", pygame.K_ESCAPE: "Q"}
            for k, name in mapping.items():
                if keys[k]:
                    pressed.add(name)
            return pressed
        if self.backend == "termios":
            # неблокирующее чтение через os.read (sys.stdin буферизуется и
            # ломает select: байты уже в буфере, а селект молчит)
            pressed = set()
            try:
                while True:
                    r, _, _ = select.select([self.fd], [], [], 0)
                    if not r:
                        break
                    chunk = os.read(self.fd, 32)
                    if not chunk:
                        break
                    for ch in chunk:
                        if ch == 3:                     # Ctrl+C в raw-режиме = выход
                            pressed.add("Q")
                            continue
                        u = chr(ch).upper()
                        if u in ("W", "S", "A", "D", "I", "K", "Q") or u == " ":
                            pressed.add("SPACE" if u == " " else u)
            except (OSError, ValueError):
                pass
            return pressed
        return set()

    def is_pressed(self, held: set, name: str) -> bool:
        return name in held

    def restore(self):
        if self.backend == "termios" and self.fd is not None and self.old is not None:
            import termios
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)
        if self.backend == "pygame":
            import pygame
            pygame.quit()


# ----------------------------- РЕЖИМЫ -------------------------
def ramp(held, up_key, down_key, current, limit, step=KEY_RAMP_STEP):
    """pygame: удержание клавиши едет до лимита; termios: шаг на нажатие."""
    if up_key in held and current < limit:
        current += step if current + step <= limit else limit - current
    if down_key in held and current > -limit:
        current -= step if current - step >= -limit else current + limit
    return current


def mode_link(link: HoverboardLink, limit: int):
    """Режим 1: нулевые команды + вывод feedback (вход-выход проверяются без движения)."""
    print("=== Режим 1: только связь (нулевые команды), Ctrl+C для выхода ===")
    print("Критерий успеха: приходят feedback, bat совпадает с мультиметром.")
    while True:
        t0 = time.monotonic()
        link.send_zero()
        for fb in link.recv_feedback():
            print("cmd1=%5d cmd2=%5d speedR=%6d speedL=%6d | bat=%.2f В | temp=%.1f °C | led=0x%04X"
                  % (fb["cmd1"], fb["cmd2"], fb["speedR"], fb["speedL"],
                     fb["batVoltage"], fb["boardTemp"], fb["cmdLed"]))
        dt = time.monotonic() - t0
        if dt < SEND_PERIOD:
            time.sleep(SEND_PERIOD - dt)


def mode_wheels(link: HoverboardLink, wheels_fn, test_speed: int, hold=2.0, pause=1.5):
    """Режим 2: тест колёс - левое, правое, оба (поднимите колёса в воздух!)."""
    print("=== Режим 2: тест колёс (поднимите колёса в воздух!) ===")
    print("Скорость теста: %d" % test_speed)
    plan = [
        ("ЛЕВОЕ вперёд", test_speed, 0),
        ("ПРАВОЕ вперёд", 0, test_speed),
        ("ОБА вперёд", test_speed, test_speed),
        ("СТОП", 0, 0),
    ]
    for name, left_v, right_v in plan:
        print("\n>> %s [left=%d, right=%d]" % (name, left_v, right_v))
        t_end = time.monotonic() + hold
        while time.monotonic() < t_end:
            t0 = time.monotonic()
            sl, sr = wheels_fn(left_v, right_v)
            link.send(sl, sr)
            for fb in link.recv_feedback():
                print("  speedR=%6d speedL=%6d | bat=%.2f В | temp=%.1f °C"
                      % (fb["speedR"], fb["speedL"], fb["batVoltage"], fb["boardTemp"]))
            dt = time.monotonic() - t0
            if dt < SEND_PERIOD:
                time.sleep(SEND_PERIOD - dt)
        # пауза: продолжаем слать нули, чтобы плата не уходила в serial-timeout (не пищала)
        t_end = time.monotonic() + pause
        while time.monotonic() < t_end:
            t0 = time.monotonic()
            sl, sr = wheels_fn(0, 0)
            link.send(sl, sr)
            link.recv_feedback()
            dt = time.monotonic() - t0
            if dt < SEND_PERIOD:
                time.sleep(SEND_PERIOD - dt)
    print("\nТест колёс завершён.")


def mode_keyboard(link: HoverboardLink, wheels_fn, limit: int, drive: str, keymode: str = "raw"):
    """Режим 3: клавиатура. drive='tank': W/S левое, I/K правое.
    drive='car': W/S газ/тормоз, A/D руль (микширование на ПК).
    keymode: raw (посимвольно, сырой режим), line (клавиша+Enter/цифры),
             pygame (удержание клавиш — плавный разгон, окно с фокусом)."""

    print("=== Режим 3: клавиатура (%s), Q/ESC/Ctrl+C - выход ===" % drive)
    print("  W/S - ЛЕВОЕ колесо (вперёд/назад), I/K - ПРАВОЕ" if drive == "tank"
          else "  W/S - газ/тормоз, A/D - руль")
    if keymode == "line":
        print("  Ввод: 'w' + Enter = шаг ±40; '100w' + Enter = сразу 100; 'q' + Enter = выход")
    elif keymode == "raw":
        print("  Ввод посимвольный (сырой режим): жмите W/S/I/K, Q - выход")
    else:
        print("  КЛИКНИТЕ ПО ОКОШКУ pygame и ДЕРЖИТЕ W/S/I/K — плавный разгон, отпустили — тормоз к 0; Q/ESC - выход")

    left, right = 0, 0
    steer, speed = 0, 0
    fb_printed = False

    def show_fb(sl, sr, fb):
        # feedback печатаем ОДИН раз — для подтверждения связи
        nonlocal fb_printed
        if not fb_printed:
            fb_printed = True
            print("Связь ОК: left=%4d right=%4d | speedR=%6d speedL=%6d | bat=%.2f В | temp=%.1f °C"
                  % (sl, sr, fb["speedR"], fb["speedL"], fb["batVoltage"], fb["boardTemp"]), flush=True)

    # ============================ LINE ============================
    if keymode == "line":
        step = KEY_RAMP_STEP
        stdin_fd = sys.stdin.fileno()
        inbuf = ""

        def apply_cmd(line):
            nonlocal left, right, steer
            raw = line.strip()
            if not raw:
                return
            num = ""
            while raw and raw[0].isdigit():
                num += raw[0]
                raw = raw[1:]
            ch = raw[:1].upper()
            val = clip_wheel(int(num), limit) if num else None
            if ch == "W":
                left = val if val is not None else clip_wheel(left + step, limit)
            elif ch == "S":
                left = val if val is not None else clip_wheel(left - step, limit)
            elif ch == "I":
                right = val if val is not None else clip_wheel(right + step, limit)
            elif ch == "K":
                right = val if val is not None else clip_wheel(right - step, limit)
            elif drive == "car":
                if ch == "A":
                    steer = val if val is not None else clip_wheel(steer - step, limit)
                elif ch == "D":
                    steer = val if val is not None else clip_wheel(steer + step, limit)
            if ch:
                print("[%s%s] left=%d right=%d" % (num or "", ch, left, right), flush=True)

        while True:
            r, _, _ = select.select([stdin_fd], [], [], 0)
            if r:
                try:
                    chunk = os.read(stdin_fd, 1024).decode("utf-8", "replace")
                except OSError:
                    break
                inbuf += chunk
                while "\n" in inbuf:
                    line, inbuf = inbuf.split("\n", 1)
                    if line.strip().upper() == "Q":
                        return
                    apply_cmd(line)
            s_left = clip_wheel(speed + steer, limit) if drive == "car" else left
            s_right = clip_wheel(speed - steer, limit) if drive == "car" else right
            sl, sr = wheels_fn(s_left, s_right)
            t0 = time.monotonic()
            link.send(sl, sr)
            for fb in link.recv_feedback():
                show_fb(sl, sr, fb)
            dt = time.monotonic() - t0
            if dt < SEND_PERIOD:
                time.sleep(SEND_PERIOD - dt)
        return

    # ============================ PYGAME (удержание) ============================
    if keymode == "pygame":
        import pygame
        try:
            keys = KeyReader(force="pygame")
        except Exception as e:
            print("ОШИБКА pygame:", e)
            return
        if keys.backend != "pygame":
            print("НЕТ: pygame не установлен (paru -S python-pygame)")
            return
        # сделаем окошко заметным
        keys.screen = pygame.display.set_mode((340, 150))
        pygame.display.set_caption("Hoverboard Control (Q/ESC - выход)")
        font = pygame.font.SysFont(None, 24)
        RATE = 160.0           # разгон, ед/с
        DECAY = 200.0          # торможение к нулю, ед/с

        def approach(cur, target, dt, rate):
            if cur < target:
                return min(target, cur + rate * dt)
            if cur > target:
                return max(target, cur - rate * dt)
            return cur

        last_fb = None
        try:
            while True:
                held = keys.poll_held()
                if "Q" in held:
                    break
                if drive == "tank":
                    if "W" in held or "S" in held:
                        tgt = limit if "W" in held else -limit
                        left = approach(left, tgt, 1.0, RATE * SEND_PERIOD)
                    else:
                        left = approach(left, 0, 1.0, DECAY * SEND_PERIOD)
                    if "I" in held or "K" in held:
                        tgt = limit if "I" in held else -limit
                        right = approach(right, tgt, 1.0, RATE * SEND_PERIOD)
                    else:
                        right = approach(right, 0, 1.0, DECAY * SEND_PERIOD)
                    s_left, s_right = left, right
                else:
                    if "W" in held or "S" in held:
                        speed = approach(speed, limit if "W" in held else -limit, 1.0, RATE * SEND_PERIOD)
                    else:
                        speed = approach(speed, 0, 1.0, DECAY * SEND_PERIOD)
                    if "D" in held or "A" in held:
                        steer = approach(steer, limit if "D" in held else -limit, 1.0, RATE * SEND_PERIOD)
                    else:
                        steer = approach(steer, 0, 1.0, DECAY * SEND_PERIOD)
                    s_left = clip_wheel(speed + steer, limit)
                    s_right = clip_wheel(speed - steer, limit)
                sl, sr = wheels_fn(s_left, s_right)
                t0 = time.monotonic()
                link.send(sl, sr)
                for fb in link.recv_feedback():
                    show_fb(sl, sr, fb)
                    last_fb = fb
                keys.screen.fill((18, 18, 28))
                def draw(txt, y):
                    keys.screen.blit(font.render(txt, True, (240, 240, 240)), (10, y))
                draw("Hoverboard Control  (Q/ESC - выход)", 8)
                draw("LEFT = %3d     RIGHT = %3d" % (s_left, s_right), 38)
                draw("W/S left   I/K right   hold=разгон, release=тормоз", 68)
                bat = last_fb["batVoltage"] if last_fb else 0
                tmp = last_fb["boardTemp"] if last_fb else 0
                draw("bat=%.2f В   temp=%.1f °C" % (bat, tmp), 100)
                pygame.display.flip()
                dt = time.monotonic() - t0
                if dt < SEND_PERIOD:
                    time.sleep(SEND_PERIOD - dt)
        finally:
            keys.restore()
        return

    # ============================ RAW (посимвольно) ============================
    keys = KeyReader()
    print("[клавиатура: бэкенд = %s]" % (keys.backend or "НЕТ (клавиши недоступны)"))
    if keys.backend is None:
        print("ВНИМАНИЕ: клавиатура недоступна (нет pygame и не TTY).")
    try:
        while True:
            held = keys.poll_held()
            if "Q" in held:
                break
            if drive == "tank":
                left = ramp(held, "W", "S", left, limit)
                right = ramp(held, "I", "K", right, limit)
                s_left, s_right = left, right
            else:
                speed = ramp(held, "W", "S", speed, limit)
                steer = ramp(held, "A", "D", steer, limit)
                # микширование «газ+руль» как в mixerFcn платы (Src/util.c):
                #   cmdL = speed + steer, cmdR = speed - steer
                s_left = clip_wheel(speed + steer, limit)
                s_right = clip_wheel(speed - steer, limit)
            sl, sr = wheels_fn(s_left, s_right)
            t0 = time.monotonic()
            link.send(sl, sr)
            for fb in link.recv_feedback():
                show_fb(sl, sr, fb)
            dt = time.monotonic() - t0
            if dt < SEND_PERIOD:
                time.sleep(SEND_PERIOD - dt)
    finally:
        keys.restore()


def main():
    # SIGTERM (например, от `timeout`) -> KeyboardInterrupt, чтобы в finally
    # ушла нулевая команда (failsafe) и соединение закрылось корректно.
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))

    ap = argparse.ArgumentParser(description="Управление гироскутером через ESP32 TCP-мост")
    ap.add_argument("--host", default=DEFAULT_HOST, help="IP ESP32 (AP: 192.168.4.1)")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="TCP-порт ESP32 (8881)")
    ap.add_argument("--mode", type=int, choices=[1, 2, 3], default=1, help="1=связь, 2=тест колёс, 3=клавиатура")
    ap.add_argument("--limit", type=int, default=1000, help="максимальная команда колеса (0..1000; скорость платы ограничена N_MOT_MAX в прошивке)")
    ap.add_argument("--drive", choices=["tank", "car"], default="tank",
                    help="режим 3: tank (W/S + I/K) или car (газ+руль)")
    ap.add_argument("--keys", choices=["raw", "line", "pygame"], default="raw",
                    help="режим 3: raw - посимвольное, line - клавиша+Enter/цифры (универсально), pygame - удержание клавиш (нужен python-pygame)")
    ap.add_argument("--inv-l", action="store_true", help="инвертировать направление левого колеса")
    ap.add_argument("--inv-r", action="store_true", help="инвертировать направление правого колеса")
    ap.add_argument("--test-speed", type=int, default=60, help="скорость в режиме 2")
    args = ap.parse_args()

    limit = max(1, min(1000, abs(args.limit)))

    def wheels(left, right):
        """Команда колёс с учётом инверсий и лимита (TANK: left->steer, right->speed)."""
        left = clip_wheel(left, limit)
        right = clip_wheel(right, limit)
        if args.inv_l:
            left = -left
        if args.inv_r:
            right = -right
        return left, right

    link = None
    try:
        link = HoverboardLink(args.host, args.port)
        print("Подключено к %s:%d (лимит команд = %d)" % (args.host, args.port, limit))

        if args.mode == 1:
            mode_link(link, limit)
        elif args.mode == 2:
            mode_wheels(link, wheels, args.test_speed)
        else:
            mode_keyboard(link, wheels, limit, args.drive, args.keys)
    except KeyboardInterrupt:
        print("\nПрерывание.")
    finally:
        if link is not None:
            print("Failsafe: отправляю нулевую команду и закрываю соединение...")
            try:
                link.send_zero()
                time.sleep(0.05)
                link.send_zero()
            except OSError:
                pass
            link.close()


if __name__ == "__main__":
    main()
