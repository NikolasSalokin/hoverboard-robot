#!/usr/bin/env bash
# Автотест связи: ПК -> Wi-Fi (HoverBot) -> ESP32 (TCP :8881) -> плата (UART1).
# 1) переключает Wi-Fi на точку ESP32 (HoverBot, пароль HoverBot_2026)
# 2) ping 192.168.4.1
# 3) проверяет TCP-порт 8881
# 4) запускает режим 1 скрипта (нулевые команды + приём feedback) на N секунд
# 5) возвращает предыдущий Wi-Fi (каким бы он ни был)
#
# Использование:  bash wifi_test.sh [HOST] [PORT] [SECONDS] [MODE] [TEST_SPEED]
# MODE: 1 - только связь (по умолчанию), 2 - тест колёс (левое/правое/оба)
# Пример:         bash wifi_test.sh 192.168.4.1 8881 40 2 60
set -u

HOST="${1:-192.168.4.1}"
PORT="${2:-8881}"
DURATION="${3:-25}"
MODE="${4:-1}"
TEST_SPEED="${5:-60}"
SSID="HoverBot"
PASS="HoverBot_2026"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

# запоминаем текущее подключение Wi-Fi, чтобы вернуть его по завершении
OLD_CONN=""
if nmcli -t -f GENERAL.CONNECTION dev show wlan0 >/dev/null 2>&1; then
  OLD_CONN=$(nmcli -t -f GENERAL.CONNECTION dev show wlan0 2>/dev/null)
fi
case "$OLD_CONN" in
  *":"*) OLD_CONN="${OLD_CONN#*:}" ;;
esac

restore() {
  if [ -n "$OLD_CONN" ] && [ "$OLD_CONN" != "$SSID" ]; then
    echo "[*] возвращаю Wi-Fi на: $OLD_CONN"
    nmcli con up "$OLD_CONN" >/dev/null 2>&1 || true
  fi
}
trap restore EXIT

echo "[*] STEP 1: Wi-Fi -> $SSID"
if nmcli -t -f ACTIVE dev wifi | grep -q "$SSID"; then
  echo "[*] уже подключены к $SSID"
else
  nmcli dev wifi connect "$SSID" password "$PASS" >/dev/null 2>&1 \
    || { echo "ОШИБКА: не удалось подключиться к $SSID"; exit 1; }
fi
sleep 2

echo "[*] STEP 2: ping $HOST"
if ping -c 3 -W 2 "$HOST"; then
  echo "[OK] ping $HOST"
else
  echo "ОШИБКА: $HOST не отвечает"
  exit 1
fi

echo "[*] STEP 3: TCP $HOST:$PORT"
timeout 6 python3 -c "
import socket
s = socket.socket(); s.settimeout(5)
try:
    s.connect(('$HOST', $PORT)); print('[OK] TCP порт $PORT открыт')
except Exception as e:
    print('ОШИБКА:', type(e).__name__, e)
finally:
    s.close()
"

echo "[*] STEP 4: режим $MODE (лимит 150, скорость теста $TEST_SPEED), ${DURATION} с"
cd "$SCRIPT_DIR" || exit 1
timeout "$DURATION" python3 -u hoverboard_ctl.py --host "$HOST" --port "$PORT" --mode "$MODE" --limit 150 --test-speed "$TEST_SPEED"

echo ""
echo "[*] тест завершён, Wi-Fi возвращается"
