#!/usr/bin/env bash
# Полный тест без железа: скрипт управления <-> имитатор платы.
# Результат: pc/test_log.txt
set -u
cd ~/Проекты/hoverboard_pkg/pc || exit 1
LOG=test_log_raw.txt
: > "$LOG"

for pid in $(pgrep -f 'board_simulator.py' 2>/dev/null); do kill -9 "$pid" 2>/dev/null; done
for pid in $(pgrep -f 'hoverboard_ctl.py' 2>/dev/null); do kill -9 "$pid" 2>/dev/null; done
sleep 0.3

python3 -u board_simulator.py --port 8881 --log /tmp/opencode/sim_final.log > /tmp/opencode/sim_final_console.log 2>&1 &
SIM=$!
sleep 1

section() { echo "==================================================================" >> "$LOG"; echo " $1" >> "$LOG"; echo "==================================================================" >> "$LOG"; }

{
section "ТЕСТ 1: режим 'только связь' (--mode 1), 4 секунды, лимит 150"
timeout 4 python3 -u hoverboard_ctl.py --host 127.0.0.1 --port 8881 --mode 1 --limit 150

section "ТЕСТ 2: тест колёс (--mode 2), скорость 60, лимит 150"
timeout 30 python3 -u hoverboard_ctl.py --host 127.0.0.1 --port 8881 --mode 2 --limit 150 --test-speed 60

section "ТЕСТ 3: тест колёс с инверсиями (--inv-l --inv-r), скорость 40, лимит 100"
timeout 30 python3 -u hoverboard_ctl.py --host 127.0.0.1 --port 8881 --mode 2 --limit 100 --test-speed 40 --inv-l --inv-r
} >> "$LOG" 2>&1

kill "$SIM" 2>/dev/null
wait "$SIM" 2>/dev/null
echo "Фаза 1 (режимы 1-2) завершена. Строк: $(wc -l < "$LOG")"
