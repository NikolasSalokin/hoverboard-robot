# Робот на плате гироскутера: WiFi-управление (STM32 + ESP32)

Робот на моторах и плате гироскутера (STM32F103RCT6), управляемый с ПК по
Wi-Fi через прозрачный мост ESP32. Режим «танк»: левое и правое колесо —
отдельно.

```
ПК (Python, TCP :8881)  →  ESP32 (AP, TX2/RX2)  →  плата (USART3)  →  2 мотора
```

## Схема проводки (кратко)

- ESP32 `TX2 (GPIO17)` → RX платы (PB11), ESP32 `RX2 (GPIO16)` ← TX платы (PB10),
  общий GND.
- Красный провод правого кабеля платы (12/15 В) к ESP32 **не подключать**.
- Питание ESP32 — от USB (или через свой DC-DC 5 В).
- Полная инструкция: **[README_FLASH.md](README_FLASH.md)**.

## Что в репозитории

| Папка | Содержимое |
|---|---|
| `stm32/` | прошивка платы (EFeru/hoverboard-firmware-hack-FOC, `VARIANT_USART`): исходники с правками, `firmware.bin/.hex/.elf`, `config_changes.diff` |
| `esp32/` | мост (AlphaLima/ESP32-Serial-Bridge): исходники с правками, `firmware*.bin`, `config_changes.diff` |
| `pc/` | скрипт управления, имитатор платы, автотест Wi-Fi, логи тестов |
| `README_FLASH.md` | прошивка и первый запуск: распиновка, ST-Link, esptool, порядок тестов, диагностика, ТБ |
| `REPORT.md` | что и как менялось, зафиксированные коммиты upstream, «не проверено на железе» |
| `SHA256SUMS.txt` | хэши всех бинарников |

## Зафиксированные версии upstream

- Плата: `EFeru/hoverboard-firmware-hack-FOC` @ `4f141cbc97b297e194fd58e56444bd0322f902ac`
- Мост:  `AlphaLima/ESP32-Serial-Bridge` @ `bb42dc3db926f9baf1f5faa76cc21bad1dd80cdf`

Сборка: PlatformIO (`pio run`), подробности и версии инструментов — в `REPORT.md`.

## Управление с ПК (Python 3, стандартная библиотека)

```bash
cd pc
python3 hoverboard_ctl.py --host 192.168.4.1 --port 8881 --mode 1          # связь
python3 hoverboard_ctl.py --host 192.168.4.1 --port 8881 --mode 2          # тест колёс
python3 hoverboard_ctl.py --host 192.168.4.1 --port 8881 --mode 3 --drive tank --keys pygame
#   pygame-режим: кликнуть по окну и держать W/S/I/K — плавный разгон до --limit
#   line-режим (без установок): '100w' + Enter = левое 100; 'w' - шаг; 'q' - выход
```

Wi-Fi моста: AP **HoverBot**, IP `192.168.4.1`. Пароль AP задаётся в
`esp32/config.h` (перед публичной загрузкой репозитория смените его на свой).

## Безопасность

Токовые лимиты платы: `I_MOT_MAX 5 А`, `I_DC_MAX 7 А` (защита электроники),
скорость `N_MOT_MAX 1000` (максимум). Все тесты — с колёсами в воздухе и с
выключателем питания под рукой. Отключаемый failsafe — serial-таймаут платы
(`SERIAL_TIMEOUT 30` ≈ 150 мс).
