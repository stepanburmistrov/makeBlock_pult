# Этап 1. Только BLE-подключение

Минимальный скетч поднимает на ESP32 имя `Makeblock_LE` и два совместимых
BLE-профиля Makeblock. Он показывает только события подключения и отключения.

![Пульт Makeblock MBBTCTR01](../assets/controller.jpg)

На этом этапе программа:

- не читает байты пульта;
- не разбирает протокол;
- не управляет моторами;
- не требует подключения драйвера.

## Проверка

1. Открыть `01_ble_connection.ino`.
2. Выбрать `ESP32 Dev Module` и COM-порт.
3. Загрузить скетч.
4. Открыть монитор порта на 115200 бод.
5. Запустить сопряжение на пульте.

Ожидаемый результат:

```text
STEP 1: BLE connection only
Starting Makeblock-compatible BLE services...
Ready. Start pairing on the MBBTCTR01 controller.
BLE: controller connected
```

Синий индикатор пульта должен гореть постоянно. После выключения пульта ESP32
снова запускает BLE-рекламу.

Следующий этап: [`../02_raw_packets_serial`](../02_raw_packets_serial).
