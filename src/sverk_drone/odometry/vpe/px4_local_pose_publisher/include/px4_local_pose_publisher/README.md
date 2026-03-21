# API: px4_local_pose_publisher (include)

Заголовки узла `pose_subscriber_tf2`: классы и параметры, используемые при публикации VIO в PX4.

---

## Файлы

| Файл | Описание |
|------|----------|
| `pose_subscriber_tf2.hpp` | Узел VPE: подписка на позу ArUco/VIO и `vehicle_local_position`, публикация в PX4. |
| `pose_subscriber_tf2_new.hpp` | Альтернативная реализация (другая логика синхронизации/offset). |
| `pose_subscriber.hpp` | Подписчик позы (другая нода). |
| `local_pose_publisher.hpp` | Публикатор локальной позы (другая нода). |

Документация ниже относится к **pose_subscriber_tf2** (основной узел для VIO → PX4).

---

## Классы (pose_subscriber_tf2.hpp)

### VpePublisher

Реализует публикацию визуальной одометрии в PX4 через `px4_ros2::LocalPositionMeasurementInterface`.

- **Базовый класс:** `px4_ros2::LocalPositionMeasurementInterface`
- **Поведение:** подписка на позу с ковариацией и на `VehicleLocalPosition`, расчёт offset (world ↔ aruco_map), преобразование в NED, отправка в `fmu/in/vehicle_visual_odometry`.

#### Публичные методы

| Метод | Описание |
|-------|----------|
| `VpePublisher(rclcpp::Node & node)` | Конструктор: объявление параметров, подписки, TF, таймер. |
| `void start()` | Запуск периодической публикации с частотой `publish_rate_hz`. |
| `void stop()` | Остановка таймера. |

#### Внутренние (private)

- `getTimestamp()` — время в микросекундах (единый источник для синхронизации с offboard/PX4).
- `timeFromMicros(uint64_t us)` — преобразование микросекунд в `rclcpp::Time`.
- `declareParameters()` / `setupSubscriptions()` — инициализация параметров и топиков.
- `poseCovCallback`, `vehicleLocalPositionCallback`, `timerCallback` — обработка входящих данных и цикл публикации.
- `resetOffset()`, `computeOffset()`, `applyOffset()` — управление offset (world ↔ aruco_map).
- `sendFallbackData()` — отправка fallback-измерения при отсутствии визуальной позы.
- Конвертеры ENU ↔ NED и утилиты TF (`poseMsgToTf`, `tfToPoseMsg`).

#### Параметры (соответствуют declare_parameter в .cpp)

Строковые (топики и frame_id):

- `pose_cov_topic`, `vehicle_local_position_topic`
- `camera_frame_id`, `base_link_frame_id`, `world_frame_id`, `aruco_map_frame_id`, `offset_frame_id`

Логика и таймауты:

- `allow_offset_timeout_reset` (bool)
- `allow_send_vio` (bool)
- `publish_rate_hz` (double)
- `offset_timeout` (double)
- `data_timeout_sec` (double)
- `fallback_variance` (float)

Константы по умолчанию в коде:

- `OFFSET_TIMEOUT_DEFAULT = 3.0`
- `DATA_TIMEOUT_DEFAULT = 0.5`
- `FALLBACK_VARIANCE_DEFAULT = 0.5f`

#### Состояние (offset и reset_counter)

- `offset_` — преобразование world → aruco_map.
- `offset_initialized_`, `reset_flag_`, `last_offset_reset_time_`.
- `reset_counter_` — счётчик сбросов, передаётся в PX4 в сообщении визуальной одометрии для EKF2.

---

### VpePublisherNode

Обёртка `rclcpp::Node`, которая создаёт `VpePublisher`, регистрирует его в навигационном интерфейсе PX4 и запускает публикацию.

- **Публичные методы:** конструктор/деструктор.
- **Внутри:** `interface_` (`VpePublisher`), вызовы `doRegister()`, `start()`, таймер для поддержания работы узла.

---

## Соответствие параметров launch и узла

Параметры, передаваемые через launch (в т.ч. `launch_arguments`), должны совпадать с именами из таблицы в [README пакета](../README.md). Все перечисленные там параметры объявлены в `VpePublisher::declareParameters()` и используются в логике узла.
