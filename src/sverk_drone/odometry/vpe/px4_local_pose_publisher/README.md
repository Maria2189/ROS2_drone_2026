# px4_local_pose_publisher

ROS 2-узел, который подписывается на визуальную позу (например, из ArUco/VIO), совмещает её с локальной позицией PX4 через offset и публикует оценку позиции в полётный контроллер PX4 по протоколу uXRCE-DDS (топик `vehicle_visual_odometry`).

## Зависимости

- ROS 2 Humble
- px4_ros2_interface_lib (LocalPositionMeasurementInterface)
- px4_msgs
- tf2_ros, geometry_msgs
- PX4 1.15.x с uXRCE-DDS

## Запуск

```bash
ros2 launch px4_local_pose_publisher pose_subscriber_tf2.launch.py
```

С переопределением параметров через аргументы launch:

```python
IncludeLaunchDescription(
    PythonLaunchDescriptionSource([...]),
    launch_arguments={
        'camera_frame_id': 'main_camera_optical',
        'publish_rate_hz': '35.0',
    }.items()
)
```

## Топики

| Направление | Топик | Тип | Описание |
|------------|--------|-----|----------|
| Вход | `pose_cov_topic` (по умолч. `aruco_map/pose_cov`) | `geometry_msgs/msg/PoseWithCovarianceStamped` | Поза камеры в системе ArUco/карты (с ковариацией). |
| Вход | `vehicle_local_position_topic` (по умолч. `/fmu/out/vehicle_local_position`) | `px4_msgs/msg/VehicleLocalPosition` | Локальная позиция от PX4 для вычисления offset. |
| Выход | `fmu/in/vehicle_visual_odometry` (через px4_ros2) | px4_msgs (VehicleOdometry) | Визуальная одометрия в PX4 для EKF2. |

## Передаваемые параметры

Все параметры объявлены в узле и могут передаваться через launch (файл или `launch_arguments`).

### Топики

| Параметр | Тип | По умолчанию | Описание |
|----------|-----|--------------|----------|
| `pose_cov_topic` | string | `aruco_map/pose_cov` | Топик входящей позы с ковариацией (ArUco/VIO). |
| `vehicle_local_position_topic` | string | `/fmu/out/vehicle_local_position` | Топик локальной позиции PX4 для расчёта offset. |

### Системы координат (TF frame_id)

| Параметр | Тип | По умолчанию | Описание |
|----------|-----|--------------|----------|
| `camera_frame_id` | string | `main_camera_optical` | Frame_id камеры, в которой задана входящая поза. |
| `base_link_frame_id` | string | `base_link` | Frame_id корпуса дрона. |
| `world_frame_id` | string | `map` | Глобальная мировая система (например, map). |
| `aruco_map_frame_id` | string | `aruco_map_detected` | Система координат карты ArUco (источник позы). |
| `offset_frame_id` | string | `aruco_map` | Frame_id для публикации статического TF offset (map → aruco_map). |

### Поведение и таймауты

| Параметр | Тип | По умолчанию | Описание |
|----------|-----|--------------|----------|
| `data_timeout_sec` | float | `0.5` | Таймаут (с) без данных с `pose_cov_topic`; при превышении отправляется fallback с высокой дисперсией. |
| `offset_timeout` | float | `3.0` (в коде) / `5.0` (в launch) | Максимальное время жизни offset (с); при `allow_offset_timeout_reset == true` по истечении offset сбрасывается. |
| `allow_offset_timeout_reset` | bool | `false` | Разрешить ли сброс offset по таймауту в полёте (обычно выключено для стабильности). |
| `allow_send_vio` | bool | `false` | Разрешить ли отправку данных с одометии по Aruco на полетный контроллер (обычно выключено для стабильности полетов). |
| `publish_rate_hz` | float | `30.0` (в коде) / `35.0` (в launch) | Частота (Гц) публикации в PX4. |
| `fallback_variance` | float | `0.5` | Дисперсия позиции/ориентации при отправке fallback (когда нет актуальной визуальной позы). |

## Поведение

1. Узел подписывается на `pose_cov_topic` и на `vehicle_local_position_topic`.
2. При первом появлении и визуальной позы, и позиции PX4 вычисляется **offset** (преобразование world → aruco_map) и публикуется статический TF `world_frame_id` → `offset_frame_id`.
3. Каждые `1/publish_rate_hz` секунд поза из ArUco переводится в world с учётом offset, затем в base_link через TF (camera → base_link), конвертируется в NED и отправляется в PX4 через `LocalPositionMeasurementInterface` (топик `fmu/in/vehicle_visual_odometry`) с поддержкой `reset_counter`.
4. При сбросе offset (релокализация и т.п.) увеличивается `reset_counter`, чтобы EKF2 корректно обработал разрыв оценки.
5. Если данные с `pose_cov_topic` не приходят дольше `data_timeout_sec`, в PX4 уходит fallback-измерение с высокой дисперсией.

## Документация API (заголовки)

См. [include/px4_local_pose_publisher/README.md](include/px4_local_pose_publisher/README.md).
