import argparse
from pathlib import Path
from typing import Optional


def get_aruco_map_config_dir() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory  # type: ignore[import-not-found]
    except ImportError:
        return Path(".")

    share_dir = Path(get_package_share_directory("aruco_map"))
    return share_dir / "config"


def find_aruco_map_source_config_dir() -> Optional[Path]:
    """
    Пытается найти директорию исходников aruco_map/config в текущем workspace,
    чтобы положить дубликат карты рядом с репозиторием.

    Ищем вверх от cwd и от местоположения файла, пока не найдём:
      sverk_ws/src/sverk_drone/odometry/aruco/aruco_map/config
    """
    rel = Path("sverk_ws") / "src" / "sverk_drone" / "odometry" / "aruco" / "aruco_map" / "config"

    candidates = []
    try:
        candidates.append(Path.cwd())
    except Exception:
        pass

    candidates.append(Path(__file__).resolve())

    for start in candidates:
        p = start if start.is_dir() else start.parent
        for parent in [p, *p.parents]:
            candidate = parent / rel
            if candidate.is_dir():
                return candidate

    # Частый путь внутри контейнера проекта
    fallback = Path("/home/sverk/sverk_ws/src/sverk_drone/odometry/aruco/aruco_map/config")
    if fallback.is_dir():
        return fallback

    return None


def default_output_path() -> Path:
    """
    Возвращает дефолтный путь сохранения карты:
    <share/aruco_map>/config/generated_map.txt

    Путь до пакета aruco_map ищется через ament_index_python.
    """
    config_dir = get_aruco_map_config_dir()
    return config_dir / "generated_map.txt"


def resolve_output_path(output_arg: Optional[str]) -> Path:
    """
    Если пользователь не задал -o/--output — пишем в дефолтный файл в config/.
    Если задал относительный путь/имя файла (например, new_map.txt) —
    сохраняем в <share/aruco_map>/config/<new_map.txt>.
    Если задан абсолютный путь — используем его как есть.
    """
    if not output_arg:
        return default_output_path()

    p = Path(output_arg)
    if p.is_absolute():
        out = p
    else:
        # Разрешаем задавать только имя файла (без директорий),
        # чтобы однозначно сохранять в config/ пакета aruco_map.
        name = p.name
        out = get_aruco_map_config_dir() / name

    if out.suffix == "":
        out = out.with_suffix(".txt")

    return out


def generate_map(length, nx, ny, dist_x, dist_y, first_id, bottom_left, output_path: Path):
    """
    Генерирует текстовый файл карты ArUco-маркеров в формате, совместимом с aruco_map.

    Формат строки:
    id  length  x  y  z  rot_z  rot_y  rot_x
    """
    lines = []
    lines.append("# id    length  x       y       z       rot_z   rot_y   rot_x")

    current_id = first_id

    # По оси X всегда слева направо (i = 0..nx-1).
    # По оси Y:
    #   bottom_left=True  -> нумерация снизу вверх (j = 0..ny-1)
    #   bottom_left=False -> нумерация сверху вниз (j = ny-1..0)
    if bottom_left:
        y_indices = range(0, ny)
    else:
        y_indices = range(ny - 1, -1, -1)

    for j in y_indices:
        for i in range(nx):
            x = i * dist_x
            y = j * dist_y
            z = 0.0

            rot_z = 0.0
            rot_y = 0.0
            rot_x = 0.0

            line = f"{current_id:d}  {length:.3f}  {x:.3f}  {y:.3f}  {z:.3f}  {rot_z:.3f}  {rot_y:.3f}  {rot_x:.3f}"
            lines.append(line)
            current_id += 1

    content = "\n".join(lines) + "\n"

    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(content, encoding="utf-8")

    # Дубликат в исходниках (если нашли workspace с aruco_map/config)
    src_cfg = find_aruco_map_source_config_dir()
    if src_cfg is not None:
        duplicate_path = src_cfg / output_path.name
        try:
            duplicate_path.parent.mkdir(parents=True, exist_ok=True)
            duplicate_path.write_text(content, encoding="utf-8")
        except OSError:
            pass


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Генерация текстовой карты ArUco-маркеров (совместимой с aruco_map).\n\n"
            "Пример:\n"
            "  ros2 run aruco_pose genmap.py 0.33 2 4 1 1 0 --bottom-left -o new_map.txt"
        ),
        formatter_class=argparse.RawTextHelpFormatter,
    )

    parser.add_argument("length", type=float, help="Размер маркера (в метрах).")
    parser.add_argument("x", type=int, help="Количество маркеров по оси X.")
    parser.add_argument("y", type=int, help="Количество маркеров по оси Y.")
    parser.add_argument("dist_x", type=float, help="Расстояние между центрами маркеров по оси X (м).")
    parser.add_argument("dist_y", type=float, help="Расстояние между центрами маркеров по оси Y (м).")
    parser.add_argument("first", type=int, help="ID первого маркера.")

    parser.add_argument(
        "-o",
        "--output",
        default=None,
        help=(
            "Имя выходного файла карты (например, new_map.txt). "
            "Если задано относительным именем — сохранит в <share/aruco_map>/config/<имя>. "
            "Если не задано — сохранит в <share/aruco_map>/config/generated_map.txt. "
            "Абсолютный путь разрешён."
        ),
    )

    parser.add_argument(
        "--bottom-left",
        action="store_true",
        help="Нумеровать маркеры, начиная с левого нижнего угла (по умолчанию — с левого верхнего).",
    )

    return parser.parse_args()


def main():
    args = parse_args()

    output_path = resolve_output_path(args.output)
    generate_map(
        length=args.length,
        nx=args.x,
        ny=args.y,
        dist_x=args.dist_x,
        dist_y=args.dist_y,
        first_id=args.first,
        bottom_left=args.bottom_left,
        output_path=output_path,
    )

    print(f"Сгенерирована карта {args.x}x{args.y} маркеров.")
    print(f"Размер маркера: {args.length} м, шаг по X: {args.dist_x} м, по Y: {args.dist_y} м.")
    print(f"ID первого маркера: {args.first}, последний ID: {args.first + args.x * args.y - 1}.")
    print(f"Файл: {output_path}")


if __name__ == "__main__":
    main()

