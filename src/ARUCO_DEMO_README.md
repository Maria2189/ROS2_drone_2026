# ArUco demo files

Files included:
- `markers.txt` — map of 9 floor markers
- `run_aruco_stack.sh` — starts map, static TF, detection, and localization
- `fly_aruco_route.py` — flies over 9 markers in map frame
- `run_aruco_demo_all.sh` — one-command launcher for stack + flight

## Quick use

Copy files to the drone:

```bash
scp markers.txt run_aruco_stack.sh fly_aruco_route.py run_aruco_demo_all.sh <user>@<drone_ip>:~
```

Place files where needed:

```bash
cp ~/markers.txt ~/sverk_ws/src/sverk_drone/odometry/aruco/aruco_map/config/markers.txt
cp ~/fly_aruco_route.py ~/sverk_ws/src/sverk_drone/sverk_interfaces/examples/fly_aruco_route.py
cp ~/run_aruco_stack.sh ~/
cp ~/run_aruco_demo_all.sh ~/
chmod +x ~/run_aruco_stack.sh ~/run_aruco_demo_all.sh
```

Build workspace:

```bash
cd ~/sverk_ws
colcon build --symlink-install
source install/setup.bash
```

Find camera topics:

```bash
ros2 topic list | grep -E 'image|camera_info'
```

Run stack in one terminal:

```bash
IMAGE_TOPIC=/main_camera/image_raw \
CAMERA_INFO_TOPIC=/main_camera/camera_info \
~/run_aruco_stack.sh
```

Run flight in another terminal:

```bash
cd ~/sverk_ws
source install/setup.bash
python3 src/sverk_drone/sverk_interfaces/examples/fly_aruco_route.py
```

Or run everything from one terminal:

```bash
IMAGE_TOPIC=/main_camera/image_raw \
CAMERA_INFO_TOPIC=/main_camera/camera_info \
~/run_aruco_demo_all.sh
```
