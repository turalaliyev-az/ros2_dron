# ros2_dron — ROS2 Jazzy + Gazebo Harmonic kvadrokopter layihəsi

C++ ilə yazılmış avtonom autopilotları olan kvadrokopter simulyasiyası.
İki rejim var:

- **follow (default):** hədəf dron avtonom dairəvi marşrut uçur; izləyici
  dron onu izləyir (feedforward + P mövqe döngəsi) və **3D lidar + dərinlik
  kamerası** ilə maneədən qaçır (potensial sahə). Tam avtonom — heç bir əl
  komandası lazım deyil.
- **mission:** tək dron qalxır, kvadrat waypoint marşrutu uçur, enir.

Fizika və daxili stabilləşdirmə Gazebo-nun multikopter plaginlərindədir;
missiya/izləmə məntiqi, geofence və teleop C++ ROS2 node-larındadır.

## Arxitektura (follow rejimi)

```
Gazebo Harmonic (dron_world.sdf)
 ├─ dron (izləyici)              dron_target (hədəf, sarı/yaşıl)
 │   MulticopterMotorModel ×4     MulticopterMotorModel ×4
 │   MulticopterVelocityControl   MulticopterVelocityControl
 │   IMU + RGB kamera             IMU
 │   Depth kamera (10 Hz)         OdometryPublisher
 │   3D gpu_lidar (10 Hz, 360°×16 qat)
 │   OdometryPublisher
        │  ros_gz_bridge (config/bridge.yaml)
        ▼
ROS2 Jazzy
 ├─ target_pilot (C++)       dairəvi marşrut + məlum maneələrdən qaçma
 │    /dron_target/odom → /dron_target/cmd_vel, /dron_target/enable
 ├─ follow_controller (C++)  izləmə + lidar/depth potensial sahə qaçması
 │    /dron/odom + /dron_target/odom + /dron/lidar/points
 │    + /dron/depth_camera/points → /dron/cmd_vel, /dron/enable
 │    /dron/follow_stats, /dron/follow_status, /dron/follow_markers
 ├─ mission_controller (C++) mission rejimi (əvvəlki davranış)
 ├─ teleop_keyboard (C++)    klaviatura (xterm pəncərəsində)
 └─ robot_state_publisher ×2 + RViz (model, TF, bulud, marker-lər)
```

## Paketlər

| Paket | Məzmun |
|---|---|
| `dron_description` | SDF modelləri (`models/dron`, `models/dron_target`), URDF-lər |
| `dron_gazebo` | Dünya (5 maneə sütunu), launch, bridge/missiya/follow config-ləri, RViz |
| `dron_control` | C++ node-lar: `mission_controller`, `follow_controller`, `target_pilot`, `teleop_keyboard` |

## Qurulma və işə salma

Tələblər: ROS2 Jazzy, Gazebo Harmonic (`ros_gz_sim`, `ros_gz_bridge` — `/opt/ros/jazzy`-də mövcuddur).

```bash
cd ~/ros2_dron
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# Tam avtonom follow rejimi (default): hədəf uçur, izləyici izləyir + qaçır
ros2 launch dron_gazebo sim.launch.xml

# Headsiz (GUI-siz) follow
ros2 launch dron_gazebo sim.launch.xml gui:=false rviz:=false

# Köhnə tək-dron missiya rejimi
ros2 launch dron_gazebo sim.launch.xml mode:=mission

# Klaviatura idarəsi (avtonom node-ları söndürün) — ayrı xterm pəncərəsində açılır
ros2 launch dron_gazebo sim.launch.xml mode:=mission teleop:=true

# Intel+NVIDIA laptopda render problemi olsa ("failed to create dri2 screen"):
ros2 launch dron_gazebo sim.launch.xml nvidia:=true
```

Başqa ROS layihələri ilə qarışmaması üçün ayrı domen tövsiyə olunur:

```bash
export ROS_DOMAIN_ID=72 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

## Missiya

`auto_start: true` olduqda dron launch olunanda özü qalxır (2 m),
kvadrat marşrutu uçur və ev nöqtəsinə enir:

```
(0,0) → (4,0) → (4,4) → (0,4) → (0,0)   hamısı 2 m hündürlükdə
```

Parametrlər: `src/dron_gazebo/config/mission.yaml` (waypoints, sürətlər,
gain-lər, geofence). Waypoints düz massivdir: `[x1,y1,z1, x2,y2,z2, ...]`.

Servislər:

```bash
ros2 service call /mission_controller/start std_srvs/srv/Trigger "{}"   # missiyanı başlat
ros2 service call /mission_controller/land  std_srvs/srv/Trigger "{}"   # olduğu yerdə en
```

Status və telemetriya:

```bash
ros2 topic echo /dron/status      # IDLE/TAKEOFF/MISSION/LAND/LANDED + mövqe
ros2 topic echo /dron/odom        # odometry (50 Hz)
ros2 topic echo /dron/imu         # IMU (200 Hz)
ros2 topic hz  /dron/camera/image # kamera (~30 Hz)
```

## Follow rejimi (dron-dron izləmə + maneədən qaçma)

Launch olunanda hər şey avtomatik başlayır:

1. Hədəf dron (sarı/yaşıl) (2,2) nöqtəsində 2.2 m-ə qalxır, radius 3 m
   dairəvi marşrut uçur (sürət 1.0 m/s, hündürlük ±0.4 m variasiya).
2. İzləyici dron (0,0)-dan qalxır, hədəfi 2.5 m geridən +0.5 m yuxarıdan
   izləyir (sürət feedforward + P döngə, maks 3.0 m/s).
3. İzləyici 3D lidar (360°, 16 qat, 10 Hz) və depth kamera (10 Hz)
   buludlarını emal edərək maneə sütunlarından qaçır (potensial sahə,
   0.9 m-də irəli hərəkət kəsilir). Hədəf öz marşrutunda məlum maneə
   mövqelərindən qaçır.

Effektivliyi ölçmək üçün:

```bash
ros2 topic echo /dron/follow_status   # FOLLOW err=X obst=Y (canlı)
ros2 topic echo /dron/follow_stats    # [err, mean_err, max_err, v_target, v_follower, obst_min]
ros2 topic hz /dron/lidar/points      # ~10 Hz
ros2 topic hz /dron/depth_camera/points
```

Node hər 5 saniyədə log-a statistika yazır: izləmə xətası (orta/maks),
hədəf və izləyici sürətləri, ən yaxın maneə məsafəsi.

### Kamera: hədəf deteksiyası və kilidlənmə

`target_detector` (C++, OpenCV) izləyicinin irəli baxan RGB kamerasında
hədəfi cyan rəng seqmentasiyası ilə tapır:

- `/dron/camera/detections` — annotated görüntü: bbox, crosshair,
  `TARGET LOCKED ~X.Xm` (məsafə bbox enindən təxmin), `LOCK` indicatoru.
  RViz-də "Camera (target lock)" paneli.
- `/dron/target_detection` — vision_msgs/Detection2DArray (bbox mərkəz/ölçü).
- Kilid: 5 ardıcıl deteksiya → LOCKED; 15 frame itki → SEARCHING.
- Maneə manevrlərində hədəf kadrdan çıxanda kilid müvəqqəti düşür (normal).
- `snapshot_path:=/path` launch arqumenti ilə annotated PNG-lər yazılır
  (latest.png + frame_NNNN.png).

RViz-də əlavə: `/world/obstacle_markers` (maneə silindrləri), lidar buludu,
follow xətti və hədəf mövqeyi marker-i. Sensor frame-ləri üçün launch-da
static TF-lər var (`base_link → dron/base_link/lidar` və s.).

### RGB rəngli bulud (depth + kamera fusion)

gz depth kamerasının öz `rgb` sahəsi boz tonlardır (depth kodlanmış), ona görə
`cloud_colorizer` (C++) node-u hər depth nöqtəsini RGB kamera görüntüsünə
proyeksiya edib rəngi oradan götürür:

- `/dron/depth_camera/points_rgb` — rənglənmiş PointCloud2.
- RViz: "DepthCloud (RGB)" display-i, Color Transformer `RGB8`.
- "Lidar" display-i ağ FlatColor olaraq qalır (360° əhatə üçün).

Parametrlər: `src/dron_gazebo/config/follow.yaml` — izləmə məsafəsi,
sürətlər, qaçma radiusu/gain-i, hədəf marşrutu, maneə siyahısı.

Servislər:

```bash
ros2 service call /follow_controller/land std_srvs/srv/Trigger "{}"  # izləyicini endir
ros2 service call /follow_controller/start std_srvs/srv/Trigger "{}" # yenidən başlat
```

## Teleop klaviaturaları

| Klaviatura | Hərəkət |
|---|---|
| `w` / `s` | irəli / geri (body x) |
| `a` / `d` | sol / sağ (body y) |
| `r` / `f` | yuxarı / aşağı (z) |
| `q` / `e` | yaw sola / sağa |
| `space` | dayan (sürətləri sıfırla) |
| `Esc` | çıxış |

Ayrı terminalda da işlətmək olar: `ros2 run dron_control teleop_keyboard`
(interaktiv terminal tələb olunur).

Qeyd: `ros2 launch` node-lara TTY vermir, ona görə `teleop:=true` node-u
`xterm -e` ilə ayrıca pəncərədə açır (`xterm` quraşdırılmalıdır:
`sudo apt install xterm`). Klaviatura həmin pəncərədə işləyir.
Launch-u interaktiv terminalda işə salın: stdin bağlanarsa (EOF, məsələn
IDE və ya skriptdən işə salanda) xterm bağlanır və teleop dayanır.

## Topic-lər

| ROS topic | Tip | İstiqamət |
|---|---|---|
| `/dron/cmd_vel` | geometry_msgs/Twist | ROS → Gazebo (body-frame sürət) |
| `/dron/enable` | std_msgs/Bool | ROS → Gazebo (nəzarətçini aktivləşdir) |
| `/dron/odom` | nav_msgs/Odometry | Gazebo → ROS |
| `/tf` | tf2_msgs/TFMessage | Gazebo → ROS (`odom` → `base_link`) |
| `/dron/imu` | sensor_msgs/Imu | Gazebo → ROS |
| `/dron/camera/image` | sensor_msgs/Image | Gazebo → ROS |
| `/dron/camera/camera_info` | sensor_msgs/CameraInfo | Gazebo → ROS |
| `/dron/status` | std_msgs/String | missiya statusu |
| `/dron/path` | nav_msgs/Path | uçulmuş trayektoriya (RViz) |
| `/dron/waypoint_markers` | visualization_msgs/MarkerArray | waypoint-lər (RViz) |
| `/dron/lidar/points` | sensor_msgs/PointCloud2 | 3D lidar buludu (maneə qaçma) |
| `/dron/depth_camera/points` | sensor_msgs/PointCloud2 | depth kamera buludu |
| `/dron/depth_camera/depth_image` | sensor_msgs/Image | dərinlik görüntüsü |
| `/dron/follow_stats` | std_msgs/Float64MultiArray | izləmə statistikası |
| `/dron/follow_status` | std_msgs/String | follow statusu |
| `/dron/follow_markers` | visualization_msgs/MarkerArray | izləmə xətti/marker (RViz) |
| `/dron_target/odom` | nav_msgs/Odometry | hədəf dron odometry |
| `/dron_target/cmd_vel` | geometry_msgs/Twist | hədəfə sürət əmri |
| `/dron_target/enable` | std_msgs/Bool | hədəf nəzarətçisi enable |

## Tuning

- **Daxili döngə** (stabilləşdirmə): `model.sdf`-də `MulticopterVelocityControl`
  gain-ləri (`velocityGain`, `attitudeGain`, `angularRateGain`).
- **Xarici döngə** (mövqe): `mission.yaml`-də `kp_xy`, `kp_z`, `kp_yaw`,
  `cruise_speed`.
- **Fizika**: kütlə/ətalət `model.sdf`-də, motor sabitləri (`motorConstant`,
  `momentConstant`, `maxRotVelocity`) həm motor plaginlərində, həm də
  `rotorConfiguration`-da eyni olmalıdır.

## Problemlərin həlli

| Simptom | Səbəb / həll |
|---|---|
| RViz-də "Detected jump back in time" xəbərdarlıqları, dron qəribə yerə enir | Eyni ROS domenində iki simulyasiya işləyir (iki `/clock`, iki `/dron/odom`). Köhnə launch-u bağlayın; hər launch-u ayrı domendə işlədin (`export ROS_DOMAIN_ID=72`). Launch artıq `GZ_PARTITION=dron` ilə Gazebo transport-u da təcrid edir. |
| `teleop_keyboard ... process has died, exit code 1` | Node TTY tələb edir. `teleop:=true` ilə launch edin (xterm açılır) və ya öz terminalınızda `ros2 run dron_control teleop_keyboard`. |
| Gazebo GUI açılmır / "failed to create dri2 screen" | Intel+NVIDIA laptop: `nvidia:=true` əlavə edin. |
| `gz topic` ilə topic-lər görünmür | Gazebo transport partition-ı: `GZ_PARTITION=dron gz topic -l`. |

## Test edilib (headless, ölçülmüş nəticələr)

- **Follow rejimi (çoxdövrəli):** hədəf dairəvi marşrutu sabit uçur (1.0 m/s,
  2.2 m ±0.4); izləyici maneələr arası **0.5-1.2 m** izləmə xətası ilə
  izləyir, qaçma manevrlərində xəta müvəqqəti ~3-5 m olur, sonra bərpa olunur.
  Sürət uyğunlaşması: izləyici hədəflə eyni sürətdə (1.0 m/s), catch-up
  zamanı 2.7 m/s-ə qədər. Toqquşma yoxdur (ən yaxın maneə ≥0.86 m).
- **Maneədən qaçma:** lidar 9.96 Hz, depth 9.98 Hz; izləyici sütunların
  yanından keçərkən yavaşlayır (0.1-0.9 m/s) və yan keçir.
- **Mission rejimi (regression):** qalxma 2 m → 4 waypoint → enmə (0.00, 0.15).
- **Servislər:** `~/start`, `~/land` işləyir.
- **Deteksiya/kilid:** `TARGET LOCKED ~2.3m` (həqiqi follow məsafəsi 2.5 m);
  RViz-də lidar buludu, maneə marker-ləri və trayektoriya screenshot ilə
  təsdiqlənib (bax `dron_follow_report.html`).
- **Teleop:** xterm pəncərəsində klaviatura ilə uçuş (əvvəlki mərhələdə
  5.8 m irəli uçuş test olunub).
- IMU 199 Hz, RGB kamera 29 Hz, TF `odom → base_link` (+ `dron_target/base_link`).

### Məlum məhdudiyyətlər

- Potensial sahə qaçması simmetrik maneələrdə lokal minimuma düşə bilər;
  hazırkı dünyada (5 sütun) problem yoxdur.
- İzləmə xətası qaçma zamanı artır — bu, qaçma vs izləmə trade-offudur;
  `avoid_influence_radius` kiçildikcə izləmə yaxşılaşır, qaçma sərtləşir.
- Lidar/dron öz rotorlarını görməsin deyə 0.45 m-dən yaxın nöqtələr
  filtrlənir (əks halda dron özünü maneə sanıb sonsuz yuxarı qaçır).