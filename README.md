# KUKA AGV Control Station

Windows Python/Tkinter cockpit for the KUKA test bench. The desktop has no
simulation mode: map position and graphs are based on received telemetry.
MQTT subscribes only; ROS telemetry uses the existing authenticated SSH
transport to the robot's ROS 2 Foxy container. No commands are sent simply
by connecting. The manual path is a commissioning aid, not a safety-rated
controller or replacement for an approved manual control device.

## Start

```cmd
python -m pip install -r requirements.txt
copy .env.example .env
notepad .env
python kuka_joystick.py
```

Copy the template only if you do not already have a local .env. Set
KUKA_ROBOT_HOST, KUKA_ROBOT_ID (numeric VDA serial), KUKA_SSH_USER,
KUKA_ROS_NAMESPACE and KUKA_SSH_PASSWORD. KUKA_MQTT_HOST defaults to the robot
host. Use quotes for passwords containing spaces or #. Process env overrides
the corresponding fields without shell expansion. The password is read for
the matching configured SSH host/user/namespace. An explicitly empty password
uses an existing SSH key/agent; an absent password prompts. The .env is
plaintext and ignored by Git; don't sync it to shared folders.

- **Application → Settings**: edit target, MQTT credentials and optional
  one-connection SSH password override in memory. Disconnect first to change
  settings. The file is never rewritten by the application.
- **Connect**: initiates ROS SSH and MQTT telemetry connections. The same
  button becomes Disconnect. Connection states remain separate.
- **Application → Diagnostics**: complete raw ROS/VDA JSON, status and
  control log with copy actions.
- **Live telemetry**: battery, voltage, reported linear/angular velocities,
  both wheel feedback channels, lift height and tray angle, with rolling
  30-second traces. Missing/stale values display as unavailable, not zero.
  Wheel and actuator fields retain reported units where firmware units are
  unverified. These are diagnostic reports, not a safety indicator.

### SSH prerequisites

The app rejects unknown or changed host keys; verify the robot's fingerprint
using the trusted device documentation before accepting in OpenSSH.
The user must already have authorized access to the ros2runtime container
via Docker or existing passwordless sudo -n docker permission. The app does
not change sudoers, robot firmware or persistent configuration.

## Manual commissioning

Select Real bench (default) for keyboard WASD (Q/E alias A/D) or mouse joystick, Real all
for WASD/Q/E chassis, Left/Right tray and Up/Down lift with one active axis,
Real tray for Left/Right, or Real lift for Up/Down. Physical key validation
remains distinct from canonical worker keys. Confirm the rated unloaded restrained stand, clear
hazard areas, verified independent safeguards and operator-attended hardware
E-stop. Connect, then explicitly prepare. In Real all select an axis and
press again after READY; a new task requires the preceding task to report rest.
No auto-start on connection. Lift requests are complete cycles; releasing the
key or losing SSH cannot cancel an accepted lift cycle. Do not rely on the UI
clear-input action as a hardware stop. Real bench and Real all start at
0.01 m/s and 0.01 rad/s. The continuous chassis sliders allow
0.01–1.8 m/s (forward/reverse) and 0.01–1.047 rad/s; the separate fixed pulse
commands remain at 0.03 m/s and 0.03 rad/s. Acceleration and lease/zero-request
logic are unchanged. Reconfirm the selected speed against the ratings of the
robot and test setup before preparing a session. Continuous physical input checking is supported on Windows; the
separate Bench pulse window remains bounded. Do not operate without
independent approved safeguards. The remote guards and transport are
unchanged by the cockpit redesign.

### Operator-reported travel test

On 2026-12-25 the operator reported successful travel at 1.0 m/s using a
locally modified application. This is a reported observation, not an
independently verified speed, stopping-distance or protective-field test.
On 2026-12-26 the operator additionally reported that the protective fields
were checked at the relevant speeds and worked correctly. No independent
field-test data was supplied. The continuous chassis command range reflects
the requested application limit, not a certified speed rating. Keep the
planner velocity parameters distinct from verified limits for remote manual control.
The angular command ceiling of 1.047 rad/s is taken from the supplied
motion planner XML (MaxVelocityRot); the new angular range has not been
independently tested on hardware. The separate tray and lift controls are
unchanged.

## Robot-up map and draft waypoints

The robot stays upright at screen centre. The viewport applies the inverse
reported heading and position to all world coordinates. The SVG icon is a
stylized top view fitted inside the 980 × 650 mm chassis extent from the
supplied KUKA configuration. Both the localized and provisional robot-up
point-cloud views scale it in pixels per metre with the grid and zoom.
The schematic assumes the reported pose is the chassis centre; the outline
is not a CAD collision model, payload footprint or safety field. The
unregistered raster views deliberately show no localized robot. The real trajectory
comes from fresh localized RobotStatus samples (agv_x/y/h); no extrapolation
or simulated movement is used. If localization or map ID becomes unavailable,
the map freezes with an explicit label. On map/target changes, drafts and
trajectory are cleared. Zoom with the buttons or mouse wheel.

The Connect button also starts a read-only NNG subscriber at
`tcp://<Robot SSH host>:5573` (native mapping preview, no additional SSH login).
Install the updated requirements first. While the native mapper is active,
the Navigation panel reports received frames and their age. **Map → Save NNG
samples…** exports up to 10 latest complete messages (32 MiB total, maximum
16 MiB per frame) plus up to 8 recent non-empty grid messages (separate 32 MiB budget) to a local ZIP with a manifest. Grid messages remain captured even after ordinary frames rotate out. Diagnostics → NNG mapping
shows counters and a hex prefix. Disconnect stops the subscriber and retains
the last capture until a new connection or target change. The NNG reader sends no mapping commands. The observed `protobuf/map_raw` envelope contains repeated XY float32
records. Ten captured stationary frames decoded successfully (1016–2116
points per frame). Navigation automatically shows the latest decoded point
cloud when **SLAM preview** is checked; uncheck it for the original localized
map. The preview freezes when its last decoded frame is older than three
seconds. Its center and orientation use the pose-shaped field provisionally;
its moving-pose semantics, units and transformation into the global map
still need verification. Points are sensor/map preview samples, not occupied
cells or evidence of free space. Draft waypoint clicks are disabled in this
view; no routes are dispatched and no map data is sent back to the robot.

The recovered MapStreamMessage schema also decodes grid dimensions, resolution,
offset, map bytes, global flag and QR/reflector features. If the raster has
exactly width × height bytes it is shown as an unregistered grayscale image
(no robot icon or route overlay). Actual live raster payloads have not yet
been observed; synthetic tests exercise this path. Unknown encoding is not
interpreted. **Map → Stationary cloud accumulation** optionally combines
quantized XY samples at an approximately unchanged provisional pose
(bounded to 12,000 points; resets on pose change or data gap).
Reset it explicitly between mapping sessions. This is diagnostic only,
not moving-frame registration or an occupancy map.

**Map → Open saved KUKA map (YAML/PGM)…** opens an offline grayscale raster
from a flat OEM YAML and sibling P5 PGM. Extract the map archive into a
directory, then select the YAML. Click to mark local draft points; undo/clear
and export a separate unregistered preview JSON. Use **Place robot reference**
and click the image to place a manual 980 × 650 mm chassis mockup; rotate with
the ±15° buttons (image-up reference heading). Its metric size follows the
raster scale/resizing and the 1 m ruler. The mockup is not a localized pose,
a clearance check or included in exported routes. It cannot be imported as a
VDA mission and no robot pose or map ID is inferred from the filename.

The SLAM layer is prepared for an occupancy-grid adapter. Use **Map → Import occupancy map**
for a local JSON file with this schema (illustrative data only):

```json
{
  "map_id": "example_room",
  "width": 3,
  "height": 2,
  "resolution": 0.05,
  "origin": [0.0, 0.0, 0.0],
  "data": [100, 100, -1, 0, 0, 100]
}
```

Data is row-major from the grid origin, resolution in metres, origin
[x,y,yaw] in the same frame as the reported pose. The layer shows occupied
cells (>=50); unfilled space is not proof of traversability. Only a matching
reported map ID permits the imported layer to display. Extremely dense maps
may show a truncated layer until zoomed in. There is no collision checking,
path planning or autonomous dispatch.

Click on a fresh localized map frame to create a numbered **local draft**
waypoint; straight connecting lines are only a preview, not a planned path.
Menu Map provides clear and JSON export of draft world coordinates. No
point publication, ROS action, VDA order or navigation task is sent.
A future integration must verify the live map source, frame, route planning
and approved robot task interface separately.

## Native mapping control

Open **Navigation → Mapping…** (also Map → Mapping control). This separate
modal panel uses the existing SSH session; the NNG preview remains receive-only.
Enter the exact map name, app ID and map ID. The initial values
`TechVill_Lab_01 / 1 / 1` are from the previously observed test session,
not inferred from the current robot. Confirm or change them before commands.
Use a new name for a new map and retain a backup of existing robot maps.

- Refresh status calls `MappingModuleStatus` and displays raw status/progress.
- Start Mapping sends OEM command 1 only when the module reports idle.
- Stop Mapping sends OEM command 2 only when mapping reports active and the
  app ID matches. For an existing session, confirm its original name/map ID
  manually; status cannot verify those fields.
- Generate Map sends OEM command 3 only after an accepted Stop for the same
  identity/SSH session and fresh idle status. Start/Generate refuse a name
  already present under /opt/robot/map. Unknown state or timeout does not retry.
  If this firmware reports a different stopped state, inspect the raw status.
- Save Map reads matching native files (PGM, YAML, XML, PNG, JSON) from
  /opt/robot/map and saves a local ZIP (16 MiB maximum, no overwrite).
  If an 8-bit P5 PGM exists, the panel shows its native raster without
  registration to the robot's global coordinates.

An accepted service response does not imply mapping/generation has finished;
refresh status and verify files. The panel does not start automatic traversal,
move the chassis, switch maps, modify configuration or dispatch tasks.
Mapping can continue after closing the panel or disconnecting. Use the existing
OEM approved supervised mapping workflow; the manual bench mode remains
unchanged and is not a room-navigation mode. The live preview is the latest
native mapper point frame and does not synthesize an accumulated occupancy map.
Full native map generation/export still requires verification on the robot.

## Offline verification

```cmd
python kuka_joystick.py --self-test
```

Tests include ROS/MQTT decoding, connection configuration, existing manual
control leases and guards, viewport transformations, occupancy-map validation,
local draft isolation and stale telemetry. Legacy isolated simulator modules
remain as offline regression-test fixtures; they are not instantiated by the
desktop app. Real hardware and Windows Tk rendering require separate testing.

## VDA 5050 mission preparation

**VDA 5050 → Route & lift tasks…** opens the local mission editor. In a
verified localized map frame, click the desired points and then choose
**Use map points**. Alternatively enter explicitly measured map coordinates
for an offline draft. Select a visit, choose Transit, Lift up or Lift down,
and press Update. Repeat transit appends a previously selected point without
repeating its lift intent; reorder visits to return through junctions.
Save/Open mission draft preserves the map ID, point IDs and visit order.
Even/odd sequence IDs prepare node/edge ordering, but the JSON is a custom
local draft format, not a publishable VDA 5050 order.

The second tab shows the connection, current VDA state/map ID and exactly
the advertised factsheet actions (including scopes and parameters). Export
VDA reports saves the received evidence, including retained status and sample
age. Broker connection alone does not establish that the AGV is online.
A retained report is not evidence of live state.

**VDA 5050 → Native SLAM mapping…** opens the existing native KUKA mapping
panel. VDA map-management actions concern prepared maps; they are not a
standard interface to start lidar SLAM recording. Continue mapping via the
native panel and NNG preview. The SLAM preview is provisional and cannot
be used as route coordinates.

No action names or parameters are guessed: VDA pick/drop actions can have
vendor- and station-dependent behavior; they are not automatically equivalent
to LoadTray. No map activation, VDA order publish, automatic lift or driving
is enabled by this release. Before adding dispatch, verify a generated and
registered map, matching ROS/VDA frame and graph, firmware action capabilities,
correct lift semantics, position accuracy, safety integration and independent
stop behavior. Existing manual bench controls remain separate.

## Reported work mode

The header displays the actual reported operating mode and its source.
Fresh ROS RobotStatus.mode is the primary controller report: 0 automatic,
1/2 manual, 3 debug, 4 T2, 5 T1, according to the installed IDL.
AppRunningStatus.device_status == 0xE is secondary evidence of manual mode;
its other task states are not treated as automatic. Fresh, non-retained,
matching VDA state reports supply operatingMode when available. Disagreement
is shown explicitly; missing or stale data becomes unknown. This is not a
safety indication or proof that an order can be executed.

**Смена режима…** opens an operator-guided mode selection and telemetry
confirmation dialog, disarming desktop input. It sends no mode-changing
request: the available SwitchSchedulePlatform changes production/testing,
not manual/automatic; the firmware's remote work-mode service has not yet
been authenticated. CommonCMD forced-offline/restore is not assumed to be a
work-mode selector. ConnectApp request_cmd 1/2 means connect/disconnect and its
result only acknowledges receipt; it is not assumed to change work mode.
Use only the approved local KUKA mode selector after
checking commissioning conditions. No automatic orders are sent.

## Offline frontier exploration preview

In **Saved map**, place the manual robot reference and select **Plan exploration
(offline)**. Blue marks the candidate centerline and viewpoint; purple marks
the associated free/unknown boundary. The algorithm searches through exact
white pixels only, treats gray 128 as unknown, and blocks all other shades and
the map exterior. It uses a conservative square around the chassis
circumscribed circle plus a 0.10 m illustrative buffer. This buffer is not
a safety clearance or stopping-distance estimate. The observed percentage is
the proportion of exact white and black pixels in this raster, not room coverage.

The planner uses four-connected reachability and prefers a reachable viewpoint
near a boundary. It reports when the footprint is not fully within known free
space or no candidate is reachable. It is not a visibility model, motion
planner, or collision certification. The preview is never exported as mission
points or sent to VDA/ROS. A new reference position invalidates the plan.
Actual autonomous mapping needs a verified live occupancy raster and mapper pose
in a common frame, approved navigation integration, and validated protective
functions on the real vehicle. The offline preview does not enable movement.

## Sensor Fusion (offline)

Application → **Sensor Fusion (offline)…** opens a recording-analysis window.
Install updated requirements (NumPy). Open the JSONL or JSONL.GZ recorded from
the four ROS topics. It reports source-timestamp rates, arrival age (where
stamped), exact same-timestamp duplicate sensor values, stationary sample
statistics, pose extent, and raw localization-quality tuples. Source and
receive clocks must agree for age estimates. The unstamped extended pose
uses receive time only. Zero variance is not an uncertainty estimate.

The separate **Synthetic EKF** tab compares a deterministic artificial
unicycle trajectory, biased odometry, and an EKF corrected by independent
synthetic position/yaw observations. Q/R are illustrative simulation settings,
not KUKA calibration. The real recording is never passed through the synthetic
filter or published; dynamic calibration, independent measurements and frame
validation are still necessary. No ROS/MQTT commands or map registration.

## Auto Mapping simulation

Map → Auto Mapping (SE2 simulation) opens the deterministic synthetic
two-room scenario (0.2 m cells). The planner receives only observed cells
and an ideal simulated pose. An ideal centre-mounted 360-degree ray sensor
reveals true cells until an obstacle or its approximately 4.4 m range;
this is not the physical dual-LiDAR configuration or an ICP simulation.

Find a target, optionally choose another proposal, and confirm the route.
Each confirmed SE(2) primitive is checked against the observed raster and
followed by a synthetic scan. The oriented body, trace, candidate route,
frontiers, coverage and newly observed cells are displayed. At the end of
the route a new plan is proposed automatically, but requires fresh operator
confirmation. Pause, resume and single-step affect only confirmed virtual
motion. An unproductive frontier is excluded until new observations change
the raster. Limits: 100 planning attempts and 10,000 recorded poses.
Termination with no candidates does not imply full coverage.

No commands or navigation targets are published, no real map is opened
or edited by this simulator. It does not certify real free space, braking,
sensor coverage or safety. PlanningStatus is optional read-only telemetry;
missing/stale records are shown as such. Live mapping and manual control
remain independent existing windows.

## Live SLAM exploration (preview)

Connect the existing NNG subscriber while native mapping is running, then open
Map → Live SLAM exploration (preview). The window reports native grid-frame counts.
Freeze a fresh grid-bearing frame (up to 3 seconds old); its raster, pose, offset and
source timestamp remain together. Point-only frames are not treated as occupancy.
Only a bounded raw grayscale raster with at least one 0/128/255 cell and at most
250,000 cells is accepted. Intermediate shades are unknown for planning.
Click a reference pixel or select the **unverified** projection hypothesis (offset
as lower-left corner, rows top-down). Plan a known-free frontier candidate using
the same footprint erosion as offline exploration. Results are snapshot-local
pixels, never navigation targets. No command, map switch or actuator API is used.
The raster coding and coordinate convention require validation with an actual
grid-bearing capture; this is not a safety or localization check.

## Map Manager (offline)

Map → Map Manager opens a flat native TAR.GZ/ZIP map bundle or a YAML with
same-stem sibling files. The manager reads PGM/YAML, optional FeatureMap XML,
VERTEX2/ROBOTLASER70/71 records and EDGE2 endpoints from textual BIN, and checks
JSON syntax if supplied (no vendor schema or registration is implied).
It shows saved vertices, scan endpoints and sampled rays; a captured NNG ZIP can
be overlaid using a translation-only hypothesis anchored to a selected vertex.
The endpoint match is a descriptive fraction of all points within 15 cm of a
black cell (raster-cell distance), not a localization estimate or validation.
The scan that generated a map is not independent evidence. A manual pixel or
saved vertex can be used to preview a frontier path; unknown and non-white
pixels remain blocked. Intermediate grays in native live raster previews are
preserved for display and normalized to unknown only for planning; completely
unrecognized palettes remain rejected. No map installation, navigation dispatch,
or robot commands are available in this window.

## Online Mapping (receive-only)

Map → Онлайн-картография (просмотр) uses the existing NNG subscriber at
TCP 5573. It does not start mapping, edit configuration, activate maps or
send motion commands.

- Live cloud: current mapper-local points and discrete reported pose hints;
  optional bounded point deduplication only while the pose hint remains
  within 5 mm / 0.005 rad of its initial anchor. Reset on gaps, pose
  changes, reader replacement or backwards timestamps. No cross-pose fusion.
- Native raster: exact latest fresh raster from the mapper, if present.
  Unknown cells include intermediate gray shades. Amber pixels are
  free/unknown boundaries, not certified reachable viewpoints.
- Freeze a snapshot, select a manual pixel reference in the raster and
  request a four-connected footprint-eroded frontier route (existing BFS
  planner). No route is generated from a point-only stream.
- Save diagnostic ZIP with original PGM bytes (if present), CSV points
  (if present) and JSON provenance. Cloud/raster source sequences and
  timestamps are separate, not assumed synchronized. This is not a
  loadable navigation bundle.

Live frames expire after 3 seconds. Freeze is explicitly labeled as a
snapshot. No sensor ray origins or coordinate registration have been
verified; scan matching, ray clearing and cross-pose probabilistic
occupancy fusion are intentionally not enabled.

## Guided SLAM (operator draft)

Map → Guided SLAM (план оператора) is a separate frozen-map editor.
Open a saved native map bundle/YAML or capture a fresh NNG native grid.
Place a manual **Старт**, add ordered **Цели** (up to 20), then optionally
draw allowed and forbidden polygons (up to 8 per kind; 3–24 vertices).
Complete each polygon before planning. With no allowed polygon the entire
raster is eligible; forbidden polygons always take precedence.

A four-connected A* preview visits the goals in the selected order.
Only exact white cells are free. The allowed mask is conservatively
eroded at polygon boundaries and by the square chassis clearance
(980 × 650 mm bounding circle plus illustrative 10 cm buffer).
Unknown, intermediate grayscale, occupied cells, map exterior and
forbidden areas are blocked for the entire assumed footprint.
If a goal is blocked or unreachable, the planner stops at the last
completed goal, reports the remaining goals as pending and does not
invent a route through unknown cells. The calculation is bounded to
250,000 raster cells and 500,000 total expansions.

Every map replacement clears the annotations with confirmation:
there is no verified cross-frame registration. A point-only NNG
stream cannot be used for planning. Save optional JSON with pixel
drafts and raster hash; deliberately no executable waypoints.
No motion commands, map switching or automatic execution.

### Guided execution and live observation

In Guided SLAM, choose **Симуляция**, click operator goals, and choose
**Исполнить (симуляция)**, **Пауза** or **Шаг**. This synthetic two-room
world adds idealized ray observations after each discrete cell step.
It recalculates a route using the updated raster before each step.
For goals not yet reachable, it can approach a reachable cell closer to
the selected goal, without moving into unknown cells or choosing any
unrequested room/frontier. If blocked or no closer point exists it waits
for another operator decision. A repeated state or step limit also stops
the simulation. This is a grid model, not a physical driving controller.

**LIVE KUKA…** opens the receive-only online viewer without replacing
the editor draft. Automatic layer selection displays the latest fresh
native raster, or the current NNG cloud when no grid is available.
Frontier highlighting defaults to off. Native rasters up to 4M pixels
can be viewed; the 250k-cell planning limit is unchanged.
Every grid replaces the preceding snapshot, never guessed alignment or
free-space fusion. Movement must be performed separately via a validated
manufacturer-supported control procedure. Neither mode emits commands
to the KUKA chassis or starts a mapping session.

### Synchronized mapping diagnostic (read-only)

From the desktop checkout with its existing connection settings and SSH host key:

```powershell
python record_mapping.py --seconds 60 --output kuka_mapping_diagnostic.zip
```

The existing native mapping session must be running to receive NNG data. This
tool never starts/stops mapping, changes configuration, or issues robot commands.
It subscribes to ROS through the existing Docker SSH permissions and receives
native NNG frames on port 5573. Wait for "ROS ready". Keep the robot stationary
if a fault remains; a dynamic recording must use the separately approved
operator procedure. A stopped mapper can legitimately produce zero NNG frames.

The ZIP contains full ROS odometry, IMU, localizer poses, operational status,
ROS mapping metadata (large grid/cloud payloads omitted), raw NNG frames and
a manifest with counts, dropped-record flags, and provisional decoded hints.
Source stamps are retained alongside robot and PC receive timestamps; PC times
do not establish exact source synchronization. No coordinate transform or
navigation readiness is inferred. Existing output files are never overwritten.

### Штатное состояние RobotControlManager (RCM)

В меню Application → «Штатное состояние RCM…» открывается отдельное окно
телеметрии. Оно подключается только NNG SUB к адресу робота на TCP 5571;
сокетов REQ, отправки команд и действий с картой нет.
Формат `0b RobotStatus + RobotState protobuf` установлен статически по
переданному бинарнику RobotControlManager 2.4.2.HF1. Фактический поток
на роботе ещё нужно проверить. Окно показывает MapStatus, LocalizerStatus,
TaskStatus, ошибки приложения и маршрутизации, счётчики сканов и свежесть.
Прогресс и match_rate выводятся как исходные числа, без предположений
о шкале; координаты не привязаны к навигационной карте. Отсутствующий
подобъект не заменяется нулевым; нулевые скаляры внутри имеющегося
сообщения являются стандартными значениями proto3.
Если кадры приходят, но не декодируются, сохраните ZIP через окно:
он содержит исходные сообщения и отметки времени приёма (до 10 кадров,
32 МиБ). Отчёты старше 3 секунд скрываются, это порог интерфейса,
не критерий безопасности. Для фактического движения этот канал не используется.

### Готовность и согласование SLAM (диагностика)

Map → «Real Mapping — диагностика…» (или Application → «Готовность и согласование SLAM…»). Окно показывает все
наблюдаемые условия предварительной проверки шасси одновременно, включая
тип ошибки, состояние зарядки, заряд, напряжение, скорости и свежесть
телеметрии. Это диагностическое отражение требований стенда, не допуск
к движению: реальный preflight, проверка физического стенда, подтверждение
оператора и проверки DDS остаются неизменными. Неизвестные/устаревшие поля
маркируются отдельно. Порог 30% и диапазон 48–50 В — ограничения нашего стенда,
не заводская спецификация.

Пусконаладочная телеметрия показывает сырые режимы приложения, ID карты, качество
локализации, FPS, map_match_rate, pose_confidence, pose_source и состояние
планировщика по отдельным источникам с контролем свежести. Кнопка
«Копировать диагностику» собирает текущие показания и все условия стенда
в текстовый отчёт. Real Mapping здесь — только диагностика, не режим движения.

Отдельный read-only запрос MappingModuleStatus через существующий SSH
сопоставляется с актуальным NNG RobotState на порту 5571. Пустой protobuf
MapStatus отличается от заполненного; шкалы прогресса не сравниваются,
привязка карты и идентификатора сессии не предполагается. Можно обновлять
статус вручную либо включить опрос с интервалом 8 секунд после ответа.
Запрос также показывает пассивный снимок DDS /cmd_vel без создания издателя.
При несвежих данных или разнице времени приёма свыше 5 секунд выводится
«неизвестно». Никаких команд движения, изменения конфигурации, запуска
картографии или переключения карты в этом окне нет.


## LiDAR Viewer (read-only diagnostics)

**Map → Лидары — просмотр…** opens the robot-relative diagnostic viewer through the authenticated ROS SSH connection. Both lidar frames are read from POSIX SHM in ros2runtime; the temporary process subscribes to raw odometry and sends up to 5 local diagnostic frames per second. It publishes no ROS messages or motion commands. Close other control, mapping and camera windows first; test with the robot stationary.

- Front/rear layers, points or 5 cm hit raster, zoom, raw odometry trail and JSONL recording.
- Freshness, frame skew and valid range filtering; schematic body and configured lidar offsets.
- JSONL stores received frames (up to 5 Hz, not original 30 Hz), compact little-endian header + ranges + intensities encoded in base64, and raw odometry. `lidar_protocol.parse_record` decodes the data offline after adding the `KUKA_LIDAR ` prefix.
- This is not a navigation map, collision detection, approved safety device, or replacement for KUKA SLAM. Unobserved cells are unknown. Actual SSH/GUI deployment requires a stationary robot test; atomic SHM consistency is not guaranteed by the best-effort duplicate read.

Tests: `python -m unittest discover -s driver_tests -p test_lidar.py`.

### Зарядная станция (экспериментальная диагностика)

В LiDAR Viewer включите **Зарядная станция (диагностика)**. На неподвижном роботе
выберите на скане предполагаемый центр контура, укажите начальный угол шаблона
в градусах в системе робота и нажмите **Снимок + анализ**. Подгонка выполняется
в фоновом потоке по одному свежему заднему скану около выбранной точки
(±20 см, ±20°). Контур и точки выводятся из одного фиксированного кадра;
**Живой скан** возвращает поток. Анализ не использует передний лидар или одометрию.
В комплект включена геометрическая часть предоставленного пользователем
`charge_line.xml` (Cradle43FWD); свободная зона показана пунктиром как часть
шаблона, её фактическая свободность не проверяется.

Покрытие — доля поддержанных точками образцов по пяти группам, а RMS ограничен
порогом 22 мм. Проверяются оба выступа, но пороги 55% на группу и 72% в среднем
экспериментальные, не параметры KUKA. Совпадение может быть ложным;
частично закрытый контур может не распознаться. Результат — локальная
геометрическая гипотеза, не достоверная поза для парковки.
Дополнительно пассивно отображаются свежие `object_result` и `object_pose`,
если штатный детектор сам их публикует; системы координат и шкалы score
не приравниваются. JSONL сохраняет эти сообщения вместе со сканами.
Интерфейс не активирует детектор, режим картографии или зарядку, не меняет
локализацию и не передаёт целей роботу.

Тесты: `python -m unittest discover -s driver_tests -p test_dock_diagnostics.py`.

### Офлайн-сравнение отражений из mappinglog

Map → «Mappinglog — фильтр наблюдений…» открывает локальную запись
ROBOTLASER70/71, без SSH, DDS или NNG. Слева — все валидные отражения,
справа — те же ячейки с классификацией. Используются записанные позы
лидаров в одометрической системе (не исправленные SLAM-позы), сетка 10 см,
дальности от 5 см до 15 м, исключая измерения на максимальной дальности.
Голоса объединяются в секундные интервалы; лучи прорежены 1:4 для оценки
пересечений, все валидные конечные точки сохранены. Буфер у концов лучей
и соседние наблюдаемые ячейки исключаются из голосов пересечения.

Бирюзовый — наблюдение в ≥3 интервалах без противоречий; оранжевый —
≥3 интервала с пересечением и больше пересечений, чем отражений; серый —
недостаточные или смешанные сведения. Синий — записанные позиции лидаров.
Противоречия возникают также от дрейфа одометрии, края объектов и ошибок
регистрации, поэтому они не доказывают движение человека. Чёрный фон
не обозначает свободное пространство. Окно не создаёт навигационную
карту, не удаляет препятствия из штатной карты, не меняет параметры
сенсоров и не отправляет команды роботу.


### Картография в главном окне (диагностическая запись)

В Map → «Картография — начать/остановить» или кнопка «Картография»
в панели Navigation запускает пассивное чтение LiDAR SHM и odom_raw
через уже подключённый SSH. Наблюдения накапливаются в локальной системе
первой одометрической позы, с проверкой свежести и разницы меток до 50 мс,
сеткой 10 см и пределами размера/длительности. Разрыв данных, смена
системы координат или скачок одометрии останавливает накопление. Цвет
показывает повторяемость, а не гарантированную занятость. Прореживание
визуализации больших записей не меняет данные записи.

Остановите запись, затем Map → «Сохранить диагностическую карту…»:
формат *.diagnostic.json намеренно не совместим с импортом навигационных
карт; он содержит ячейки наблюдений и одометрический след. Старые карты
робота, условия допуска движения, штатный MapperMain и сенсоры не
изменяются. Для навигации требуется отдельно проверенная и штатно
зарегистрированная карта с достоверной локализацией. Режим не разрешает
перемещение на полу и не запускает движение автоматически.

### Live SLAM preview (картография)

Кнопка «Картография» теперь дополнительно совмещает синхронные сканы
двух лидаров с локальной подкарточной историей (до четырёх принятых
кадров), используя существующий ICP и одометрию как начальное приближение.
Обновление ограничено интервалом 350 мс. Отклонённые ICP кадры не меняют
растр или опорные сканы. При отсутствии надёжной геометрии остаётся
прежний диагностический слой. Растр 5 см, ограничен 250 000 наблюдавшихся
ячеек, лучи прорежены до 160 на лидар и ограничены 15 м. Накопление
свидетельств отражения и пересечения лучом уменьшает устойчивость
временных препятствий, но не распознаёт людей и не гарантирует свободу
проезда. Чёрный — занято, белый — наблюдалось свободным, серый — неизвестно.

После остановки записи Map → «Сохранить SLAM-растр (ZIP)…» сохраняет
PGM и JSON происхождения с началом координат и разрешением. Это локальный
предпросмотр, не готовый пакет KUKA. Loop closure и глобальная оптимизация добавлены (см. ниже).
Проверка записей реального помещения и штатная регистрация ещё не выполнены. Активация карты и команды движения отсутствуют.

### Замыкание петель (экспериментально)

При записи SLAM сохраняет граф SE(2) (шаг узлов 18 см или 0.12 рад) и
локальные лучи принятых наблюдений. При возвращении в район старого узла
(не менее 2 м пройденного пути, близкая ориентация) ищутся согласованные
двунаправленные ICP-соответствия. Кандидаты, согласованные только в одном
направлении, с малым перекрытием или несовместимыми оценками отклоняются.
Число узлов и петель отображается в главном окне.

После штатного нажатия «Стоп записи» выполняется ограниченная оптимизация
графа с фиксированной первой позой и полное повторное накопление растра
по исправленным позам. Пока рабочий поток не закончил, экспорт недоступен.
При невозможности оптимизации, чрезмерной деформации, неполной истории
(лимит 240 узлов, 1800 наблюдений, 20 ограничений петель) или превышении
лимита карты сохраняется исходный растр. На длинной или симметричной
траектории петли могут не обнаружиться или быть неоднозначными; результат
требует проверки реальными данными. Флаг loop_closure в ZIP показывает
именно применённую коррекцию, а не только найденные кандидаты. Процесс
не меняет карты робота, локализатор или параметры движения.

### Фронтиры SLAM и симуляция маршрута

Во время или после картографии: Map → «SLAM — фронтиры и симуляция…».
Окно использует только замороженный локальный растр 5 см и последнюю
записанную позу SLAM (не глобальную локализацию). Границы — наблюдавшиеся
свободными ячейки, соседние с неизвестными, сгруппированные в 8-связные
компоненты; группы меньше примерно 30 см суммарной длины исключаются.
Перед кластеризацией требуется локальная двумерная поддержка свободных
клеток (при 5 см — минимум 11 из 25 вокруг границы), что отфильтровывает
одиночные тонкие лучи из фронтиров, не изменяя исходный растр.
Предпросмотр использует решётку SE(2): координаты центров ячеек и восемь
ориентаций с шагом 45°. Прямоугольник 980 × 650 мм увеличен на 10 см
с каждой стороны для предпросмотра; дополнительно учитывается площадь
клетки. Доступны продольные шаги вперёд/назад и развороты на месте.
Повороты проверяются по промежуточным углам с консервативным запасом,
прямые шаги — по перекрывающимся конечным отпечаткам корпуса.
Только наблюдавшиеся свободными (белые) клетки разрешены; неизвестные,
занятые и внешние клетки блокируются. Если начальная поза или разворот
до ближайшего дискретного угла не помещаются, маршрут не строится.
Записанная поза представлена центром соответствующей ячейки; это
дискретное приближение, не проверка фактического положения шасси.

Из достижимых состояний выбираются до шести точек, близких к фронтирам,
с учётом количества различных непосредственно соседних неизвестных ячеек
и стоимости пути (включая повороты). Это грубая оценка новой информации,
не модель видимости и не прогноз освобождения пространства.
Поиск — ограниченный Dijkstra по SE(2), до 150 000 состояний и карты до
250 000 пикселей. При исчерпании бюджета результат помечается неполным.
Клик по снимку задаёт только условный старт, список углов позволяет
сменить его ориентацию. «Поза записи SLAM» возвращает исходную отметку.
Симуляция показывает точную последовательность уже рассчитанных
SE(2)-поз: синие стрелки — движение вперёд, сиреневые — назад,
оранжевые круги — развороты на месте, зелёная линия — пройденная в
симуляции часть. Подписаны старт, цель и отдельно поза записи, если
старт условный. При запуске проверяется соответствие выбранному
старту и его углу; контур начинает с первой позы, линейно
интерполирует только соседние примитивы и заканчивает в последней
позе. Угол интерполируется по кратчайшей дуге — без срезания углов
маршрута. Кнопка «Стоп» прекращает только анимацию.
«Старт с зарядки (условно)» позволяет оператору обозначить записанную
позу как зарядную станцию. Если маршрут с этой позы недоступен, выберите
условный выход кликом в наблюдавшейся свободной области, задайте угол
и выберите цель. При запуске контур появляется на записанной позе и
ждёт кнопки «Условно перенести к выходу». Оранжевый пунктир обозначает
разрыв между позами, а не траекторию распарковки: его нельзя проиграть
как движение, он не входит в длину маршрута. Кнопка переносит только
виртуальный контур к первой рассчитанной позе, откуда начинается
анимация SE(2). Если записанная поза совпадает с началом допустимого
пути, переход не нужен. Зоны и проверки проходимости не ослабляются.
Выход с зарядки и возвращение на неё ещё не рассчитываются.
Длительность — условный темп изображения, не расчёт скорости,
динамики или торможения реального робота. Симуляция не имитирует
новые сканы и не обновляет карту.
После завершения анимации «Следующая цель» сохраняет этап зелёной
линией с номером, переносит начало планирования в последнюю позу
(включая угол) и исключает уже посещённый фронтир из списка на том же
снимке. Другую цель можно выбрать вручную, затем вновь запустить
симуляцию. Приоритеты и запреты остаются неизменными. Отображается
суммарная длина сохранённых этапов в метрах и углы разворота.
Если следующих целей нет, это не означает, что всё помещение исследовано.
Изменение зон или стартовой позы сбрасывает цепочку. При старте от
зарядки условный разрыв сохраняется на рисунке, но не учитывается как
движение: повторной распарковки между этапами нет.
Настоящий снимок не расширяется от виртуального движения: нужны новые
измерения LiDAR. Для моделирования расширения с известной синтетической
геометрией остаётся
существующий Map → Auto Mapping (SE2 simulation). Маршруты не экспортируются
в управление и не разрешают движение; защитные поля и реальная
проходимость не проверяются.

На остановленном снимке доступны режимы «Старт», «Приоритет» и «Запрет
исследования». Для зоны выберите режим и перетащите мышь по карте —
прямоугольник включает все указанные клетки. Синяя заливка обозначает
приоритет; красная — запрет. Приоритетные фрагменты фронтира отделяются
от соседних обычных фрагментов и идут первыми среди достижимых целей
(★ в списке). Для направления в неизвестное помещение включите в зону
саму наблюдавшуюся границу или непосредственно соседние неизвестные клетки.
Приоритет никогда не расширяет свободное пространство.

Запрет исключает клетки из свободной области для проверки всего корпуса
и промежуточных углов поворота; неизвестные клетки внутри запрета не
участвуют в формировании и оценке фронтиров. Запрет имеет приоритет
над пересекающейся синей зоной. До 16 прямоугольников, удаление последней
зоны или очистка всех; любое изменение пересчитывает маршруты.
Зоны привязаны к текущему остановленному снимку и не переносятся при
замене снимка или закрытии окна. В живом режиме редактирование отключено.
Это ограничения офлайн-планировщика, не защитные зоны контроллера и
не маска записи LiDAR: зоны не стирают, не фильтруют и не скрывают
фактические сканы, полученные при ручном перемещении.

При активной записи окно немодальное, читает только неизменяемые снимки
существующей записи примерно раз в две секунды (после завершения текущего
расчёта), показывает номер обработанного снимка и пересчитывает черновые
цели. В живом режиме условный старт и симуляция отключены. После
остановки и финальной обработки графа окно становится просмотром снимка.
Ни один маршрут не передаётся роботу.

Оранжевый ориентированный прямоугольник — предполагаемый контур
980 × 650 мм при допущении, что SLAM-поза соответствует центру корпуса.
Отмечены положения двух лидаров из EXTRINSICS; фиолетовым показаны
неизвестные ячейки с центром внутри этого контура. Они не очищаются
и не считаются свободными; это диагностическая геометрия, не маска
реальных слепых зон или сигнал безопасности.
