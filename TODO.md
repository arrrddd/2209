# UMPI (TÜBİTAK 2209-A) — Master Actionable TODO List

> **Workspace:** `/home/arda/source/2209`  
> **Sources:** `arda_demir_projesi.pdf` (Proposal), `PROJECT_ANALYSIS.md`, `reports/umpi_progress_report.pdf`, and live codebase verification (`22 Nov 2026`).  
> **Legend:** `[ ]` Remaining task | `[~]` Partially done (see note) | `[x]` Verified complete in current codebase

---

## 1. Mekanik, CAD ve URDF Eksikleri (`İP-1`) — **COMPLETE**

- [x] **1.1 İkinci Ekipman Modülü (In-Situ Değişim İçin)**
  - **Done:** Created `build_option_b_sensor_payload()` in `cad/generate_three_nasa_options.py`, exported `object_descriptions/meshes/payload_sensor_cam.stl` (`860` faces, `wt=True`) & `cad/payload_sensor_cam.step`, built `object_descriptions/urdf/payload_sensor_cam.urdf` (`0.25 kg`, Option B base + forward optical bezel, U-handle, `grasp_target_link`, `PosePublisher`, and Ignition `<sensor name="payload_camera" type="camera">`), spawned at `(-0.04, 0.42, 0.46)` in `gazebo.launch.py`, and bridged `/payload_sensor_cam/image` (`sensor_msgs/msg/Image`).

- [x] **1.2 F Tipi Güç Soketi (Proposal §2.1)**
  - **Done:** Replaced the coaxial placeholder with a proper **2-pin Type F (CEE 7/4 Schuko)** recessed socket (`Y = +12.5 mm`, `26.0 x 12.0 x 3.2 mm` well, side ground-clip notches, dual pin bores at `X = ±9.5 mm` with `19.0 mm` spacing) in `add_common_dock_features()` and mating plug body (`25.0 x 11.0 x 2.8 mm`, side ground tabs, dual `Ø4.8 mm` beveled pins) in `add_common_payload_features()` across all 3 CAD options (`dock_cylinder.stl` `708`f, `test_payload_usb_c.stl` `844`f, `payload_sensor_cam.stl` `908`f, all `wt=True`); verified mating clearances in `reports/figures/option_b_hd_usbc_verification.png` and Gazebo capture `reports/figures/ip1_two_payloads_and_fsocket.png`.

- [x] **1.3 Kaynak CAD ve STEP Dosyalarının Senkronizasyonu (`cad/`)**
  - **Done:** Added `export_step()` in `cad/generate_three_nasa_options.py` and exported updated `.step` files (`cad/dock_cylinder.step`, `cad/sliding_latch_pin.step`, `cad/test_payload_usb_c.step`, `cad/payload_sensor_cam.step`).

- [x] **1.4 `rover.urdf.xacro` Hall Sensör Yorum & Ölçü Senkronizasyonu**
  - **Verified:** Lines 245 & 251 of `rover_description/urdf/rover.urdf.xacro` already reflect Option B coordinates (`(±26 mm in X, ±20 mm in Y, Z = 0.264 m)`), matching `hall_sensor_simulator_node.py`. *(Re-check only if adding F-socket clearances shifts deck Z.)*

---

## 2. Kontrol Yazılımı ve Sensör Simülasyonu Eksikleri (`İP-2`) — **COMPLETE**

- [x] **2.1 Tam 3B Yönelimli ve Fiziksel Magnetostatik Hall Sensör Hesabı**
  - **Done:** Upgraded `arm_controller/arm_controller/hall_sensor_simulator_node.py` with full 3D quaternion projection (`rotate_vector_by_quaternion`, `rotate_vector_by_quaternion_inv`), calibrated **3D regularized magnetic dipole superposition** for the four `Ø5.0 × 3.0 mm` N52 corner magnets (`Br = 1.44 T`, `r0 = 1.45 mm` matching cylindrical Biot–Savart within `< 2%` across `3.5–20 mm`), unipolar linear Hall IC saturation (`B_sat = 150 mT`, `0.35 mT` RMS noise, natural inverted-polarity rejection, raw flux telemetry on `/rover/sensors/hall_flux_mt`), physical USB-C mating tolerances (`axial -1.0..+2.5 mm`, `radial <= 1.5 mm`, `tilt/yaw <= 5°`), multi-payload closest selection (`test_payload_usb_c`, `payload_sensor_cam`), and dead threshold cleanup.

- [x] **2.2 Tak-Çalıştır Güç ve Veri Akışı Yönetimi (`usb_c_male_tip_link` / `usb_c_female_bottom_link` & Stream Gating)**
  - **Done:** Added physical USB-C connector frames (`usb_c_female_bottom_link` at `0.009 m` in `rover_description/urdf/rover.urdf.xacro` and `usb_c_male_tip_link` at `-0.00665 m` in `test_payload_usb_c.urdf` & `payload_sensor_cam.urdf`). Split USB-C mating simulation out of `hall_sensor_simulator_node.py` into dedicated `arm_controller/arm_controller/usb_connector_simulator_node.py` to measure mating directly between male tip and female bottom links (`0.35 mm` flush clearance) and publish `/rover/sensors/usb_connected`, `/rover/sensors/usb_c_tip_distance_m`, and `/rover/sensors/active_payload`. Implemented `PayloadPowerDataGate` inside `umpi_control/umpi_control/umpi_control_node.py` to publish `/rover/payload/power_status`, `/rover/payload/active_module`, `/rover/payload/data` (12V JSON telemetry at 5 Hz), and forward `/payload_sensor_cam/image` onto `/rover/payload/image` only when `is_locked and usb_connected`, isolating power/data immediately on `CMD_UNDOCK`, abort, cancel, or USB disconnect.

- [x] **2.3 ROS 2 Service Uyumluluğu (`dock` & `undock` Servis Sargısı)**
  - **Done:** Added `std_srvs/srv/Trigger` service servers `/umpi/dock` and `/umpi/undock` inside `UMPIControlNode` (`umpi_control/umpi_control/umpi_control_node.py`) with reentrant `ActionClient` + `threading.Event` delegation to `/umpi/dock_action` (`CMD_DOCK` / `CMD_UNDOCK`) and `format_trigger_result()` formatting, plus live multi-threaded ROS 2 service verification.

- [x] **2.4 Otomatik Birim Testleri (`pytest`)**
  - **Done:** Created 9 deterministic unit tests in `umpi_control/test/test_umpi_control_node.py` covering nominal dock + 12V/data activation, `ERR_TIMEOUT_ALIGNMENT`, tilt disparity rejection (`> 0.15`), mid-stroke slip interlock (`S < 0.595` -> `ERR_ALIGNMENT_LOST_MID_LATCH`), mechanical stall (`ERR_MECHANICAL_STALL`), alignment/latch goal cancellation (`ERR_ABORT_REQUESTED`), USB handshake timeout warning, immediate power isolation on `CMD_UNDOCK`, and `PayloadPowerDataGate` / `format_trigger_result()`; registered via `ament_add_pytest_test` in `umpi_control/CMakeLists.txt`.

- [x] **2.5 `umpi_control` Paket Temizliği**
  - **Done:** Removed unused `umpi_control/setup.py` and `umpi_control/setup.cfg` boilerplate from the `ament_cmake` package and verified `colcon build --packages-select umpi_control` and `colcon test --packages-select umpi_control` (`10 tests, 0 errors, 0 failures, 0 skipped`).

---

## 3. Gazebo Fiziği, Dinamik Test ve Launch Entegrasyonu (`İP-3`)

- [ ] **3.1 Yüklü Temas Fiziği ve Risk 1 B Planı**
  - **Gap:** Twin Option B L-hooks (`8.00 mm` / `7.94 mm`) have only been actuated in an unloaded dock slot; seated physical collision/retention with `test_payload_usb_c` is untested.
  - **Action:**
    1. Spawn `test_payload_usb_c` directly above/seated inside the Option B rover dock (`x=0.60, y=0.00, z=0.716`), run `CMD_DOCK` (`command: 0`), verify live Hall signals trigger latching cleanly (`error_code: 0`) and L-hooks engage beneath the payload hooded bails without snagging or interpenetration.
    2. Add appropriate surface contact parameters (`mu1/mu2`, `kp/kd`) where needed; if Gazebo DART physics exhibits excessive contact jitter or payload slip under load, implement **Risk 1 Plan B**: an Ignition Gazebo `DetachableJoint` / custom plugin triggered on lock confirmation to rigidly couple `rover::center_cylinder` and `payload::base_link` (detaching on `CMD_UNDOCK`).
  - **Targets:** `rover_description/urdf/rover.urdf.xacro`, `object_descriptions/urdf/*.urdf`, `arm_controller/launch/gazebo.launch.py`.

- [ ] **3.2 Dinamik Rover Sürüş Testi (Dynamic Load Retention Verification)**
  - **Gap:** Rover wheel joints currently clamp velocity to `velocity="0.0"` with `damping="50.0"`, `friction="100.0"`.
  - **Action:** Remove the `velocity="0.0"` clamp in `rover.urdf.xacro` (keeping realistic joint damping/friction) or wire Ignition `DiffDrive` (`gz-sim-diff-drive-system` + `/rover/cmd_vel` bridge), then run a driving trajectory (forward acceleration, braking, turning) with the Option B payload docked and locked to prove the latches retain the payload under inertial/vibration loads without dropping USB-C contact. Capture before/during/after Gazebo screenshots.
  - **Targets:** `rover_description/urdf/rover.urdf.xacro`, `arm_controller/launch/gazebo.launch.py`.

- [~] **3.3 Tek Merkezli Başlatma ve Çift `robot_state_publisher` TF Çakışmasının Çözümü**
  - **Status:** `umpi_control_node` is already launched in `arm_controller/launch/gazebo.launch.py`, **but** `arm_moveit` (`move_group` / `rviz2`) is still launched separately via `arm_moveit/launch/launch.py`, which unconditionally starts a second `robot_state_publisher`.
  - **Action:**
    1. Add `launch_rsp:=false` (or disable `robot_state_publisher` when `is_sim:=true`) in `arm_moveit/launch/launch.py` so MoveIt shares the single `robot_state_publisher` started by `gazebo.launch.py`.
    2. Add a `use_moveit:=true|false` argument to `arm_controller/launch/gazebo.launch.py` to include `arm_moveit/launch/launch.py` cleanly in one command without TF publisher conflicts.
  - **Targets:** `arm_moveit/launch/launch.py`, `arm_controller/launch/gazebo.launch.py`.

---

## 4. Kapalı Döngü Manipülasyon ve `İP-4` Deneyleri

- [ ] **4.1 Uçtan Uca Otonom In-Situ Modül Değişimi (`arm_motion_executor.cpp`)**
  - **Gap:** `arm_moveit/src/arm_motion_executor.cpp` only executes a fixed demo sequence (`open -> ready -> -0.08 Z -> closed -> +0.08 Z -> ready`) and never talks to `/umpi/dock_action`.
  - **Action:** Upgrade `ArmMotionExecutor` (or add a Python/C++ mission coordinator) to execute the full autonomous swap workflow:
    1. **Undock & Extract Faulted Module:** Call `CMD_UNDOCK` on `/umpi/dock_action` -> plan MoveIt 2 approach above rover dock -> descend (`Cartesian`) -> close gripper on payload handle -> lift vertically out of conical drogues -> place onto free slot on `landing_platform` -> open gripper.
    2. **Pick Reserve Module & Dock:** Move above second payload on `landing_platform` -> descend & grasp -> carry above `rover/dock_socket_link` -> aligned Cartesian descent into conical drogues until Hall parity -> call `CMD_DOCK` (`0`) -> await `STATE_COMPLETED` & `usb_link_detected == True` -> release gripper -> retract to `ready`.
    3. **Verify Swap:** Confirm sensor data switches cleanly to the newly installed payload module.
  - **Targets:** `arm_moveit/src/arm_motion_executor.cpp`, `arm_moveit/config/` (if reach/collision tuning needed).

- [ ] **4.2 Bağımlı / Bağımsız Değişken Tolerans Taramaları (`İP-4`)**
  - **Gap:** Automated trial harness for Proposal §2.3 & İP-4 is not yet built.
  - **Action:** Build an automated ROS 2 trial runner script that injects controlled alignment offsets just before final dock insertion:
    - **Independent variables:** Positional error `(±ΔX, ±ΔY)` (e.g., `0` to `±6 mm` in `1–2 mm` steps) and angular error `(±Δroll, ±Δpitch, ±Δyaw)` (e.g., `0°` to `±6°`).
    - **Dependent variables:** Docking success (`Boolean`), `error_code`, USB handshake confirmation, and total docking time (`s`).
    - Log all trial outcomes reproducibly into CSV/JSON under `reports/data/` (plus Gazebo captures of pass/fail edge cases).
  - **Targets:** New test runner script (e.g., `umpi_control/scripts/ip4_tolerance_sweep.py` or `tests/`), `reports/data/`.

---

## 5. İstatistiksel Analiz, Açık Kaynak ve Final Rapor (Bölüm 4 & Final)

- [ ] **5.1 Yakalama Zarfı (`Capture Envelope`) ve Süre Dağılımı Grafikleri**
  - **Action:** From the İP-4 CSV/JSON trial dataset, generate publication-ready `matplotlib`/`seaborn` figures:
    - 2D pass/fail capture-envelope heatmaps over `(ΔX, ΔY)` and `(Δroll/pitch, Δyaw)`.
    - Docking duration histograms/boxplots & USB handshake latency vs. initial misalignment.
  - **Targets:** `reports/figures/` (plus reproducible plotting script in `reports/`).

- [ ] **5.2 Açık Kaynak Paketleme (`README.md`)**
  - **Action:** Write a complete workspace `README.md` for GitHub release (Proposal Section 4 open-source deliverable) documenting system dependencies (ROS 2 Humble, Ignition Gazebo 6, MoveIt 2, CadQuery), `colcon build` steps, launch options (`gazebo.launch.py`, `use_moveit`, `headless`), ROS 2 topics/actions/services, and hardware prototyping CAD export overview.
  - **Target:** `/home/arda/source/2209/README.md`.

- [ ] **5.3 Nihai TÜBİTAK 2209-A Sonuç Raporu**
  - **Action:** Compile the final submission PDF replacing interim placeholder/bench results with complete loaded docking metrics, dynamic rover driving retention validation, full end-to-end in-situ payload swap evidence, İP-4 tolerance heatmaps, statistical conclusions, and annotated Gazebo visual sequences strictly aligned with `arda_demir_projesi.pdf`.
  - **Targets:** `reports/umpi_final_report.pdf` (and generator script).

