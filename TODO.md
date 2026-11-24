# UMPI (TÜBİTAK 2209-A) — Master TODO List

> **Workspace:** `/home/arda/source/2209`  
> **Single Source of Truth:** `arda_demir_projesi.pdf` (Sections 1–4, Work Plan `İP-1`–`İP-4`, Risk Table `3.2`) + live codebase audit (`24 Nov 2026`).  
> **Scope Note:** Non-proposal extras (such as rover driving / `DiffDrive`) are excluded.  
> **Legend:** `[x]` Verified complete | `[~]` Partially complete | `[ ]` Remaining

---

## İP-1: Mekanik / Elektronik Tasarım (%25) — **COMPLETE**

- [x] **1.1 Pasif Hizalama (Kılavuz Pinler & Konik Yuvalar, Öneri §2.1)**
  - Twin tapered conical guide pins + matching rover drogues (`±14.0 mm`), D-keyed against `180°` reversal, modeled in `cad/generate_three_nasa_options.py` and integrated into `rover_description` / `object_descriptions`.

- [x] **1.2 Hall-Effect Sensör Yuvaları & Aktif Mekanik Mandal (`İP-1`, Öneri §2.1)**
  - Four recessed Hall pockets at `(±26.0, ±20.0) mm`, `Z = 0.264 m` synced in `rover_description/urdf/rover.urdf.xacro`.
  - NASA NDS Block 1 **Option B** twin L-hook yokes (`latch_pin_left_joint`, `latch_pin_right_joint`, `0.0 -> 8.0 mm` stroke) verified in Ignition Gazebo 6 (`8.00 mm` left / `7.94 mm` right).

- [x] **1.3 USB-C Veri/Güç Arayüzü, 2-Pin F Tipi Güç Soketi & Konnektör Linkleri (Öneri §2.1)**
  - Standardized USB-C cavity/plug at center + 2-pin Type F (CEE 7/4 Schuko) socket/plug (`Y = +12.5 mm`, `19.0 mm` pin spacing).
  - Direct connector reference links added in URDF: `usb_c_female_bottom_link` (`0.009 m` in `rover_description/urdf/rover.urdf.xacro`) and `usb_c_male_tip_link` (`-0.00665 m` in `object_descriptions/urdf/test_payload_usb_c.urdf` and `payload_sensor_cam.urdf`).

- [x] **1.4 İkinci Ekipman Modülü (`payload_sensor_cam`) & Kaynak CAD/STEP Arşivi (`cad/`)**
  - Second interchangeable sensor payload (`object_descriptions/urdf/payload_sensor_cam.urdf`, `payload_sensor_cam.stl`, Ignition `<sensor name="payload_camera">` bridged on `/payload_sensor_cam/image`) spawned in `arm_controller/launch/gazebo.launch.py`.
  - Parametric source & `.step` exports archived under `cad/` (`dock_cylinder.step`, `sliding_latch_pin.step`, `test_payload_usb_c.step`, `payload_sensor_cam.step`).

---

## İP-2: ROS 2 Kontrol Yazılımı (%30) — **COMPLETE**

- [x] **2.1 3B Magnetostatik Hall Sensör Simülatörü (`arm_controller/arm_controller/hall_sensor_simulator_node.py`)**
  - Pure-3D quaternion dipole superposition model for the four `Ø5.0 × 3.0 mm` N52 corner magnets (`Br = 1.44 T`, `DIPOLE_REG_R0_M = 0.00145`, `HALL_SATURATION_MT = 150.0 mT`, `0.35 mT` RMS noise, inverted-polarity rejection), publishing `/rover/sensors/hall_signals` and `/rover/sensors/hall_flux_mt` at 20 Hz.

- [x] **2.2 Ayrıştırılmış USB-C Konnektör Simülatörü & Tak-Çalıştır 12V Güç/Veri Akışı (Öneri §1.2, §2.1)**
  - Dedicated `arm_controller/arm_controller/usb_connector_simulator_node.py` measuring mating directly between `rover/usb_c_female_bottom_link` and `<closest_payload>/usb_c_male_tip_link` (`0.35 mm` flush clearance), publishing `/rover/sensors/usb_connected`, `/rover/sensors/usb_c_tip_distance_m`, and `/rover/sensors/active_payload`.
  - `PayloadPowerDataGate` in `umpi_control/umpi_control/umpi_control_node.py` publishes `/rover/payload/power_status`, `/rover/payload/active_module`, `/rover/payload/data` (12V JSON telemetry at 5 Hz), and forwards `/payload_sensor_cam/image` to `/rover/payload/image` **only when** `is_locked and usb_connected`, isolating power/data immediately on undock, cancel, abort, or USB disconnect.

- [x] **2.3 ROS 2 `dock` & `undock` Servisleri (Öneri §2.2, `İP-2`)**
  - Exposed `/umpi/dock` and `/umpi/undock` (`std_srvs/srv/Trigger`) in `UMPIControlNode` wrapping `/umpi/dock_action` (`UmpiDock.action`), verified live with `ros2 run umpi_control umpi_control_node`.

- [x] **2.4 Otomatik Birim Testleri (`pytest`) & `umpi_control` Paket Temizliği (`İP-2`)**
  - 9 deterministic unit tests in `umpi_control/test/test_umpi_control_node.py` passing under both standalone `pytest` (`9 passed in 0.68s`) and `colcon test --packages-select umpi_control` (`10 tests, 0 errors, 0 failures, 0 skipped`).
  - Removed unused `setup.py` and `setup.cfg` from `umpi_control/`.

---

## İP-3: Ignition Gazebo 6 Simülasyon Ortamı Kurulumu (%20) — **IN PROGRESS**

- [ ] **3.1 Yüklü Kenetlenme Fiziği ve Risk 1 B Planı (Öneri §2.3, Tablo `3.2`)**
  - **Gap:** Twin L-hooks have only been tested unloaded; seated payload docking (`CMD_DOCK`) and live 12V/camera gating in Gazebo are untested.
  - **Action:** Spawn payload seated in Option B dock, call `/umpi/dock`, verify physical latch holding + USB/Hall/data flow; apply **Risk 1 Plan B** (fixed joint on Hall confirmation) only if Gazebo latch physics jams or slips.
  - **Targets:** `rover_description/urdf/rover.urdf.xacro`, `object_descriptions/urdf/*.urdf`.

- [ ] **3.2 Launch & TF Çakışması Düzeltmesi**
  - **Gap:** `arm_moveit/launch/launch.py` launches a duplicate `robot_state_publisher` when running with `arm_controller/launch/gazebo.launch.py`, and `mission_test.launch.py` / `scripts/run_sim_check.py` are empty 0-byte stubs.
  - **Action:** Disable duplicate `robot_state_publisher` in `arm_moveit/launch/launch.py` when `is_sim:=true`, add `use_moveit:=true|false` toggle in `arm_controller/launch/gazebo.launch.py`, and delete empty 0-byte stubs (`mission_test.launch.py`, `scripts/run_sim_check.py`).
  - **Targets:** `arm_moveit/launch/launch.py`, `arm_controller/launch/gazebo.launch.py`.

- [ ] **3.3 Robotik Kolun Gazebo'da Hareketi ve UMPI ROS 2 İletişimi (`İP-3` Başarı Ölçütü, Risk 3)**
  - **Gap:** Joint execution of the 6-DOF arm in Ignition Gazebo 6 together with `/umpi/dock` & `/umpi/undock` service handshakes has not yet been tested end-to-end.
  - **Action:** Verify robotic arm trajectory execution in Gazebo + ROS 2 communication with `umpi_control_node` (keeping Proposal Risk 3 Plan B predefined trajectory + noise fallback if needed).
  - **Targets:** `arm_moveit/src/arm_motion_executor.cpp`, `arm_moveit/config/`.

---

## İP-4: Entegrasyon ve Doğrulama Testleri (%15) — **PENDING**

- [ ] **4.1 Otonom `undock` & `dock` Modül Değişimi (Öneri §1.2, §2.3)**
  - **Gap:** `arm_motion_executor.cpp` only runs a static demo and does not execute the full swap loop.
  - **Action:** Arm undocks the current payload onto `landing_platform`, picks the second payload (`payload_sensor_cam`), docks it onto the rover via `/umpi/dock`, and confirms data stream transfer.
  - **Target:** `arm_moveit/src/arm_motion_executor.cpp`.

- [ ] **4.2 Tolerans Taramaları — Bağımlı / Bağımsız Değişkenler (Öneri §2.3, Tablo `3.1`)**
  - **Gap:** Alignment tolerance sweep tests are not yet executed.
  - **Action:** Sweep **independent variables** — positional and angular alignment errors — and record **dependent variables** — docking success (`Boolean`) and docking duration (`s`) — to CSV under `reports/data/`.
  - **Targets:** Sweep script, `reports/data/`.

---

## Bölüm 4 & Final: Sonuç Analizi, Açık Kaynak ve Sonuç Raporu (%10) — **PENDING**

- [ ] **5.1 `İP-4` Sonuç Analizi ve Nihai TÜBİTAK 2209-A Sonuç Raporu (Öneri Tablo `3.1`)**
  - **Action:** Analyze `4.2` success/duration data (tables & charts) and populate the official TÜBİTAK 2209-A Sonuç Raporu (`.docx` / PDF) strictly from verified `İP-1`–`İP-4` results.

- [ ] **5.2 Açık Kaynak GitHub Paketi (`README.md`, Öneri Bölüm 4)**
  - **Action:** Write `/home/arda/source/2209/README.md` with build/run steps for the open-source ROS 2 package and CAD/STEP files.
