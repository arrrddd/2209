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

## İP-3: Ignition Gazebo 6 Simülasyon Ortamı Kurulumu (%20) — **COMPLETE**

- [x] **3.1 Yüklü Kenetlenme Fiziği ve Risk 1 B Planı (Öneri §2.3, Tablo `3.2`)**
  - **Done (Original Physical Plan A Passed — Risk 1 Plan B NOT Activated):** Fixed `1.70 mm` dust-hood/tie-bar interference and `0.50 mm` hook-toe overlap in `cad/generate_three_nasa_options.py` (`0.000000 mm³` analytical overlap), replaced high-poly STL collision tags with exact Option B multi-box primitives in `rover.urdf.xacro` and `test_payload_usb_c.urdf`/`payload_sensor_cam.urdf` (preserving visual STLs), and unified both latches under symmetric Ignition `JointPositionController` (`/rover/latch_{left,right}_cmd`). Live Gazebo verification with `payload_sensor_cam` seated at `(0.60, 0.00, 0.716)`: `hall=[1.0, 1.0, 1.0, 1.0]` (`193.3–194.0 mT`), `tip_dist=0.348 mm` (`usb=True`), `/umpi/dock` succeeded symmetrically (`L=8.00 mm`, `R=7.99 mm`), `power_status=True` with live `/rover/payload/image` & 12V telemetry, and `/umpi/undock` retracted both hooks to `0.04 / 0.01 mm` while isolating power/data.

- [x] **3.2 Launch & TF Çakışması Düzeltmesi**
  - **Done:** Gated `robot_state_publisher` with `UnlessCondition(is_sim)` and `rviz2` with `IfCondition(use_rviz)` in `arm_moveit/launch/launch.py`; added `use_moveit`, `use_rviz`, `payload_x/y/z`, and `cam_payload_x/y/z` arguments to `arm_controller/launch/gazebo.launch.py`; deleted empty 0-byte stubs (`mission_test.launch.py`, `scripts/run_sim_check.py`). Live multi-launch verified single `/robot_state_publisher`, `/rover/robot_state_publisher`, and active `/move_group`.

- [x] **3.3 Robotik Kolun Gazebo'da Hareketi ve UMPI ROS 2 İletişimi (`İP-3` Başarı Ölçütü, Risk 3)**
  - **Done (MoveIt 2 Verified Live — Risk 3 Plan B NOT Needed):** Upgraded `arm_moveit/src/arm_motion_executor.cpp` with `callUmpiService()` (`std_srvs/srv/Trigger` client) and verified end-to-end in Ignition Gazebo 6: `arm_motion_executor` executed `ready` (`j2=0.7849`, `j3=1.5695`, `j5=0.7849 rad`), Cartesian `dz = ±0.08 m` (`100.00%` path coverage), full `0.018 m` installed gripper stroke, and direct `/umpi/dock` (`success=true`, `L=8.00 mm`, `R=7.99 mm`, `power_status=True`) + `/umpi/undock` (`success=true`, `power_status=False`) calls exiting with `rc = 0`. *(Note: reconcile installed prismatic `0.018 m` gripper vs revolute source `arm_description/urdf/arm.urdf.xacro` before `4.1` handle grasping.)*

---

## İP-4: Entegrasyon ve Doğrulama Testleri (%15) — **COMPLETE**

- [x] **4.1 Otonom `undock` & `dock` Modül Değişimi (Öneri §1.2, §2.3)**
  - **Done (100% Physical Plan A Verified in Live Gazebo + MoveIt 2):** Upgraded `arm_description/urdf/arm.urdf.xacro`, `arm_controller`, `arm_moveit/config/arm.srdf`, and `arm_moveit/src/arm_motion_executor.cpp` with symmetric Ignition `JointPositionController` form-closure jaws (`-0.010 -> +0.0124 m`), unloaded release heights (`0.618 m` depot / `0.884 m` dock), and `0.7 mm` tie-bar clearance on payload bails (`cad/generate_three_nasa_options.py`, `test_payload_usb_c.urdf`, `payload_sensor_cam.urdf`). Full autonomous swap executed cleanly (`rc=0`, `ALL PASSED`): undocked `test_payload_usb_c` -> deposited onto Depot Slot 1 at `(-0.2201, 0.3699, 0.4500)` (`0.14 mm` error) -> picked `payload_sensor_cam` from Depot Slot 2 -> seated flush onto rover UMPI dock at `(0.5999, -0.0001, 0.7160)` (`0.14 mm` XY error) -> `/umpi/dock` locked symmetrically (`L=7.98 mm`, `R=7.99 mm`, `hall=[1.0, 1.0, 1.0, 1.0]`, `usb=True`) -> switched plug-and-play bus to `power_status=True`, `active_module='payload_sensor_cam'`, 12V telemetry (`/rover/payload/data`), and live 640×480 camera frames (`/rover/payload/image`). Visual proof: `reports/figures/ip4_autonomous_swap_verified.png`.

- [x] **4.2 Tolerans Taramaları — Bağımlı / Bağımsız Değişkenler (Öneri §2.3, Tablo `3.1`)**
  - **Done (35/35 Trials Verified in Live Ignition Gazebo 6 + MoveIt 2):** Added 45° passive self-centering funnel ramps (`rover_description/urdf/rover.urdf.xacro` + `cad/generate_three_nasa_options.py`), 12-triangle convex beveled payload foot (`object_descriptions/meshes/payload_foot_bevel_collision.stl`), analytical 6-DOF spherical-wrist IK (`arm_moveit/src/arm_motion_executor.cpp` `mode:=tolerance_trial`), and automated runner (`scripts/run_ip4_tolerance_sweep.py`).
  - **Verified Dataset (`reports/data/ip4_tolerance_sweep.csv`):** 35/35 rows complete (`0` NaNs, `0` MoveIt aborts; `17/35` overall pass across the intentional pass + out-of-envelope fail matrix).
  - **Dependent Variables (Passing Trials):** UMPI `dock_duration_s` mean **`0.323 s`** (`0.269–0.431 s`), `release_to_lock_s` mean **`4.258 s`** (`3.950–4.814 s`), settled radial error mean **`0.58 mm`** (`max 1.01 mm`), `0.00°` tilt, `100%` USB-C + 12V power active.
  - **Measured Capture Envelopes & Rejection Mechanisms:** Positional passive self-centering verified across `ΔX ∈ [-3, +7] mm`, `ΔY ∈ [-7, +5] mm`, 2D diagonal `(±3, ±3)` & `(+5, -5) mm` (`7.07 mm` radial), `ΔPitch = ±8°`, and `ΔYaw` (`-10°`, `+18°`); out-of-envelope failures cleanly isolated by (i) funnel-lip hang-up (`5.4°–12.9°` tilt at `ΔY ∈ {-10, +7, +10} mm`, `(+7, +7) mm`, `ΔYaw = -18°`), (ii) 4-corner Hall-effect gate (`hall_min = 0.68–0.82 < 0.85` keeping latches open), and (iii) gripper hook-lip snag under roll / large pitch release (`ΔRoll ∈ {±8°, ±15°}`, `ΔPitch = ±15°`).
  - Visual proof: `reports/figures/ip4_sweep_pass_offset.png` and `reports/figures/ip4_sweep_fail_rejected.png`.

---

## Bölüm 4 & Final: Sonuç Analizi, Açık Kaynak ve Sonuç Raporu (%10) — **PENDING**

- [ ] **5.1 `İP-4` Sonuç Analizi ve Nihai TÜBİTAK 2209-A Sonuç Raporu (Öneri Tablo `3.1`)**
  - **Action:** Analyze `4.2` success/duration data (tables & charts) and populate the official TÜBİTAK 2209-A Sonuç Raporu (`.docx` / PDF) strictly from verified `İP-1`–`İP-4` results.

- [ ] **5.2 Açık Kaynak GitHub Paketi (`README.md`, Öneri Bölüm 4)**
  - **Action:** Write `/home/arda/source/2209/README.md` with build/run steps for the open-source ROS 2 package and CAD/STEP files.
