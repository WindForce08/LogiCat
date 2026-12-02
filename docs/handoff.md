# LogiCat 작업 인수인계 (2026-12-02 저녁 기준)

다음 작업자(사람 또는 코딩 에이전트)가 이 문서만 읽고 이어갈 수 있게 정리했습니다. 실물 실행 명령과 설정은 [자율주행 실행 가이드](자율주행_실행가이드.md), Isaac 실행은 [README.md](../README.md), SLAM·탐색 설계와 근거는 [slam정리.md](slam정리.md)에 있습니다.

- 2026-12-01: [업무일지_2026-12-01.md](업무일지_2026-12-01.md). 본문은 저녁 실물 Auto SLAM(시도별 결과, 문제 16개와 해결, 기록 위치), 부록 A는 낮 작업 상세(타임라인, 측정값, 근거 자료 색인), 부록 B는 Codex 인계 프롬프트
- 2026-12-02: [업무일지_2026-12-02.md](업무일지_2026-12-02.md), 수치 결과는 [분석결과_auto_slam.md](분석결과_auto_slam.md)
- 로그, CSV, 지도, 녹화는 Git에서 제외된 `simulation/records/<날짜>/`에 있습니다.

## 1. 목표와 현재 단계

**미션(2026-12-02 사용자):**
- 실물 미로(약 2 × 2.3 m 방, 좌우 벽에서 짧은 칸막이 하나씩) 바닥의 무작위 위치에 물체 3개가 있습니다.
- 로봇이 그 물체를 집어 알맞은 재활용함에 넣습니다. 재활용함 위치는 아직 정하지 않았습니다.
- 2026-12-03에 RealSense D435를 그리퍼에 달아 카메라로 물체를 인식합니다.
- 줍기와 분리배출은 VLM/VLA로 할 예정입니다(방식과 모델 미정).
- 주행과 SLAM은 LiDAR만 씁니다.
- Isaac 프로젝트 3 공통 맵(4.5 × 6.4 m)은 미션 지도가 아니고, SLAM·탐색 시험용입니다.

| 항목 | 상태 |
|---|---|
| 실물 Auto SLAM | **완료(12-02 2회).** 36~37 s, 목표 실패 0. 이중 벽이 사라짐, 두 지도가 벽 칸 95 %에서 3 cm 안으로 일치 |
| 실물 목표 주행 | 12-02 오후 11회 중 8회 성공. 실패는 시계 어긋남, Wi-Fi 좌표 지연, 벽 앞 마지막 맞춤 |
| 갑작스런 장애물 | 상자 1회(오후): 여유 4.3 cm에서 멈춤(MPPI가 멈춤, 충돌 감시 미작동). 저녁 8자 2바퀴 주행 중 상자를 놓았고 **잘 비켜 감**(사용자 확인) |
| 경유점 반복 주행 | `nav_loop.py`. 8자 경로(한 바퀴 5.24 m) 2바퀴 + 시작 자세 복귀. loop3는 17구간 완주와 상자 회피(사용자 확인). loop5는 좁은 틈에 끼어 중단(이전 상자가 지도에 남음). 시작 자세 복귀 4.3~5.4 cm, 4.8~5.6° |
| 최적화(12-02 저녁) | `map → odom` 50 Hz(Pi 수신 −38 %), RealSense 기본 끔, 바퀴 명령 반올림 |
| 센서 보정 | 바퀴 odom이 회전을 약 4.2 % 많게 잼(녹화 분석). **회전 보정은 팀에서 진행 중.** LiDAR 장착 위치 약 3 cm 차이 의심(줄자 확인 필요) |
| 1 cm 지도 | 후처리 방식과 용도를 팀장님께 확인 중. 12-01 업무일지 8절 |

## 2. 환경

| 항목 | 값 |
|---|---|
| PC | Ubuntu 24.04, ROS 2 Lyrical(`/opt/ros/lyrical`, apt), RTX 5060 Laptop 8 GB. Wi-Fi 주소 10.2.150.180(2026-12-02, 공유기 자동 할당) |
| 작업 공간 | `~/GIT/LogiCat` (저장소 = colcon 작업 공간 루트). `colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF` |
| Isaac Sim 6.1 | `~/pa-course/.venv-isaacsim/bin/python` (실행 시 `PYTHONPATH=$PYTHONPATH:/usr/lib/python3/dist-packages`) |
| Isaac Lab | `~/pa-course/IsaacLab-6.1/.venv/bin/python` (`--headless` 옵션 없음, 기본이 창 없음) |
| Pi | Raspberry Pi 4, Ubuntu 26.04, `ssh windforce08@windforce08-rbp4.local`(키 인증, sudo는 비밀번호 필요). **주소가 재부팅마다 바뀔 수 있음**: 12-01 10.2.150.217, 12-02 .188 → .240. `getent hosts windforce08-rbp4.local`로 확인. 켠 직후 1분쯤은 이름이 안 잡힘. 전원을 끌 때는 `sudo shutdown -h now`(비밀번호 필요) 뒤 LED가 멈추면 스위치를 끔 |
| Pi 작업 공간 | `~/LogiCat`: 패키지 7개(로봇 5개 + `explore_lite`, `explore_lite_msgs`; Nav2와 `ros2_controllers`는 apt), 실물 도구 5개(`src/tools/dev/`). symlink 빌드라 config, launch, xacro는 src 파일이 바로 쓰임. Cartographer ROS 패키지는 Pi에 없음. `~/waffle_mpx`는 예전 작업 공간으로 **건드리지 않음**. Pi `~/.bashrc`는 waffle_mpx를 불러오므로 LogiCat은 터미널마다 직접 source |
| OpenCR | ROBOTIS turtlebot3_manipulation 펌웨어, DYNAMIXEL protocol 2.0 ID 200, 모델 0x5000, 버전 5. 팔 자세를 저장하지 않음(전원 켤 때 자리에서 토크만 켬) |
| 센서 | LDS-03(바닥에서 0.132 m, 0°=정면, 후방 약 ±19°는 팔 받침에 가려 안 보임). **D435는 탈착**: 그리퍼 장착으로 바뀔 예정. `robot.launch.py`는 RealSense를 기본으로 띄우지 않음(`camera:=true`로 켬, 2026-12-02 저녁부터) |
| ROS 도메인 | 실물 31. 양쪽 모두 상대 주소를 `ROS_STATIC_PEERS`로 지정해야 함(Wi-Fi 멀티캐스트 탐색이 끊김). Isaac 시험 89 (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`) |
| 배터리 | 11.1 V LiPo 1800 mAh. 완충 12.22 V(2026-12-02). 한 개로 약 65분(12-01, bringup 여러 번, 팔 토크 계속 켬). `/battery_state`로 전압 확인 |

## 3. 저장소 상태 (커밋 안 함, 브랜치 `sangjun`)

사용자 요청 전에는 커밋하지 않는 것으로 진행해 왔습니다.

**수정 (12-01 낮까지)**
- `src/turtlebot3_manipulation_description/urdf/turtlebot3_waffle_pi.urdf.xacro`: `base_link` 질량 위치를 차체 상자 중심(−0.064, 0, 0.047)으로. Isaac 차체 기울기 8.5° → 0°
- `.../urdf/turtlebot3_manipulation.urdf.xacro`: `use_sim` 인자(Isaac 분기)
- `.../ros2_control/turtlebot3_manipulation_system.ros2_control.xacro`: Isaac 분기(`topic_based_ros2_control`), 주행 팔 자세 `arm_ready` 한 곳 정의, `heartbeat_period` 0.2 s, `arm_refresh_period` 2.0 s
- `src/turtlebot3_manipulation_hardware/.../turtlebot3_manipulation_system.{hpp,cpp}`: `write()`가 필요한 패킷만 보냄(실물 제어 주기 6.8 → 21 Hz). `on_activate()`에서 바퀴 위치 기준점을 저장하고 `read()`에서 빼서 odom이 0에서 시작
- `src/turtlebot3_manipulation_cartographer/rviz/cartographer.rviz`: Claude 작성이 아님. RViz GUI가 저장한 세션 상태로 보고 유지([업무일지_2026-12-01 부록 A 6절](업무일지_2026-12-01.md#부록-a-낮-작업-상세-기록))
- `src/turtlebot3_manipulation_bringup/launch/robot.launch.py`: `mode:=isaac`, 컨트롤러 주기를 launch에서 모드별로(하드웨어 `hardware_update_rate` 기본 50)
- `.../config/hardware_controller_manager.yaml`: `update_rate` 제거(노드 이름 키가 launch의 `/**` 값을 이겨서 적용이 안 됐음)
- `.../CMakeLists.txt`, `package.xml`: `robot_diagnostics` 설치, 의존성
- `src/vendor/revisions.repos`, `.gitignore`(`/simulation/`), `README.md`, `docs/slam정리.md`, `docs/turtlebot3_physical_ai_project.md`

**수정 (12-01 저녁, 실물 Auto SLAM)**
- `src/turtlebot3_manipulation_bringup/config/nav2.yaml`: MPPI 시각화 끔, 로컬 코스트맵 2D, 코스트맵 3 cm, 충돌 감시에 몸통 무시 영역 `robot_body`와 `base_shift_correction: false`, 진척 판정 `movement_time_allowance` 20 s
- `.../config/explore.yaml`: `potential_scale` 33.3(= 1/해상도), `planner_frequency` 0.25 Hz
- `src/turtlebot3_manipulation_cartographer/config/turtlebot3_2d.lua`: 서브맵 3 cm. `.../launch/cartographer.launch.py`: `/map` 해상도 기본값 0.03
- `auto_slam.launch.py`에 `start_cartographer`, `start_nav2`, `start_explore` 인자(Codex). `nl_drive` 제거(Codex)

**수정 (12-02 오후·저녁)**
- `slam_navigation.launch.py`, `auto_slam.launch.py`: `stop_distance` 인자(충돌 감시 정지 영역, 기본 0), `inflation_radius`·`cost_scaling` 인자(비우면 `nav2.yaml` 값)
- `nav2.yaml`(20:2x~20:3x): 부풀림 0.7 → 0.35 m, 비용 감소 3.0 → 5.0(상자 5개 미로용). 0.30 m와 MPPI 몸 윤곽 검사(`consider_footprint: true`)도 시도했으나 상자 옆에서 멈추고 주기가 떨어져 중심 검사로 되돌림
- `src/tools/dev/pi_nav2_load.sh`: `BOXES=1`(상자 5개 지도), 지도 해상도 기본 3 cm
- `src/turtlebot3_manipulation_cartographer/config/turtlebot3_2d.lua`: `pose_publish_period_sec` 20 ms(50 Hz)
- `.../bringup/launch/robot.launch.py`: `camera` 인자(기본 false)
- `src/turtlebot3_manipulation_hardware/src/opencr.cpp`: 바퀴 명령 반올림(`std::lround`)
- `.../config/behavior_trees/navigate_to_pose_no_backup_replan.xml`(새 파일): 항상 경로를 새로 계산하는 트리. `nav_loop.py`만 요청
- `src/sim/scene.py`: 이전 변환본(`simulation/converted/`) 지우기
- 도구(`src/tools/dev/`):
  - 새로 만듦: `nav_loop.py`, `odom_vs_slam.py`, `obstacle_stop_eval.py`
  - 고침: `nav_step.py`(목표 시각 0), `speed_sweep.py`(`--rounding`), `speed_fit.py`(`--driver`)
- 문서:
  - 새로 만듦: `docs/자율주행_실행가이드.md`. README의 실물 절차를 이 문서로 옮김
  - 고침: `docs/업무일지_2026-12-01.md`(낮 기록과 Codex 프롬프트를 부록으로 합침), `docs/분석결과_auto_slam.md` 8절(센서 보정 점검)
  - 지움: `docs/worklog_2026-12-01.md`, `docs/codex_prompt.md`
- Pi에 반영: `opencr.cpp`(빌드), `robot.launch.py`, 새 트리(bringup 다시 빌드), `nav_loop.py`, `speed_sweep.py`, `nav_step.py`. 체크섬이 PC와 일치합니다.

**외부 소스 로컬 수정**: `src/vendor/revisions.repos`에 저장소별로 기록했고, 패치는 `src/vendor/patches/`에 있습니다. 2026-12-02에 원본 커밋과 비교해서, 패치를 적용하면 지금 사본과 같아지는 것을 확인했습니다.
- `coin_d4_driver/src/coin_d4_base_handler.cpp`:
  - 측정 범위 0.05–12 m(원본 0.10–100 m). `waffle-mpx-lyrical`에서 물려받아 LogiCat 첫 커밋부터 있었음
  - 12-01: 점을 찍힌 순서대로 내보내고 스캔 시각을 첫 점 시각으로 찍음. 드라이버 시계(부팅 후 경과 시간)를 ROS 시각으로 환산
- `m-explore-ros2`:
  - `explore/src/explore.cpp`: 실패 지점 제외 범위를 "5칸"에서 0.25 m로(12-01)
  - `map_merge/COLCON_IGNORE`(빈 파일)
- `dynamixel_sdk`(저장소 최상위 LICENSE만 더 있음)와 `topic_based_ros2_control`은 원본과 같음
- `vcs validate`는 버전을 커밋 해시로 고정한 항목에서 vcstool 내부 오류(`UnboundLocalError`)를 냄. 수정 전 파일도 같음. `vcs import --input src/vendor/revisions.repos`는 정상

**수정 (12-02)**
- `.../ros2_control/turtlebot3_manipulation_system.ros2_control.xacro`: 배터리 인터페이스 이름을 `battery_voltage`, `battery_percentage`, `battery_present`로 바꿈. 드라이버는 이름이 아니라 순서로 값을 연결하므로 순서는 그대로
- `.../config/hardware_controller_manager.yaml`, `.../launch/robot.launch.py`: `battery_state_broadcaster` 추가. 하드웨어 모드에서만, 별도 spawner로 띄움(실패해도 주행 컨트롤러는 뜸). `/battery_state`로 remap
- `src/tools/dev/real_explore_watch.py`: 배터리 전압 표시와 저전압 종료, 로그 경로 옵션, 목표 교체 수(`repl`)
- 문서: `README.md`(네트워크, 실물 Auto SLAM 절차), `src/tools/dev/README.md`, 이 문서, `docs/업무일지_2026-12-01.md` 7절

**추가**
- `src/sim/`: `scene.py`(옵션 `--world --start --obstacle --arm-pose --no-cameras`), `ros_io.py`(정답 자세 `/isaac/ground_truth/pose`), `lab_*.py`, `worlds/project3/`(공통 맵 USD)
- `src/tools/export_urdf.py`, `src/tools/dev/`(평가·진단·실물 도구, 목록은 그 폴더 README). 12-01 저녁에 실물 도구 6개, 12-02에 `record_slam_bag.sh`
- `src/turtlebot3_manipulation_bringup/launch/slam_navigation.launch.py`(Cartographer+Nav2, 실물 설정 인자), `auto_slam.launch.py`(+explore_lite, 기본 15 s 지연 시작)
- `.../config/explore.yaml`, `.../config/behavior_trees/navigate_to_pose_no_backup.xml`
- `.../scripts/robot_diagnostics`(주행 명령 없이 LiDAR·odom·시각 진단)
- `src/vendor/m-explore-ros2`(326cf8a, `map_merge` 제외), `src/vendor/topic_based_ros2_control`(aa9f9ef)
- `docs/archive/deferred-ai/`, `docs/업무일지_2026-12-01.md`(낮 상세 기록과 Codex 프롬프트를 부록으로 포함)

**Pi에 반영한 것**: 하드웨어 드라이버(odom 기준점), `explore_lite`(제외 범위 수정), `coin_d4_driver`(시각 수정), `nav2.yaml`, `explore.yaml`(12-01). 배터리 관련 3개 파일과 실물 도구 5개(12-02, description·bringup 다시 빌드, 체크섬이 PC와 일치).

## 4. 확정된 설계

- **배치:** 하드웨어 제어기, Nav2, explore_lite는 Pi. Cartographer는 PC(Pi에 패키지가 없음). PC가 `/map`과 `map → odom`을 Pi에 보내고, `/cmd_vel` 루프는 Pi 안에서 돎.
- **SLAM:** Cartographer 2D(LiDAR + 바퀴 odom, IMU 끔), 서브맵과 `/map` 3 cm. 실시간 지도는 벽이 75 정도라 전역 코스트맵 `lethal_cost_threshold` 65.
- **탐색:** explore_lite. 입력은 `/global_costmap/static_layer`(값 0만 빈칸으로 봐서 안전 여유 없는 지도가 필요). 점수 = `1.0·직선거리 − 경계 길이`. `potential_scale`은 1/해상도라서 해상도를 바꾸면 함께 바꿔야 함. 목표 재계산 4 s.
- **실물 Nav2:** `max_speed:=0.08 max_turn:=0.4 reverse:=false backup:=false`. 진척 판정 20 s. 충돌 감시는 몸통 안 LiDAR 점을 무시(`robot_body`). LiDAR가 팔 받침을 스캔마다 21~23점 잡기 때문.
- **탐색 절차:** Nav2를 띄운 뒤 제자리 360° 회전을 하고 나서 explore를 시작(`explore_delay:=1.0`). 출발 전 최근접 점 0.32 m 이상.
- **녹화:** 실물 탐색마다 원본(`/scan /odom /tf /tf_static /battery_state`)을 PC에서 녹화. 1 cm 지도는 SLAM을 1 cm로 돌리지 않고 녹화를 후처리하는 방향(방식 확정 전).
- **팔 자세:** 주행 자세는 실물 bringup 자세 (0, −1.0, 0.7, 0.3) rad. 휴식(접힘) 자세는 OpenCR 측정값 (0.0353, −2.0862, 1.5171, 0.6865).
- `robot_diagnostics`는 `/cmd_vel`을 보내지 않고 LiDAR 여유, odom, 시각 차이만 출력.
- **Cartographer `map → odom` 50 Hz:** 200 Hz와 Isaac 결과 차이가 없고, Wi-Fi 부담만 줄어듦.
- **경유점 주행(`nav_loop.py`):**
  - 목표 방향은 들어오는 방향으로 줍니다. MPPI `GoalAngleCritic`이 목표 0.5 m 안에서 방향부터 맞추기 때문입니다.
  - 목표마다 항상 경로를 새로 계산하는 트리를 씁니다.
  - 복귀는 위치로 간 뒤 제자리에서 방향을 맞춥니다.

## 5. 검증 결과

| 항목 | 결과 |
|---|---|
| Isaac 직진 1 m | odom 대 정답 0.6 cm 차이 |
| Isaac Cartographer 수동 매핑(4×4 m 방) | 벽 셀 95 %가 2.4 cm 안 |
| Isaac 공통 맵 Auto SLAM, 5 cm, 0.1/0.8 (12-01) | 292 s, 21.1 m, 빈 바닥 95.5 %, 벽 오차 중앙값 0.3 cm, 끝 SLAM 오차 1.6 cm, 후진 0회 |
| Isaac 공통 맵 Auto SLAM, 3 cm, 0.08/0.4 (12-02) | 422 s, 23.6 m, 빈 바닥 97.4 %, 벽 오차 중앙값 0.0 cm(95 %가 0.4 cm 안, 최대 3.0 cm), 끝 SLAM 오차 0.5 cm, 후진 0회. 140 s에 빈 바닥 26.6 m²를 다 덮고, 이후 280 s 동안 +0.3 m²(6절 "막바지") |
| 실물 bringup (12-02) | 컨트롤러 6개 active(`battery_state_broadcaster` 포함), `/battery_state` 12.22 V 약 22 Hz, odom 원점, 시각 차이 +3 ms, PC에서 `/scan` 10 Hz 수신 |
| Pi Nav2 부하 | MPPI 20 Hz 유지, CPU 38~54 % |
| 실물 Nav2 직진 (12-01) | 0.6 m 목표에 37.8 cm(도착 허용 반경 0.25 m). 바퀴, LiDAR 앞뒤, 지도 세 측정이 일치. 좌표 변환 오류 0 |
| LiDAR 드라이버 시각 수정 (12-01) | 메시지 시각 차이 1.9 ms → 101 ms(정상), 방향별 거리 동일, Cartographer 경고 2,259번 → 0번 |
| 실물 탐색 1 (2 cm, 0.1/0.8) | 51 s, odom 2.04 m, 남은 경계 0으로 완료. 지도에 이중 벽, 휜 모서리, 끊긴 칸막이 |
| 실물 탐색 3 (3 cm, 0.08/0.4, 회전 후) | 20 s 정상 전진 뒤 배터리 방전. 그때까지의 지도는 벽이 한 줄, 모서리가 직각 |
| 녹화 (12-02, mock) | `/tf_static` 포함 기록, `cartographer_rosbag_validate`가 mcap bag을 읽음 |

## 6. 알려진 문제와 함정

- **Nav2 기본 트리가 새 목표에 이전 경로를 다시 씀:** 0.1~0.6 s 만에 목표 0.7 m 앞에서 "성공"합니다(12-02 19:45~19:47, 3구간). `navigate_to_pose_no_backup_replan.xml`로 해결했습니다. Auto SLAM은 기본 트리를 그대로 씁니다(explore 목표에는 영향이 확인되지 않음).
- **목표 방향이 진행 방향과 다르면 목표 앞에서 돌아선 뒤 멈춤:** `GoalAngleCritic`이 0.5 m 안에서 작동합니다. 출발점이 첫 목표와 0.5 m 안일 때도 같습니다.
- **좁은 곳(양옆 0.35 m)에서 360° 회전이 "Collision Ahead"로 중간에 멈춤:** 약 290°까지 돌았습니다(12-02 19:31).
- **바퀴 odom 회전 약 4.2 % 과대:** "360°" 회전이 실제로는 약 347°입니다. 보정은 팀에서 진행 중입니다.
- **PC 시계:** systemd-timesyncd가 Wi-Fi가 나쁠 때 받은 값으로 0.19 s 틀어진 적이 있습니다. 실험 전에 PC·Pi 시각 차이를 확인합니다(가이드 1.3절).
- **움직이는 물체가 SLAM 지도에 남음:** 주행 중 놓았다 치운 상자가 Cartographer 지도에 벽처럼 남아, 다음 주행에서 좁은 틈으로 경로가 잡혔습니다(12-02 loop5). 시험 사이에는 Cartographer를 다시 띄웁니다.
- **바닥 물체가 LiDAR(0.132 m)에 안 보임:** 종이팩, 누운 페트병이 해당하고 캔은 겨우 걸칩니다. 미션 물체 인식·회피는 카메라로 해야 합니다.

- **Pi 주소가 바뀜:** 공유기 자동 할당이라 재부팅하면 바뀔 수 있음. 옛 주소로 정적 피어를 주면 탐색이 조용히 실패함. 호스트 이름으로 확인.
- **Wi-Fi:** 품질이 크게 바뀜. 12-01에는 Pi 재부팅 전 평균 611 ms, 재부팅 뒤 25 ms. 실물 제어 루프는 Pi에서 돌림. 양쪽 정적 피어 필수. 지연 원인은 미확인(Pi 절전 모드 의심, `iw`가 없어 확인 못 함). PC에서 처음 토픽을 조회하면 탐색에 수 초가 걸려 "토픽 없음"이 나올 수 있음.
- **탐색 막바지(12-02 Isaac):** 벽 바로 앞에 생긴 얇은 미지 영역이 탐색 경계로 남음. explore가 경계 중심(벽 위)을 목표로 보내고, 닿지 못해 진척 실패(20 s) 뒤 제외하기를 반복함. 3 cm에서 두드러짐. 실물에서는 미로가 다 덮이면 중지하고 지도를 저장. 고칠 후보: 목표가 벽이나 안전 여유 안에 있는 경계를 건너뛰기(explore 소스), 또는 면적 증가가 멈추면 끝내는 관리 노드.
- **NavigatorMutex "Major error!":** explore가 진행 중인 목표를 바꿀 때마다 Nav2(Lyrical)가 찍는 로그. 같은 종류의 이동 명령끼리 목표를 바꾸는 정상 동작이라 무시(`behavior_tree_navigator.hpp`의 `startNavigating`).
- **Nav2 도착 허용 반경 0.25 m:** 짧은 목표는 거의 안 움직이고 성공함. 시험 목표는 0.6 m 이상.
- **지도 작성 중 손으로 옮기면 지도가 틀어짐:** 바퀴 odom은 손 이동을 모름. Cartographer와 Nav2를 다시 띄우고 녹화도 새로.
- **배터리:** 한 개로 약 65분. 방전되면 OpenCR 통신이 끊기고, 이어서 충돌 감시의 몸통 무시 영역이 "stale"(좌표 오래됨) 경고를 냄. 경고 전압(11.2/11.0 V)은 임시값.
- **`battery_state_broadcaster`(6.9):** 인터페이스 이름이 `<배터리>/battery_voltage` 형식이어야 함. 예전 `sensor_name` 방식은 필수 파라미터 `batteries`와 함께 쓸 수 없어 못 씀. `battery_present`는 bool 형식이어야 해서 읽지 않음. 잔량은 OpenCR 값 그대로 0~100(메시지 규격은 0~1).
- **odom 시작 점프:** 해결됨(활성화 시점 엔코더 값을 기준으로 뺌). 확인: `robot_diagnostics`.
- **diff_drive_controller는 0.5 s보다 오래된 `/cmd_vel`(TwistStamped)을 버림:** PC와 Pi 시계가 어긋나면 원격 명령이 무시될 수 있음. Pi 4는 RTC가 없어 재부팅 직후 위험. NTP 동기화 확인(`timedatectl`). Nav2를 Pi에서 돌려 이 경로는 없앰.
- **실물 제어 주기 21 Hz가 한계**(OpenCR 왕복 약 20 ms). overrun 경고 초당 1~2줄은 정상. `hardware_update_rate`를 20으로 낮추면 오히려 14.8 Hz가 됨. bringup 시작 때 "There is no status packet!" 1번은 매번 나옴.
- `/joint_states` 바퀴 속도 단위가 m/s(ROBOTIS 드라이버). odom은 위치 기반이라 영향 없음.
- LiDAR 0.13 m 아래(공통 맵 받침대 7 cm)는 안 보임. 후방 ±19° 안 보임.
- **Isaac:** 공통 맵 바닥 2 cm → `scene.py`가 두꺼운 충돌체를 깔아 해결. 제자리 회전 시 odom이 4~5 % 과대, 정지 중 1분에 약 4 cm 밀림. Isaac Lab은 바퀴 동역학 불안정.
- **explore_lite:** 첫 지도에 로봇이 없으면 즉시 종료(실물은 360° 회전 뒤 시작, Isaac은 15 s 지연으로 회피). 목표는 경계 중심, 방향 고정. 종료 원인(다 탐색 / 전부 실패)을 구분할 수 없음.
- **미해결 경고:** 복구 동작의 코스트맵 비우기 시간 초과(비우기 자체는 실행됨), Nav2 충돌 검사 설정 불일치 경고, `/map` 원점 격자 정렬 경고.
- **셸 함정:** 비대화형 셸에서 `&`로 띄운 `ros2 launch`는 SIGINT를 무시함 → `setsid -f`. `pkill -f`/`pgrep -f "패턴"`은 자기 명령줄도 잡음 → `"[r]os2_control_node"`처럼 쓰거나 `ps -eo comm`. 12-01에 이 실수로 Nav2와 RViz가 안 뜬 일이 있음. `ros2 ... --no-daemon` 그래프 조회는 누락이 잦음. `tee`로 launch 출력을 남길 때는 `tee -i`(Ctrl+C에 tee가 먼저 죽지 않게).
- `RewrittenYaml`은 리스트 파라미터를 못 바꿈 → `slam_navigation.launch.py`는 YAML을 Python으로 고쳐 임시 파일로 넘김.

## 7. 2026-12-01 저녁 실물 Auto SLAM 요약

| 시도 | 설정 | 결과 |
|---|---|---|
| 탐색 1 | 2 cm, 0.1 m/s, 0.8 rad/s | 51 s 만에 탐색 완료. 벽 이중선, 휜 모서리, 끊긴 칸막이 |
| 탐색 2 | 3 cm, 0.08 m/s, 0.4 rad/s, 드라이버 수정 | 약 40 s에 중단. 저속에서 진척 판정(10 s)에 걸려 모든 목표 실패 |
| 탐색 3 | 탐색 2 + 진척 20 s, 재계산 4 s, 사전 360° 회전 | 20 s 정상 전진 뒤 배터리 방전 |

주행이 막혔던 원인과 해결은 다음과 같습니다.
- 충돌 감시가 몸통 점을 충돌로 봄 → `robot_body`
- 충돌 감시의 좌표 변환 실패 → `base_shift_correction: false`
- Pi가 PC를 못 찾음 → Pi에도 정적 피어 지정

지도 품질의 원인은 세 가지였습니다: LiDAR 드라이버의 시각과 점 순서, 빠른 회전, 2 cm 해상도. 문제 16개의 전체 표는 [업무일지 5절](업무일지_2026-12-01.md), 로그는 `simulation/records/2026-12-01/autoslam_real/`에 있습니다.

## 8. 다음 작업 (우선순위)

1. **D435 그리퍼 장착(2026-12-03)과 카메라 물체 인식:**
   - 반영할 곳: URDF(그리퍼 링크에 마운트·질량), `scene.py` 카메라(그리퍼 링크에 직접 붙임), MoveIt 충돌 모델, 팔 부하
   - bringup에 `camera:=true`
   - 바닥 물체를 Nav2 장애물로 넣을지 정함(LiDAR에 안 보임)
2. **VLM/VLA 줍기·분리배출:** 방식과 모델, 추론 위치(PC/Pi)를 정합니다. 재활용함 위치도 정해야 합니다.
3. **센서 보정 마무리:**
   - 회전 보정 결과를 받으면 `odom_vs_slam.py`로 360° 회전 비율이 1에 가까운지 확인
   - 줄자로 LiDAR 위치 재기(URDF x = −0.024 m)
   - 멀티미터로 배터리 전압 비교
4. **상자 5개 배치 시험(사용자 계획):**
   - 안전거리를 좁혀 두었습니다: `nav2.yaml` 부풀림 0.35 m, 비용 감소 5.0, MPPI 중심 검사.
   - 0.30 m에 몸 윤곽 검사를 켠 설정은 실물에서 상자 옆에 끼어 멈췄고 제어 주기가 떨어져 되돌렸습니다(12-02 20:2x).
   - 12-02 저녁 배치에서는 8자 고리가 없었습니다. 아래와 위가 0.54 m 틈 하나로만 이어지고, 다른 틈은 0.40 m였습니다.
   - loop7 결과: 가운데 틈을 지나 위쪽 왼쪽 끝까지는 갔지만, 여유 0.30 m인 곳에서 제자리 회전을 못 해 멈췄습니다.
   - **사용자: 물리적으로는 지나갈 수 있는데 못 감. 12-03에 고칠 것:**
     - 진척 판정: `SimpleProgressChecker`(20 s에 0.5 m)는 제자리 회전을 진척으로 치지 않습니다. 회전도 세는 `PoseProgressChecker` 또는 조정
     - 좁은 곳 회전: MPPI CostCritic 가중치·부풀림 비용, Rotation Shim 컨트롤러 검토
     - 경유점 도착 방향 허용 넓히기
     - 출발·복귀점은 제자리에서 돌 수 있는 곳(여유 0.35 m 이상)
     - 근거: `simulation/records/2026-12-02/obstacle_loop/run_log.md`, 녹화 `loop6`, `loop7`
   - 시험 사이에 Cartographer를 다시 띄웁니다(상자가 지도에 남음).
   - 빈 미로 Auto SLAM은 0.7 m로 검증했습니다. 필요하면 `inflation_radius:=0.7 cost_scaling:=3.0`으로 되돌립니다.
5. **논문용 남은 실험:**
   - 실물 미로 실측
   - 수정 후 Auto SLAM 3회 이상
   - 장애물 정지 시험(T2·T3, 시험계획). 오늘 8자 주행 녹화 `loop3`, `loop5`에서 장애물이 나타난 시각과 우회 경로를 분석
6. **1 cm 지도:** 팀장님 답을 받으면 녹화로 시험
7. **탐색 막바지 문제:** 벽 위·벽 밖 경계를 건너뛰는 explore 수정, 또는 관리 노드
8. **커밋:** 요청 시(12-02 저녁에 `ef72830 first commit`이 추가됨. 그 뒤 변경은 미커밋). 변경이 많아 드라이버, 설정, 시뮬레이션, 도구, 문서로 나누는 것을 권합니다.

## 9. 실물 안전 규칙

- 로봇을 움직이는 코드는 **시간 제한과 LiDAR 검사**를 반드시 넣고, 가능하면 Pi에서 실행.
- 바닥 주행, bringup, 토크 변경, 제자리 회전, 탐색 시작 전 사용자 확인. bringup은 팔을 주행 자세로 움직임. 종료는 launch에 SIGINT(팔 접고 토크 끔).
- 출발 전 로봇이 어디에 있는지 확인(미로 / 박스 위에서 바퀴 띄움). 박스 위에서는 진단의 LiDAR 여유가 방 안 물체 기준이라 의미가 없음.
- 제자리 회전은 최근접 점 0.32 m 이상일 때만(뒤 모서리 회전 반경 0.26 m).
- 지도 작성 중에는 로봇을 손으로 옮기지 않음. Cartographer를 띄우기 전에는 바퀴가 굴러가지 않게 들어서 옮김.
- OpenCR 레지스터 쓰기는 필요한 경우만(읽기 도구는 bringup이 꺼져 있을 때 사용, 포트 공유 불가).
- 후진은 LiDAR가 거의 못 보므로 쓰지 않음.
