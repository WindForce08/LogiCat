
# TurtleBot3 Physical AI 프로젝트 기술 설계 및 진행 기록

- 문서 목적: 프로젝트 설계 기준 및 진행 상황 인수인계
- 작성 기준: 2026-12-01
- 프로젝트 유형: 자율 이동·탐색·객체 인식·로봇 매니퓰레이션
- 상태: 시스템 구성 및 기술 검토 단계
- 핵심 목표: 시뮬레이션과 실제 로봇에서 공통 ROS 2 인터페이스를 사용하는 하이브리드 미션 구현

---

# 1. 프로젝트 개요

## 1.1 프로젝트 목표

TurtleBot3 Waffle Pi를 이동 플랫폼으로 사용하고 OpenMANIPULATOR-X를 장착하여 다음 작업을 수행하는 Physical AI 로봇 시스템을 개발한다.

1. 주변 환경을 인식하고 지도를 생성한다.
2. 미탐색 영역을 자율적으로 탐색한다.
3. 지정된 물체를 카메라로 탐지한다.
4. 물체의 3차원 위치를 추정한다.
5. 이동형 로봇 팔을 이용해 물체를 파지한다.
6. 작업 결과에 따라 다음 목표를 수행한다.

단순히 SLAM을 실행하는 것이 아니라, 자율 탐색과 객체 인식 및 조작을 결합하는 것이 최종 목표다.

## 1.2 미션 유형

**Hybrid Mission**

- Autonomous Exploration: 미탐색 영역을 스스로 탐색
- Object Detection: 목표 물체 탐지
- Object Localization: 물체의 3차원 위치 추정
- Manipulation: 물체 접근 및 파지
- Mission Management: 작업 상태와 실패 상황 관리

전체 작업 흐름:

```text
미션 시작
   |
   v
센서 및 로봇 상태 확인
   |
   v
SLAM 초기화
   |
   v
Frontier 탐색 목표 생성
   |
   v
Nav2 경로 계획 및 이동
   |
   v
카메라 객체 탐지
   |
   +---- 목표 물체 없음 ----> 다음 탐색 목표
   |
   v
물체 3차원 위치 추정
   |
   v
로봇 팔 접근 및 IK 계산
   |
   v
물체 파지
   |
   v
파지 성공 여부 확인
   |
   +---- 실패 ----> 재시도 또는 다른 목표
   |
   v
미션 완료
```

---

# 2. 하드웨어 구성

## 2.1 이동 플랫폼

| 항목 | 구성 |
|---|---|
| 로봇 | TurtleBot3 Waffle Pi |
| 구동 방식 | 차동 구동 |
| 구동 모터 | DYNAMIXEL XM430 계열 |
| 메인 제어기 | OpenCR |
| SBC | Raspberry Pi 계열 구성 확인 필요 |
| ROS 2 | Lyrical 사용 계획 |

## 2.2 매니퓰레이터

| 항목 | 구성 |
|---|---|
| 로봇 팔 | ROBOTIS OpenMANIPULATOR-X |
| 구동기 | DYNAMIXEL |
| 제어 방식 | ROS 2 기반 제어 |
| 모션 계획 | MoveIt 2 검토 |
| 역기구학 | IK 기반 엔드이펙터 위치 제어 |

OpenMANIPULATOR-X는 TurtleBot3와 함께 사용할 수 있도록 설계된 ROS 호환 로봇 팔이다.

## 2.3 센서

| 센서 | 모델 | 역할 | 상태 |
|---|---|---|---|
| 2D LiDAR | LDS-03 (COIN-D4) | SLAM, 장애물 인식, Navigation | 장착 확인 |
| RGB-D Camera | Intel RealSense D435 | 객체 인식, 거리 측정, 3D 위치 추정 | 장착 확인 |
| IMU | Waffle Pi 내장 구성 확인 필요 | 자세 및 운동 상태 추정 | 세부 확인 필요 |

### LDS-03

LDS-03은 360도 2D Laser Distance Sensor다.

공식 사양:
- 측정 거리: 0.05~12m
- 측정 각도: 360도
- 스캔 주파수: 약 10Hz
- 각도 분해능: 약 0.9도
- 인터페이스: 3.3V UART
- UART 통신: 115200bps
- 전원: 5V DC

주요 용도:
- 2D SLAM
- 장애물 감지
- Navigation costmap
- Frontier 기반 탐색

주의:
LDS-03은 LDS-02(LD08)와 다른 센서다. 드라이버를 혼용하지 않는다.

### Intel RealSense D435

역할:
- RGB 영상 취득
- Depth 영상 취득
- 물체 검출
- 물체까지의 거리 측정
- 물체의 카메라 기준 3차원 좌표 계산

D435는 D435i와 달리 IMU가 내장된 모델로 간주하면 안 된다.

현재 설계에서는 카메라를 로봇 본체 전면에 고정한다.
따라서 카메라 좌표계와 로봇 본체 좌표계 사이의 변환을 정확히 설정해야 한다.

---

# 3. 소프트웨어 및 개발 환경

| 항목 | 버전 또는 구성 |
|---|---|
| OS | Ubuntu 24.04 LTS |
| ROS 2 | Lyrical |
| Simulator | NVIDIA Isaac Sim 6.x |
| SLAM | Cartographer 2D (SLAM Toolbox는 비교용) |
| Navigation | Nav2 |
| Manipulation | MoveIt 2 |
| Camera SDK | librealsense |
| ROS Camera Driver | realsense-ros |
| LiDAR Driver | coin_d4_driver |
| Build System | colcon |
| Package Manager | rosdep |

## 3.1 ROS 2 Lyrical과 Ubuntu 24.04 호환성

중요한 기술적 주의사항이다.

ROS 2 Lyrical의 Ubuntu 24.04(Noble) 지원은 Tier 3이다.

따라서 Ubuntu 24.04에서 Lyrical을 사용할 경우 공식적으로 검증된 일반적인 바이너리 설치 경로와 동일하게 취급하면 안 된다. 소스 빌드와 의존성 검증이 필요하다.

반면 Ubuntu 26.04는 Lyrical의 Tier 1 플랫폼이다.

현재 프로젝트 환경인 Ubuntu 24.04 + Lyrical은 유지할 수 있지만, 드라이버와 ROS 패키지의 빌드 가능성을 개별적으로 확인해야 한다.

## 3.2 Isaac Sim 6.x 호환성

NVIDIA의 Isaac Sim 6.2 문서는 다음 구성을 권장한다.

- Ubuntu 24.04
- ROS 2 Jazzy

공식적으로 테스트된 ROS 배포판은 Humble과 Jazzy다.

다른 ROS 배포판을 시스템에 직접 설치하고 Isaac Sim에서 불러오는 방식은 Experimental로 분류된다.

따라서 현재 Lyrical 환경에서 Isaac Sim Bridge가 작동할 것이라고 가정해서는 안 된다.

## 3.3 RealSense ROS Wrapper 호환성

공식 realsense-ros README의 Ubuntu 지원 목록:

| Ubuntu | ROS 2 |
|---|---|
| Ubuntu 24.04 | Jazzy, Kilted |
| Ubuntu 22.04 | Iron, Humble |

Ubuntu 24.04 + Lyrical 조합은 해당 README에서 명시적으로 안내되지 않는다.

따라서 다음 사항을 확인해야 한다.

1. librealsense SDK 설치
2. RealSense 장치 인식
3. realsense-ros 소스 빌드
4. ROS 2 Lyrical에서 의존성 해결
5. RGB 및 Depth 토픽 발행
6. TF 프레임 정상 발행

## 3.4 LDS-03 드라이버 호환성

공식 드라이버:

- Repository: ROBOTIS-GIT/coin_d4_driver
- 센서: LDS-03 (COIN-D4)
- ROS Index에 등록된 패키지 배포판: Humble
- ROS Index 기준 버전: 1.0.2

현재 확인된 ROS Index 정보만으로 Ubuntu 24.04 + Lyrical의 바이너리 설치를 보장할 수 없다.

드라이버 저장소에는 humble, jazzy, main 브랜치가 확인된다. Lyrical에서 사용하려면 소스 빌드와 실제 센서 테스트가 필요하다.

---

# 4. 전체 시스템 아키텍처

## 4.1 시스템 구성

```text
                   Mission Supervisor
                           |
           +---------------+---------------+
           |               |               |
           v               v               v
      Exploration       Perception      Manipulation
           |               |               |
           v               v               v
       Cartographer     Object Detect     MoveIt 2
           |               |               |
           v               v               v
          Nav2          3D Position       IK / Motion
           |               |               |
           v               |               v
       /cmd_vel             |          Arm Controller
           |               |               |
           v               v               v
      TurtleBot3       RealSense       OpenMANIPULATOR-X
           |
           v
        LDS-03
```

## 4.2 핵심 소프트웨어 모듈

| 모듈 | 역할 |
|---|---|
| robot_bringup | 로봇 전체 시스템 실행 |
| robot_description | URDF, Xacro, TF 구조 |
| sensor_bringup | LiDAR 및 Camera 실행 |
| slam | 지도 생성 및 위치 추정 (Cartographer 2D) |
| exploration | Frontier 탐색 목표 생성 |
| navigation | 경로 계획 및 주행 |
| perception | 객체 탐지 및 위치 추정 |
| manipulation | 로봇 팔 제어 |
| mission_supervisor | 전체 미션 상태 관리 |

패키지 이름은 현재 설계용 예시이며 실제 생성 및 구현이 완료된 패키지를 의미하지 않는다.

---

# 5. SLAM 설계

## 5.1 기본 전략

1차 SLAM 구현에서는 LDS-03 기반 2D SLAM을 우선 적용한다.

선정:
- Cartographer 2D

비교 후보:
- SLAM Toolbox (2D, 같은 rosbag으로 비교)
- RTAB-Map (RGB-D)

선정 근거와 비교 분석은 [slam정리.md](slam정리.md) 5.2절에 정리했다.

### Cartographer 2D

사용 구현체:
- 패키지: `turtlebot3_manipulation_cartographer` (`waffle_mpx` 저장소에서 LogiCat `src/`로 복사함)
- 설정 파일: `config/turtlebot3_2d.lua`
- 라이브러리: `cartographer_ros` (Lyrical apt 바이너리, 개발 PC에 설치됨)

주요 입력:
- `/scan`
- `/tf` (`odom → base_footprint`, `base_footprint → base_scan`, `imu_link`)
- `/odom`

주요 출력:
- `/map` (`cartographer_occupancy_grid_node`)
- `/tf` (`map → odom`)
- `.pbstream` 상태 파일 (`/write_state`)

역할:
- 2D 지도 생성
- 로봇 위치 추정
- 지도 갱신
- Navigation을 위한 지도 제공

주의사항:
- 실시간 `/map`의 칸 값은 0/100이 아니라 중간 확률값을 포함한다. 시험에서 벽 칸은 최대 75였고, Nav2 기본값(`lethal_cost_threshold` 100)에서는 global costmap에서 벽이 모두 사라졌다. `slam_navigation.launch.py`는 이 값을 65로 둔다. 탐색 노드의 free/occupied 판정 기준도 같은 값에 맞춘다.
- `nav2_bringup`의 `slam:=True`는 SLAM Toolbox만 실행한다. 지도 작성 중 Nav2를 쓸 때는 `turtlebot3_manipulation_bringup/launch/slam_navigation.launch.py`로 Cartographer와 Nav2(AMCL·map_server 없음)를 함께 띄운다.
- 현재 설정은 `max_range=3.5` m(TurtleBot3 기본값), `use_imu_data=false`다. LDS-03은 12 m까지 측정하므로 시험 공간 크기에 맞춰 조정한다.
- 프로세스를 다시 시작하면 지도가 초기화되므로 주기적으로 `.pbstream`을 저장한다.

### SLAM Toolbox

Cartographer 선정을 검증하기 위한 비교 대상이다.

LogiCat `src/`의 `slam_toolbox.yaml`을 사용하고, 같은 rosbag으로 지도 품질과 처리 시간을 비교한다.

### RTAB-Map

RGB-D 카메라 데이터를 활용하는 SLAM 후보이다.

주요 활용:
- RGB-D 기반 3D 환경 인식
- 시각 기반 위치 추정
- 3D 환경 재구성

다만 현재 프로젝트에서는 LDS-03을 주 SLAM 센서로 사용하는 구성이 우선이다.

따라서 처음부터 여러 SLAM 시스템을 동시에 연결하지 않는다.

권장 순서:
1. Cartographer로 2D SLAM 검증
2. Navigation 연동 (지도 작성 중 Nav2 주행 포함)
3. D435 객체 인식 구현
4. 필요할 때 SLAM Toolbox, RTAB-Map과 비교 실험

---

# 6. 자율 탐색 설계

## 6.1 Frontier-Based Exploration

Frontier는 현재 지도에서 탐색된 영역과 아직 탐색되지 않은 영역이 만나는 경계다.

로봇은 Frontier 후보를 탐색 목표로 설정하여 지도를 확장한다.

기본 과정:

1. 현재 지도 수신
2. 미탐색 영역과 탐색 영역 경계 계산
3. Frontier 후보 추출
4. 후보 영역 클러스터링
5. 로봇과의 거리 및 이동 비용 계산
6. 탐색 목표 선정
7. Nav2에 목표 전달
8. 이동 완료 후 지도 갱신
9. 반복

## 6.2 Frontier 목표 평가

단순히 가장 가까운 Frontier를 선택하는 방식에서 시작할 수 있다.

이후 다음 요소를 추가한다.

- 이동 거리
- 예상 이동 시간
- 새롭게 관측할 수 있는 영역
- 장애물 및 위험도
- 이전에 실패한 목표인지 여부

예시 목적 함수:

```text
Score(frontier) =
    InformationGain
    - TravelCost
    - RiskPenalty
    - FailurePenalty
```

실제 구현에서는 각 항목의 단위와 정규화 방식을 정의해야 한다.

## 6.3 Exploration Supervisor

탐색을 담당하는 별도 노드를 구현한다.

주요 기능:
- SLAM 상태 확인
- Frontier 생성 및 평가
- Nav2 목표 전송
- 목표 성공 및 실패 확인
- 실패한 목표 블랙리스트 관리
- 탐색 완료 판단
- 지도 저장 요청 (`map_saver_cli`, Cartographer `/write_state`)

탐색 알고리즘과 Nav2 경로 계획은 별개의 기능으로 유지한다.

---

# 7. Navigation 설계

Nav2를 이동 로봇의 경로 계획 및 주행 제어 시스템으로 사용한다.

주요 기능:
- Global Planner
- Local Controller
- Costmap
- Behavior Tree
- Recovery Behavior

핵심 인터페이스:

| 인터페이스 | 용도 |
|---|---|
| `/cmd_vel` | 속도 명령 |
| `/odom` | 로봇 이동 정보 |
| `/scan` | LiDAR 데이터 |
| `/map` | SLAM 지도 (Cartographer occupancy grid 노드) |
| `/tf` | 좌표계 변환 |
| NavigateToPose | 목표 위치 이동 액션 |

탐색 노드는 Nav2의 `NavigateToPose` 액션을 사용해 목표를 전달하는 구조를 우선 검토한다.

---

# 8. Perception 설계

## 8.1 카메라 입력

RealSense D435에서 다음 데이터를 받는다.

- RGB Image
- Depth Image
- Camera Info
- Camera TF

실제 토픽 이름은 드라이버 설정과 namespace에 따라 달라질 수 있으므로 실행 후 확인한다.

## 8.2 객체 인식

객체 인식 파이프라인:

```text
RGB Image
   |
   v
Object Detection
   |
   v
Bounding Box
   |
   v
Bounding Box 중심 좌표
   |
   v
Depth Image에서 거리 추출
   |
   v
Camera 3D Coordinate
   |
   v
TF Transform
   |
   v
Robot Base Coordinate
```

객체 검출 모델은 프로젝트의 목표 물체와 연산 성능에 따라 선택한다.

## 8.3 3차원 좌표 변환

카메라 좌표계에서 계산한 물체 위치를 로봇 본체 좌표계로 변환해야 한다.

```text
Object Position (Camera Frame)
             |
             v
      Camera-to-Base TF
             |
             v
Object Position (Base Frame)
```

카메라가 본체 전면에 고정되어 있으므로 카메라와 본체 사이의 변환은 정적 변환으로 구성할 수 있다.

단, 카메라 장착 위치와 각도를 실제 측정하여 TF에 반영해야 한다.

## 8.4 인식 시 주의사항

- Depth 데이터의 유효 범위 확인
- RGB와 Depth 정렬 여부 확인
- 카메라 내부 파라미터 확인
- 카메라 가림 현상 확인
- LiDAR와 카메라의 시야 차이 고려
- 물체 좌표의 기준 프레임 명확화

---

# 9. Manipulation 설계

## 9.1 전체 과정

```text
객체 인식
   |
   v
물체 3D 위치 계산
   |
   v
Base Frame 기준 좌표 변환
   |
   v
목표 파지 자세 생성
   |
   v
Inverse Kinematics
   |
   v
관절 목표 생성
   |
   v
MoveIt 2 / Controller
   |
   v
OpenMANIPULATOR-X 동작
   |
   v
파지 성공 여부 확인
```

## 9.2 IK

IK(Inverse Kinematics)는 엔드이펙터의 목표 위치와 자세를 기준으로 각 관절이 움직여야 하는 각도를 계산하는 방법이다.

예를 들어 로봇 팔 끝부분을 물체 위치로 이동시키려면 각 관절의 목표 각도가 필요하다.

MoveIt 2를 사용하면 로봇 모델과 관절 제한을 바탕으로 모션 계획 및 IK 기능을 구성할 수 있다.

## 9.3 구현 시 확인할 항목

- OpenMANIPULATOR-X URDF
- 관절 이름 및 관절 제한
- End Effector 링크
- Gripper 제어 인터페이스
- MoveIt 2 설정
- 로봇 팔과 카메라의 충돌
- TurtleBot3 본체와 로봇 팔의 충돌

---

# 10. TF 좌표계 설계

기본 구조 예시:

```text
map
 └── odom
      └── base_footprint
           └── base_link
                ├── base_scan
                └── camera_link
                     └── camera_color_optical_frame
```

실제 프레임 이름은 URDF 및 센서 드라이버에서 제공하는 이름을 확인한 뒤 확정한다.

주요 프레임:

| Frame | 역할 |
|---|---|
| map | 전역 지도 좌표계 |
| odom | 연속적인 로봇 이동 좌표계 |
| base_footprint | 지면 기준 로봇 중심 |
| base_link | 로봇 본체 기준 |
| base_scan | LiDAR 기준 |
| camera_link | 카메라 기준 |
| camera_color_optical_frame | RGB 카메라 광학 좌표계 |

TF 구조가 잘못되면 SLAM, Navigation, 객체 위치 추정, 로봇 팔 제어가 모두 잘못될 수 있다.

---

# 11. Isaac Sim 연동 설계

## 11.1 목표

Isaac Sim에서 실제 로봇과 동일한 ROS 2 인터페이스를 사용한다.

시뮬레이션 센서:
- 가상 LiDAR
- 가상 RGB Camera
- 가상 Depth Camera
- Odometry
- TF

시뮬레이션 제어:
- `/cmd_vel`
- 로봇 관절 명령
- 로봇 상태 피드백

## 11.2 권장 연동 방식

실제 로봇과 시뮬레이션이 동일한 토픽 계약을 사용하도록 구성한다.

| 기능 | 실제 로봇 | Isaac Sim |
|---|---|---|
| LiDAR | LDS-03 | 가상 LiDAR |
| RGB | RealSense D435 | 가상 RGB Camera |
| Depth | RealSense D435 | 가상 Depth Camera |
| Odometry | 실제 구동부 | 시뮬레이션 |
| TF | 실제 URDF 및 센서 | 시뮬레이션 TF |
| 이동 명령 | `/cmd_vel` | `/cmd_vel` |
| 로봇 팔 | 실제 OpenMANIPULATOR-X | 가상 매니퓰레이터 |

시뮬레이션의 Ground Truth는 평가용으로 사용한다.

SLAM 입력에 Ground Truth 위치를 넣으면 실제 센서 기반 SLAM 성능을 검증할 수 없으므로 구분해야 한다.

## 11.3 ROS 2 배포판 주의사항

Isaac Sim 6.x의 공식 문서는 Ubuntu 24.04에서 Jazzy를 권장한다.

Humble과 Jazzy는 테스트된 배포판이며, Lyrical 등 다른 네이티브 배포판은 Experimental이다.

따라서 현재 프로젝트의 Lyrical 환경에서 Isaac Sim Bridge를 연동하는 것은 별도 검증 항목이다.

---

# 12. 개발 단계 및 실행 순서

전체 구현은 다음 단계로 진행한다.

## Phase 1. 환경 및 하드웨어 검증

목표: 각 장치가 ROS 2에서 정상적으로 동작하는지 확인한다.

- [ ] Ubuntu 24.04 환경 확인
- [ ] ROS 2 Lyrical 설치 상태 확인
- [ ] `ros2 doctor --report`
- [ ] LDS-03 USB 및 Serial 인식
- [ ] LDS-03 드라이버 빌드
- [ ] `/scan` 발행 확인
- [ ] LiDAR TF 확인
- [ ] TurtleBot3 `/odom` 확인
- [ ] TurtleBot3 `/cmd_vel` 확인
- [ ] D435 SDK 인식 확인
- [ ] RealSense ROS Wrapper 빌드
- [ ] RGB 및 Depth 토픽 확인
- [ ] 카메라 TF 확인
- [ ] OpenMANIPULATOR-X 제어 확인
- [ ] Isaac Sim ROS Bridge 확인

주의: 현재 위 항목은 체크리스트이며 완료된 것으로 간주하지 않는다.

## Phase 2. 기본 ROS 2 시스템 구성

목표: 로봇의 센서, TF, 제어 인터페이스를 안정화한다.

- robot_description
- robot_bringup
- sensor_bringup
- TF 구조
- Joint State
- Odometry
- cmd_vel

## Phase 3. SLAM 및 Navigation

목표: 실제 로봇이 지도를 만들고 목표 위치로 이동하게 한다.

- Cartographer 패키지 LogiCat 이식 및 빌드
- Cartographer 지도 작성
- RViz2 지도 확인
- 지도 저장 및 불러오기
- 지도 작성 중 Nav2 주행 launch (AMCL·map_server 없음)
- Nav2 설정
- Costmap 설정
- 경로 계획
- 장애물 회피
- 목표 위치 이동

## Phase 4. 자율 탐색

목표: 로봇이 미탐색 영역을 스스로 찾아 이동하게 한다.

- Frontier 추출
- Frontier Clustering
- 목표 평가
- Nav2 액션 연동
- 실패 목표 관리
- 탐색 종료 조건

## Phase 5. 객체 인식

목표: 카메라를 통해 지정된 물체를 찾고 위치를 계산한다.

- RGB 입력
- 객체 검출
- Depth 추출
- 3D 좌표 계산
- TF 변환
- 객체 위치 검증

## Phase 6. 로봇 팔 조작

목표: 물체를 실제로 잡고 이동한다.

- URDF 및 SRDF
- MoveIt 2
- IK
- 충돌 검사
- 접근 자세 생성
- Gripper 제어
- 파지 결과 확인

## Phase 7. 하이브리드 미션 통합

목표: 자율 탐색과 객체 파지를 하나의 미션으로 통합한다.

- Mission Supervisor
- 탐색 및 인식 상태 전환
- 객체 발견 시 탐색 중단
- 물체 위치 계산
- 로봇 팔 파지
- 실패 시 재시도
- 미션 완료 판단

## Phase 8. Isaac Sim 검증

목표: 실제 로봇에 적용하기 전 시뮬레이션에서 통합 검증한다.

- 로봇 모델 구성
- 센서 모델 구성
- ROS 2 Bridge
- SLAM
- Navigation
- Object Detection
- Manipulation
- 실제 로봇과 결과 비교

---

# 13. 현재 진행 상태

## 확정된 사항

- [x] TurtleBot3 Waffle Pi 사용
- [x] OpenMANIPULATOR-X 사용
- [x] LDS-03 사용
- [x] Intel RealSense D435 사용
- [x] 카메라 본체 전면 고정
- [x] 하이브리드 미션 목표 설정
- [x] Ubuntu 24.04 환경을 기준으로 설계
- [x] ROS 2 Lyrical 사용 계획
- [x] Isaac Sim 6.x 사용 계획
- [x] 2D SLAM을 우선 검토
- [x] SLAM 엔진: Cartographer 2D (SLAM Toolbox는 비교용)
- [x] Frontier 기반 자율 탐색 설계
- [x] Nav2 기반 이동 제어 설계
- [x] MoveIt 2 기반 매니퓰레이션 설계

## 아직 검증되지 않은 사항

- [ ] ROS 2 Lyrical 전체 설치 및 빌드 상태
- [ ] LDS-03 드라이버의 Lyrical 빌드
- [ ] RealSense ROS Wrapper의 Lyrical 빌드
- [x] Isaac Sim 6.1과 Lyrical 연결 (별도 브리지 없이 Isaac Python 프로세스가 Lyrical `rclpy`를 직접 사용. LogiCat `robot.launch.py mode:=isaac`로 주행·팔 확인)
- [ ] Waffle Pi 실제 토픽 및 TF 이름
- [ ] OpenMANIPULATOR-X의 현재 ROS 2 제어 패키지 호환성
- [ ] 전체 로봇 URDF 통합
- [ ] Cartographer 실제 구동 (LogiCat 이식·빌드와 `slam_navigation.launch.py` 기동은 확인. `waffle_mpx`에서 Isaac 6.1로 지도 작성까지 확인, 실물 미확인)
- [ ] Nav2 실제 구동
- [ ] Frontier 탐색 구현 (explore_lite로 Isaac 프로젝트 3 공통 맵 LiDAR 전용 탐색 완료, 2026-12-01. 실물 미확인)
- [ ] 객체 인식 모델 선정
- [ ] 물체 파지 파이프라인

## 현재 단계

**Phase 1: 환경 및 하드웨어 검증**

아직 실제 진단 명령의 출력 결과를 확인하지 않았으므로, 설치나 빌드 상태를 추정하지 않는다.

---

# 14. 다음 실행 작업

가장 먼저 현재 개발 PC의 환경을 확인한다.

```bash
lsb_release -a
uname -r
python3 --version
gcc --version
cmake --version

printenv | grep -E 'ROS|RMW|AMENT|COLCON'
ls -la /opt/ros 2>/dev/null

ros2 doctor --report
ros2 pkg list | head -30
```

다음으로 하드웨어 인식 여부를 확인한다.

```bash
lsusb

ls -l /dev/ttyUSB*
ls -l /dev/ttyACM*
ls -l /dev/serial/by-id/

groups
dmesg | tail -50
```

이 명령의 결과를 기준으로 다음 순서를 결정한다.

1. ROS 2 설치 상태 확인
2. LDS-03 드라이버 빌드 및 `/scan` 확인
3. RealSense SDK 및 ROS Wrapper 검증
4. TurtleBot3 odometry 및 cmd_vel 확인
5. OpenMANIPULATOR-X 제어 확인
6. TF 통합

기존 설치 환경을 확인하기 전에는 ROS 배포판을 삭제하거나 재설치하지 않는다.

---

# 15. 참고자료

## 15.1 공식 문서 및 프로젝트

### ROS 2

- ROS 2 Documentation
  https://docs.ros.org/

- ROS 2 Lyrical Installation
  https://docs.ros.org/en/lyrical/Installation.html

- ROS 2 Lyrical Supported Platforms
  https://docs.ros.org/en/lyrical/Releases/Release-Lyrical-Luth.html

### NVIDIA Isaac Sim

- Isaac Sim Documentation
  https://docs.isaacsim.omniverse.nvidia.com/

- Isaac Sim 6.2 ROS 2 Installation
  https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/install_ros.html

- Isaac Sim ROS 2 Tutorials
  https://docs.isaacsim.omniverse.nvidia.com/6.2.0/ros2_tutorials/index.html

### ROBOTIS TurtleBot3

- TurtleBot3 e-Manual
  https://emanual.robotis.com/docs/en/platform/turtlebot3/overview/

- LDS-03 Documentation
  https://emanual.robotis.com/docs/en/platform/turtlebot3/appendix_lds_03/

- TurtleBot3 GitHub
  https://github.com/ROBOTIS-GIT/turtlebot3

- coin_d4_driver
  https://github.com/ROBOTIS-GIT/coin_d4_driver

### ROBOTIS OpenMANIPULATOR-X

- OpenMANIPULATOR-X Documentation
  https://emanual.robotis.com/docs/en/platform/openmanipulator_x/overview/

- OpenMANIPULATOR-X Quick Start
  https://emanual.robotis.com/docs/en/platform/openmanipulator_x/quick_start_guide/

- OpenMANIPULATOR ROS 2 Packages
  https://github.com/ROBOTIS-GIT/open_manipulator

### Intel RealSense

- RealSense ROS Wrapper
  https://github.com/realsenseai/realsense-ros

- librealsense SDK
  https://github.com/realsenseai/librealsense

### Navigation 및 SLAM

- Navigation2 Documentation
  https://docs.nav2.org/

- Cartographer ROS
  https://github.com/cartographer-project/cartographer_ros

- Cartographer ROS Documentation
  https://google-cartographer-ros.readthedocs.io/

- SLAM Toolbox
  https://github.com/SteveMacenski/slam_toolbox

- RTAB-Map
  https://github.com/introlab/rtabmap_ros

- MoveIt 2 Documentation
  https://moveit.picknik.ai/

## 15.2 연구 논문 및 학술 자료

### 1. Frontier-Based Exploration

**Yamauchi, B. (1997).**
A Frontier-Based Approach for Autonomous Exploration.

Proceedings of the IEEE International Symposium on Computational Intelligence in Robotics and Automation (CIRA).

- 핵심 주제: Frontier 기반 자율 탐색
- 활용: 현재 프로젝트의 미탐색 영역 탐색 알고리즘 설계
- 연결 모듈: Exploration Supervisor

논문 검색:
https://scholar.google.com/scholar?q=A+Frontier-Based+Approach+for+Autonomous+Exploration

### 2. Simultaneous Localization and Mapping: Part I

**Bailey, T., & Durrant-Whyte, H. (2006).**
Simultaneous Localization and Mapping (SLAM): Part I.

IEEE Robotics & Automation Magazine.

- 핵심 주제: SLAM의 기본 수학적 구조
- 활용: 위치 추정과 지도 생성의 관계 이해
- 연결 모듈: SLAM

DOI:
https://doi.org/10.1109/MRA.2006.1638022

### 3. Simultaneous Localization and Mapping: Part II

**Bailey, T., & Durrant-Whyte, H. (2006).**
Simultaneous Localization and Mapping (SLAM): Part II.

IEEE Robotics & Automation Magazine.

- 핵심 주제: SLAM 알고리즘 구현과 실제 적용
- 활용: SLAM 시스템의 오차와 구현상 고려사항 이해

DOI:
https://doi.org/10.1109/MRA.2006.1678149

### 4. Cartographer

**Hess, W., Kohler, D., Rapp, H., & Andor, D. (2016).**
Real-Time Loop Closure in 2D LIDAR SLAM.

IEEE International Conference on Robotics and Automation (ICRA), pp. 1271–1278.

- 핵심 주제: Submap 기반 2D LiDAR SLAM과 실시간 루프 폐쇄
- 활용: LDS-03 기반 지도 생성 및 위치 추정 (현재 선정 SLAM)
- 연결 모듈: SLAM

논문:
https://research.google/pubs/real-time-loop-closure-in-2d-lidar-slam/

### 5. SLAM Toolbox

**SLAM Toolbox Project**

- 핵심 주제: ROS 2 기반 2D SLAM 구현
- 활용: Cartographer와의 2D SLAM 비교 실험
- 구분: 연구 논문이 아닌 오픈소스 소프트웨어 프로젝트

Repository:
https://github.com/SteveMacenski/slam_toolbox

### 6. RTAB-Map

**RTAB-Map Project**

- 핵심 주제: RGB-D 및 Visual SLAM 기반 3D 환경 인식
- 활용: D435를 활용한 RGB-D SLAM 비교 실험
- 구분: 연구 논문과 오픈소스 구현을 함께 참고할 프로젝트

Repository:
https://github.com/introlab/rtabmap_ros

---

# 16. 기술적 결론 및 설계 원칙

현재 프로젝트에서는 다음 원칙을 유지한다.

1. LDS-03을 2D SLAM 및 Navigation의 주 센서로 사용한다.
2. D435는 객체 인식과 물체의 3차원 위치 추정에 우선 사용한다.
3. SLAM(Cartographer 2D)과 Frontier Exploration은 별도 모듈로 구현하고, 다른 모듈은 `/map`과 `map → odom` TF에만 의존하게 한다.
4. Nav2는 이동 경로 계획 및 주행을 담당한다.
5. MoveIt 2는 로봇 팔의 모션 계획을 담당한다.
6. Mission Supervisor는 각 모듈의 상태를 통합 관리한다.
7. 실제 로봇과 Isaac Sim은 가능한 한 동일한 ROS 2 인터페이스를 사용한다.
8. 시뮬레이션 Ground Truth와 실제 센서 기반 추정 결과를 구분한다.
9. ROS 배포판과 센서 드라이버의 호환성은 실제 빌드 및 실행으로 검증한다.
10. 환경 진단을 마치기 전에는 기존 ROS 설치를 삭제하거나 재설치하지 않는다.

**현재 가장 중요한 작업은 새로운 알고리즘을 구현하는 것이 아니라, Ubuntu 24.04 + ROS 2 Lyrical 환경에서 LDS-03, D435, TurtleBot3, OpenMANIPULATOR-X가 각각 정상적으로 동작하는지 검증하는 것이다.**
