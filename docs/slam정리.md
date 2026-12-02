# SLAM 및 Auto SLAM 조사와 아키텍처

> 기존 SLAM 기술들의 작동 원리와 장단점을 조사하고, 자동화된 지도 생성 및 자율 탐색 기술을 비교 분석하여, 현재 프로젝트의 센서와 시뮬레이션 환경에 적합한 SLAM 및 Auto SLAM 아키텍처를 제안한다.

> 기존에 검증된 SLAM 및 Autonomous Exploration 기술을 조사하고, 우리 프로젝트의 Isaac Sim 환경에서 재사용할 알고리즘과 구현체를 선정하여 Auto SLAM 시스템의 아키텍처를 확정한다.

이 문서는 세 부분으로 나뉩니다.

1. **기존 SLAM 기술** (1~2장): 작동 원리, 방식별 장단점, 대표 구현체 비교
2. **자동 지도 생성과 자율 탐색** (3장): Auto SLAM 구성 요소, 탐색 방식과 구현체 비교, Frontier 탐색 원리, 매핑 자동화
3. **프로젝트 적용** (4~7장): 현재 센서·시뮬레이션 환경 분석, 재사용 구현체 선정과 아키텍처, 검증 계획, 개발 단계

4장의 환경 정보는 `waffle-mpx-lyrical` 저장소(`~/waffle_mpx`)의 코드(`sim/ros_io.py`, `sim/scene.py`, `turtlebot3_2d.lua`, `nav2.yaml`, `robot.launch.py`, `navigation.launch.py`)와 README를 직접 읽고 정리했습니다. LogiCat `src/`는 이 저장소에서 실물 로봇 부분만 옮겨 온 상태였고, 이후 Cartographer 패키지를 복사하고 `slam_navigation.launch.py`를 추가했습니다. **Isaac 인터페이스(`sim/`)는 아직 없습니다**(4.2절). 외부 탐색 구현체 정보는 각 저장소 공개 정보 기준이며, 이 PC(ROS 2 Lyrical)에서 빌드·실행은 아직 확인하지 않았습니다.

## 한눈에 보기

**재사용 원칙**: 검증된 구현체를 그대로 쓰고, 새로 만드는 것은 이들을 묶는 관리 계층과 launch, 평가 도구로 한정합니다.

| 구성 요소 | 선정 | 방식 |
|---|---|---|
| SLAM | **Cartographer 2D** (2D LiDAR + 휠 오도메트리) | 재사용. `waffle_mpx`에 설정돼 있고 Isaac 6.1에서 지도 저장까지 확인됨. LogiCat `src/`로 옮김. 설정값만 조정 |
| SLAM 비교 대상 | SLAM Toolbox | 비교 실험(EXP-02)에만 사용. 주 경로에는 넣지 않음 |
| 주행 | **Nav2** (기존 `nav2.yaml`, MPPI) | 재사용. 탐색 중에는 AMCL·map_server 없이 실행하는 launch만 신규 |
| 자율 탐색 | **`explore_lite`** (m-explore-ros2, Frontier 기반) | 재사용(소스 빌드). 안 맞으면 `frontier_exploration_ros2` 또는 같은 알고리즘으로 자체 구현 |
| 지도 저장 | `map_saver_cli` + Cartographer `/write_state` | 재사용 |
| 평가 | `evo` (ATE/RPE) + 커버리지 스크립트 | 재사용 + 신규 스크립트 |
| Auto SLAM Manager | 센서·TF 검사 → SLAM 기동·검증 → 탐색 → 저장 → 평가 | **신규** |
| 후속 조작 계층 | 현재 Auto SLAM 범위 밖 | 보류 |
| D435 카메라 | 현재 LiDAR 전용 SLAM에는 사용하지 않음 | 보류 |

**SLAM 엔진 결정**: 프로젝트 계획서([turtlebot3_physical_ai_project.md](turtlebot3_physical_ai_project.md))에는 "SLAM Toolbox 우선 검토"로 적혀 있고 LogiCat `src/`에도 `slam_toolbox.yaml`이 있지만, 이 문서는 **Cartographer를 주 SLAM으로 확정**합니다. 근거와 감수할 비용은 5.2절에 있습니다.

**첫 목표**: `slam_navigation.launch.py`로 Cartographer 실시간 `/map` 위에서 Nav2 주행(SLAM 모드)을 검증. 탐색은 그다음입니다.

---

# 1부. 기존 SLAM 기술

## 1. 개념 정리

### 1.1 SLAM

SLAM(Simultaneous Localization and Mapping)은 로봇이 자기 위치를 추정하면서 동시에 주변 지도를 만드는 기술입니다. 두 문제는 서로 의존합니다.

- 벽의 위치를 알아야 로봇 위치를 추정할 수 있습니다.
- 로봇 위치를 알아야 관측한 벽을 지도에 기록할 수 있습니다.

확률적으로는 센서 관측 $z$와 제어 입력 $u$가 주어졌을 때 궤적 $x$와 지도 $m$의 결합 분포를 추정하는 문제입니다.

$$
P(x_{0:t},\, m \mid z_{1:t},\, u_{1:t})
$$

| 기호 | 의미 |
|---|---|
| $x_{0:t}$ | 시간에 따른 로봇 자세(위치와 방향) |
| $m$ | 환경 지도 |
| $z_{1:t}$ | LiDAR, 카메라 등의 관측 |
| $u_{1:t}$ | 제어 입력 또는 오도메트리 |

### 1.2 Localization, Mapping, SLAM

| 작업 | 입력 | 출력 | 예 |
|---|---|---|---|
| Localization | 기존 지도 + 센서 | 로봇 위치 | 저장된 지도에서 AMCL로 위치 추정 |
| Mapping | 정확한 위치 + 센서 | 지도 | 위치를 이미 아는 상태에서 지도 작성 |
| SLAM | 센서만 | 위치 + 지도 | 처음 들어간 공간에서 지도 작성 |

SLAM은 지도를 만드는 동안만 필요합니다. 일반적인 운용 흐름은 다음과 같습니다.

1. SLAM으로 지도를 만듭니다.
2. 지도를 저장하고 SLAM을 끕니다.
3. 저장 지도에서 Localization(AMCL 등)으로 위치를 추정합니다.
4. Nav2가 목적지까지 경로를 계획하고 주행합니다.

현재 프로젝트도 이 흐름입니다(4.3절).

### 1.3 Auto SLAM

**Auto SLAM은 새로운 SLAM 알고리즘이 아닙니다.** 기존 SLAM 엔진의 준비, 실행, 감시, 평가, 복구를 시스템이 대신하는 상위 운용 계층입니다. 자율 탐색이 붙으면 "누가 로봇을 움직이는가"까지 자동화합니다.

| 단계 | 일반 SLAM | Auto SLAM |
|---|---|---|
| 센서 준비 | 사람이 연결과 데이터 확인 | 센서·TF·시간 자동 검사 |
| 설정 | 사람이 설정 파일 선택 | 센서 구성에 맞는 설정 자동 선택 |
| 실행 | 사람이 launch 실행 | 조건이 맞으면 자동 기동, 실제 동작까지 확인 |
| 주행 | 사람이 텔레옵 | 자율 탐색(Frontier 등) |
| 완료 판단 | 사람이 지도를 보고 판단 | 종료 조건 자동 판정 |
| 품질 확인 | 육안 | 지표로 자동 평가 |
| 실패 대응 | 사람이 재시작 | 원인 분류 후 유형별 대응 |

## 2. SLAM의 작동 원리

### 2.1 오도메트리와 누적 오차

오도메트리는 로봇의 이동량을 내부 센서로 계산합니다. 차동구동 로봇은 좌우 바퀴의 이동 거리 $\Delta s_L, \Delta s_R$와 바퀴 간격 $b$로 계산합니다.

$$
\Delta s = \frac{\Delta s_R + \Delta s_L}{2}, \qquad \Delta\theta = \frac{\Delta s_R - \Delta s_L}{b}
$$

$$
x_{t+1} = x_t + \Delta s \cos\theta_t, \qquad y_{t+1} = y_t + \Delta s \sin\theta_t, \qquad \theta_{t+1} = \theta_t + \Delta\theta
$$

바퀴 미끄러짐, 바닥 마찰 차이, 바퀴 지름 오차 때문에 작은 오차가 계속 쌓입니다(drift). 특히 방향 오차는 이후 이동 전체를 틀어지게 하므로 위치 오차가 거리에 따라 빠르게 커집니다. SLAM은 외부 센서 관측으로 이 오차를 보정합니다.

### 2.2 센서별 특성

| 센서 | 측정 | 강점 | 약점 |
|---|---|---|---|
| 2D LiDAR | 평면 거리 스캔 | 거리 정확, 조명과 무관 | 유리·거울·검은 물체, 높이 정보 없음, 긴 복도처럼 특징이 없는 곳에서 정합이 모호함 |
| RGB 카메라 | 영상 | 외관 정보가 풍부해 장소 인식에 유리 | 조명·텍스처 의존. 단안은 축척을 모름 |
| 깊이 카메라 | 영상 + 깊이 | 3D 구조 | 측정 거리가 짧음(수 m). 반사·투명 물체에 약함 |
| IMU | 가속도, 각속도 | 높은 주기, 회전 변화가 정확 | 적분하면 드리프트 |
| 휠 엔코더 | 바퀴 회전량 | 단순하고 단기적으로 정확 | 미끄러짐, 바퀴 지름 오차 |

### 2.3 센서 융합과 좌표계

여러 센서의 불확실성을 고려해 하나의 상태를 추정하는 것을 센서 융합이라 합니다. ROS 2에서는 `robot_localization`의 EKF로 휠 오도메트리와 IMU를 합치는 구성이 흔합니다. 예측(이전 상태 + 이동량)과 보정(새 관측)을 반복하는 구조입니다.

좌표계는 ROS REP-105 관례를 따릅니다.

```
map ── odom ── base_link ── (센서 프레임: laser, imu_link, camera ...)
```

| 변환 | 발행 주체 | 성질 |
|---|---|---|
| `map → odom` | SLAM 또는 AMCL | 불연속적으로 보정됨. 장기적으로 정확 |
| `odom → base_link` | 오도메트리 또는 EKF | 연속적이고 부드러움. 시간이 지나면 drift |
| `base_link → 센서` | URDF + robot_state_publisher | 고정 |

각 변환은 **발행자가 하나**여야 합니다. 예를 들어 SLAM과 AMCL이 동시에 `map → odom`을 내면 TF가 충돌합니다.

### 2.4 확률적 상태 추정: 베이즈 필터

로봇 위치를 하나의 값이 아니라 확률분포로 다룹니다. 새 관측이 들어오면 베이즈 규칙으로 갱신합니다.

$$
P(x \mid z) = \frac{P(z \mid x)\,P(x)}{P(z)}
$$

| 항 | 의미 |
|---|---|
| $P(x)$ | 사전 확률. 관측 전 예측 |
| $P(z \mid x)$ | 우도. 그 위치에서 이 관측이 나올 가능성 |
| $P(x \mid z)$ | 사후 확률. 관측 후 갱신된 추정 |
| $P(z)$ | 정규화 상수 |

SLAM 알고리즘은 이 "예측 → 관측 → 갱신"을 시간에 따라 반복합니다. 분포를 어떻게 표현하느냐에 따라 EKF, 파티클 필터, 그래프 최적화로 나뉩니다.

### 2.5 필터 기반: EKF-SLAM

로봇 자세와 모든 랜드마크 위치를 하나의 상태 벡터와 공분산 행렬로 관리합니다.

$$
X = \left[\, x_r,\ y_r,\ \theta_r,\ x_1,\ y_1,\ \dots,\ x_n,\ y_n \,\right]^{\top}
$$

로봇 운동과 관측이 비선형이므로 현재 추정점 주변에서 선형화(Jacobian)해 칼만 필터를 적용합니다.

예측:

$$
\hat{x}_k^{-} = f(\hat{x}_{k-1}, u_k), \qquad P_k^{-} = F_k P_{k-1} F_k^{\top} + Q_k
$$

갱신:

$$
K_k = P_k^{-} H_k^{\top} \left( H_k P_k^{-} H_k^{\top} + R_k \right)^{-1}, \qquad \hat{x}_k = \hat{x}_k^{-} + K_k \left( z_k - h(\hat{x}_k^{-}) \right)
$$

$F_k, H_k$는 운동·관측 모델의 Jacobian, $Q_k, R_k$는 각각의 잡음 공분산, $K_k$는 예측과 관측 중 어느 쪽을 얼마나 믿을지 정하는 칼만 이득입니다.

- **장점**: 수식이 명확하고 불확실성을 직접 다룹니다. 소규모 랜드마크 환경에서 정확합니다.
- **단점**: 랜드마크 $n$개에 대해 갱신 비용이 $O(n^2)$입니다. 선형화 오차가 쌓이고, 잘못된 데이터 연관(관측을 엉뚱한 랜드마크에 대응)을 되돌리기 어렵습니다.

### 2.6 파티클 기반: FastSLAM, GMapping

파티클 필터는 여러 위치 가설(입자)을 동시에 유지합니다. 관측과 잘 맞는 입자에 높은 가중치를 주고, 가중치에 따라 다시 뽑습니다(재표본화).

FastSLAM은 Rao-Blackwellized Particle Filter(RBPF)를 씁니다. 입자마다 로봇 궤적을 하나씩 가지고, 그 궤적을 조건으로 각 입자가 자기 지도를 따로 관리합니다. 궤적이 주어지면 지도 추정이 단순해지는 조건부 독립성을 이용한 것입니다.

GMapping(Grisetti et al., 2007)은 이를 2D 격자 지도에 적용하고, 스캔 정합을 반영한 제안 분포와 필요할 때만 재표본화하는 적응형 방식으로 필요한 입자 수를 줄였습니다.

- **장점**: 다봉 분포(여러 위치 가능성)를 표현할 수 있어 비선형 문제에 유연합니다. 소규모 실내 2D 매핑에서 오래 검증됐습니다.
- **단점**: 입자마다 지도를 가지므로 메모리와 연산이 입자 수에 비례합니다. 긴 루프를 돌면 올바른 가설의 입자가 사라지는 입자 고갈 문제가 있습니다.

### 2.7 그래프 기반 SLAM

현대 LiDAR·Visual SLAM 대부분이 쓰는 방식입니다.

- **노드**: 특정 시점의 로봇 자세
- **엣지**: 두 자세 사이의 상대 관계(오도메트리, 스캔 정합, 루프 폐쇄)와 그 신뢰도

모든 제약을 가장 잘 만족하는 자세 집합을 최적화로 구합니다.

$$
X^{\ast} = \arg\min_{X} \sum_{(i,j) \in E} e_{ij}^{\top}\, \Omega_{ij}\, e_{ij}
$$

| 기호 | 의미 |
|---|---|
| $X$ | 최적화할 로봇 자세들 |
| $E$ | 엣지(제약) 집합 |
| $e_{ij}$ | 제약이 말하는 상대 자세와 현재 추정 상대 자세의 차이 |
| $\Omega_{ij}$ | 정보 행렬(측정 신뢰도) |

과거 자세를 수정하면 그 자세에서 만든 지도 조각도 함께 이동하므로, 루프 폐쇄 한 번으로 지도 전체가 정렬됩니다. 대규모 환경에 유리합니다. Cartographer, SLAM Toolbox, RTAB-Map, ORB-SLAM3가 이 계열입니다.

### 2.8 Loop Closure

로봇이 건물을 한 바퀴 돌아 출발점에 왔는데, 누적 오차 때문에 추정 위치는 출발점에서 벗어나 있다고 하겠습니다. 이때 "지금 보는 곳은 예전에 본 곳"이라는 사실을 알아내 과거 노드와 현재 노드 사이에 엣지를 추가하고 그래프를 다시 최적화하면 누적 오차가 궤적 전체로 분산되어 사라집니다. 이것이 루프 폐쇄입니다.

구현 단계:

1. **후보 찾기**: LiDAR는 현재 스캔을 과거 스캔이나 submap과 비교합니다(ICP, correlative scan matching, branch-and-bound). 카메라는 Bag of Visual Words 같은 장소 인식을 씁니다.
2. **기하 검증**: 후보가 실제 기하 구조와 맞는지 정합 점수로 확인합니다.
3. **그래프 최적화**: 검증된 경우에만 엣지를 추가하고 최적화합니다.

**잘못된 루프 폐쇄는 지도를 크게 망가뜨립니다.** 비슷한 복도가 반복되는 환경에서는 특히 위험하므로 정합 점수 임계값을 보수적으로 둡니다. Durrant-Whyte와 Bailey의 Part II 논문도 데이터 연관을 SLAM의 핵심 난제로 다룹니다.

### 2.9 방식별 장단점 비교

| 구분 | EKF-SLAM | 파티클(FastSLAM, GMapping) | 그래프 기반 |
|---|---|---|---|
| 추정 대상 | 현재 자세 + 랜드마크(가우시안 하나) | 궤적 가설 여러 개, 입자별 지도 | 전체 궤적(노드)과 제약(엣지) |
| 계산량 | 랜드마크 수의 제곱 | 입자 수 × 지도 크기 | 희소 최적화. 대규모에 유리 |
| 비선형성 | 선형화 오차 누적 | 다봉 분포 표현 가능 | 반복 최적화로 재선형화 |
| 과거 수정 | 불가(필터) | 재표본화로 간접 반영 | 루프 폐쇄 시 궤적 전체 수정 |
| 약점 | 데이터 연관 실패에 취약 | 긴 루프에서 입자 고갈 | 잘못된 루프 폐쇄에 민감 |
| 현재 쓰임 | 교육·이론 | 소규모 2D | LiDAR·Visual SLAM 대부분 |

### 2.10 대표 구현체 비교

| 구현체 | 방식 | 센서 | 장점 | 단점 | ROS 2 |
|---|---|---|---|---|---|
| GMapping | RBPF | 2D LiDAR + 오도메트리 | 단순, 소규모 실내에서 검증됨 | 큰 환경과 긴 루프에 약함, 메모리 사용이 입자 수에 비례 | 공식 배포 없음(커뮤니티 포팅) |
| Cartographer | Submap + 스캔-submap 정합 + branch-and-bound 루프 폐쇄 + 그래프 최적화 | 2D/3D LiDAR, 오도메트리, IMU(선택) | 실시간 루프 폐쇄, 큰 환경, 상태 저장(`.pbstream`) | 파라미터가 많아 튜닝이 어렵고 업스트림 개발 활동이 적음. `/map`을 얻으려면 occupancy grid 노드를 따로 실행 | 있음 |
| SLAM Toolbox | Karto 계열 스캔 정합 + 포즈 그래프 | 2D LiDAR + 오도메트리 | Nav2 기본 SLAM, lifecycle 지원, 포즈 그래프 직렬화와 이어서 매핑, localization 모드 | 2D 전용, IMU를 직접 쓰지 않음(오도메트리 TF로 받음) | 있음 |
| RTAB-Map | 그래프 기반 + 외관 기반 루프 폐쇄 + 메모리 관리 | RGB-D, 스테레오, LiDAR | 센서 조합이 다양함, 3D 지도, 장기·다중 세션 | 연산·메모리 사용량이 큼, 시각 루프 폐쇄는 조명·텍스처에 민감 | 있음 |
| ORB-SLAM3 | 특징점 기반 Visual(-Inertial) + 번들 조정 | 단안, 스테레오, RGB-D (+IMU) | 높은 궤적 정확도, multi-map, relocalization | 희소 특징점 지도라 Nav2용 점유 지도를 바로 주지 않음, 텍스처 부족에 약함, GPL-3.0 | 공식 래퍼 없음 |

---

# 2부. 자동 지도 생성과 자율 탐색

## 3. 기술 비교 분석

### 3.1 Auto SLAM의 구성 요소

| 구성 요소 | 역할 | 대표 기술 |
|---|---|---|
| 센서 관리 | 연결, 데이터 주기, 타임스탬프, 프레임 검사 | 토픽 모니터링, `diagnostic_updater` |
| 상태 추정 | 오도메트리, IMU 융합 | `diff_drive_controller`, `robot_localization` |
| SLAM 엔진 | 위치 추정과 지도 생성 | Cartographer, SLAM Toolbox |
| 파라미터 조정 | 센서와 환경에 맞는 설정 | 규칙 기반 선택, 파라미터 탐색 |
| 자율 탐색 | 다음에 갈 곳 결정 | Frontier, 정보 이득, Active SLAM |
| 지도 품질 평가 | 지도의 정확도와 완성도 판정 | 커버리지, ATE/RPE, 일관성 지표 |
| 오케스트레이션 | 기동 순서, 상태 감시, 실패 복구 | 상태 머신, lifecycle 노드, launch |

### 3.2 자율 탐색 방식 비교

| 방식 | 원리 | 장점 | 단점 | 본 프로젝트 |
|---|---|---|---|---|
| 수동 텔레옵 | 사람이 운전 | 구현 불필요 | 재현성 없음, 자동화 아님 | 현재 방식(기준선) |
| 최근접 Frontier (Yamauchi 1997) | 알려진 빈 공간과 미지 공간의 경계 중 가장 가까운 곳으로 이동 | 단순, 실내에서 효과적 | 왔다 갔다 하는 비효율 | 기본 |
| 효용 기반 Frontier | 정보량 − 이동 비용(− 위험도)으로 점수화 | 같은 구조로 효율 개선 | 가중치 튜닝 필요 | **채택**(`explore_lite` 방식) |
| WFD (Wavefront Frontier Detection) | 로봇 위치에서 도달 가능한 free 공간만 BFS로 훑어 frontier 검출 | 지도 전체를 매번 훑지 않음, 도달 불가 frontier 자동 제외 | 지도가 크게 바뀌면 재탐색 | 대안 구현체의 방식 |
| 샘플링 기반 (RRT exploration, Umari 2017) | RRT로 공간을 뻗어 frontier 점 탐지 | 넓은 공간에 유리 | 무작위성, 파라미터 민감 | 범위 밖 |
| 정보 이득 / Next-Best-View | 후보 자세에서 새로 관측될 미지 셀 수를 레이캐스트로 예측 | 탐색 효율이 높음 | 후보 평가 비용 | 2차 개선 후보 |
| Active SLAM | 지도 확장과 위치 불확실성 감소를 함께 고려(루프 폐쇄 유도) | 지도 품질까지 개선 | 불확실성 추정이 필요하고 구현이 어려움 | 연구 확장 |
| 학습 기반 | 강화학습 등으로 탐색 정책 학습 | 복잡한 환경 적응 | 학습 데이터·시간, 일반화 검증 어려움 | 범위 밖 |

실내 단일 로봇, 2D LiDAR 환경에서는 Frontier 계열이 가장 검증된 방식입니다.

### 3.3 자율 탐색 구현체 비교

ROS 2 + Nav2와 바로 연동되는 공개 구현체를 비교했습니다. Nav2 공식 탐색 패키지는 없으므로 모두 서드파티입니다.

| 구현체 | 방식 | 검증된 배포판(저장소 기준) | 특징 | 판단 |
|---|---|---|---|---|
| **`explore_lite`** (m-explore-ros2) | 효용 기반 Frontier(크기·거리 점수) | Humble 이상 대상 | ROS 1 `explore_lite`의 포팅으로 가장 널리 쓰임. Nav2 `NavigateToPose` 사용. `explore/resume`(Bool)으로 정지·재개, `return_to_init`, `explore/frontiers` 마커. 도달 못 하는 목표 blacklist | **1순위** |
| `frontier_exploration_ros2` | WFD 기반 + 목표 순서 최적화 | Humble, Jazzy | 탐색 로직이 노드와 분리된 C++ 라이브러리. 비교적 최근 프로젝트 | 2순위(대안) |
| `roadmap_explorer` | 로드맵 기반 탐색 | Humble(Jazzy 미검증) | Nav2 end-to-end 연동 | 보류 |
| 자체 구현 | 3.4절 알고리즘 | — | 종료 상태·미션 연동을 원하는 대로 설계 | 위 둘이 맞지 않을 때 |

공통 주의점:

- **Lyrical 지원은 확인되지 않았습니다.** 세 구현체 모두 이 프로젝트의 ROS 2 Lyrical용 바이너리가 없을 가능성이 크므로 `vendor/`에 소스로 넣어 빌드합니다(기존 `coin_d4_driver`, `topic_based_ros2_control`과 같은 방식).
- **예제는 대부분 SLAM Toolbox 기준입니다.** 이 프로젝트는 Cartographer를 쓰므로 지도 값 차이(3.4.1절, 4.4절)를 맞춰야 합니다.
- 파라미터 이름과 동작은 빌드할 커밋의 `params.yaml`과 소스로 확인합니다.

### 3.4 Frontier 탐색의 작동 원리

재사용하는 구현체를 튜닝하고 문제를 진단하려면 내부 원리를 알아야 합니다. 구현체가 맞지 않아 직접 만들 때도 이 절을 기준으로 합니다.

#### 3.4.1 Occupancy Grid와 Frontier 정의

`nav_msgs/OccupancyGrid`의 셀 값은 다음과 같습니다.

| 값 | 의미 |
|---|---|
| -1 | 미지(unknown) |
| 0~100 | 점유 확률(%) |

map_server가 내는 저장 지도는 0과 100만 쓰지만, **Cartographer의 occupancy grid 노드는 중간 확률값을 그대로 발행합니다.** 따라서 free와 occupied를 임계값으로 나눠야 합니다. 예를 들어 저장 지도 설정(`free_thresh 0.196`, `occupied_thresh 0.65`)에 맞춰 0 ≤ 값 < 20을 free, 값 > 65를 occupied로 봅니다. free를 "값이 정확히 0"으로 판정하는 코드에 Cartographer 지도를 그대로 넣으면 frontier가 잡히지 않습니다. 시험에서 Cartographer `/map`의 free 셀은 모두 1~64였고 값 0인 셀은 하나도 없었습니다. `explore_lite`가 이렇게 판정합니다(5.3절).

Frontier는 free 셀 중 이웃에 unknown 셀이 있는 셀입니다(Yamauchi, 1997).

$$
c \in F \iff \mathrm{free}(c) \;\land\; \exists\, n \in N(c) : M(n) = -1
$$

```
? ? ? ? ? ? ? ?        ? ? ? ? ? ? ? ?
? ? F F F ? ? ?   →    ? ? * * * * ? ?
? ? F F F ? ? ?        ? ? * F F * ? ?
? ? ? ? ? ? ? ?        ? ? ? ? ? ? ? ?
 F: free   ?: unknown   *: frontier
```

로봇이 frontier로 가면 LiDAR가 새 영역을 관측하고, 새 frontier가 생깁니다. 이를 더 이상 도달 가능한 frontier가 없을 때까지 반복합니다.

#### 3.4.2 이웃 연결성

- **4방향**: 상하좌우. 단순하고 보수적입니다.
- **8방향**: 대각선 포함. 대각선으로 이어진 경계를 놓치지 않습니다.

8방향으로 검출하고, 대각선 틈을 통과 가능으로 오판하지 않도록 목표 도달 가능 여부는 Nav2 costmap과 경로 계획으로 따로 검증합니다.

#### 3.4.3 클러스터링과 대표점

문 앞에 frontier 셀이 50개 있다고 목표를 50개 만들면 안 됩니다. 인접한 frontier 셀을 연결 성분 레이블링(BFS 등)으로 묶어 클러스터 하나를 후보 하나로 봅니다.

```python
import numpy as np
from scipy import ndimage

EIGHT = np.ones((3, 3), dtype=bool)

def detect_frontier_clusters(grid, free_max=20, min_cells=7):
    """grid: OccupancyGrid.data를 (height, width)로 바꾼 int 배열."""
    free = (grid >= 0) & (grid < free_max)
    unknown = grid == -1
    frontier = free & ndimage.binary_dilation(unknown, structure=EIGHT)
    labels, n = ndimage.label(frontier, structure=EIGHT)
    clusters = []
    for k in range(1, n + 1):
        rows, cols = np.nonzero(labels == k)
        if len(rows) >= min_cells:
            clusters.append((rows, cols))
    return clusters
```

클러스터의 무게중심은 free 공간 밖에 있을 수 있습니다(예: L자 경계). 목표는 다음 순서로 정합니다.

1. 클러스터 무게중심 계산
2. 무게중심에 가장 가까운 클러스터 셀 또는 주변 free 셀 선택
3. Nav2 costmap 비용이 inscribed(253) 미만인지 확인
4. 경로 계획이 가능한지 확인
5. `PoseStamped` 생성

#### 3.4.4 목표 선택 점수

가장 가까운 frontier만 고르면 작은 구석을 오가며 시간을 낭비할 수 있습니다. 정보량, 이동 비용, 위험도를 함께 봅니다.

$$
S(g) = \alpha\, G(g) - \beta\, D(g) - \gamma\, R(g)
$$

| 항 | 의미 | 기본 | 개선 |
|---|---|---|---|
| $G(g)$ | 예상 정보 획득량 | 클러스터 크기 | 목표 자세에서 레이캐스트로 예상한 신규 관측 셀 수 |
| $D(g)$ | 이동 비용 | 로봇과 frontier 사이 거리 | Nav2 `ComputePathToPose` 경로 길이 |
| $R(g)$ | 위험도 | 미사용 | costmap 평균 비용, 좁은 통로 |

`explore_lite`의 `gain_scale`과 `potential_scale`이 각각 $\alpha$와 $\beta$에 해당합니다. 예를 들어 A는 2 m 거리의 작은 구석, B는 5 m 거리의 큰 방 입구라면 거리만 보면 A, 점수로 보면 B가 선택될 수 있습니다.

#### 3.4.5 격자 좌표 → 월드 좌표

`OccupancyGrid.data`는 행 우선(row-major)입니다. 인덱스 `k`의 열 $i$ = `k % width`, 행 $j$ = `k // width`입니다. 해상도 $r$, 원점 $(x_0, y_0, \theta_0)$일 때 셀 중심의 월드 좌표는 다음과 같습니다.

$$
x = x_0 + (i + 0.5)\,r\cos\theta_0 - (j + 0.5)\,r\sin\theta_0
$$

$$
y = y_0 + (i + 0.5)\,r\sin\theta_0 + (j + 0.5)\,r\cos\theta_0
$$

목표는 `frame_id: map`인 `geometry_msgs/PoseStamped`로 만듭니다. **목표 위치는 반드시 도달 가능한 free 공간이어야 합니다.**

#### 3.4.6 Nav2 연동

Frontier 노드는 목적지만 정하고, 경로 계획·추종·복구는 Nav2가 맡습니다.

```
Frontier 목표 (PoseStamped, frame map)
  → NavigateToPose 액션 (/navigate_to_pose)
  → BT Navigator → Planner Server → Controller Server
  → /cmd_vel
```

탐색 루프는 다음과 같습니다. 실제 노드는 액션을 비동기로 호출하고 지도 갱신은 콜백으로 처리합니다.

```text
주기마다(또는 /map 갱신 시):
    frontier 클러스터 재계산
    현재 목표의 클러스터가 사라졌으면(이미 관측됨) 새 목표로 교체

목표 선택:
    후보 = 최소 크기 이상, blacklist 아님
    점수 최댓값 선택. 후보가 없으면 탐색 종료

NavigateToPose 결과:
    SUCCEEDED → 다음 목표 선택
    ABORTED 또는 일정 시간 진행 없음 → blacklist에 추가하고 다음 목표 선택
    CANCELED → 외부 지시(일시정지 등)를 따름
```

#### 3.4.7 실패 목표 blacklist

벽 너머, 좁은 통로, costmap상 장애물 위의 목표는 계속 실패합니다. 같은 목표를 반복 선택하지 않도록 실패한 목표를 후보에서 뺍니다. 지도가 바뀌면 길이 열릴 수 있으므로 시간이 지나거나 그 주변 지도가 바뀌면 다시 후보로 넣는 것이 이상적입니다. `explore_lite`는 blacklist를 내장하고 있으며, 해제 조건은 빌드할 소스로 확인합니다.

#### 3.4.8 탐색 종료 판정

frontier가 없다고 바로 "완료"는 아닙니다. 도달 못 하는 frontier만 남은 경우도 있습니다. 구현체가 이 구분을 해 주지 않으면 Auto SLAM Manager가 판정합니다(5.8절).

| 상태 | 조건 |
|---|---|
| `COMPLETE` | 최소 크기 이상의 frontier가 없음 |
| `PARTIAL` | frontier는 남았지만 모두 반복 실패(blacklist) |
| `TIMEOUT` | 전체 제한 시간 초과 |
| `STALLED` | 일정 시간 동안 known 셀이 거의 늘지 않음 |
| `FAILED` | SLAM 또는 주행 계층 오류 |
| `STOPPED` | 사용자나 Auto SLAM 관리 로직이 중단 |

### 3.5 매핑 자동화 기술

#### 3.5.1 센서·TF·시간 검사

토픽이 존재하는지만 보면 안 됩니다. 다음을 확인합니다.

- 메시지가 실제로 들어오는가(최근 수신 시각)
- 주기가 기대값에 가까운가
- 타임스탬프가 단조 증가하고 시뮬레이션 시간과 맞는가
- NaN, 범위 밖 값의 비율
- `frame_id`가 설정과 같은가
- 필요한 TF가 조회되는가

예를 들어 10 Hz여야 할 LiDAR가 2 Hz로 들어오면 SLAM을 시작하지 않습니다.

#### 3.5.2 SLAM 알고리즘 자동 선택

| 센서 구성 | 후보 |
|---|---|
| 2D LiDAR + 오도메트리 | Cartographer 2D, SLAM Toolbox |
| 3D LiDAR + IMU | Cartographer 3D 등 |
| RGB-D | RTAB-Map |
| 스테레오 + IMU | ORB-SLAM3, RTAB-Map |
| 단안 카메라 | ORB-SLAM3 Monocular |

센서 종류만으로 고르면 안 됩니다. 실제 주기, 데이터 품질, 연산 여유, 환경 특성(텍스처, 반복 구조)을 함께 봐야 합니다. 이 프로젝트는 센서 구성이 고정돼 있으므로 **자동 선택은 우선순위가 낮습니다**(5.11절).

#### 3.5.3 파라미터 자동 조정

평가 함수를 정의하고 이를 최소화하는 파라미터를 찾습니다.

$$
J(\theta) = w_1 E_{\mathrm{traj}} + w_2 E_{\mathrm{map}} + w_3 E_{\mathrm{time}}, \qquad \theta^{\ast} = \arg\min_{\theta} J(\theta)
$$

$\theta$는 SLAM 파라미터 집합, $E_{\mathrm{traj}}$는 궤적 오차, $E_{\mathrm{map}}$은 지도 품질 오차, $E_{\mathrm{time}}$은 연산 시간입니다.

| 방법 | 원리 | 특징 |
|---|---|---|
| Grid Search | 정한 조합을 모두 실험 | 단순, 조합 수가 늘면 비용 급증 |
| Random Search | 무작위 조합 | 구현 쉬움, 고차원에서 Grid보다 효율적 |
| Bayesian Optimization | 이전 결과로 다음 실험 선택 | 실험 횟수 절약 |
| 유전 알고리즘 | 교배·변이로 개선 | 복잡한 공간 탐색 |
| 강화학습 | 환경 변화에 따라 정책 학습 | 연구 주제, 해석 어려움 |

도입 순서가 중요합니다. 센서나 TF가 잘못된 상태에서 파라미터를 최적화하면 틀린 결과에 맞추게 됩니다.

1. **수동 고정**: 기본 설정으로 안정적인 지도를 만듭니다.
2. **규칙 기반**: 센서 주기와 품질에 따라 미리 정한 설정 중 하나를 고릅니다.
3. **파라미터 탐색**: Isaac에서 같은 rosbag을 반복 재생해 설정별 지도 품질을 비교합니다.
4. **적응형 최적화**: 환경과 결과에 따라 자동 선택합니다.

#### 3.5.4 지도 품질 평가

| 지표 | 내용 | 정답 필요 |
|---|---|---|
| ATE (Absolute Trajectory Error) | 추정 궤적과 실제 궤적의 전체 오차 | 필요 |
| RPE (Relative Pose Error) | 구간별 상대 이동 오차 | 필요 |
| 커버리지 | 탐색 대상 영역 중 known 셀 비율 | 대상 영역 정의 필요 |
| 지도 일관성 | 벽 중복(이중 벽), 끊긴 복도 여부 | 정답 지도가 있으면 정량화 가능 |
| 루프 폐쇄 보정량 | 루프 폐쇄 전후 자세 변화 | 불필요 |
| 처리 시간 | SLAM 연산 지연 | 불필요 |

커버리지는 지도 밖 공간까지 분모에 넣지 않도록 탐색 대상 영역을 정의해야 합니다. 커버리지가 높아도 이중 벽이 있으면 좋은 지도가 아닙니다. 시뮬레이션은 실제 궤적과 장면 형상을 알기 때문에 ATE/RPE와 정답 지도 비교가 가능합니다. 이것이 Isaac에서 먼저 개발하는 큰 이유입니다.

#### 3.5.5 실패 감지와 복구

모든 오류를 재시작으로 해결하면 안 됩니다. LiDAR가 끊겼는데 SLAM을 재시작하면 지도만 잃습니다.

| 오류 | 대응 |
|---|---|
| LiDAR 끊김 | 탐색 일시정지, 주행 취소, 센서 복구 대기 |
| 오도메트리 이상 | 로봇 정지, 컨트롤러 상태 점검 |
| SLAM 프로세스 종료 | 로그 확인 후 재시작. 지도가 초기화되므로 주기적 상태 저장 필요 |
| 위치 추정 실패(scan matching 실패, 위치 급변) | 정지, 제자리 회전으로 관측 확보, 지속되면 오류 |
| 잘못된 루프 폐쇄 의심 | 지도 신뢰도 저하 표시, 재매핑 판단 |
| 지도 품질 저하 | 파라미터 조정 또는 재매핑 |

---

# 3부. 프로젝트 적용

## 4. 현재 환경 분석

### 4.1 로봇과 센서

| 구분 | 실물 | Isaac Sim | SLAM 관점 |
|---|---|---|---|
| 차체 | TurtleBot3 Waffle Pi, 차동구동. 바퀴 간격 0.288 m, 반지름 0.033 m, 최대 0.26 m/s·1.82 rad/s | 같은 URDF를 USD로 변환 | 저속 실내 로봇 |
| 2D LiDAR | LDS-03(COIN-D4), Pi USB 연결 | PhysX 레이캐스트 `/scan`: 360°, 400점(0.9° 간격), 0.05~12 m, 10 Hz, `base_scan` 프레임, **잡음 없음** | 주 SLAM 센서 |
| 휠 오도메트리 | OpenCR가 읽은 바퀴 위치 → `diff_drive_controller` | `/isaac/joint_states` → Isaac 토픽 하드웨어 플러그인 → `diff_drive_controller` | `/odom`과 `odom → base_footprint` TF |
| IMU | OpenCR IMU → `imu_broadcaster` → `/imu` | **없음** | 현재 Cartographer는 IMU 미사용 |
| RGB-D | RealSense D435(전방) | 이상적 핀홀 RGB + m 단위 32FC1 깊이, **잡음 없음** | SLAM 대신 장애물·물체 인식 |
| 매니퓰레이터 | OpenMANIPULATOR-X | 동일 | 주행 중 접은 자세(Nav2 footprint 기준) |
| 연산 | Pi: 센서·바퀴·팔 제어, 로봇 TF / 제어 PC: Cartographer, Nav2, MoveIt | RTX 5060 노트북 | SLAM과 탐색은 PC에서 |

### 4.2 이미 있는 SLAM·주행 자산

위치는 `waffle_mpx/src` 기준입니다. 마지막 열은 LogiCat `src/`에 있는지 나타냅니다.

| 자산 | 위치 | 내용 | 검증 상태 | LogiCat `src/` |
|---|---|---|---|---|
| Cartographer 패키지 | `turtlebot3_manipulation_cartographer/` | ROBOTIS 패키지. 자체 `online_node`(cartographer_ros 노드 실행 파일) + `cartographer_occupancy_grid_node`(해상도 0.05 m). `cartographer.launch.py`(`use_sim_time` 기본 false) | Isaac 6.1에서 지도 작성·저장 확인 | 있음(그대로 복사, Lyrical 빌드 확인) |
| Cartographer 설정 | `.../config/turtlebot3_2d.lua` | tracking `imu_link`, published `odom`, `provide_odom_frame=false`, `use_odometry=true`, `use_imu_data=false`, `min_range=0.12`, `max_range=3.5`, online correlative scan matching 켬, 루프 폐쇄 `min_score=0.65` | TurtleBot3 기본값 기반 | **없음**(패키지와 함께 옮김) |
| Cartographer 라이브러리 | `/opt/ros/lyrical` | apt 바이너리 `cartographer` 2.0.9004, `cartographer_ros` 2.0.9003 | 이 PC에 설치됨 | 소스 빌드 불필요 |
| SLAM Toolbox 설정 | LogiCat `turtlebot3_manipulation_bringup/config/slam_toolbox.yaml` | online async, `base_frame: base_footprint`, 거리 범위는 Cartographer 설정에서 가져옴(0.12~3.5 m) | 실행한 적 없음(쓰는 launch 없음) | 있음. 비교 실험(EXP-02)용으로 유지 |
| Nav2 설정 | `turtlebot3_manipulation_bringup/config/nav2.yaml` | MPPI 컨트롤러. global costmap(static + obstacle + inflation 0.7 m, unknown 추적), local costmap(voxel, 3×3 m rolling, nvblox 선택). planner `allow_unknown: true`. AMCL·map_server 설정 포함 | 저장 지도로 목표 도달 확인(Isaac 6.1) | 있음(nvblox layer 제외) |
| Nav2 launch | `navigation.launch.py` | `nav2_bringup/bringup_launch.py`에 `map` 인자 필수 → AMCL + map_server 기동 | **SLAM 중 Nav2를 띄우는 launch 없음** | 있음(같은 상태) |
| SLAM 모드 Nav2 launch | LogiCat `slam_navigation.launch.py` | Cartographer + Nav2(AMCL·map_server 없음), `lethal_cost_threshold` 65 | mock 로봇 + 합성 scan으로 기동 확인(5.6절) | 있음(신규) |
| 예제 지도 | `maps/isaac_room.yaml` | 0.05 m, 원점 (-2.3, -2.25) | 있음 | 없음 |
| 시뮬레이터 인터페이스 | `sim/scene.py`, `sim/ros_io.py`, `vendor/topic_based_ros2_control`, `robot.launch.py mode:=isaac` | 장면 생성, `/scan`·카메라·`/clock` 발행, 바퀴·팔 명령 수신 | 있음 | 옮김(`src/sim/`, `src/tools/export_urdf.py`, Isaac Lab `lab_demo.py`·`lab_robot.py` 포함). LogiCat만으로 Isaac 주행·팔 확인 |
| 외부 소스 관리 | `vendor/`, `vendor/revisions.repos` | `coin_d4_driver`, `dynamixel_sdk`, `topic_based_ros2_control` | 탐색 구현체도 여기에 추가 | 있음(`coin_d4_driver`, `dynamixel_sdk`, `topic_based_ros2_control`, `m-explore-ros2`) |
| 자율 탐색 | LogiCat `vendor/m-explore-ros2`, `config/explore.yaml` | `explore_lite` 326cf8a. 입력 `/global_costmap/static_layer` | Lyrical 빌드, mock 연결 시험(5.3절) | 있음(신규) |
| Auto SLAM Manager | — | — | **없음** | 없음 |

### 4.3 현재 매핑 흐름과 자동화 대상

지금은 사람이 모든 단계를 진행합니다. 아래는 `waffle_mpx` 기준이고, Cartographer 패키지와 Isaac 인터페이스를 LogiCat으로 옮겼으므로 LogiCat에서도 같은 흐름입니다.

```
Isaac: scene.py ──/scan, /clock, /camera/*──────────────────────────┐
       ▲ /isaac/wheel_commands     │ /isaac/joint_states             │
       │                           ▼                                 ▼
       └── ros2_control (robot.launch.py mode:=isaac)          Cartographer
             diff_drive_controller ──/odom, TF odom→base_footprint──▶ │
             ▲ /cmd_vel                                               │ TF map→odom
             │                                                        ▼
         키보드 텔레옵 (사람)                          occupancy_grid_node → /map
                                                                      │
                                     map_saver_cli (사람) → isaac_room.pgm/yaml
                                                                      │
                     Cartographer 종료 → navigation.launch.py map:=... (AMCL)
                     → RViz 2D Pose Estimate(사람) → Nav2 Goal(사람)
```

| 단계 | 현재(사람) | 목표(자동) |
|---|---|---|
| 기동 | 터미널마다 launch 실행 | launch 하나 + Manager가 순서와 준비 상태 확인 |
| 센서 확인 | RViz로 눈으로 확인 | 센서·TF·시간 자동 검사 |
| 주행 | 키보드 텔레옵 | `explore_lite` → Nav2 |
| 완료 판단 | 지도를 보고 판단 | 종료 판정 상태 |
| 저장 | `map_saver_cli` 수동 실행 | 자동 저장 + 메타데이터 |
| 품질 확인 | 육안 | 지표 계산(Isaac 정답과 비교) |
| 이후 주행 | Cartographer 끄고 AMCL로 Nav2 재기동, 초기 위치 수동 지정 | (선택) 자동 전환과 초기 위치 자동 설정 |

### 4.4 확인된 제약과 주의점

1. **시뮬레이션 센서에 잡음이 없습니다.** `/scan`은 이상적인 레이캐스트이고 깊이 영상도 잡음 모델이 없습니다. Isaac에서의 SLAM 결과는 실물보다 낙관적입니다. 거리 잡음과 누락을 넣은 조건을 실험에 포함해야 합니다.
2. **Cartographer `max_range`가 3.5 m입니다.** TurtleBot3 기본값을 그대로 쓴 것으로 보입니다. 시뮬레이션 LiDAR와 LDS-03 모두 12 m까지 냅니다. 큰 공간에서는 3.5 m 밖의 벽을 정합에 쓰지 못하므로 시험 환경 크기에 맞춰 재검토합니다. LogiCat `slam_toolbox.yaml`도 이 값을 그대로 가져왔으므로, EXP-02 비교 때 두 값을 같게 맞춥니다.
3. **Cartographer 실시간 `/map`은 중간 확률값입니다.** 저장 지도는 `map_saver_cli`가 0/100으로 바꿔 주지만, 탐색 중에는 Nav2와 탐색 노드가 실시간 `/map`을 직접 받습니다. Nav2 static layer는 기본적으로 값 100 이상만 장애물로 봅니다(costmap 수준 파라미터 `lethal_cost_threshold`. `static_layer.` 아래가 아님). **실측 결과 Cartographer 벽 셀은 최대 75이고 100은 나오지 않았습니다.** 기본값 100에서는 static layer가 벽을 전부 free로 바꿔 global costmap에서 벽이 사라졌고, 65로 낮추면 벽이 모두 장애물로 들어왔습니다(5.6절 시험). 그래서 `slam_navigation.launch.py`는 이 값을 저장 지도 기준인 65로 둡니다. 저장 지도(0/100)로 주행할 때는 결과가 같으므로 영향이 없습니다.
4. **시뮬레이션에 IMU가 없습니다.** `use_imu_data=false`라 지금은 실물과 시뮬레이션이 일관됩니다. 실물에서 IMU를 쓰려면 시뮬레이션에도 IMU를 추가해야 합니다. 예전에는 `base_link` 질량이 바퀴 축 위(x = 0)에 있어 Isaac 차체가 약 8.5° 앞으로 기운 채 놓였습니다. 질량 위치를 차체 상자 중심(x = −0.064, z = 0.047 m)으로 옮겨 지금은 수평입니다(pitch −0.15°, 2026-12-01). 전체 무게중심은 팔 자세에 따라 바퀴 축 뒤 38~66 mm입니다. `ros_io.py`는 차체가 기울어도 LiDAR 레이를 수평으로 유지합니다.
5. **SLAM 모드 Nav2 launch가 필요했습니다.** `navigation.launch.py`는 저장 지도를 요구하고 AMCL을 띄웁니다. 탐색 중에는 Cartographer가 `map → odom`을 내므로 AMCL을 띄우면 TF가 충돌합니다. AMCL과 map_server 없이 Nav2 주행 계층만 띄우는 `slam_navigation.launch.py`를 추가했습니다(5.6절).
6. **`odom → base_footprint` 발행자는 `diff_drive_controller` 하나입니다.** `ros_io.py`는 TF를 내지 않으므로 중복 발행 문제는 없습니다. Cartographer도 `provide_odom_frame=false`라 odom 프레임을 만들지 않습니다.
7. **Nav2 footprint는 팔을 접은 자세 기준입니다.** 탐색 중에는 팔을 접어 둬야 합니다.
8. **검증 버전이 다릅니다.** README의 Cartographer·Nav2 검증은 Isaac Sim 6.1이고, LogiCat 평가 문서는 Isaac Sim 6.2 기준을 포함합니다. 6.2에서 매핑·주행을 다시 확인해야 합니다.
9. **Cartographer 패키지는 `waffle_mpx`에서 그대로 복사했습니다.** 개발 PC에는 의존 `cartographer_ros` Lyrical apt 바이너리가 있어 별도 빌드 없이 LogiCat 작업 공간 전체가 빌드됩니다. 2026-12-01 확인 당시 Pi의 로컬 ROS 패키지 목록에는 Cartographer ROS core가 없어, 실물에서는 Cartographer를 PC에 두고 Nav2와 explore_lite를 Pi에서 실행하도록 분리했습니다. LogiCat의 `slam_toolbox.yaml`은 어떤 launch에서도 쓰지 않으므로 비교 실험(EXP-02)용으로만 남깁니다. 실물에서는 `use_sim_time:=false`(기본값), Isaac에서는 `true`로 실행합니다.
10. **Isaac에서 제자리 회전하면 odom이 실제보다 크게 셉니다.** 360° 회전 세 번에서 odom/정답 비율이 1.037~1.054였습니다(방향·속도 무관). `wheel_separation`(0.288 m)과 `wheel_radius`(0.033 m)는 URDF와 같고 직진 1 m 오차는 0.6 cm라, 바퀴 미끄러짐으로 봅니다. Cartographer 스캔 정합이 보정하므로 SLAM에는 영향이 작았습니다(5.6절). 실물 비율은 따로 재야 하므로 공용 설정의 `wheel_separation_multiplier`는 바꾸지 않았습니다.
11. **Isaac Lab(Newton MJWarp)에서는 바퀴 구동이 불안정합니다.** `lab_demo.py`로 바퀴에 2 rad/s를 주면 바퀴 속도가 ±110 rad/s까지 튀고 명령을 끊은 뒤에도 돌며, 차체는 1초에 1~2 cm만 움직입니다. `waffle_mpx` 원본 USD도 결과가 같고, 팔(`joint1`)은 목표를 따릅니다. 이 PC의 Lab 환경에서 `--physics physx`는 USD 모듈 충돌로 시작하지 못합니다. Lab을 주행 학습에 쓰려면 바퀴·캐스터 접촉 모델부터 손봐야 합니다.
12. **프로젝트 3 공통 맵의 바닥판은 두께 2 cm입니다.** 이 위에서 탐색하던 로봇이 같은 지점에서 두 번, 차체가 7 mm 가라앉고 앞으로 2.4° 숙은 채 굳었습니다. 그 뒤로는 바퀴만 헛돌았고, 그동안 odom이 움직였다고 보고해 Cartographer 지도가 번졌습니다. 그 지점에는 바닥 말고 충돌체가 없었습니다. `scene.py`가 `--world`일 때 바닥면(z = 0) 아래에 두께 1 m짜리 보이지 않는 충돌체를 깔자 같은 구간을 문제없이 지나갔습니다. 에셋 파일은 바꾸지 않았습니다.
13. **explore_lite는 첫 비용 지도에 경계가 없으면 바로 끝납니다.** Cartographer와 동시에 띄우면 첫 지도에 로봇이 들어 있지 않아("Robot out of costmap bounds") 시작하자마자 `exploration_complete`를 냅니다. `auto_slam.launch.py`는 explore_lite를 15초(`explore_delay`) 늦게 띄웁니다. 그래도 일찍 끝난 경우를 Manager가 `explore/resume`으로 다시 시작하게 해야 합니다(5.8절).
14. **팔 주행 자세는 bringup 자세입니다.** OpenCR 펌웨어(ROBOTIS turtlebot3_manipulation, 모델 0x5000·버전 5, PING으로 확인)는 팔 자세를 저장하지 않고 전원을 켤 때 있던 자리에서 토크만 겁니다. bringup 때 팔을 움직이는 것은 하드웨어 드라이버의 `arm_ready_positions`(0, −1.0, 0.7, 0.3 rad)입니다. 이 값을 ros2_control xacro의 `arm_ready` 한 곳에 두고 mock 초기값과 Isaac 시작 자세(`scene.py` `ARM_READY`)에도 씁니다. 이 자세에서 전체 무게중심은 바퀴 축 뒤 59.5 mm이고, 팔 전체가 Nav2 footprint 안에 들어갑니다.
15. **Isaac에서 정지 명령 중에도 로봇이 천천히 밀립니다.** 바퀴 목표 속도가 0인데 1분에 약 4 cm 앞으로 움직였습니다. 바퀴 구동이 강성 0·감쇠 1의 속도 구동이라 위치를 붙잡지 못합니다. odom은 바퀴 회전을 따라가므로 SLAM과는 일관되지만, 정지 정확도를 재는 시험에서는 고려해야 합니다.
16. **OpenCR 바퀴 엔코더는 bringup 사이에도 누적될 수 있습니다.** PC 하드웨어 드라이버는 `on_activate()`에서 방향 보정된 좌우 바퀴 위치를 기준점으로 저장하고 `read()`에서 빼도록 수정했습니다(2026-12-01). 전체 빌드와 mock 기동은 확인했으나, 실물 Pi에 반영하거나 실물 odom 시작값을 확인하지는 않았습니다.

## 5. 재사용 구현체 선정과 아키텍처

### 5.1 선정 기준

1. **검증 이력**: 논문이나 널리 쓰이는 공개 구현으로 동작이 검증됐는가
2. **센서 적합성**: 2D LiDAR + 휠 오도메트리(시뮬레이션에 IMU 없음)로 동작하는가
3. **기존 자산**: 이 프로젝트에 이미 설정·검증된 것이 있는가
4. **Nav2 연동**: `/map`, `map → odom`, `NavigateToPose`로 바로 연결되는가
5. **Lyrical 빌드**: 이 PC의 ROS 2 Lyrical에서 빌드할 수 있는가
6. **제어 가능성**: Manager가 시작·정지·재개·완료 확인을 할 수 있는가

### 5.2 SLAM 엔진: Cartographer 2D

| 후보 | 센서 적합성 | 기존 자산 | Nav2 연동 | 지도 저장·재사용 | 위험 | 판단 |
|---|---|---|---|---|---|---|
| **Cartographer 2D** | LiDAR + 오도메트리(+IMU 선택) | 패키지·설정·Isaac 검증 있음(`waffle_mpx`에서 LogiCat으로 복사함) | `map → odom` 제공, `/map`은 occupancy grid 노드 | `map_saver_cli`로 pgm, `/write_state`로 `.pbstream` | 파라미터 많음, 실시간 지도가 중간값(4.4절 3), 업스트림 정체 | **선정** |
| SLAM Toolbox | LiDAR + 오도메트리 | LogiCat `slam_toolbox.yaml`(실행한 적 없음). `nav2_bringup`의 `slam:=True`가 기본으로 사용 | Nav2 기본 SLAM | 포즈 그래프 직렬화, 이어서 매핑, localization 모드 | 2D 전용 | **비교용**(EXP-02) |
| RTAB-Map (RGB-D) | D435 + 오도메트리 | 없음 | 2D 투영 지도 가능 | DB, 다중 세션 | 연산량 큼, 시뮬레이션 깊이가 이상적이라 sim-real 차이 큼 | 보류(3D 지도가 필요해지면) |
| ORB-SLAM3 | D435 RGB-D | 없음 | 점유 지도를 바로 주지 않음 | atlas | ROS 2 공식 래퍼 없음, GPL-3.0 | 제외 |

**Cartographer를 주 SLAM으로 확정합니다.** 프로젝트 계획서의 "SLAM Toolbox 우선 검토"와 다르게 정한 이유는 다음과 같습니다.

1. 이 로봇의 설정(`turtlebot3_2d.lua`)으로 Isaac에서 지도 작성·저장까지 확인된 유일한 SLAM입니다. `slam_toolbox.yaml`은 아직 한 번도 실행하지 않았습니다.
2. 실시간 루프 폐쇄와 `.pbstream` 상태 저장을 지원합니다.
3. 실물에서 OpenCR IMU를 쓰고 싶으면 `use_imu_data`만 켜면 됩니다(4.4절 4). SLAM Toolbox는 IMU를 직접 쓰지 않습니다.
4. Lyrical apt 바이너리(`cartographer_ros` 2.0.9003)가 있어 빌드 부담이 없습니다.

대신 다음 비용을 감수하고, 각각 아래처럼 대응합니다.

| 비용 | 대응 |
|---|---|
| 실시간 `/map`이 중간 확률값 | Nav2 `lethal_cost_threshold` 65(4.4절 3). 탐색 입력은 static layer 출력(5.3절) |
| `nav2_bringup`의 `slam:=True`와 `slam_launch.py`는 SLAM Toolbox 전용 | Cartographer와 Nav2(AMCL·map_server 없음)를 묶은 `slam_navigation.launch.py`를 직접 작성(5.6절) |
| lifecycle 노드가 아님 | Manager가 프로세스 상태와 `map → odom`·`/map` 출력으로 정상 여부 판정(5.8절) |
| 재시작하면 지도가 초기화됨 | 탐색 중 주기적으로 `.pbstream` 저장(5.8절) |
| 파라미터가 많고 업스트림 개발이 정체됨 | TurtleBot3 기본값에서 출발해 `max_range` 등 몇 개만 조정 |
| 탐색 예제 대부분이 SLAM Toolbox 기준 | `explore_lite`에 `/map` 대신 Nav2 static layer 출력(0/100/-1)을 넣어 SLAM 엔진과 분리(5.3절) |

다른 구성 요소는 `/map`과 `map → odom` TF만 입력으로 받게 해서 SLAM 엔진에 묶이지 않게 합니다. 같은 rosbag으로 SLAM Toolbox와 비교하는 실험(EXP-02)은 선정 검증용으로만 하고, Cartographer로 M3가 막히지 않는 한 주 경로를 바꾸지 않습니다.

### 5.3 자율 탐색: `explore_lite` (m-explore-ros2)

선정 이유:

- Yamauchi의 Frontier 방식에 크기·거리 점수를 더한 검증된 알고리즘이고, ROS 1 시절부터 가장 널리 쓰인 구현의 ROS 2 포팅입니다.
- Nav2 `NavigateToPose`를 그대로 사용하므로 기존 `nav2.yaml`과 바로 연결됩니다.
- `explore/resume`(Bool)으로 정지·재개가 가능합니다. 현재 Auto SLAM 실행 절차에서는 자동 작업 전환에 사용하지 않습니다.
- 실패 목표 blacklist와 frontier 시각화(`explore/frontiers`)가 내장돼 있습니다.

적용 방식:

- `vendor/m-explore-ros2`에 소스를 넣고 `revisions.repos`에 커밋(`326cf8a`)을 고정했습니다. `explore_lite`와 `explore_lite_msgs`만 빌드하고, 다중 로봇용 `map_merge`는 `COLCON_IGNORE`로 제외합니다. 이 PC의 Lyrical에서 빌드됩니다(경고는 `rclcpp::spin_some` deprecated뿐).
- 파라미터는 `turtlebot3_manipulation_bringup/config/explore.yaml`에 있습니다.
- `explore_lite`는 **값이 정확히 0인 셀만 free**로 봅니다(`costmap_client.cpp` 변환표). 그래서 입력 지도를 다음과 같이 골랐습니다.

| 입력 후보 | 결과 |
|---|---|
| Cartographer `/map` | free 셀이 1~64라 frontier를 하나도 찾지 못함(3.4.1절) |
| `/global_costmap/costmap` | 벽 주변 0.7 m 팽창(inflation) 때문에 벽 근처 셀이 0이 아님. 폭 약 1.4 m보다 좁은 복도에는 free 셀이 없어 frontier를 놓침 |
| **`/global_costmap/static_layer`** (선정) | Lyrical Nav2가 발행하는 static layer 자체 출력. Cartographer 지도를 `lethal_cost_threshold` 65로 0/100/-1 세 값으로 바꾼 것이고 팽창이 없음. global costmap 주기(1 Hz)로 전체 지도 발행, RELIABLE·TRANSIENT_LOCAL |

| 파라미터 | 값 | 근거 |
|---|---|---|
| `robot_base_frame` | `base_link` | Nav2 `robot_base_frame`과 동일 |
| `costmap_topic` | `/global_costmap/static_layer` | 위 설명 |
| `costmap_updates_topic` | `/global_costmap/static_layer_updates` | `always_send_full_costmap: true`라 실제로는 발행되지 않음 |
| `planner_frequency` | 0.5 Hz | 입력 지도 주기(1 Hz)보다 느리게 |
| `progress_timeout` | 30 s | 진행이 없으면 목표 포기 후 blacklist |
| `potential_scale`, `gain_scale` | 3.0, 1.0 | 저장소 `params.yaml` 값. 3.4.4절의 $\beta$, $\alpha$ |
| `min_frontier_size` | 0.35 m | 차체 폭 0.32 m(저장소 예시 0.75 m) |
| `return_to_init` | `false` | 종료 후 행동은 Manager가 결정 |

파라미터 이름은 고정한 커밋의 `explore.cpp`, `costmap_client.cpp`에서 확인했습니다.

연결 시험(이 PC, 격리된 ROS domain): mock 로봇 + `slam_navigation.launch.py` + 60° 열린 원형 벽 합성 `/scan` + `explore_lite`(`explore.yaml`). `explore_lite`가 열린 쪽에서 frontier를 찾아 `NavigateToPose` 목표(예: (2.19, 1.61))를 보냈고, Nav2가 받아 경로를 계산하고 제어를 시작했습니다. mock 로봇은 실제로 움직이지 않아 Nav2가 "Failed to make progress"로 목표를 중단했고, `explore_lite`는 모든 frontier를 blacklist에 넣은 뒤 멈췄습니다. 이 결과는 설정 문제가 아니라 시험 조건 때문입니다. 실제 탐색은 Isaac이나 실물에서 확인해야 합니다.

**교체 조건**: 다음 중 하나가 해결되지 않으면 `frontier_exploration_ros2`로 바꾸고, 그래도 안 되면 3.4절 알고리즘으로 자체 노드를 만듭니다. 어느 경우든 Manager와의 인터페이스(시작·정지·재개·종료 상태)는 같게 유지합니다.

- Lyrical에서 빌드·실행 불가
- Cartographer 지도(또는 global costmap)에서 frontier가 정상적으로 잡히지 않음
- 종료·정지 상태를 Manager가 판정할 방법이 없음

### 5.4 구성 요소별 최종 선정

| 구성 요소 | 선정 구현체 | 재사용 방식 | 신규 작업 |
|---|---|---|---|
| 시뮬레이터 인터페이스 | `sim/scene.py`, `sim/ros_io.py` | `waffle_mpx`에서 이식(`topic_based_ros2_control`, `mode:=isaac` 포함) | 정답 자세 토픽 `/isaac/ground_truth/pose` 추가함(`base_footprint`, 프레임 `isaac_world`, TF에는 넣지 않음) |
| 휠 오도메트리 | `diff_drive_controller` | 그대로 | — |
| SLAM | Cartographer 2D (`turtlebot3_manipulation_cartographer`) | `waffle_mpx`에서 LogiCat `src/`로 그대로 복사 | `max_range` 등 설정 검토 |
| 주행 | Nav2 (`nav2.yaml`, MPPI) | 설정 재사용 | SLAM 모드 launch, static layer 임계값 확인 |
| 자율 탐색 | `explore_lite` (m-explore-ros2) | 소스 빌드 + 파라미터 | — |
| 지도 저장 | `map_saver_cli`, Cartographer `/write_state` | 그대로 | Manager에서 호출 |
| 궤적 평가 | `evo` | 그대로 | 커버리지·지도 비교 스크립트 |
| 장애물(선택) | nvblox costmap layer | `waffle_mpx`의 `nvblox:=true` 옵션(LogiCat에는 없음) | 필요할 때 이식 |
| Auto SLAM Manager | — | — | **신규**(5.8절) |
| 작업 미션 관리자 | — | — | 현재 범위 밖 |

새로 만드는 코드는 Auto SLAM Manager, launch 두 개, 평가 스크립트, `ros_io.py`의 정답 자세 발행뿐입니다. Cartographer 패키지와 Isaac 인터페이스는 `waffle_mpx`에서 옮겼습니다.

### 5.5 계층 구조와 데이터 흐름

| 계층 | 구성 요소 | 역할 |
|---|---|---|
| L1 시뮬레이션·하드웨어 | Isaac Sim(`scene.py`, `ros_io.py`) / 실물 Pi·OpenCR | 센서 데이터 생성, 바퀴·팔 구동 |
| L2 ROS 인터페이스·상태 추정 | ros2_control(`diff_drive_controller`), robot_state_publisher | `/odom`, TF, `/joint_states` |
| L3 SLAM·탐색 | Cartographer, `explore_lite` | 위치 추정, 지도 생성, 다음 목표 결정 |
| L4 주행 | Nav2(SLAM 모드) | 경로 계획, 장애물 회피, 목표 도달 판정 |
| 상위 관리 | Auto SLAM Manager(후속 구현) | 기동·감시·복구·저장 |

| 구성 요소 | 답하는 질문 |
|---|---|
| SLAM | 로봇은 어디에 있고 환경은 어떻게 생겼는가? |
| `explore_lite` | 아직 모르는 곳 중 어디로 갈까? |
| Nav2 | 그곳까지 어떻게 안전하게 갈까? |
| Auto SLAM Manager | 매핑 시스템이 정상인가? 언제 시작하고 끝낼까? |

탐색 중 데이터 흐름:

```
Isaac Sim (scene.py / ros_io.py)
  │ /scan (base_scan, 10 Hz)      │ /isaac/joint_states        ▲ /isaac/wheel_commands
  │ /clock                        ▼                            │
  │                    ros2_control: diff_drive_controller ────┘
  │                       │ /odom, TF odom→base_footprint      ▲ /cmd_vel (TwistStamped)
  ▼                       ▼                                    │
Cartographer (online_node) ── TF map→odom                      │
  │ submaps                                                    │
  ▼                                                            │
cartographer_occupancy_grid_node ── /map                       │
                                     ▼                         │
                     Nav2 global costmap (static layer)        │
                       │ /global_costmap/static_layer          │
                       ▼                                       │
                   explore_lite ── NavigateToPose ──▶ Nav2 ────┘
                       ▲ explore/resume                (planner → MPPI)
                       │
       Auto SLAM Manager (후속 구현: 토픽·TF·상태 감시, 기동·정지·저장 지시)
```

TF 트리와 발행 책임:

```
map ──(Cartographer)──▶ odom ──(diff_drive_controller)──▶ base_footprint
    ──(robot_state_publisher)──▶ base_link ─┬─▶ base_scan
                                            ├─▶ imu_link
                                            └─▶ camera_*
```

### 5.6 Nav2 SLAM 모드 구성

| 구성 | 매핑(탐색) 중 | 매핑 후 주행 |
|---|---|---|
| Cartographer + occupancy grid 노드 | 실행: `/map`, `map → odom` | 종료 |
| map_server | **끔** | 실행(저장 지도) |
| AMCL | **끔**(`map → odom` 충돌 방지) | 실행 |
| Nav2 planner, controller, BT navigator, behavior | 실행(`nav2_bringup/bringup_launch.py`, `use_localization:=False`) | 실행 |
| global costmap static layer | Cartographer `/map` 구독. QoS 일치 확인(양쪽 RELIABLE·TRANSIENT_LOCAL). `lethal_cost_threshold` 65 | map_server `/map` |
| `explore_lite` | 실행 | 끔 |

`nav2_bringup`의 `slam_launch.py`와 `bringup_launch.py slam:=True`는 SLAM Toolbox만 띄우므로 쓰지 않습니다. 대신 신규 launch 두 개를 둡니다.

- `slam_navigation.launch.py`(**작성됨**): `turtlebot3_manipulation_cartographer/cartographer.launch.py` + `nav2_bringup/bringup_launch.py`(`slam:=False`, `use_localization:=False`, `serve_static_map:=False`). Lyrical의 `navigation_launch.py`에는 lifecycle manager가 없어(`bringup_launch.py`가 가짐) 단독으로 쓰면 Nav2 노드가 활성화되지 않으므로 `bringup_launch.py`를 씁니다. `start_cartographer`와 `start_nav2`로 각 계층을 host별로 켜고 끕니다. 기존 mock·Isaac 실행에서는 둘 다 기본 활성화입니다.
- `auto_slam.launch.py`(**작성됨**): `slam_navigation.launch.py` + `explore_lite`(`explore.yaml`). `start_cartographer`, `start_nav2`, `start_explore`로 각 프로세스를 분리할 수 있습니다. Pi apt 목록에는 Cartographer ROS core가 확인되지 않았으므로 실물 제어는 Pi에서, 지도 작성은 PC에서 실행하도록 배치합니다.

실물 분리 실행은 다음과 같습니다. PC는 `ROS_DOMAIN_ID=31 ROS_STATIC_PEERS=10.2.150.217`에서 `cartographer.launch.py start_rviz:=true`를 실행하고, Pi는 `ROS_DOMAIN_ID=31`에서 `auto_slam.launch.py start_cartographer:=false start_nav2:=true start_explore:=true max_speed:=0.1 max_turn:=0.8 reverse:=false backup:=false`를 실행합니다. `/cmd_vel` 생성·수신은 Pi 안에서 유지되며 `/scan`은 PC Cartographer로, `/map`과 `map → odom` TF는 Pi Nav2로 네트워크를 건넙니다.

`slam_navigation.launch.py` 기동 시험(이 PC, 격리된 ROS domain): `robot.launch.py mode:=mock`에 반지름 2.8 m 원형 벽을 그리는 합성 `/scan`을 넣었습니다. 2.8 m는 obstacle layer 범위(2.5 m) 밖이라 global costmap의 벽은 static layer에서만 들어옵니다.

| 확인 항목 | 결과 |
|---|---|
| AMCL, map_server | 실행 안 됨 |
| controller, planner, BT navigator, global costmap | 모두 active |
| TF `map → odom` | Cartographer가 발행 |
| Cartographer `/map` 벽 셀 값 | 최대 75 (100 없음) |
| global costmap 벽 셀, 임계값 100 | 0개(벽이 free로 바뀜) |
| global costmap 벽 셀, 임계값 65 | 378개(지도 벽 전체) + 팽창 |

Isaac 주행 시험(`isaac_room`, Isaac 6.1 GUI, `/isaac/ground_truth/pose`와 비교): 로봇이 Cartographer가 만든 실시간 지도로 블록을 돌아가는 목표 두 개를 복구 동작 없이 성공했습니다. 실제 최종 위치 오차는 21.6 cm와 29.1 cm였습니다. Nav2는 자기 추정으로 목표에서 약 24.6 cm, 즉 goal checker 경계(25 cm)에서 멈췄고, 같은 구간의 SLAM 추정 오차는 4.7 cm·1.6°였습니다. 경로 계획은 전역 costmap 갱신을 기다리느라 2~4 Hz로 돌았습니다(목표 20 Hz). 실물 주행은 아직 확인하지 않았습니다.

`auto_slam.launch.py` 기동 시험(같은 조건 + 60° 열린 원형 벽): `explore_node`가 `explore.yaml` 값(`costmap_topic: /global_costmap/static_layer`, `min_frontier_size: 0.35`)으로 떴습니다. 지도 수신 4초 뒤 Nav2 액션 서버에 연결했고, `explore/status`로 `exploration_started`를 냈습니다. frontier 목표(예: (2.19, 1.62), (1.05, 2.12))가 `bt_navigator`에 들어간 것까지 확인했습니다.

global costmap이 이미 unknown 공간을 추적하고(`track_unknown_space: true`) planner가 unknown 통과를 허용하므로(`allow_unknown: true`) 탐색에 맞는 설정입니다. local costmap은 `/scan` voxel layer를 쓰고, 필요하면 nvblox(D435 깊이)를 더해 LiDAR 평면 밖 장애물(책상 상판 등)을 잡습니다.

### 5.7 목표 도달 정밀도

Nav2 goal checker는 xy 0.25 m, yaw 0.25 rad(약 14°)입니다. 탐색 목표에는 충분합니다. Isaac에서 Nav2는 이 경계 바로 안쪽(약 24.6 cm)에서 멈췄고, SLAM 오차가 더해져 실제 오차는 21.6~29.1 cm였습니다(5.6절).

### 5.8 Auto SLAM Manager

상태 머신:

```
INIT → SENSOR_CHECK → SLAM_START → SLAM_VERIFY → EXPLORING → SAVING → EVALUATING → DONE
          │               │             │             │          │
          └───────────────┴─────────────┴─────────────┴──────────┴──▶ ERROR → RECOVERY
                                                                       (원래 단계로 복귀 또는 ABORT)
```

| 상태 | 하는 일 | 다음 상태 조건 |
|---|---|---|
| `SENSOR_CHECK` | 아래 검사표 확인 | 전부 통과 |
| `SLAM_START` | Cartographer와 occupancy grid 노드 기동 | 프로세스 기동 |
| `SLAM_VERIFY` | `map → odom` 조회, `/map` 수신, global costmap에 벽 반영 | 프로세스가 떠 있어도 이들이 없으면 실패로 봄 |
| `EXPLORING` | `explore_lite` 시작(`explore/resume` = true), 진행 감시, 종료 판정(3.4.8절) | 종료 상태 결정 |
| `SAVING` | `map_saver_cli`로 pgm/yaml, `/write_state`로 `.pbstream` 저장 | 파일 생성 확인 |
| `EVALUATING` | 커버리지, (Isaac이면) ATE/RPE 계산, 보고서 기록 | 완료 |

`explore_lite`는 `explore/status`(`explore_lite_msgs/ExploreStatus`, TRANSIENT_LOCAL)로 `exploration_started`, `exploration_paused`, `exploration_complete` 등을 알립니다. 다만 frontier가 남아 있어도 모두 blacklist에 들어가면 "All frontiers traversed/tried out"으로 멈추므로, 완료 신호만으로는 `COMPLETE`와 `PARTIAL`을 구분할 수 없습니다. Manager는 이 신호에 커버리지, blacklist된 목표 수, known 셀 증가량을 더해 `COMPLETE`/`PARTIAL`/`STALLED`를 판정합니다.

센서 검사표(초기값, 실험으로 조정):

| 항목 | 통과 기준 | 근거 |
|---|---|---|
| `/clock` | 증가 중 | `use_sim_time` 사용 |
| `/scan` | 주기 ≥ 8 Hz, 유한 거리값 비율 ≥ 50 %, `frame_id = base_scan` | `ros_io.py` 10 Hz |
| `/odom` | 최근 0.5 s 이내 수신 | `diff_drive_controller` |
| TF `odom → base_footprint` | 조회 성공 | `diff_drive_controller` |
| TF `base_footprint → base_scan`, `→ imu_link` | 조회 성공 | robot_state_publisher. Cartographer tracking frame이 `imu_link` |
| 타임스탬프 | `/scan` stamp와 `/clock` 차이 < 0.2 s | Cartographer `lookup_transform_timeout_sec = 0.2` |
| (기동 후) TF `map → odom` | 조회 성공, 갱신 중 | Cartographer |
| (기동 후) `/map` | 수신, known 셀 증가 | occupancy grid 노드 |

실패 감지와 대응:

| 증상 | 감지 | 대응 |
|---|---|---|
| `/scan` 끊김 | 1 s 이상 미수신 | 탐색 일시정지, Nav2 목표 취소, 복구 대기. SLAM은 재시작하지 않음 |
| `/odom` 끊김·튐 | 미수신, 최대 속도로 설명 안 되는 점프 | 정지, 컨트롤러 상태 확인 |
| `map → odom` 정지 | TF stamp 정체 | Cartographer 프로세스 확인. 재시작하면 지도가 초기화되므로 탐색 중 주기적으로 `.pbstream` 저장 |
| 위치 급변 | `map → odom`이 한 번에 크게 변함(예: 0.3 m 또는 15° 이상) | 정지 후 제자리 회전으로 관측 확보. 반복되면 `ERROR`, 루프 폐쇄 오류 의심 표시 |
| 탐색 정체 | 60 s 동안 known 셀 증가 < 1 % | 탐색 종료 판정(`STALLED`) |
| 전체 시간 초과 | 15분(`isaac_room` 기준, 환경에 따라 조정) | `TIMEOUT`, 저장 후 종료 |

### 5.9 현재 Auto SLAM 범위

현재 작업은 LDS-03 LiDAR와 휠 오도메트리로 미지 공간을 탐색하고 지도를 저장하는 데 한정합니다. 언어·영상 추론과 물품 인식·집기 기능은 실행 코드와 현재 실행 절차에서 제외했습니다. 후속 조작 기능은 Auto SLAM 완성 뒤 별도로 다시 설계합니다. Nav2 주행 중에는 footprint 조건에 맞게 팔을 접습니다.

### 5.10 패키지와 인터페이스

```
src/
├── vendor/
│   ├── m-explore-ros2/               # 추가함: explore_lite (326cf8a 고정, map_merge 제외)
│   ├── topic_based_ros2_control/     # 옮김: waffle_mpx 사본 그대로 (Isaac용)
│   └── revisions.repos
├── turtlebot3_manipulation_cartographer/  # 복사함: waffle_mpx 그대로
│   ├── launch/cartographer.launch.py      #   online_node + occupancy_grid_node
│   └── config/turtlebot3_2d.lua           #   max_range 재검토
├── turtlebot3_manipulation_bringup/
│   ├── launch/
│   │   ├── slam_navigation.launch.py # Cartographer와 Pi Nav2를 독립 실행 가능
│   │   └── auto_slam.launch.py       # host별 Cartographer·Nav2·explore_lite 실행 지원
│   └── config/
│       ├── explore.yaml              # 작성됨: explore_lite 파라미터
│       └── slam_toolbox.yaml         # 기존: EXP-02 비교용
├── auto_slam/                        # 신규
│   ├── auto_slam/
│   │   ├── manager.py                # 상태 머신, 기동·정지·저장 지시
│   │   ├── sensor_check.py           # 토픽·TF·시간 검사
│   │   ├── slam_monitor.py           # map→odom, /map 감시, 위치 급변 감지
│   │   └── map_evaluator.py          # 커버리지, 정답 지도 비교, evo 호출, 보고서
│   └── config/auto_slam.yaml
└── sim/                             # 옮김: scene.py, ros_io.py, lab_*.py (ros_io.py에 /isaac/ground_truth/pose 추가함)
    └── worlds/project3/              # 프로젝트 3 공통 맵 USD (scene.py --world)
```

Manager는 지도 데이터를 직접 처리하거나 드라이버를 구현하지 않고, 상태와 실행 흐름만 관리합니다.

인터페이스:

| 이름 | 종류 | 발행/제공 | 사용 |
|---|---|---|---|
| `explore/resume` | topic(Bool) | Manager들 | `explore_lite` 정지·재개 |
| `explore/frontiers` | topic(MarkerArray) | `explore_lite` | RViz, 종료 판정 |
| `/auto_slam/state` | topic | Auto SLAM Manager | 대시보드 |
| `/auto_slam/health` | topic | Auto SLAM Manager | 대시보드 |
| `/auto_slam/save_map` | service | Auto SLAM Manager | 사용자 |
| `/isaac/ground_truth/pose` | topic | `ros_io.py` | 평가(ATE/RPE) |

`ros_io.py`가 매 프레임 `body.get_world_poses()`로 읽은 `base_footprint`의 실제 자세를 `geometry_msgs/PoseStamped`(프레임 `isaac_world`)로 발행합니다. 로봇 스택이 실수로 쓰지 않도록 TF에는 넣지 않았습니다.

### 5.11 기능 우선순위

| 기능 | 우선순위 |
|---|---|
| Cartographer 패키지 LogiCat 이식·빌드 | P0 |
| SLAM 모드 Nav2 launch, static layer 임계값 확인 | P0 |
| `explore_lite` 빌드와 Cartographer·Nav2 연동 | P0 |
| 센서·TF·시간 자동 검사 | P0 |
| SLAM 자동 기동과 실제 동작 검증 | P0 |
| 종료 판정, 지도 자동 저장(pgm + pbstream) | P1 |
| 지도 품질 평가(커버리지, ATE/RPE) | P1 |
| 위치 급변·센서 끊김 복구 | P1 |
| 정보 이득 기반 목표 선택 | P2 |
| 파라미터 자동 조정 | P2 |
| SLAM 엔진 자동 선택 | P2 |

P0만으로 "사람 조작 없이 지도 작성"이 됩니다.

## 6. 검증 계획

### 6.1 Isaac 시험 환경

| 환경 | 확인할 것 |
|---|---|
| 직선 복도 | 기본 SLAM, 오도메트리, 특징 부족 구간의 정합 |
| ㄱ자 복도 | 회전 중 스캔 정합 |
| 사각 루프 | 루프 폐쇄 |
| 여러 방이 연결된 공간 | 탐색 효율, 종료 판정 |
| 장애물이 많은 공간 | Nav2 경로 계획, 목표 필터링 |
| 막힌 통로 | blacklist, `PARTIAL` 판정 |
| `isaac_room`(기존) | 기존 수동 지도와 비교 |

각 환경은 LiDAR 잡음 없음 / 있음(거리 잡음, 누락) 두 조건으로 돌립니다. 복잡한 창고보다 직선 복도부터 시작합니다.

### 6.2 지표

| 지표 | 목적 |
|---|---|
| ATE, RPE | 궤적 정확도(정답: `/isaac/ground_truth/pose`, 계산: `evo`) |
| 커버리지 | 탐색 대상 영역 중 known 비율 |
| 지도 정확도 | 정답 장면에서 만든 지도와 셀 단위 비교 |
| 탐색 시간, 주행 거리 | 탐색 효율 |
| 탐색 목표 성공률 | 목표 선택 품질 |
| 주행 실패 횟수, 복구 성공률 | 견고성 |
| SLAM 처리 시간 | 실시간성 |

### 6.3 실험 목록

| 실험 | 조건 | 확인할 것 |
|---|---|---|
| EXP-01 | 수동 텔레옵 + Cartographer | 기준선 지도 품질 |
| EXP-02 | 같은 rosbag으로 Cartographer vs SLAM Toolbox(`slam_toolbox.yaml`, 거리 범위 동일) | Cartographer 선정 검증 |
| EXP-03 | SLAM 모드 Nav2 + 수동 목표 | 실시간 지도 위 주행 |
| EXP-04 | `explore_lite`, 입력 지도 2종(static layer 출력 / global costmap) | 탐색 가능 여부, 좁은 통로에서 frontier 누락 확인 |
| EXP-05 | `explore_lite` + 막힌 통로 | blacklist, 종료 판정 |
| EXP-06 | Auto SLAM 전체 | 기동부터 저장·평가까지 무인 수행 |

필요하면 EXP-04에 `frontier_exploration_ros2`를 같은 조건으로 추가해 탐색 구현체 선정을 검증합니다. 같은 환경과 시작 위치에서 여러 번 반복하고 rosbag으로 기록합니다.

```
experiments/
├── exp_001/
│   ├── metadata.yaml      # 환경, 시드, 파라미터, 커밋
│   ├── rosbag/
│   ├── map.pgm, map.yaml, map.pbstream
│   └── metrics.json
└── reports/
    ├── trajectory_error.csv
    ├── exploration_time.csv
    └── success_rate.csv
```

## 7. 개발 단계

| 단계 | 내용 | 완료 기준 | 상태 |
|---|---|---|---|
| M1 시뮬레이터 인터페이스 | `/scan`, `/odom`, TF, `/clock`, `/cmd_vel` 구동 | ROS 2에서 로봇 구동과 센서 수신 | LogiCat으로 옮김. Isaac 6.1에서 컨트롤러 4개 active, 1 m 직진 오차 0.6 cm(정답 자세 기준), `/scan`이 장면 기하와 일치, 카메라 640×480 약 19 Hz, 팔·그리퍼 목표 도달. 제자리 회전은 odom이 실제보다 3.7~5.4 % 크게 셈(바퀴 미끄러짐) |
| M2 Cartographer 매핑 | Cartographer 패키지 LogiCat 이식·빌드, 텔레옵 매핑, `/map`, `map → odom`, 저장 | 일관된 지도 생성·저장 | LogiCat·Isaac 6.1에서 확인(`isaac_room`, EXP-01). 저장 지도의 벽 셀 95 %가 실제 면에서 2.4 cm 안(최대 5.4 cm), 벽·블록 면의 99 %가 지도에 잡힘. `max_range` 재검토는 큰 장면에서 |
| M3 SLAM 모드 Nav2 | Cartographer 실행 중 Nav2(AMCL·map_server 없음), static layer 임계값 | 실시간 지도 위에서 수동 목표 도달 | Isaac에서 목표 2개 성공(복구 0회). 실제 최종 오차 21.6·29.1 cm, goal checker 경계에서 정지(5.6절). 실물 미확인 |
| M4 자율 탐색 | `explore_lite` 빌드·연동, 파라미터 조정 | 사람 조작 없이 탐색 완료(`isaac_room`은 4×4 m로 작아 여러 방 장면 필요) | Isaac 6.1·프로젝트 3 공통 맵(4.4 × 6.3 m)에서 LiDAR만으로 탐색 완료 2회(2026-12-01), 둘 다 explore_lite가 경계 소진으로 종료. 팔 휴식 자세: 126초·19.8 m, 주행 자세: 180초·30.0 m. 저장 지도를 정답에 맞추면 벽 셀 100 %가 5 cm 안, 실제 빈 바닥 94.4~94.5 %가 free. 탐색 끝의 SLAM 자세 오차 1.5 cm·0.2° / 7.0 cm·1.8°. 받침대(70 mm)는 지도에 없음. 실물 미확인 |
| M5 Auto SLAM Manager | 검사, 기동, 감시, 종료 판정, 저장, 평가 | launch 하나로 시작부터 지도 저장·보고서까지 | 대기 |
| M6 실물 Auto SLAM | Pi Nav2 제어 + Cartographer 매핑, 지도 저장 | 실물에서 사람 개입 없이 지도 작성·저장 | 진행 중 |
| M7 실험·평가 | 6장 실험 반복 | 수치로 성능 보고 | 대기 |

**Cartographer를 LogiCat으로 옮긴 뒤 첫 작업은 M3입니다.** 탐색보다 먼저, 로봇이 Cartographer의 실시간 지도 위에서 목표 좌표 하나를 받아 스스로 갈 수 있어야 합니다. 그래야 탐색 구현체가 만든 목표를 실제 주행으로 검증할 수 있습니다. Isaac 인터페이스를 옮기기 전이라도 실물(`robot.launch.py mode:=hardware`, `use_sim_time:=false`)에서 같은 항목을 확인할 수 있습니다. M3 검증 항목은 다음과 같습니다.

- `ros2 launch turtlebot3_manipulation_bringup slam_navigation.launch.py`(Isaac이면 `use_sim_time:=true`)
- Isaac 6.2(또는 실물)에서 `/scan`, `/odom`, TF 정상, Isaac이면 `/clock`도 정상
- Cartographer `/map` 발행, `map → odom` 조회
- AMCL과 map_server 없이 Nav2 기동
- global costmap에 Cartographer 지도의 벽이 장애물로 반영됨(4.4절 3)
- RViz Nav2 Goal → `/cmd_vel` → 로봇 이동 → 지도 갱신

M3가 되면 M4에서 `explore_lite`를 붙이고, 그 위에 M5 Manager를 올립니다.

## 8. 참고 문헌

여기서 확정한 Auto SLAM은 특정 논문의 단일 알고리즘이 아니라, 아래 SLAM·탐색·주행 연구와 공개 구현체를 조합한 시스템 설계입니다.

| 우선순위 | 자료 | 볼 부분 |
|---|---|---|
| 1 | Yamauchi (1997) | Frontier 정의와 탐색 전략 |
| 2 | m-explore-ros2 저장소 | `explore_lite` 파라미터, 입력 지도, 정지·재개 |
| 3 | Hess et al. (2016) | Cartographer 원리, 루프 폐쇄 |
| 4 | Nav2 BT Navigator, NavigateToPose 문서 | 액션 연동, 복구 동작 |
| 5 | Yamauchi et al. (1999) | 탐색과 위치 추정의 통합 |
| 6 | Durrant-Whyte & Bailey (2006) Part I, II | SLAM 이론 전반, 데이터 연관 |

SLAM 이론과 구현체:

- Durrant-Whyte, H., & Bailey, T. (2006). *Simultaneous Localisation and Mapping: Part I – The Essential Algorithms*. IEEE Robotics & Automation Magazine. [PDF](https://people.eecs.berkeley.edu/~pabbeel/cs287-fa09/readings/Durrant-Whyte_Bailey_SLAM-tutorial-I.pdf)
- Bailey, T., & Durrant-Whyte, H. (2006). *Simultaneous Localisation and Mapping: Part II – State of the Art*. IEEE Robotics & Automation Magazine. [PDF](https://www.cic.ipn.mx/~pescamilla/Sensor_Fusion/papers/Durrant-Whyte2006b.pdf)
- Grisetti, G., Stachniss, C., & Burgard, W. (2007). *Improved Techniques for Grid Mapping with Rao-Blackwellized Particle Filters*. IEEE Transactions on Robotics. [PDF](https://people.eecs.berkeley.edu/~pabbeel/cs287-fa13/optreadings/GrisettiStachnissBurgard_gMapping_T-RO2006.pdf)
- Hess, W., Kohler, D., Rapp, H., & Andor, D. (2016). *Real-Time Loop Closure in 2D LIDAR SLAM*. IEEE ICRA, pp. 1271–1278. [Google Research](https://research.google/pubs/real-time-loop-closure-in-2d-lidar-slam/)
- Macenski, S., & Jambrecic, I. (2021). *SLAM Toolbox: SLAM for the dynamic world*. Journal of Open Source Software. [DOI](https://doi.org/10.21105/joss.02783)
- Labbé, M., & Michaud, F. (2019). *RTAB-Map as an Open-Source Lidar and Visual SLAM Library for Large-Scale and Long-Term Online Operation*. Journal of Field Robotics. [DOI](https://doi.org/10.1002/rob.21831)
- Campos, C., et al. (2021). *ORB-SLAM3: An Accurate Open-Source Library for Visual, Visual-Inertial, and Multimap SLAM*. IEEE Transactions on Robotics. [DOI](https://doi.org/10.1109/TRO.2021.3075644)

자율 탐색:

- Yamauchi, B. (1997). *A Frontier-Based Approach for Autonomous Exploration*. IEEE CIRA, pp. 146–151. [PDF](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated1/yamauchi_frontiers.pdf)
- Yamauchi, B., Schultz, A., & Adams, W. (1999). *Integrating Exploration and Localization for Mobile Robots*. Adaptive Behavior. [DOI](https://journals.sagepub.com/doi/10.1177/105971239900700204)
- Umari, H., & Mukhopadhyay, S. (2017). *Autonomous Robotic Exploration Based on Multiple Rapidly-exploring Randomized Trees*. IEEE/RSJ IROS.
- [m-explore-ros2 (`explore_lite`)](https://github.com/robo-friends/m-explore-ros2)
- [`explore_lite` (ROS 1 문서, 알고리즘·파라미터 설명)](https://wiki.ros.org/explore_lite)
- [frontier_exploration_ros2 소개](https://discourse.openrobotics.org/t/frontier-exploration-ros2-modern-autonomous-exploration-system-for-ros-2/57222)
- [roadmap_explorer](https://index.ros.org/r/roadmap_explorer/)

Nav2:

- [Nav2 BT Navigator 설정](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/configuring_bt_navigator/)
- [Nav2 Behavior Tree 상세 설명](https://ros-navigation.github.io/mkdocs.nav2.org/lyrical/getting_started/nav2_behavior_trees/detailed_behavior_tree_walkthrough/detailed_behavior_tree_walkthrough/)
- [NavigateToPose 액션](https://ros-navigation.github.io/mkdocs.nav2.org/lyrical/configuration_and_development/configuration_guide/core_servers/bt_plugins/actions/NavigateToPose/)

## 부록. 핵심 용어

| 용어 | 뜻 |
|---|---|
| Odometry | 바퀴 회전 등 내부 센서로 계산한 이동량 |
| Drift | 오도메트리 오차가 시간에 따라 쌓이는 현상 |
| Bayes Filter | 예측과 관측으로 확률분포를 갱신하는 추정 틀 |
| EKF | 비선형 모델을 선형화해 쓰는 칼만 필터 |
| Particle Filter | 여러 가설(입자)로 분포를 표현하는 추정 |
| Scan Matching | 두 LiDAR 스캔(또는 스캔과 지도)을 겹쳐 상대 자세를 구함 |
| Submap | Cartographer가 짧은 구간의 스캔으로 만드는 지역 지도 |
| Pose Graph | 자세(노드)와 상대 관계(엣지)로 만든 그래프 |
| Loop Closure | 다시 방문한 장소를 인식해 누적 오차를 보정 |
| Bundle Adjustment | 카메라 자세와 3D 점을 함께 최적화(Visual SLAM) |
| ATE / RPE | 궤적 전체 오차 / 구간별 상대 오차 |
| Frontier | 알려진 빈 공간과 미지 공간의 경계 |
| WFD | 도달 가능한 free 공간만 BFS로 훑는 frontier 검출법 |
| Active SLAM | 위치 불확실성까지 고려해 이동 경로를 정하는 탐색 |
| Auto SLAM | SLAM의 준비·실행·감시·평가·복구와 탐색을 자동화한 운용 시스템 |
