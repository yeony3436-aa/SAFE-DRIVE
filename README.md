# SAFE-Drive

**ROS 2 Humble / Gazebo Classic 11 기반 자율주행 위험 시나리오 탐색 및 검증 플랫폼**

SAFE-Drive는 제한된 시뮬레이션 예산 안에서 자율주행 차량의 위험 교통 조건을 자동으로 탐색하고, 독립 안전 모니터와 웹 워크벤치를 통해 결과를 정량 분석·재현하는 졸업 프로젝트입니다.

---

## 핵심 연구 질문

> **동일한 시뮬레이션 예산(budget) 하에서, 무작위 탐색(Random Sampling)과 위험 기반 적응형 격자 탐색(Risk-Guided Adaptive Grid Refinement) 중 어떤 방법이 사전 정의된 위험 교통 조건을 더 효과적으로 찾는가?**

- **대상 시나리오 2종** (`connected_road.world` 통합 도로 환경):
  1. **황색신호 딜레마 (`yellow_dilemma`)**: 정지선 접근 중 황색신호 전환 시 정지/통과 판단과 적색신호 진입·보행자 충돌 위험 탐색
  2. **시야 가림 보행자 (`occluded_crossing`)**: 정차된 배달 밴 뒤에서 진입하는 보행자를 전방 카메라·평면 LiDAR로 판단하는 비신호 횡단보도 위험 탐색

---

## 시스템 구성

### ROS 2 패키지 (`ros2_ws/src/`)

| 패키지 | 역할 |
|---|---|
| `safe_drive_description` | 시뮬레이터 독립 차량 URDF/Xacro 모델 (Prius 시각 메시 + 단순 충돌 박스) |
| `safe_drive_sim` | `connected_road.world` 통합 도로망, Ackermann 차량 플러그인, 카메라·LiDAR 센서 |
| `safe_drive_control` | Pure Pursuit 경로 추종, 곡률·거리 기반 감속, 신호 정지, 카메라·LiDAR 양보 판단 |
| `safe_drive_scenario` | 단일 원천 교통 신호등(동서·남북·보행자), 스킨드 보행자 액터, 정차 가림 차량, 반응형 보행자(옵션) |
| `safe_drive_safety` | 제어기와 분리된 독립 모니터(중심 거리, 표면 간격, 시선 TTC, 접촉 속도, 정지선·차선 위반) |
| `safe_drive_bringup` | 시나리오별 통합 Launch 진입점 |

### 실험 러너 & 웹 워크벤치

- `scripts/run_risk_search.py`: Random / Adaptive 동일 예산 탐색 비교 러너 (크래시 재시도 옵션 포함)
- `scripts/run_demo.py`: [config/demo/scenes.yaml](config/demo/scenes.yaml) 기반 대표 장면 원커맨드 실행기
- `scripts/demo_recording/`: 실시간 ROS 2 텔레메트리 HUD가 포함된 Gazebo 주행 영상 녹화 스크립트
- `dashboard/server.py`: 저장된 본 실험 결과 시각화, 2D 도로 도식, 텔레메트리 영상 대조, Gazebo 재실행/중지 웹 워크벤치

---

## 설치 및 빌드

Ubuntu 22.04 + **ROS 2 Humble** + **Gazebo Classic 11** 환경에서 동작합니다.

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

> **참고**: 이전 Gazebo 서버가 기본 포트(`11345`)를 점유 중이면 새 실행이 중단됩니다. `ss -ltnp '( sport = :11345 )'`로 기존 프로세스를 확인하고 종료한 뒤 실행하세요.

---

## 주요 실행 명령어

### 1. 웹 검증 워크벤치 실행

```bash
python3 dashboard/server.py
# 브라우저에서 http://127.0.0.1:8765 접속
```

- **연구 요약**: 600회 본 실험 핵심 지표, 3축 탐색 비교, 4단계 통합 위험 심각도 도넛 차트
- **위험 공간 탐색**: 무작위 vs 적응형 좌우 분할 히트맵, 3번째 변수 구간 슬라이서, 셀 클릭 드릴다운, 예산 대비 발견 곡선
- **위험 장면 분석**: 심각도·방법별 필터, 2개 실행 나란히 비교(Diff), 중앙 모달(텔레메트리 영상·2D 도로 도식·계측 수치·Gazebo 재실행)
- **주행 검증**: 본 실험 대표 텔레메트리 녹화 6건 + 특수 장면 2건(반응형 보행자·통합 코스) 대조 재생 및 Gazebo 실행
- **실험 근거**: 사전 동결 설정 SHA-256 해시, 파라미터 범위, 시드별 결과, 충돌 감사 요약, 무효 실행 현황, CSV 내보내기

> 웹 대시보드는 위험도나 안전 지표를 직접 계산하지 않고, 독립 모니터가 저장한 결과만 표시합니다.

### 2. 시뮬레이션 장면 실행 (`ros2_ws` source 후)

| 장면 | 명령어 |
|---|---|
| 통합 코스 (직진·회전·신호·횡단보도·곡선) | `ros2 launch safe_drive_bringup full_course.launch.py` |
| 신호 교차로 우회전 루프 | `ros2 launch safe_drive_bringup signal_intersection.launch.py` |
| 황색신호 딜레마 (정지선 6 m 앞 전환) | `ros2 launch safe_drive_bringup signal_intersection.launch.py spawn_x:=-38 route_config:=fast_straight.yaml yellow_policy:=dilemma yellow_trigger_distance:=6` |
| 비신호 우회전 (카메라·LiDAR 양보 판단) | `ros2 launch safe_drive_bringup unsignalized_right_turn.launch.py sensor_decision:=true` |
| 시야 가림 보행자 (정차 밴 + 센서 판단) | `ros2 launch safe_drive_bringup unsignalized_right_turn.launch.py sensor_decision:=true pedestrian_direction:=southbound scenario_config:=$(ros2 pkg prefix safe_drive_scenario)/share/safe_drive_scenario/config/unsignalized_crossing_occluded.yaml` |
| 대표 시연 장면 원커맨드 실행 | `python3 ../scripts/run_demo.py --list` / `python3 ../scripts/run_demo.py dilemma_collision` |

### 3. 위험 탐색 실험 및 테스트 실행

```bash
# 위험 탐색 비교 실험 실행 (예: 시야 가림 시나리오)
python3 ../scripts/run_risk_search.py \
  --config ../config/risk_search_occluded.yaml \
  --output-dir ../data/experiments/occluded_custom

# 단위 테스트 실행
colcon test
colcon test-result --verbose
```

---

## 본 실험 결과 요약 (총 600회)

사전 파일럿 실험으로 범위를 동결한 뒤, **5×5×5 평가 격자(125칸) · 방법당 예산 50회 · 시드 11/23/37** 조건으로 총 600회(시나리오별 300회)를 수행했습니다.

- **사전 정의 위험 기준**: 보행자 접촉(충돌) 또는 자차–보행자 중심 거리 `2.5 m` 미만 *(황색신호 딜레마는 적색신호 진입 위반 포함)*

### 1. 탐색 방법 비교

| 시나리오 | 탐색 방법 | 고유 위험 셀 (평균 ± 표준편차) | 위험 실행 / 유효 실행 | 위험 집중률 | 평균 방문 셀 | 무효 실행 |
|---|---:|---:|---:|---:|---:|---:|
| **황색신호 딜레마** | 무작위 (Random) | **23.0 ± 2.0** | 76 / 143 | 53.1% | ~43칸 | 7건 |
| **황색신호 딜레마** | 적응형 (Adaptive) | 17.7 ± 0.6 | **134 / 146** | **91.8%** | 20칸 | 4건 |
| **시야 가림 보행자** | 무작위 (Random) | **11.0 ± 1.7** | 34 / 150 | 22.7% | ~43칸 | 0건 |
| **시야 가림 보행자** | 적응형 (Adaptive) | 10.3 ± 1.5 | **74 / 147** | **50.3%** | ~26칸 | 3건 |

- **해석 (탐색 vs 활용 트레이드오프)**: 사전 정의 지표인 **고유 위험 셀 수(공간 커버리지)**에서는 무작위 탐색이 높거나 비슷했습니다. 반면 적응형 탐색은 발견한 위험 영역을 깊이 3까지 집중 세분화해 **위험 실행 비율은 약 2배**, **주행 중 충돌 발견 수는 3.4배(111건 vs 33건)** 높았습니다.
- **무효 실행 (14건)**: 실행 중 `gzserver` 비정상 종료(segfault)로 측정 파일이 생성되지 않았으며, 두 방법 모두 동일하게 예산에 포함하고 위험 집계에서 제외했습니다.

### 2. 충돌 249건 전수 사후 감사 및 모델 개선

저장된 모든 충돌 실행(249건)을 재실행해 **첫 접촉 순간 자차 속도**를 측정했습니다 (`1.0 m/s` 기준 분류).

| 시나리오 | 저장 충돌 | 주행 중 충돌 (`≥ 1.0 m/s`) | 정지 차량 접촉 (`< 1.0 m/s`) | 미재현 |
|---|---:|---:|---:|---:|
| **황색신호 딜레마** | 144건 | **144건** (`1.92–3.98 m/s`) | 0건 | 0건 |
| **시야 가림 보행자** | 105건 | 0건 | **104건** (`< 0.1 m/s`) | 1건 |

- **규명된 한계**: 시야 가림 충돌 104건은 차량이 급정지한 뒤 비반응형 보행자가 측면에 걸어 들어온 접촉이었습니다. *(모든 사례가 중심 거리 `2.5 m` 미만 기준에 이미 해당하므로 사전 정의 위험 판정은 변하지 않습니다.)*
- **후속 보강**: 차체 표면 간격(`min_body_clearance_m`) 계측, 크래시 자동 재시도(`--crash-retries`), 그리고 차량을 인지하고 대기 후 뒤로 우회하는 **반응형 보행자(`occluded_reactive`)**를 구현해 동일 조건에서 접촉 0건·최소 표면 간격 `0.558 m`를 검증했습니다.

---

## 구현 현황 및 한계

- **검증 완료**: Ackermann 경로 추종(직선 50 km/h, 9개 교차로 `grand_tour`), 단일 원천 신호 제어, 카메라 신호 인식 및 LiDAR 횡단보도 점유 판단, 600회 본 실험 및 249건 충돌 감사, 텔레메트리 HUD 녹화 및 웹 워크벤치, 단위 테스트(colcon 149개 + scripts 45개).
- **한계 및 해석 주의**:
  - 본 결과는 고정된 시뮬레이션 장면과 단일 제어기 내의 상대 비교이며, **실제 도로 사고 확률이나 실차 센서 성능을 추정하지 않습니다.**
  - 시뮬레이션 보행자 충돌체는 접촉력이 비활성화된 기구학적 접촉 감지이며, 실제 충격 물리나 상해를 모사하지 않습니다.
  - 기록된 TTC는 경로 교차 예측이 아닌 **시선 방향(Line-of-sight) 거리 ÷ 양의 접근 속도**이며, 미정의(`NaN`) 시 `0`이 아닌 측정 불가(`—`)로 표시합니다.
  - 레이더 시뮬레이션 및 웹 상단 실시간 ROS 토픽 스트리밍 고도화는 선택적 후속 확장 항목입니다.
