# acr_project

Simulation and control system for an Autonomous Case-handling Robot (ACR) in automated warehouses

자동화 창고에서 토트(보관 상자)를 옮기는 로봇 14대와 집품용 로봇 암 5대를 NVIDIA Isaac Sim 4.5 로 구현한 프로젝트입니다.
실제 물류센터 도면의 치수로 맵을 만들었고, 입고부터 보관, 집품, 출고, 공토트 배출까지 사람 없이 돌아갑니다. ROS 2 로 상태를 보고 명령을 보낼 수 있습니다.

![전체](isaac/docs/videos/06_site_site_map.gif)

| 작업대와 레일 | 토트에서 물건을 꺼내는 암 |
|---|---|
| ![작업대](isaac/docs/videos/06_site_site_west.gif) | ![암](isaac/docs/videos/06_site_arm.gif) |

통로 안에서 토트를 넣고 빼는 RS6: [영상](isaac/docs/videos/06_site_aisle.mp4). 화면 왼쪽 위 숫자는 시뮬레이션 시간과 배속입니다.

## 첫날과 지금

혼자서 만든 첫날 밤(2026-12-23 새벽)의 버전과 비교했습니다. 왼쪽은 그날의 장면과 코드(커밋 `33753b0`)를 고치지 않고 다시 실행해 찍은 것입니다.

| 첫날 (2배속) | 지금 (8배속) |
|---|---|
| ![첫날](isaac/docs/videos/01_first_day.gif) | ![지금](isaac/docs/videos/06_site_site_map.gif) |

| | 첫날 | 지금 |
|---|---|---|
| 로봇 | P40 1대, RS6 1대 | P40 8대, RS6 6대, 로봇 암 5대 |
| 움직임 | 정해 둔 한 점을 향해 가다가 벽이나 장애물 앞에서 정지. 키보드로 조종 | 주문을 받아 스스로 일을 나누고, 길을 미리 점유해 서로 비켜 감 |
| 토트 | 없음 | 입고, 보관, 집품, 출고, 공토트 배출 |
| 맵 | 벽으로 둘러싼 네모난 바닥, 2 m 높이 랙 | 도면 치수로 만든 존, 8단 랙, 보관 자리 4,896곳, 그물 펜스 |
| 주행 | 바퀴가 헛돌아 명령한 속도가 나오지 않음 | P40 3 m/s, RS6 1.8 m/s |
| 외부 연결 | 없음 | ROS 2 |
| 파이썬 코드 | 약 1,000줄 | 약 9,000줄 |

그 사이의 문제와 해결은 [개발일지](isaac/docs/개발일지.md)에 있습니다.

## 로봇과 역할

| 로봇 | 수 | 하는 일 | 토트를 잡는 방법 | 속도 |
|---|---|---|---|---|
| **P40** | 8 | 레일, 작업대, 랙 맨 아래 단 사이를 운반 | 밑으로 들어가 들어 올림 | 3 m/s |
| **RS6** | 6 | 랙 맨 아래 단과 위 8단 사이를 옮김 | 포크로 앞면을 흡착해 당김 | 1.8 m/s, 토트를 들면 1.4 m/s |
| **프랑카 판다** | 5 | 존 밖에서 PPS 너머로 팔을 뻗어 토트의 물건을 꺼내고, 존 밖의 포장 상자에 담음 | 흡착컵으로 윗면을 흡착 | |

```
입고:   입고 레일 -> P40 -> 랙 맨 아래 단 -> RS6 -> 위 단
집품:   위 단 -> RS6 -> 맨 아래 단 -> P40 -> PPS 에서 암이 물건 1~3개를 꺼내 존 밖의 상자로
그 뒤:  물건이 남음 -> 랙으로 복귀 또는 출고 레일
        토트가 빔   -> 공토트 레일
```

## 핵심 기능

- **P40 경로 계획**: 임무를 받으면 도착할 때까지의 길을 시간까지 정해 미리 점유합니다. 노는 로봇은 길을 비키고, 길이 겹치면 돌아가거나 순서대로 지나갑니다. 통로에서는 RS6 가 항상 먼저입니다.
- **RS6 통로 이어받기**: 통로마다 1대가 맡고, 충전하러 가면 다른 RS6 가 그 통로를 이어받습니다.
- **앞뒤 두 줄 보관**: 안쪽 토트를 꺼낼 때 앞 토트를 로봇 선반에 잠깐 싣고, 끝나면 제자리에 돌려놓습니다.
- **존 밖에서 집품**: PPS 가 존의 경계에 있습니다. 로봇은 존 안에만 다니고 암과 포장 상자는 존 밖에 있습니다. 암이 닿지 않는 쪽은 P40 이 제자리에서 돌아 보여 줍니다.
- **충전**: 잔량과 일이 있는지에 따라 스스로 충전하고 돌아옵니다.
- **위치 추정**: 바퀴 엔코더와 바닥 QR 을 칼만 필터로 합칩니다. 로봇은 이렇게 추정한 위치만 보고 달립니다. 라이다는 장애물을 감지해 속도를 줄이고 멈추는 데 씁니다.

## 맵

- 통로 6개(폭 1.15 m), 보관 8단, 보관 자리 4,896곳, 바닥 QR 871개
- 입고 레일 4개, 작업대(PPS) 5곳, 출고 레일 2개, 공토트 레일 1개, 충전소 7곳
- 랙, 통로, 작업대, QR 간격은 도면 치수입니다. 다만 동쪽 랙 통로의 QR 은 도면에 표시가 없어 간격을 0.95 m 로 정했습니다. 레일과 충전소는 도면의 이 구역에 없어 임시로 놓았습니다.
- 존은 네모가 아닙니다. 줄마다 랙 길이가 다르고, 그물 펜스가 그 모양을 따라 꺾입니다. 줄 길이는 도면의 들쭉날쭉한 모양을 참고해 정했습니다.
- 랙 배치는 `isaac/configs/map.yaml` 의 그림(`#` 은 랙, `.` 은 빈자리)을 고친 뒤 `tools/build_site_map.py` 로 다시 만들고, `tools/inspect_map.py` 로 로봇이 걸리는 곳이 없는지 확인합니다.

## 결과

| 시험 | 결과 |
|---|---|
| Isaac Sim 에서 추정 위치로 전체 흐름 600초, 조건 3가지 | 모두 통과. 집품 23~27건, 추정 위치의 오차 최대 11 mm |
| 암이 P40 위의 토트에서 물건 꺼내기 | 126개 중 126개, 놓은 위치 오차 최대 6 mm |
| 가짜 로봇으로 600초, 조건 40가지 | 모두 막힘과 충돌 없이 통과. 집품 평균 35건 (배터리 31% 로 시작하면 25건) |
| 맵 전수 검사 | P40 의 길 1,349개, 도는 자리 597곳 중 걸리는 곳 0 |
| ROS 2 맵, 상태, 점유한 길 받기, 주문, P40 보내기 | 통과 |

가짜 로봇 시험은 물리를 계산하지 않아 빠르지만 처리량이 Isaac 보다 많이 나옵니다.

문제가 생긴 과정과 실패한 시도, 해결 방법은 [개발일지](isaac/docs/개발일지.md)에 정리했습니다.

## 실행

Isaac Sim 4.5 와 NVIDIA GPU 가 필요합니다. RTX 4070 Laptop(8 GB), RAM 30 GB 에서 개발했습니다.
아래 `~/isaac-sim` 은 Isaac Sim 을 설치한 폴더로 바꾸세요.

```bash
cd isaac
~/isaac-sim/python.sh main.py                        # 도면 맵
~/isaac-sim/python.sh main.py --config robots.yaml   # 처음에 만든 작은 맵
```

실행하면 로봇이 자동으로 일을 시작합니다. 키보드는 화면을 한 번 클릭한 뒤 사용합니다.

| 키 | 동작 |
|---|---|
| 1~9 | 로봇 선택 |
| M | 자동 / 수동 전환 |
| 방향키 | 수동 주행 |
| X | 정지 |

로봇 수와 속도, 토트 양, 입고 간격, 출고 비율, 주문마다 꺼내는 물건 수는 `isaac/configs/site.yaml` 에서 바꿉니다.

### ROS 2 (Humble)

![RViz2](isaac/docs/videos/07_rviz_goal.gif)

Isaac Sim 과 연결한 RViz2 화면입니다. `2D Goal Pose` 로 바닥을 찍으면 가까운 P40 한 대가 하던 일을 마치고 그 자리로 갑니다. ([영상](isaac/docs/videos/07_rviz_goal.mp4), 빠르게 돌린 것)

- 파란 선은 P40 이 미리 점유한 길, 동그라미는 목적지
- 파란색 일하는 P40, 보라색 일이 없는 P40, 주황색 RS6, 초록색 충전 중
- 회색은 랙, 검은색은 기둥

```bash
~/isaac-sim/python.sh main.py --ros                  # 터미널 1

source /opt/ros/humble/setup.bash                    # 터미널 2
python3 tools/ros_view.py                            # RViz2 로 보기 (맵, 로봇, 배터리, 점유한 길)
python3 tools/ros_client.py watch                    # 글자로 상태 보기
python3 tools/ros_client.py order                    # 토트 주문
python3 tools/ros_client.py goto P40_01 4.2 3.8      # P40 보내기
```

| 토픽 | 형식 | 내용 |
|---|---|---|
| `/map` | OccupancyGrid | 존의 모양과 랙 |
| `/<로봇>/odom`, `/tf` | Odometry, TFMessage | 추정한 위치와 불확실성, 속도 |
| `/<P40>/plan` | Path | 미리 점유한 길 |
| `/<로봇>/battery`, `/<로봇>/state` | BatteryState, String | 배터리, 하는 일 |
| `/PPS_1/joint_states` ~ `/PPS_5/joint_states` | JointState | 암 관절 각도 |
| `/acr/status` | String (JSON) | 처리한 수 |
| `/acr/order` (받음) | String | 주문할 토트 번호. 비우면 아무거나 |
| `/<P40>/goal_pose` (받음) | PoseStamped | 가장 가까운 QR 로 이동 |
| `/goal_pose` (받음) | PoseStamped | 일이 없는 P40 중 가장 가까운 로봇이 이동. RViz2 의 2D Goal Pose 로 바닥을 찍으면 됨 |

## 테스트

`isaac` 폴더에서 실행합니다. 스스로 끝나고 통과 여부를 알려 줍니다.

| Isaac Sim 이 필요한 것 (`~/isaac-sim/python.sh` 뒤에 입력) | 확인하는 것 |
|---|---|
| `tools/test_traffic.py --config site.yaml` | 600초 동안 전체 흐름이 막히지 않고 토트가 떨어지지 않는지. `--seed` 로 조건을 바꿈 |
| `tools/test_mission.py --config site.yaml --flow inbound` | 입고 → 보관. `ship`(출고), `return`(복귀)도 있음 |
| `tools/test_arm.py --all --p40` | 암이 P40 위의 토트에서 물건을 모두 꺼내는지 |
| `tools/test_fork.py`, `test_p40.py`, `test_drive.py`, `test_charge.py` | 포크, 리프트, 주행, 충전 |

| 필요 없는 것 (`python3` 뒤에 입력) | 확인하는 것 |
|---|---|
| `tools/test_site_mission.py` | 가짜 로봇으로 전체 임무를 여러 조건에서 반복 |
| `tools/test_planner.py` | 경로 계획기: 부딪히지 않고 모두 도착하는지 |
| `tools/inspect_map.py` | 맵 전체에서 로봇이 지나가거나 돌 때 걸리는 곳 (USD 파이썬 필요. 없으면 `python.sh` 로 실행) |
| `tools/test_panda.py` | 암이 닿는 범위 |
| `tools/test_ros.py` | ROS 2 상태와 명령 (ROS 2 환경에서 실행) |
| `tools/test_battery.py`, `test_duty.py`, `test_localizer.py`, `test_site.py` | 충전 규칙, 통로 이어받기, 위치 추정, 도면 치수 |

## 폴더

```
isaac/
  main.py               실행 파일
  configs/              site.yaml(도면 맵), map.yaml(통로 수와 랙 배치), robots.yaml(공통 설정과 작은 맵)
  acr/                  로봇 제어, 임무, 경로 계획, 암, ROS 2
  assets/               로봇과 맵 USD
  tools/                맵 생성, 테스트, 영상 녹화, ROS 2 클라이언트
  docs/                 개발일지, 영상, 그림
isaac_backup_1223/      이전 버전 백업
```

## 한계

- QR 카메라 영상은 만들지 않습니다. QR 위를 지나면 정해 둔 크기의 오차를 섞은 위치를 받습니다. 출발 위치는 정확히 알고 시작합니다.
- RS6 가 토트에 포크를 맞출 때 보는 토트의 위치도 시뮬레이터에서 받습니다.
- 다 찬 포장 상자는 새것으로 바뀝니다. 상자를 실어 내는 과정은 없습니다.
- 흡착은 진공 압력을 계산하지 않고, 맞게 닿으면 붙는 것으로 봅니다.
- 암은 물건의 위치를 카메라가 아니라 시뮬레이터에서 받습니다.
- 로봇의 일부 치수와 속도는 추정값이라 실제 장비와 다를 수 있습니다. 목록은 개발일지 끝에 있습니다.
