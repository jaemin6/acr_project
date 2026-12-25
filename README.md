# acr_project

Simulation and control system for an Autonomous Case-handling Robot (ACR) in automated warehouses

자동화 창고에서 토트(보관 상자)를 옮기는 로봇 두 종류를 NVIDIA Isaac Sim 4.5 로 구현하는 프로젝트입니다.
**개발 중**이며, 지금은 여러 대를 함께 운영하는 단계입니다.

![창고 맵](isaac/docs/images/03_map.png)

## 로봇과 역할

| 로봇 | 역할 | 토트를 잡는 방법 |
|---|---|---|
| **P40** | 인바운드, PPS(작업 공간)와 랙 맨 아래 단 사이를 운반 | 밑으로 들어가 들어 올림 |
| **RS6** | 랙 맨 아래 단과 위 단 사이를 옮김 | 포크로 양옆을 흡착해 당김 |

```
들어오기: 인바운드 -> P40 -> 랙 맨 아래 단 -> RS6 -> 위 단
나가기:   위 단 -> RS6 -> 맨 아래 단 -> P40 -> PPS -> 출고, 또는 다시 랙으로
```

| P40 | RS6 |
|---|---|
| ![P40](isaac/docs/images/03_p40.png) | ![RS6](isaac/docs/images/02_fork.png) |

## 현재 구성

- 랙 80개(5단), 통로 4개(폭 1.40 m), 보관 위치 640곳
- 인바운드 1곳, PPS 2곳, 충전소 6곳(P40 2, RS6 4)
- 토트 60 x 40 x 34 cm, 3~30 kg, 처음에 384개 배치
- RS6 4대(통로마다 1대), P40 3대

## 진행 상황

- [x] 주행: 바퀴 구동, 라이다 장애물 정지, 키보드 조작
- [x] 1단계: 랙에 토트 배치, 위치 번호
- [x] 2단계: RS6 리프트와 포크
- [x] 3단계: P40 과 RS6 를 잇는 물류 흐름 (각 1대)
- [x] 4단계: 여러 대 운영
  - [x] RS6 4대
  - [x] P40 3대: 길 예약, 선착순, 비켜 주기, 2차선
  - [x] RS6 가 통로를 옮겨 다니며 빈자리를 이어받기
  - [x] 충전: 유휴 충전, 긴급 충전, 충전소 나눠 쓰기
- [ ] 5단계: 위치 추정 (진행 중)
  - [x] 엔코더로 위치 계산
  - [x] 바닥 QR 221개 배치, QR 로 바로잡기
  - [ ] 추정 위치로만 움직이기

### 알려진 문제

- **처리량이 낮습니다.** PPS 작업이 600초에 4~7건입니다. P40 3대가 거의 쉬지 않고 움직여, P40 의 이동과 길 기다림이 병목입니다.
- 로봇은 시뮬레이터가 알려 주는 정확한 위치를 씁니다. 엔코더와 QR 로 추정한 위치는 계산만 하고 아직 쓰지 않습니다.
- 길이 정해져 있어, 앞에 장애물이 있으면 멈추고 돌아가지 못합니다.

## 실행

Isaac Sim 4.5 와 NVIDIA GPU 가 필요합니다. RTX 4070 Laptop(8 GB), RAM 30 GB 에서 개발했습니다.
아래 `~/isaac-sim` 은 Isaac Sim 을 설치한 폴더로 바꾸세요.

```bash
cd isaac
~/isaac-sim/python.sh main.py
```

실행하면 로봇이 자동으로 일을 시작합니다. 키보드는 화면을 한 번 클릭한 뒤 사용합니다.

| 키 | 동작 |
|---|---|
| 1~9 | 로봇 선택 |
| M | 자동 / 수동 전환 |
| 방향키 | 수동 주행 |
| X | 정지 |
| R | 경로 다시 시작 (물류 임무 중에는 무시) |

로봇 수, 토트, 입고 간격, 출고 비율은 `isaac/configs/robots.yaml` 에서 바꿉니다.

## 테스트

창 없이 실행되고 스스로 종료합니다. `isaac` 폴더에서 실행합니다.

| 명령 (`~/isaac-sim/python.sh` 뒤에 입력) | 확인하는 것 | 결과 |
|---|---|---|
| `tools/test_drive.py` | 명령한 속도와 실제 속도 | 통과 |
| `tools/test_drive.py --mode auto` | 자동 주행 | 통과 |
| `tools/test_totes.py` | 토트가 제자리에 있는지 | 통과 |
| `tools/test_fork.py` | RS6 가 토트를 넣고 빼기 | 통과 |
| `tools/test_p40.py` | P40 이 토트를 들고 내려놓기 | 통과 |
| `tools/test_mission.py --flow inbound` | 입고 → 보관 | 통과 |
| `tools/test_mission.py --flow ship` | 주문 → PPS → 출고 | 통과 |
| `tools/test_mission.py --flow return` | 주문 → PPS → 랙 복귀 | 통과 |
| `tools/test_traffic.py` | P40 3대가 서로 막지 않는지 (600초). `--battery P40_01=29` 로 잔량을 정할 수 있음 | 통과 |
| `tools/test_charge.py` | P40 과 RS6 가 충전하고 돌아오기 | 통과 |
| `tools/test_qr.py` | 다니는 모든 길에 바닥 QR 이 있는지 | 통과 |
| `tools/test_encoder.py` | 엔코더만 쓸 때와 QR 보정의 오차 | 측정용 |

아래는 Isaac Sim 없이 `python3` 로 바로 실행합니다.

| 명령 (`python3` 뒤에 입력) | 확인하는 것 | 결과 |
|---|---|---|
| `tools/test_reserve.py` | 길 예약 규칙 | 통과 |
| `tools/test_trips.py` | 가짜 로봇의 무작위 이동과 충전소 나눠 쓰기 | 통과 |
| `tools/test_duty.py` | RS6 통로 이어받기 규칙 | 통과 |
| `tools/test_battery.py` | 충전 규칙과 충전소 고르기 | 통과 |
| `tools/test_localizer.py` | 엔코더 계산과 QR 보정 | 통과 |

## 폴더

```
isaac/
  main.py               실행 파일
  configs/robots.yaml   로봇, 토트, 물류 흐름 설정
  acr/                  로봇 제어, 임무 관리, 교통 정리, 컨베이어, 토트
  assets/               로봇과 맵 USD
  tools/                USD 생성 스크립트와 자동 테스트
  docs/개발일지.md       문제, 실패한 시도, 해결 과정
isaac_backup_1223/      이전 버전 백업
```

로봇이나 맵을 다시 만들 때는 `tools/build_assets.py rs6 p40 map` 을 실행합니다.
`isaac/scenes/` 의 USD 는 예전 맵 기준이며 `main.py` 는 사용하지 않습니다.

## 개발 기록

문제가 생긴 과정과 실패한 시도, 해결 방법은 [개발일지](isaac/docs/개발일지.md)에 정리했습니다.

로봇과 창고의 일부 치수는 추정값이라 실제 장비와 다를 수 있습니다. 목록은 개발일지 끝에 있습니다.
