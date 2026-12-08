# 산업안전 AMR 관제 시스템 (intelli1)

> 두산로보틱스 ROKEY 부트캠프 팀 프로젝트의 제출 스냅샷을 포트폴리오용으로 공개한 저장소입니다. 코드는 제출 당시 그대로이고, README를 정리했습니다.

> ▶️ **[1분 시연 영상](https://youtu.be/-Q8ITIWgUp4)** — 이 프로젝트를 가장 빨리 파악할 수 있는 자료입니다. 사진과 함께 만든 과정·팀에서 일한 방식은 🖼️ [프로젝트 소개 페이지](https://gwanhuigim.github.io/intelli1.html)에 있습니다.

천장 웹캠 2대로 작업자의 **쓰러짐 / 안전모 미착용**을 감지하면, 관제 노드 `fleet_fsm`이 TurtleBot4 AMR 2대(`robot2`·`robot9`) 중 출동 가능한 최근접 로봇을 골라 현장으로 보냅니다.
평시에는 AMR이 웨이포인트를 순찰합니다. 이 밖에 소화기 ArUco 인식·점검 결과 DB 기록(SQLite + Flask 조회) 모듈과 무단침입 감지 모듈이 들어 있습니다. 각 모듈의 연결 상태는 [한계](#한계--미완성)에 정리했습니다.

> **핵심 설계**: 토픽을 **관찰(`/safety/*`) → 요청(`/alert/*`) → 명령(`/robotN/*`)** 3계층으로 나눴습니다. 카메라 쪽은 로봇을 모르고, 로봇 쪽은 카메라를 모릅니다. 로봇 선정은 `fleet_fsm` 한 곳에서만 하므로, 웹 버튼으로 넣은 요청도 감지 요청과 같은 경로로 처리됩니다.

<details open>
<summary>시스템 구성도</summary>

칸은 하는 일, 화살표는 주고받는 내용입니다. 노드·토픽 이름과 코드 위치는 그림 아래 표에 있습니다. 점선은 코드에 있지만 연결이 완성되지 않은 부분입니다.

![전체 구성](images/chart_system_overview.png)

<details>
<summary>Mermaid 원본</summary>

```mermaid
flowchart TB
    subgraph DETECT["감지 · 관제"]
        direction LR
        CAM["웹캠 2대"] -->|"영상"| VIS["사람 감지 · 판정<br/>쓰러짐 · 안전모 · 침입"]
        VIS -->|"쓰러짐 · 안전모 위치"| SAB["출동 요청으로 변환<br/>(응급 · 안전모만)"]
        WEB["관제 웹 버튼"] -->|"출동 · 순찰 요청"| FSM
        SAB -->|"출동 요청"| FSM["출동 로봇 선정<br/>제외 사유 판정 → 최근접 · 큐 관리"]
    end
    DETECT -->|"선정된 로봇에게만 출동 · 순찰 명령"| FIELD
    subgraph FIELD["출동 · 소화기 점검"]
        direction LR
        EXE["주행 실행 (robot2 · robot9 각 1개)<br/>순찰 · 출동 · 도킹"] -.->|"소화기 지점 도착 시 스캔 켜기<br/>(연결 미완성, 한계 참조)"| AR["소화기 마커 인식 (OAK-D)"]
        AR -->|"마커 ID"| DBU["점검 결과 기록"]
        DBU -->|"점검 완료 → 다음 지점으로"| EXE
        DBU --> FL["점검 현황 웹"]
    end
```

</details>

| 칸 | 코드 | 주고받는 토픽 (전체 목록은 [토픽 계약](#토픽-계약)) |
|---|---|---|
| 사람 감지 · 판정 | [`12_dual_camera_entry_yolo_tracking_modular.py`](src/1_vision_pc3/12_dual_camera_entry_yolo_tracking_modular.py), 판정 [`safety_lib/`](src/1_vision_pc3/safety_lib) | 발행 `/safety/*` ([`safety_lib/ros_bridge.py`](src/1_vision_pc3/safety_lib/ros_bridge.py)) |
| 출동 요청으로 변환 | [`safety_alert_bridge.py`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/safety_alert_bridge.py) | 구독 `/safety/{emergency,helmet}_{goal,state}` · 발행 `/alert/*` |
| 관제 웹 버튼 | [`web/fleet_monitor.html`](src/2_ros2_packages/fp_amr_fsm/web/fleet_monitor.html) (rosbridge) | 발행 `/alert/*` |
| 출동 로봇 선정 | [`fleet_fsm.py`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/fleet_fsm.py) | 구독 `/alert/*`, 로봇별 `battery_state` `dock_status` `amcl_pose` `amr_status` · 발행 `/robotN/{emergency_goal,helmet_goal,patrol_cmd,*_clear}` `/fleet/status` |
| 주행 실행 | [`amr_patrol_emer_helmet.py`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/amr_patrol_emer_helmet.py) | 구독 `/robotN/*` 명령 `/robotN/aruco_check_done` · 발행 `/robotN/amr_status` · Nav2(`TurtleBot4Navigator`) |
| 소화기 마커 인식 | [`aruco_detect.py`](src/2_ros2_packages/amr_aruco/amr_aruco/aruco_detect.py) | 구독 `aruco_scan_enable` · 발행 `aruco/detection/ids` |
| 점검 결과 기록 | [`db_update.py`](src/2_ros2_packages/sqlite3db/sqlite3db/db_update.py) | 구독 `/robotN/aruco/detection/ids` · 발행 `/robotN/aruco_check_done` |
| 점검 현황 웹 | [`app.py`](src/2_ros2_packages/sqlite3db/sqlite3db/app.py) | Flask `127.0.0.1:5000` |

</details>

## 본인 담당

5인 팀의 팀장으로 **관제 FSM · 출동 배정 정책 · ROS 2 통신 총괄**을 맡았습니다(발표 역할 분담표 기준). 다른 팀원은 웹캠 감지, AMR 제어·ArUco, DB·Flask 웹, Flow chart 리뷰를 나눠 맡았습니다.

> 아래 항목은 제가 설계·디버깅한 로직 단위로 적었고, 파일·패키지 전체를 혼자 작성했다는 뜻이 아닙니다. [무엇을 할 수 있나](#무엇을-할-수-있나) 표의 '담당' 열은 기능별 코드 위치이며 사람 담당과는 관계가 없습니다.

1. **관제 FSM 설계와 디버깅**
   - 로봇이 원래 발행하는 표준 토픽(`battery_state`·`dock_status`·`amcl_pose`·Nav2 액션 상태)이 들어오는 것을 heartbeat로 삼아, 로봇별 상태(오프라인·대기·출동·저배터리 복귀·충전)를 관리합니다.
   - 배터리 신호는 오는데 위치 추정이 없는 로봇(`NO_LOCALIZATION`)과 Nav2 노드가 없는 로봇(`NO_NAV2`)을 따로 진단해 출동 후보에서 뺍니다.
   - 오프라인 판정 대기 시간(`OFFLINE_TIMEOUT`)은 실기 Wi-Fi에서 정상 순찰 로봇이 오프라인으로 깜빡이는 것을 보고 늘려 잡은 값입니다. 늘린 뒤 다시 측정한 기록은 없습니다.
   - 코드: [`fleet_fsm.py`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/fleet_fsm.py) — 수신 기록 [`mark_alive`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/fleet_fsm.py#L510-L521), 스택 진단 [`diagnose_stacks`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/fleet_fsm.py#L940-L976), 오프라인 판정 시간 [`OFFLINE_TIMEOUT`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/fleet_fsm.py#L320-L327)

   <p align="center"><img src="images/fleet_status_panel.jpg" alt="관제 웹의 로봇 상태 칸: 로봇별 현재 상태와 도킹·주행·위치·마지막 수신 뒤 지난 시간(last_seen)" width="664"><br><sub>관제 웹의 로봇 상태 칸 — 로봇별 현재 상태와 표준 토픽 수신 정보(last_seen 등)</sub></p>

2. **출동 배정과 우선순위 선점**
   - 출동할 수 없는 로봇을 뺀 뒤 사람에게 가장 가까운 로봇을 골라 출동 명령을 보냅니다. 안전모 요청은 바로 움직일 수 있는 대기 로봇을 먼저 고르고, 그중 가까운 로봇을 보냅니다. 우선순위는 응급 > 안전모 > 순찰입니다.
   - 최종 코드에서 순찰 시작은 관제가 로봇을 골라 명령하고, waypoint 이동과 순찰 중단·재개는 로봇 실행부가 맡습니다. 로봇 실행부는 응급·안전모 신호를 받으면 순찰을 끊고 출동하고, 끝나면 끊긴 waypoint부터 순찰을 이어 갑니다.
   - 출동 종료는 Nav2 액션 상태 전이로 추론합니다. 새 goal이 이전 goal을 취소하는 중(`CANCELING`)을 '이동 끝'으로 읽어 출동 실패로 오판하고 재배정하던 문제를 팀원과 함께 찾아, `CANCELING`을 이동 중으로 보도록 고쳤습니다.
   - 코드: 후보 제외 [`fleet_fsm.py#L1097-L1136`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/fleet_fsm.py#L1097-L1136), 로봇 선정 [`#L1168-L1221`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/fleet_fsm.py#L1168-L1221), 순찰 배정 [`#L1310-L1331`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/fleet_fsm.py#L1310-L1331), 종료 판정 [`fleet_fsm.py#L565-L576`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/fleet_fsm.py#L565-L576), 순찰 선점 [`amr_patrol_emer_helmet.py#L479-L541`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/amr_patrol_emer_helmet.py#L479-L541)

3. **메시지 전달 정책(QoS)과 오래된 명령 거르기**
   - 팀에서 정한 관찰·요청·명령 3계층 토픽 위에서, 메시지 성격에 따라 전달 정책을 나눴습니다. 비전→관제 구간에서 상태 라벨은 마지막 값을 남기고(`RELIABLE`+`TRANSIENT_LOCAL`), 좌표 명령은 남기지 않아 처리가 끝난 옛 좌표가 다시 전달되지 않게 하고(`RELIABLE`+`VOLATILE`), 영상·마커는 손실을 허용합니다(`BEST_EFFORT`).
   - 관제→로봇 명령은 늦게 뜬 로봇도 받도록 마지막 명령을 남기는 대신, 명령에 발행 시각을 넣고 로봇 쪽에서 오래된 명령을 버리게 했습니다.
   - 감지 코드(`1_vision_pc3`)는 다른 팀원 담당이고, 아래 문제는 그 코드에서 함께 고쳤습니다. 쓰러진 직후 '대상 없음'이 한 프레임씩 튀어 응급 해제가 바로 발행되던 것을, 해제 방향에만 디바운스를 걸어 '대상 없음'이 이어질 때만 해제를 내리도록 했습니다.
   - 코드: QoS [`ros_bridge.py#L75-L126`](src/1_vision_pc3/safety_lib/ros_bridge.py#L75-L126), 해제 디바운스 [`ros_bridge.py#L473-L499`](src/1_vision_pc3/safety_lib/ros_bridge.py#L473-L499), 명령 QoS·발행 시각 [`fleet_fsm.py#L142-L154`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/fleet_fsm.py#L142-L154)·[`#L1271-L1273`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/fleet_fsm.py#L1271-L1273), 오래된 명령 폐기 [`amr_patrol_emer_helmet.py#L385-L403`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/amr_patrol_emer_helmet.py#L385-L403)

4. **쓰러짐 판정 규칙**
   - 머리 높이 하나로 판정하던 초기 방식은 사람이 누우면 '머리는 발 바로 위에 있다'는 계산 전제가 깨집니다. 몸통(어깨→엉덩이) 기울기를 주 지표로 삼고, 다리 한쪽이 곧게 서 있으면 쓰러짐 판정을 거부하는 규칙으로 바꾸는 과정에 참여해 함께 다듬었습니다(공동작업).
   - 코드: 초기 방식의 한계 [`safety_logic.py#L144-L155`](src/1_vision_pc3/safety_lib/safety_logic.py#L144-L155), 몸통 지표·다리 거부권 [`safety_logic.py#L230-L275`](src/1_vision_pc3/safety_lib/safety_logic.py#L230-L275)

5. **실기 파라미터를 launch에서 yaml로 분리 제안**
   - 실기에서 도킹 좌표·대기 시간 같은 값을 바꿀 때마다 launch를 고쳐야 해서, 튜닝 값은 yaml로 빼고 namespace는 launch 인자로 받는 구조를 제안했습니다. 팀은 yaml만 고쳐 다시 launch하며 실기 시험에 함께 썼습니다.
   - 이 분리판은 [실행](#실행) 순서의 현재 경로에는 들어가지 않았습니다([launch · 파라미터 분리](#launch--파라미터-분리)).
   - 코드: [`amr_aruco_params.yaml`](src/2_ros2_packages/amr_aruco/config/amr_aruco_params.yaml)·[`amr_aruco.launch.py`](src/2_ros2_packages/amr_aruco/launch/amr_aruco.launch.py), [`fleet_params.yaml`](src/fp_amr_fsm/config/fleet_params.yaml)·[`fleet.launch.py`](src/fp_amr_fsm/launch/fleet.launch.py)

## 목차

_주제별 바로가기입니다. 본문 배치 순서와 다를 수 있습니다._

- **개요·구조**: [환경 · 장비](#환경--장비) · [저장소 구성](#저장소-구성) · [무엇을 할 수 있나](#무엇을-할-수-있나) · [시스템 구조](#시스템-구조)
- **돌려 보기**: [설치](#설치) · [실행](#실행)
- **검증·한계·참고**: [한계 · 미완성](#한계--미완성) · [더 읽을 문서](#더-읽을-문서) · [검증](#검증) · [License](#license)

## 환경 · 장비

<details>
<summary>OS·RMW, 장비 설정, PC 배치, 보정 도구</summary>

- Ubuntu 22.04, ROS 2 Humble, Python 3. 비전 PC에서는 YOLO 추론을 돌립니다(GPU 필요 여부는 확인하지 않았습니다).
- RMW는 `rmw_fastrtps_cpp`, `ROS_DOMAIN_ID=6`이고, 로봇 2대를 Discovery Server로 묶습니다.

| 장비 | 설정 |
|---|---|
| TurtleBot4 ×2 | namespace `robot2`, `robot9`. Discovery Server를 로봇마다 하나씩 둡니다(문자열 위치 2·9, 서버 설정과는 대조 전. [`start.sh`](start.sh) 주석엔 robot9 자리가 6) |
| 천장 웹캠 ×2 | cam0 = "Web Camera", cam1 = "USB Composite"(Jieli). `start.sh`는 `v4l2-ctl` 이름으로 찾습니다 |
| 비전 PC | 감지, `fleet_fsm`, bridge, rosbridge, 웹 서빙을 맡습니다 |
| AMR PC | 로봇별 localization, nav2, `amr_patrol_emer_helmet`을 맡습니다 |

PC 배치 문서는 둘입니다.
- [`4_docs/RUN_PC3.md`](4_docs/RUN_PC3.md): PC 한 대로 전부 돌리는 검증용 배치입니다.
- [`4_docs/FOR_AMR_TEAM.md`](4_docs/FOR_AMR_TEAM.md): 비전 PC와 AMR PC로 나누는 배치입니다.

**보정**: `src/1_vision_pc3/calibration/`의 `camN_to_map.npz`(호모그래피)·`camN_z_calib.npz`(3×4 P)·`entry_roi.json`은 카메라 위치와 맵(`final_project.yaml`)에 묶여 있습니다. 카메라를 옮기거나 맵을 다시 만들면 `src/3_calibration_tools/`로 다시 만들어야 합니다(번호가 곧 작업 순서).

| 스크립트 | 하는 일 |
|---|---|
| [`00_capture_ref.py`](src/3_calibration_tools/00_capture_ref.py) · [`01_dual_camera_capture.py`](src/3_calibration_tools/01_dual_camera_capture.py) | 기준 프레임을 촬영합니다 |
| [`02_make_homography_pairwise.py`](src/3_calibration_tools/02_make_homography_pairwise.py) | 픽셀↔map 대응점으로 `camN_to_map.npz`를 만듭니다 |
| `03` · `04` | 호모그래피를 눈으로 검증합니다 |
| `05_guided_…` / [`05_auto_single_camera_capture.py`](src/3_calibration_tools/05_auto_single_camera_capture.py) | 높이별 대응점을 수집합니다 |
| [`08_z_height_calibration_test.py`](src/3_calibration_tools/08_z_height_calibration_test.py) | 3×4 P를 구해 `camN_z_calib.npz`를 만듭니다 |

</details>

## 저장소 구성

```
.
├── src/
│   ├── 1_vision_pc3/          # ★ 비전 감지 (단독 Python) + calibration/ + 맵
│   ├── 2_ros2_packages/       # ★ 현재 ROS 2 패키지: fp_amr_fsm, amr_aruco, sqlite3db
│   ├── 3_calibration_tools/   # 호모그래피·Z캘리브 제작 도구 + 판정 개발 이력
│   ├── fp_amr_fsm/            # 이력: 관제 리팩터 시도 (같은 패키지명!)
│   ├── fp_amr_vision/         # 이력: 구 패키지 + ArUco 마커 이미지
│   └── turtlebot4*, m-explore-ros2   # upstream
├── map/                       # final_project 맵 + fleet_monitor.html 사본
├── 4_docs/                    # 실행 절차서 (RUN_PC3, PC4_SETUP, FOR_AMR_TEAM)
└── start.sh                   # 비전 PC 일괄 기동 스크립트 (원래 실행 PC 경로 기준, 한계 참조)
# ★ = 아래 "핵심 코드 바로가기" 파일이 있는 곳
```

<details>
<summary>핵심 코드 바로가기</summary>

| 파일 | 하는 일 | 설명 위치 |
|---|---|---|
| ⭐ **[`fp_amr_fsm/fleet_fsm.py`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/fleet_fsm.py)** | 관제: 로봇 상태 추적, 출동 로봇 선정(제외 사유·최근접), 응급/안전모/순찰 큐 관리 | [우선순위](#우선순위) |
| **[`fp_amr_fsm/amr_patrol_emer_helmet.py`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/amr_patrol_emer_helmet.py)** | 로봇 실행부: Nav2 순찰·출동·도킹, 응급>안전모>순찰 선점, 오래된 명령 폐기 | [시스템 구조](#시스템-구조) |
| **[`safety_lib/safety_logic.py`](src/1_vision_pc3/safety_lib/safety_logic.py)** | 쓰러짐/안전모 판정, 트랙별 상태 | [시스템 구조](#시스템-구조) |
| **[`safety_lib/global_fusion.py`](src/1_vision_pc3/safety_lib/global_fusion.py)** | 두 카메라에 잡힌 같은 인물을 하나로 묶음(global_id) | [시스템 구조](#시스템-구조) |
| **[`safety_lib/ros_bridge.py`](src/1_vision_pc3/safety_lib/ros_bridge.py)** | 비전 결과를 `/safety/*` 토픽으로 발행 | [토픽 계약](#토픽-계약) |

</details>

<details>
<summary>저장소에 없는 것(모델 가중치 등)</summary>

**저장소에 없는 것**

| 항목 | 받는 법 |
|---|---|
| 모델 가중치 `*.pt` (`.gitignore`로 제외) | 아래 두 줄 참고 |
| `fire_db.db` | `create_db`가 만듭니다 |
| `camera_frames/` | 실행 중에 생깁니다 |

- `yolo11s-pose.pt`: ultralytics 공개 가중치입니다. 첫 로드 때 자동으로 내려받을 수 있습니다(설치 3단계).
- `yolo_experiments/best.pt`: **미포함입니다(팀이 학습한 helmet 모델).** 없으면 감지 프로그램이 시작 단계에서 `FileNotFoundError`로 멈춥니다.

</details>

## 무엇을 할 수 있나

| 기능 | 시스템이 하는 일 | 담당 |
|---|---|---|
| 위험 감지 | 천장 웹캠 2대의 영상에서 쓰러짐·안전모 미착용·무단침입을 판정하고, 사람 위치를 map 좌표로 바꿔 `/safety/*`로 발행합니다 | `src/1_vision_pc3/safety_lib/` |
| 쓰러짐 출동 | 상황을 `EMERGENCY`로 바꾸고, 사람에게서 0.7 m 떨어진 접근점으로 로봇을 출동시킵니다. 이때 배터리는 보지 않습니다 | `safety_alert_bridge` → `fleet_fsm` → `amr_patrol_emer_helmet` |
| 안전모 배달 | 대기 중이거나 순찰 중인 로봇을 보내 안전모를 배달합니다. 배달 후에는 도킹하지 않고 끊긴 지점부터 순찰을 이어 갑니다 | 위와 같음 |
| 순찰 · 소화기 점검 | 웨이포인트를 순찰하고, 소화기 지점에서는 ArUco 대조가 끝날 때까지 기다립니다. 소화기 모듈은 인식한 마커 ID로 점검 결과와 스냅샷을 DB에 기록합니다(실행부와의 연결은 [한계](#한계--미완성)) | `amr_patrol_emer_helmet`, `aruco_detect`, `db_update` |
| 관제 · 점검 웹 | 지도 위에 로봇과 사람 위치, 로봇별 선정 근거(거리·배터리·제외 사유)를 보여 주고 이벤트를 주입할 수 있습니다. 소화기 점검 결과와 스냅샷은 Flask 웹에서 조회합니다 | [`fleet_monitor.html`](src/2_ros2_packages/fp_amr_fsm/web/fleet_monitor.html)(rosbridge), `sqlite3db`의 `app` |

<p align="center"><img src="images/fleet_monitor.jpg" alt="fleet_monitor.html 관제 화면: 지도 위 로봇과 사람 위치, 로봇별 선정 근거" width="800"></p>
<p align="center"><sub>관제 웹 <code>fleet_monitor.html</code> — 지도 위 로봇·사람 위치, 로봇별 선정 근거(거리·배터리), 이벤트 주입</sub></p>

<p align="center"><img src="images/flask_inspection_history.jpg" alt="Flask 웹의 소화기 점검 결과와 스냅샷 조회 화면" width="800"></p>
<p align="center"><sub>Flask 웹(<code>127.0.0.1:5000</code>) — 소화기 점검 결과와 스냅샷 조회</sub></p>

<p align="center"><img src="images/homography_check.jpg" alt="호모그래피 검증 화면: 카메라 영상과 map의 대응점" width="800"></p>
<p align="center"><sub>호모그래피 검증 — 왼쪽 cam0 영상, 오른쪽 map의 대응점</sub></p>

## 시스템 구조

<details>
<summary>쓰러짐 감지부터 출동까지의 흐름 (sequence)</summary>

응급 한 건이 정상적으로 처리되는 경우만 그렸습니다. 안전모 미착용도 같은 경로로 처리되고, 웹 버튼 요청은 출동 로봇 선정이 요청을 받는 단계부터 같습니다.

![응급 출동 순서](images/chart_dispatch_sequence.png)

<details>
<summary>Mermaid 원본</summary>

```mermaid
sequenceDiagram
    autonumber
    participant VIS as 사람 감지 · 판정
    participant SAB as 출동 요청 변환
    participant FSM as 출동 로봇 선정
    participant AMR as 주행 실행 (robotN)
    participant NAV as Nav2
    VIS->>SAB: 쓰러진 사람 위치
    SAB->>FSM: 응급 출동 요청 (JSON)
    Note over FSM: 갈 수 없는 로봇 제외 → 가장 가까운 로봇 선정
    FSM->>AMR: 출동 명령 (사람 앞 0.7 m 접근점 · 바라볼 방향)
    Note over AMR: 30초 넘게 지난 명령은 버림
    AMR->>NAV: 도킹 중이면 undock → 접근점으로 이동
    AMR-->>FSM: 로봇 상태
    Note over AMR: 도착 후 해제 신호를 최대 5분 기다림
    VIS->>SAB: 상황 해제
    SAB->>FSM: 해제 요청
    FSM->>AMR: 해제 명령 → 출동 종료
```

</details>

</details>

<details>
<summary>모듈별 파일·노드, 우선순위, 토픽 계약, launch·파라미터 분리, 현재 경로와 이력</summary>

**비전** — `src/1_vision_pc3/`는 ROS 패키지가 아닌 단독 Python 프로그램입니다.
- 진입점은 [`12_dual_camera_entry_yolo_tracking_modular.py`](src/1_vision_pc3/12_dual_camera_entry_yolo_tracking_modular.py)이고, 판정 로직은 `safety_lib/`에 있습니다.

| 파일 | 하는 일 |
|---|---|
| [`safety_lib/vision_core.py`](src/1_vision_pc3/safety_lib/vision_core.py) | 카메라 루프, YOLO 추론(pose 모델은 사람·키포인트, `best.pt`는 helmet bbox만), 좌표 변환 |
| [`safety_lib/safety_logic.py`](src/1_vision_pc3/safety_lib/safety_logic.py) | 쓰러짐/안전모 판정, 트랙별 상태 |
| [`safety_lib/base_utils.py`](src/1_vision_pc3/safety_lib/base_utils.py) | 호모그래피, Z캘리브(3×4 P 행렬), 키포인트 유틸 |
| [`safety_lib/global_fusion.py`](src/1_vision_pc3/safety_lib/global_fusion.py) | 두 카메라에 잡힌 같은 인물을 하나로 묶음 (global_id) |
| [`safety_lib/ros_bridge.py`](src/1_vision_pc3/safety_lib/ros_bridge.py) | `/safety/*` 발행 (아래 토픽 표) |

**관제** — `src/2_ros2_packages/fp_amr_fsm`

| 노드 | 하는 일 |
|---|---|
| `fleet_fsm` | 로봇별 상태 추적, 출동 로봇 선정, 응급/안전모/순찰 큐 관리, `/fleet/status` 발행 |
| `safety_alert_bridge` | `/safety/{emergency,helmet}_*`(PoseStamped)을 `/alert/*`(JSON String)로 변환 |

로봇 상태는 표준 토픽(`battery_state`, `dock_status`, `amcl_pose`)과 노드 그래프로 판단합니다.
- `OFFLINE` / `NO_LOCALIZATION` / `NO_NAV2`인 로봇은 어떤 출동에서도 빠집니다.
- `NO_NAV2`는 노드 그래프에 `planner_server`와 `smoother_server`가 둘 다 있는지로 판단합니다(하나라도 없으면 `NO_NAV2`). 그래서 `ROS_SUPER_CLIENT=True`가 필요합니다([실행](#실행)).

**실행부** — `src/2_ros2_packages/fp_amr_fsm`의 `amr_patrol_emer_helmet`
- 로봇마다 1개씩 띄우며, `TurtleBot4Navigator`(Nav2)로 이동합니다.
- payload의 `timestamp`가 30초 넘게 지난 명령은 버립니다([`amr_patrol_emer_helmet.py:78`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/amr_patrol_emer_helmet.py#L78)).
- 현장 대기는 최대 5분입니다(`:144`).

**소화기 점검** — `src/2_ros2_packages/amr_aruco`의 `aruco_detect`와 `src/2_ros2_packages/sqlite3db`

| 노드 | 하는 일 |
|---|---|
| `aruco_detect` | `aruco_scan_enable`이 True인 동안에만 OAK-D(`oakd/rgb/image_raw/compressed`)를 구독하고, `aruco/detection/ids`(Int32MultiArray)를 발행합니다 |
| `db_update` | `/robotN/aruco/detection/ids`를 받아 점검 결과와 스냅샷을 기록하고 `/robotN/aruco_check_done`을 발행합니다 |
| `ros2_db_node` | ROS 토픽과 DB를 연동합니다 (로봇 카메라 프레임 저장 포함) |
| `create_db` | DB와 테이블을 만들고 CSV·JSON·XLSX 초기 데이터를 넣습니다 |
| `app` | Flask 웹, `127.0.0.1:5000` |

### 우선순위

> **응급(EMERGENCY) > 안전모(HELMET) > 순찰**

- 응급은 배터리·충전 상태를 보지 않습니다. 물리적으로 갈 수 없는 상태(`OFFLINE`, `NO_NAV2`, 측위 미실행, 위치 미수신)만 제외합니다([`fleet_fsm.py:1097-1123`](src/2_ros2_packages/fp_amr_fsm/fp_amr_fsm/fleet_fsm.py#L1097-L1123)).
- 안전모는 순찰을 선점합니다. 배달이 끝나면 같은 웨이포인트 index부터 순찰을 재개합니다.
- 요청에 `robot_id`를 지정했는데 그 로봇이 갈 수 없는 경우:
  - 응급이 아니면 요청을 한 번 경고하고 버립니다.
  - 응급이면 큐에 되돌려 재시도합니다(`fleet_fsm.py:1061-1070`).

### 토픽 계약

| 계층 | 토픽 | 의미 |
|---|---|---|
| 관찰 | `/safety/emergency_state`·`_goal`, `/safety/helmet_state`·`_goal`, `/safety/unauthorized_state`·`_person`, `/safety/persons`(MarkerArray), `/safety/persons_json` | 카메라가 본 것입니다. 로봇 개념이 없고, 좌표는 사람의 발 위치입니다 |
| 요청 | `/alert/emergency`, `/alert/helmet`, `/alert/emergency_clear`, `/alert/helmet_clear`, `/alert/patrol`, `/alert/queue_clear` | 관제가 받는 창구입니다. 감지에서 오든 웹에서 오든 같게 처리합니다 |
| 명령 | `/robotN/emergency_goal`, `/robotN/helmet_goal`, `/robotN/patrol_cmd`, `/robotN/*_clear` | 특정 로봇에게 보내는 명령입니다. 좌표는 사람에서 0.7 m 물러난 접근점이고, yaw는 사람을 바라보는 방향입니다 |

명령 토픽 QoS는 `RELIABLE` + `TRANSIENT_LOCAL`(depth 1)입니다.
- 나중에 뜬 구독자도 마지막 명령을 받도록 한 설정입니다.
- 그 대가로 옛 명령이 늦게 도착할 수 있어서, 실행부가 위의 30초 기준으로 걸러 냅니다.

### launch · 파라미터 분리

실기에서 튜닝해야 하는 값은 launch에서 yaml로 옮기고, 노드 묶음과 namespace는 launch 인자로 받게 나눈 판이 있습니다. 코드를 고치지 않고 로봇과 현장에 맞춰 값을 바꾸려는 구조입니다.

| 패키지 | launch | 파라미터 yaml | 인자 |
|---|---|---|---|
| `amr_aruco` | [`amr_aruco.launch.py`](src/2_ros2_packages/amr_aruco/launch/amr_aruco.launch.py): 실행부와 `aruco_detect`를 같은 namespace에 띄움, `/tf` 리맵 | [`amr_aruco_params.yaml`](src/2_ros2_packages/amr_aruco/config/amr_aruco_params.yaml): 배터리 복귀 임계값, 도킹 좌표·접근 지점·방향, 안전모 대기·전달 시간, ArUco 대기·타임아웃, 순찰 지점 파일, ArUco 사전 | `namespace:=`(기본 `robot2`), `params_file:=` |
| `src/fp_amr_fsm` (리팩터판) | [`fleet.launch.py`](src/fp_amr_fsm/launch/fleet.launch.py): `fleet_fsm` + `safety_alert_bridge` | [`fleet_params.yaml`](src/fp_amr_fsm/config/fleet_params.yaml): 관제 대상 로봇, 지도 파일, 배터리 임계값(복귀·재개·배정 최소), 오프라인 판정 시간, 재시도 횟수 등 | `params_file:=` |

- 두 패키지 모두 `setup.py`의 `data_files`로 `launch/`·`config/`를 share에 설치합니다. `--symlink-install`로 빌드하면 설치된 yaml이 소스 파일을 가리키므로, 이미 있는 yaml은 고치고 다시 launch하면 됩니다(새 yaml 파일을 추가하면 다시 빌드). ⚠️ README 정리 때 이 저장소 패키지로 다시 빌드해 확인하지는 않았습니다. 다른 위치의 yaml은 `params_file:=`로 통째로 바꿔 넘깁니다.
- 토픽 이름과 QoS는 상대 노드와 맞춰야 하는 약속이라 일부러 파라미터로 빼지 않았습니다. `amr_aruco/common.py`의 상수로 두고, 바꿔야 하면 리맵(`-r`)을 씁니다.
- 각 값 옆에는 그 값을 둔 이유를 주석으로 적었습니다(예: 도킹 좌표로 곧장 가면 코스트맵상 도킹 스테이션과 겹쳐 경로 계획이 실패하므로 접근 지점을 따로 둠).
- 현재 경로의 `fp_amr_fsm`판 노드는 같은 값을 코드 상수로 둡니다([한계](#한계--미완성)).

```bash
# ⚠️ 미검증: README 정리 때 이 저장소에서 다시 돌려 보지 않음
ros2 launch amr_aruco amr_aruco.launch.py namespace:=robot9 params_file:=/path/to/site_params.yaml
ros2 launch fp_amr_fsm fleet.launch.py params_file:=/path/to/fleet_params.yaml   # src/fp_amr_fsm을 빌드했을 때
```

### 현재 경로와 이력

| 경로 | 지위 |
|---|---|
| `src/1_vision_pc3/`, `src/2_ros2_packages/*` | **현재 경로**입니다 (robot2·robot9) |
| `src/2_ros2_packages/amr_aruco`의 `amr_patrol_emer_helmet` | 실행부를 모듈로 나눈 판입니다. ArUco 게이트 연동은 있지만, `fp_amr_fsm`판의 최신 수정(`helmet_clear`, 현장 5분 상한 등)은 빠져 있습니다 |
| `src/fp_amr_fsm/` | 관제 리팩터 시도입니다 ([`robot_context.py`](src/fp_amr_fsm/fp_amr_fsm/robot_context.py)·[`map_view.py`](src/fp_amr_fsm/fp_amr_fsm/map_view.py)·launch·params로 분리). 기본 robots가 `robot2`·`robot6`이고 실행부가 없습니다 |
| `src/fp_amr_vision/` | 구 패키지명 시절의 이력입니다 |
| `src/3_calibration_tools/06~12`, [`debug_posture.py`](src/3_calibration_tools/debug_posture.py) 등 | 판정 알고리즘 개발 이력입니다 (bbox → z → pose) |
| `src/turtlebot4*`, `src/m-explore-ros2` | upstream 코드입니다 |

</details>

## 한계 · 미완성

- **무단침입은 출동으로 이어지지 않습니다.** 비전이 `/safety/unauthorized_*`를 발행하지만 `safety_alert_bridge`·`fleet_fsm`·웹 어디서도 구독하지 않습니다.
- **현재 경로에서는 소화기 점검 게이트가 연결되지 않습니다.** `aruco_detect`를 켜는 `aruco_scan_enable`은 `amr_aruco`판 실행부([`patrol_navigator.py:71`](src/2_ros2_packages/amr_aruco/amr_aruco/patrol_navigator.py#L71))만 발행해서, `fp_amr_fsm`판 실행부는 소화기 지점에서 `aruco_check_done`을 기다리며 서 있습니다(`amr_patrol_emer_helmet.py:533`). 응급·안전모 요청, 저배터리 복귀(`:511-518`), 수동 `aruco_check_done` 발행으로 풀립니다.
- **`start.sh`·`4_docs/`는 원래 실행 PC 기준이라 그대로 돌지 않습니다.** 경로(`$HOME/turtlebot4_ws/final_project/{detection_final, fp_amr_fsm_connec_vision}`)·로봇 IP(`192.168.107.x`)·NIC(`wlo1`)가 하드코딩돼 있습니다(`start.sh:15,25,127,130,141`).
- **helmet 모델 `best.pt`는 저장소에 없습니다.** 없으면 감지 프로그램이 시작 단계에서 멈춥니다([저장소 구성](#저장소-구성)).
- **`src/` 전체를 `colcon build`하면 깨집니다.** `fp_amr_fsm` 패키지가 두 곳에 있습니다([설치](#설치)).

<details>
<summary>그 밖의 제약</summary>

- 두 판의 통합(`amr_aruco`의 모듈 구조 + `fp_amr_fsm`의 최신 수정)은 남은 과제입니다.
- 실행부의 순찰 웨이포인트(`PATROL_POINTS`)와 `fleet_fsm`의 `ROBOTS`가 코드 상수로 박혀 있습니다. 웹 `fleet_monitor.html`의 `ROBOTS`와 손으로 맞춰야 합니다.
- Flask `app`은 `127.0.0.1:5000`, `debug=True`로 뜹니다. 다른 PC에서는 접속할 수 없습니다.

</details>

<details>
<summary>통신 불안정과 부트캠프 후 분석 (향후 과제)</summary>

- 실기 중 노트북에서 돌리던 localization·Nav2·SLAM이 실행 도중 멈추는 일이 있었습니다. 당시 구성은 위 [환경 · 장비](#환경--장비)의 Fast DDS + Discovery Server입니다. 일정 안에 제공 장비의 통신 설정을 바꿔 시험하기 어려워 프로젝트 기간에는 대응을 적용하지 않았습니다.
- 부트캠프가 끝난 뒤 공식 문서와 유사 장애 사례를 대조해 원인 후보를 정리했습니다: Discovery·서비스 통신, namespace·TF 충돌, Nav2 Lifecycle 초기화, QoS, Wi-Fi 혼잡·연산 자원. **원인은 특정하지 않았습니다**(실측 전).
- 대안으로 로봇 내부 DDS와 외부 통신을 나누는 CycloneDDS + Zenoh 구성을 검토했고, Simple Discovery / Fast DDS Discovery Server / CycloneDDS + Zenoh를 같은 조건에서 비교하는 실험을 계획했습니다. 이 저장소의 코드·설정에는 반영하지 않았고 실측도 하지 않았습니다.

</details>

## 더 읽을 문서

| 문서 | 내용 | 지위 |
|---|---|---|
| [발표 자료(PDF, 58쪽)](https://github.com/gwanhuiGIM/Rokey_intelli1/releases/download/presentation/intelli1_presentation.pdf) | 세부 기술 발표 자료 | 참고 |
| [`src/2_ros2_packages/fp_amr_fsm/README.md`](src/2_ros2_packages/fp_amr_fsm/README.md) | 관제·실행부 노드 상세 | 정본 패키지 문서 |
| [`src/2_ros2_packages/amr_aruco/README.md`](src/2_ros2_packages/amr_aruco/README.md) | ArUco 인식·모듈 분리판 실행부, 파라미터 | 정본 패키지 문서 |
| [`src/1_vision_pc3/PC3_ROS_INTERFACE.md`](src/1_vision_pc3/PC3_ROS_INTERFACE.md) | 비전이 발행하는 토픽 명세 | 정본 |
| [`4_docs/RUN_PC3.md`](4_docs/RUN_PC3.md), [`PC4_SETUP.md`](4_docs/PC4_SETUP.md), [`FOR_AMR_TEAM.md`](4_docs/FOR_AMR_TEAM.md) | PC별 실행 절차 (원래 실행 PC 경로 기준) | 참고 이력 |
| [`src/fp_amr_fsm/README.md`](src/fp_amr_fsm/README.md) | 리팩터 시도판 설명 (robot2·robot6) | 참고 이력 |

## 설치

<details>
<summary>설치·빌드 절차와 주의점</summary>

```bash
# 1. ROS 의존성: package.xml의 exec_depend (flask, openpyxl, opencv, nav2_simple_commander, turtlebot4_navigation 등)
sudo apt install python3-opencv ros-humble-rosbridge-server
rosdep install --from-paths src/2_ros2_packages --ignore-src -y

# 2. 비전 전용 pip 패키지 (ultralytics만 pip)
pip install ultralytics      # opencv-python이 딸려 오면 rclpy와 충돌 가능 → 아래 주의
                             # numpy는 2.0 미만 필요 (Humble cv_bridge 호환)

# 3. pose 모델: 파일이 없으면 감지 프로그램이 시작하지 않으므로 미리 받아 둠
(cd src/1_vision_pc3 && python3 -c "from ultralytics import YOLO; YOLO('yolo11s-pose.pt')")   # subshell이라 끝나면 저장소 루트로 복귀

# 4. 빌드: 현재 경로 패키지만
colcon build --symlink-install --base-paths src/2_ros2_packages
source install/setup.bash
```

빌드할 때 주의할 점:
- **`src/` 전체를 대상으로 `colcon build`하지 마세요.**
  - `src/fp_amr_fsm`과 `src/2_ros2_packages/fp_amr_fsm`의 패키지 이름이 둘 다 `fp_amr_fsm`이라 colcon이 중복 패키지로 멈춥니다.
  - `src/fp_amr_vision`에도 같은 이름의 실행 파일이 있습니다.
- **OpenCV는 apt(`python3-opencv`)를 쓰세요.** pip `opencv-python`과 rclpy가 한 프로세스에 함께 올라가면 Qt 충돌로 segfault가 날 수 있습니다.

> 이 절의 명령은 코드와 `package.xml` 기준으로 정리했습니다(새 환경에서 처음부터 재현하지는 않음).

</details>

## 실행

<details>
<summary>실행 순서, 분할 기동 명령, 종료 방법</summary>

모든 터미널에서 공통 환경을 먼저 잡습니다.

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=6
export ROS_DISCOVERY_SERVER=";;<robot2_ip>:11811;;;;;;;<robot9_ip>:11811"   # 위치 2 = robot2, 9 = robot9 (서버 설정과 대조 전)
export ROS_SUPER_CLIENT=True   # 필수
```

`ROS_SUPER_CLIENT=True`는 필수입니다.
- 일반 client는 자기가 구독하는 토픽만 discovery합니다.
- 그래서 `fleet_fsm`이 살아 있는 `planner_server`·`smoother_server`를 보지 못해 `NO_NAV2`로 판단하고, 출동을 배정하지 않습니다.

| 순서 | 실행 | 위치 | 정상이면 |
|---|---|---|---|
| 1 | `ros2 launch turtlebot4_navigation localization.launch.py namespace:=/robotN map:=<final_project.yaml>` | AMR PC | `/robotN/amcl_pose` 수신 |
| 2 | `ros2 launch turtlebot4_navigation nav2.launch.py namespace:=/robotN` | AMR PC | `planner_server`·`smoother_server` 노드가 뜸 |
| 3 | `ros2 run fp_amr_fsm amr_patrol_emer_helmet --robot robotN` | AMR PC | 도킹 상태로 `patrol_cmd`를 기다림 |
| 4 | `ros2 run amr_aruco aruco_detect` (기본 namespace `robot2`) | AMR PC | 소화기 점검 경로, 한계 참조 |
| 5 | rosbridge + `fleet_fsm` + `safety_alert_bridge` + 웹 서빙 + 감지 | 비전 PC | 아래 참조 |
| 6 | `ros2 launch sqlite3db monitoring.launch.py` | 관제 PC | `create_db`가 끝난 뒤 `ros2_db_node`·`db_update`·`app`이 respawn으로 뜸 |
| 7 | 브라우저에서 `http://<비전PC_IP>:8000/fleet_monitor.html` | 임의 PC | rosbridge(9090) 연결 표시 |

5단계는 원래 `./start.sh`로 한 번에 띄웠습니다. 이 저장소에서는 아래처럼 나눠 띄웁니다(`start.sh` 경로 문제는 [한계](#한계--미완성), 분할 명령은 재현 전).

```bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml        # 포트 9090. 중복 실행 시 웹이 좀비 쪽에 붙어 'connecting'에서 멈춤
ros2 run fp_amr_fsm fleet_fsm
ros2 run fp_amr_fsm safety_alert_bridge
python3 -m http.server 8000 --directory src/2_ros2_packages/fp_amr_fsm/web   # 다른 PC에서 접속하려면 http로 서빙
cd src/1_vision_pc3 && python3 12_dual_camera_entry_yolo_tracking_modular.py --cam0-id <N> --cam1-id <M> --publish-ros
```

- 감지 프로그램은 모델·캘리브레이션을 스크립트 위치 기준으로 찾습니다. 카메라 번호는 `v4l2-ctl --list-devices`로 확인합니다.

**종료**
- 감지는 반드시 **감지 창에서 `q`**로 끝내세요.
  - `kill -9`로 죽이면 `cap.release()`가 돌지 않아 UVC 카메라가 물린 채로 남습니다. 다음 실행 때 프레임을 한 장도 읽지 못합니다.
  - 복구 명령은 `sudo usbreset <vendor:product>`입니다(cam1은 `4c4a:4a55`).
  - `start.sh --stop`도 감지에는 SIGINT만 보냅니다.
- 로봇은 Nav2 goal이 끝났거나 취소됐는지 확인한 뒤 실행부를 끕니다(실행부에 별도의 종료 절차 코드는 없습니다).

</details>

## 검증

- 자동 테스트는 각 패키지의 `test_copyright`·`test_flake8`·`test_pep257`(스타일 린트)뿐입니다. 판정·선정 로직의 단위 테스트는 없습니다(README 정리 때 재실행하지 않음).
- launch·yaml 분리판(`amr_aruco`, `src/fp_amr_fsm`)은 기존 launch에 있던 실기 튜닝 파라미터를 yaml로 옮겨 구현했고, 팀 실기 테스트에 썼습니다. 실행 로그는 저장소에 없습니다.
- 실기 성능 검증은 하지 않았습니다.

## License

별도 license를 부여하지 않습니다 (All rights reserved). 팀 프로젝트 결과물을 포트폴리오로 열람할 수 있게 공개한 것입니다.
`src/turtlebot4*`, `src/m-explore-ros2`는 upstream 코드이며 각 디렉터리의 `LICENSE`(Apache-2.0 / BSD)를 따릅니다.
