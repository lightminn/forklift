# 하드웨어 선택과 확인 상태

기준일: 2026-09-23 (최초 작성 2026-09-10)

이 문서는 프로젝트 장비의 확정·권장·미확인 상태를 구분하는 정본이다. 구매 권장은 주문이나 보유를 뜻하지 않으며, 후보 카탈로그 값은 실물 측정값으로 사용하지 않는다.

## 현재 상태

| 항목 | 상태 | 결정과 남은 확인 |
|---|---|---|
| RGB-D 카메라 | **확정** | Intel RealSense D435i를 사용한다. 실물 장착 위치·외부 보정·Jetson 드라이버 동작은 미검증 |
| RGB-D **장착 위치** | ⚠️ **미확정 — 결정 대기** | 합성 측정은 전부 잠정값 (0.75, 0, 0.5)에서 냈다. **장착이 검출 근접한계를 직접 정한다**(검출기 게이트가 아니라 수직 화각이다). EPAL 6 실측: 0.50 m 에서 최근접 2.3 m, 0.27 m 에서 2.1 m, **브리프가 말하는 마스트 높이 0.90 m 에서 2.8 m**. 삽입은 그보다 가까이서 끝나므로 **마스트 장착이면 마지막 접근을 못 본다.** 후보 장착은 `sim/gazebo/build_scene_world.py` 의 `APPROVED_CAMERAS` 에 등록돼 있고, 측정은 `tools/measure_pocket_evidence.py --camera-z/--camera-tilt`, 캡처용 카탈로그는 `tools/retarget_scene_catalogue.py --camera` 로 낸다. 근거: `docs/validation/2026-09-14-epal6-capture-and-evaluation.md` §6 |
| 2D LiDAR | **확정 / A2M12 보유** | Slamtec RPLIDAR A2M12 를 사용한다. 팀이 이미 보유한 장비라 고른 것이다(2026-10-12 사용자 확인). 인터페이스와 스캔 설정은 실기 확인 후 고정. 카탈로그 값은 아래 표 참고 |
| 2D LiDAR **장착 위치** | 실측(2026-12-21, 줄자) | 뒷바퀴 축에서 앞으로 0.21 m, 좌우 0, 바닥에서 레이저까지 1.05 m, yaw 180°(센서 0° 가 차 뒤쪽). 회전이지 거울 뒤집힘이 아닌 것은 차 왼쪽에 선 사람이 스캔의 왼쪽에 나온 것으로 확인. 값은 `config/real/lidar.yaml`. 아래는 실측 전 시뮬 산출물의 가정이다 — 커밋된 산출물마다 가정이 다르다 — `sim/gazebo/scene_config.yaml` (0.75, 0, 0.50), `tools/deck/lidar_plane.py` (0.60, 0, 0.50), `config/isaac_slam_lidar.yaml` (−0.12, 0, 1.05; 가드 윗면 위, 2026-09-26 Isaac SLAM 기록용). 목적이 다른 합성 실험이라 서로 같을 이유는 없으나 **셋 다 실측이 아니다.** 잠정 모델 URDF 상자로는 0.55 m 이하 장착이 빔의 34–100 %, 0.75 m 도 약 9.5 % 를 차체에 가린다([계획](plans/2026-09-26-factory-hall-and-isaac-slam.md)). 실제 차의 후방 가림 구간은 아직 재지 않았다 |
| 상위 제어기 | **구매 권장 / 미구매** | NVIDIA 공식 Jetson Orin Nano Super Developer Kit 8GB 권장 |
| 하위 제어 MCU | **유력안 / 미구매·핀맵 초안** | STM32H743VIT6(WeAct Studio MiniSTM32H7xx)가 유력하다(2026-10-22 사용자; 7주차 자료의 Nucleo STM32H533RE 구성을 대체하는 중). 실기기 없음. 팀 핀맵 초안 대조 결과는 [핀맵 초안 검토](design/2026-10-22-h743-pinmap-draft-review.md), 보드와 무관한 펌웨어 코어는 [펌웨어 코어 설계](design/2026-10-22-mcu-firmware-core.md)·[링크 계약](interfaces/2026-10-22-mcu-link-contract.md) |
| 저장장치 | **구매 권장 / 미구매** | M.2 2280 NVMe 256GB 권장. 128GB는 이미 보유했거나 비용 제약이 있을 때 허용 |
| 차체 | **입고 완료 (2026-09-23) / 주요 치수 실측 (2026-09-29–30), 일부 미측정** | 승용 완구형 지게차 1대가 들어와 팀이 조립하였고, 흑색 플라스틱 팔레트 1장이 동봉돼 있었다. 전면에 `DLS` 각인이 있으나 **SKU 동일성은 미확인**이고 `dls08_provisional`의 1.46 × 0.63 × 1.01 m·24 kg은 여전히 카탈로그 값이다. 기존 제어 경로는 제어기 `J6 D-CC-12V` + 무선 조종기 `T07D-DGN`이며 주행·조향·승강 세 축이 모두 무선 입력이다. **2026-09-29–30 팀 실측:** 축간 거리 0.66 m, 윤거 0.53 m, 바퀴 반지름 0.125 m, 최대 조향각 15°(한쪽 바퀴), 포크 360 × 55 × 25 mm·중심 간격 55–380 mm 수동 조절, 승강 280 mm. 전장·전폭·전고·질량은 카탈로그 값과 같았다. 역분석 결과 기존 제어기는 릴레이 on/off 로 속도 조절이 없어 DRV8244 기반 제어기로 교체하는 방향이다. 실측 반영 모델은 `sim/models/dls08_measured/`(필드별 출처는 그 README). 조사 범위와 남은 미확인 항목은 [입고 조사 기록](validation/2026-09-23-chassis-intake.md) |

과제 자료의 Gemini 335Le는 참고 센서이며 선택 장비가 아니다. 다른 목적으로 접근 가능한 Jetson도 이 프로젝트 장비로 간주하지 않는다.

## 상위 제어기 권장안

비용을 우선하면서 과제의 ROS 2 센서 처리와 온보드 실행을 시작하는 구성으로 **NVIDIA 공식 Jetson Orin Nano Super Developer Kit 8GB + 256GB M.2 2280 NVMe** 조합을 권장한다. 시장 전체의 최저가나 실제 처리속도를 보장하는 판단은 아니다.

- 공식 개발자 키트는 캐리어 보드와 전원 구성을 포함해 별도 보드 설계 없이 개발을 시작할 수 있다.
- 개발자 키트의 M.2 Key M 슬롯은 2280 NVMe와 PCIe Gen3 x4를 지원한다.
- 256GB는 ROS 2, 센서 SDK, 로그·rosbag, 컨테이너 이미지를 함께 운용할 때 기본 여유를 확보하는 선택이다.
- 128GB는 기능상 배제하지 않는다. 이미 가지고 있거나 예산을 더 줄여야 할 때 사용하되, 원본 데이터와 장시간 결과는 원격 저장소로 옮기고 여유 공간을 관리한다.
- 현재 권장안은 구매하지 않았다. 차체 전원 분배, DC-DC 정격, 냉각, 케이스와 케이블은 차체 확인 후 별도로 선정한다.

초기 설치 후보는 JetPack 7.2.1 / Jetson Linux 39.2.1의 Ubuntu 24.04 기반이다. 개발자 키트의 최초 설정에는 16GB 이상 USB 저장장치와 포함된 19V 전원 공급 장치를 사용할 수 있다. 실제 구매 후 공식 빠른 시작 절차와 펌웨어 요구 경로를 다시 확인한다.

## 버전 고정 전 검증

JetPack 7.2.1과 ROS 2 Jazzy는 공통 Ubuntu 24.04 기준으로 맞추는 제안이다. 아래 실물 검증을 통과하기 전에는 배포 버전을 최종 고정하지 않는다.

1. ARM64에서 librealsense 빌드 또는 지원 패키지 설치
2. D435i RGB·depth·IMU 열거와 지속 스트리밍
3. `realsense-ros`의 정합 영상, CameraInfo, 시각과 TF 확인
4. RPLIDAR A2M12 에서 `sllidar_ros2` 스캔과 통신 안정성 확인
5. 두 센서 동시 동작, 저장장치 처리량, 온도·전력과 재부팅 후 재현 확인

librealsense의 Jetson 설치 문서는 참고 절차를 제공하지만 Orin Nano Super의 JetPack 7.2.1과 D435i 조합을 정확히 인증하는 문서로 간주하지 않는다. 실제 장치 시험 결과를 검증 기록에 남긴 뒤 버전을 동결한다.

## 2D LiDAR 세부형 — A2M12 보유 (2026-10-12 확인)

팀이 A2M12 를 이미 보유하고 있다(2026-10-12 사용자 확인). 아래는 제조사 비교표의 값이며 실측값으로 쓰지 않는다. 같은 페이지에 세 변종이 함께 있어 비교용으로 셋을 모두 적는다.

| | A2M7 | A2M8 | **A2M12 (보유)** |
|---|---|---|---|
| 측정 거리 | 0.2 ~ 16 m | 0.2 ~ 12 m | **0.2 ~ 12 m** |
| 표본율 | 16 K sample/s | 8 K sample/s | **16 K sample/s** |
| 회전 속도 | 10 Hz (5 ~ 15 Hz) | 10 Hz (5 ~ 15 Hz) | **10 Hz (5 ~ 15 Hz)** |
| 각 분해능 | 0.225° | 0.45° | **0.225°** |

출처: [Slamtec RPLIDAR A2 제품 페이지](https://www.slamtec.com/en/lidar/a2) (2026-09-15 확인). 같은 페이지가 두께를 "cut the thickness to only 4cm"로 적는다. 통신 인터페이스, 공급 전압, 무게는 이 페이지에 없어 미확인이며 제품 Spec 하위 페이지를 아직 확인하지 않았다. 데이터시트 PDF는 직접 내려받기가 막혀 있다(HTTP 403).

⚠️ **각 분해능은 회전 속도에 따라 달라진다.** 표의 0.225°는 표본율 16 K 를 기본 10 Hz 로 나눈 값(회전당 1,600점)이다. 같은 센서라도 5 Hz 에서는 0.1125°, 15 Hz 에서는 0.3375° 가 된다. 두 값을 독립된 사양처럼 읽지 않는다.

**스캔 모드별 응답(2026-12-07 확인, 우리 장치 실측 아님).** 공개된 A2M12 실측(펌웨어 1.32, model 0x2C, hw 6 — [takumi-abe/M5Stack_RPLiDAR](https://github.com/takumi-abe/M5Stack_RPLiDAR#a2m12-scan-modes-observed))에서 Standard 는 `0x81`·252 µs(3,968 표본/s), Express `0x82`·126 µs, Boost·Sensitivity `0x84`(Ultra capsule)·63 µs, Stability `0x84`·100 µs 였다. 데이터시트(2022-04 판)는 Enhanced 모드 16 kHz·0.225° 만 적는다. 고정 커밋 `sllidar_node` 의 `angle_compensate` 는 회전당 360 × ⌊표본/회전 ÷ 360 + 1⌋ 슬롯을 내고(10 Hz 에서 Sensitivity 1,800, Standard 720), 한 표본이 그 배수만큼 이웃 슬롯을 채운다 — 슬롯 수는 독립 표본 수가 아니다. 운용 모드는 `config/real/lidar.yaml` `scan_mode` 한 곳이고, Ultra 응답이면 패치 0003 이 무반사를 표시하지 못해(nan0) 하드웨어 날 첫 확인에서 Standard 로 바꾼다([계획](plans/2026-12-07-scan-standard-mode-c14-key.md)).

`config/isaac_slam_lidar.yaml` 주석에는 아직 "A2M12 is the likely subvariant, not a purchase" 가 남아 있다. 그 파일은 근접 추적 실측 주행항(`near_field_drive_terms*.json` 의 `argument lidar`)과 재위치 판정 지문(`tools/reloc_judge.py`)에 내용 해시로 묶여 있어, 주석만 고쳐도 기존 계약이 어긋난다. 그 파일을 다른 이유로 고칠 때 함께 고친다. 보유 사실은 이 문서가 정본이다.

**시뮬레이션 설정과 비교하지 않는다.** `sim/gazebo/scene_config.yaml` 의 LiDAR(회전당 360점·5 Hz)는 2026-09-10 에 승인·동결된 **단발 기준 실험**의 값이다. 설계 문서가 "범용 2D scan 을 쓰며 RPLIDAR SKU 충실도를 주장하지 않는다"고 명시했고, `build_sensor_world.py` 는 이 값이 조금이라도 다르면 거부하며 생성물 SHA-256 이 시험에 고정돼 있다. 즉 실기 사양에 맞출 대상이 아니다. 현재 장면 촬영 경로인 `build_scene_world.py` 에는 LiDAR 자체가 없다(RGB-D 만). 실제 스캔 설정은 장비 입고 후 `sllidar_ros2` 로 정하고 별도 검증 기록에 남긴다.

## 공식 참고 자료

- [JetPack SDK 다운로드와 지원 플랫폼](https://developer.nvidia.com/embedded/jetpack/downloads)
- [Jetson Orin Nano Developer Kit 빠른 시작](https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/latest/quick_start.html)
- [개발자 키트 하드웨어 구성과 M.2 슬롯](https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/latest/hardware_layout.html)
- [librealsense의 Jetson 설치 안내](https://github.com/realsenseai/librealsense/blob/master/doc/installation_jetson.md)
- [RealSense ROS 2 wrapper](https://github.com/realsenseai/realsense-ros)
- [Slamtec ROS 2 driver](https://github.com/Slamtec/sllidar_ros2)
