// Persistent console plan D13 (docs/plans/2026-10-18-persistent-live-console.md, 3rd edition): what the screen makes
// of the results book, the scene, the recovery and the session requests. Display rules only; the vehicle decides.

import { slamPoseRow } from "./sitemap.js";

// The results explanation table: reason head -> what it means. It is not the exception classification
// (failures.classify): a preparation, a recovery or a delivery verdict ends one mission and the session goes on.
// tests/unit/console/test_results_reasons.py checks that every reason a result can carry has a head here.
export const REASONS = {
  // 10b-2: the B approach-only mission's ends
  "approach_only_done": "B 접근을 마치고 정지 지점에 섰습니다(접근만)",
  "b_off_path": "B 경로에서 허용보다 벗어나 멈췄습니다",
  "b_fork_clearance": "계획 끝에서 포크 끝이 배치 범위에 너무 가까워 시작하지 않았습니다",
  "b_plan_changed": "계획 경로가 확인한 영역을 벗어나 시작하지 않았습니다 · 미리보기를 보고 다시 확인하세요",
  // c-relook (plan 2026-12-21 stage 5b): the vehicle's own relook move ended before it started -- the person takes over
  "relook:": "차가 스스로 다시 보려던 이동을 시작하지 않았습니다 · C 를 직접 다시 보거나 B 를 다시 하세요",
  // 10b-3b: C's adoption and its check before the insert (cargo free) -- the operator goes back to B or relocalizes
  "c_fork_clearance": "계획 끝에서 포크 끝이 팔레트에 너무 가까워 시작하지 않았습니다",
  "insert_aside": "카메라로 보니 포크가 팔레트 다리에 닿을 것 같아 들어가기 전에 멈췄습니다 · 물러났다가 스스로 다시 맞춥니다",
  "blade_way_blocked": "포크가 지나갈 자리에 물건이 보여 멈췄습니다 · 치운 뒤 다시 관측하세요",
  "real:first_byte:blade_way_blocked": "삽입 직전 다시 본 포크 자리에 물건이 보여 움직이기 전에 멈췄습니다(짐 없음) · 치운 뒤 다시 관측하세요",
  "depth_unknown": "팔레트 깊이를 몰라(명목값도 없음) 시작하지 않았습니다",
  "past_forward_limit": "포크가 실측 삽입 가능 깊이를 넘게 되어 멈췄습니다",
  "hold_expired_before_insert": "위치 유지 한도를 넘어 삽입 전에 멈췄습니다(짐 없음) · 재시도 여부는 인식 줄을 보세요",
  "c_region_exceeded": "삽입 직전 팔레트 위치가 등록한 C 영역을 벗어나 멈췄습니다",
  "c_region_unknown": "삽입 직전 C 영역을 판정할 스캔이 없어 멈췄습니다",
  "insert_start_misaligned": "삽입 시작 자세가 포켓에 맞지 않아 삽입 전에 멈췄습니다",
  "insert_yaw_bound": "포크 각도가 포켓 허용 범위를 넘어 멈췄습니다",
  "insert_fit_bound": "삽입 중 포크가 포켓 벽 여유를 넘게 되어 멈췄습니다",
  "insert_speed_bound": "바퀴가 출발할 때마다 빨라져 포크가 포켓 벽 여유를 넘을 수 있어, 여러 번 다시 출발한 뒤 멈췄습니다",
  "c_registration_lost": "C 등록이 바뀌어 멈췄습니다",
  "stop_ended": "첫 주행 명령이 적용된 것을 확인하지 못해 끝냈습니다",
  "parent_read_hold": "인식 읽기를 이 프로세스가 대신 하는 동안 30 초 넘게 기다려 멈췄습니다",
  "b_inputs:": "B 계획에 필요한 값(배치 범위·정지 지점·여유)을 만들지 못해 시작하지 않았습니다",
  "c_inputs:": "C 계획에 필요한 값(등록 영역·접근 간격·포크 맞춤)을 만들지 못해 시작하지 않았습니다",
  "first_drive_unproven": "첫 주행 명령의 적용 확인 전에 정지 명령이 나가 끝냈습니다",
  "b_geometry_changed": "확인한 B 영역이 지금 값과 달라 시작하지 않았습니다 · 새로 그려진 영역을 보고 다시 확인하세요",
  // the real loop's other mission ends (10b-2, Codex impl round 2 P3: scanned from real_loop.py too)
  "real:loop_slow": "컴퓨터가 느려 차를 세우고 끝냈습니다",
  "real:computer_too_slow": "컴퓨터가 너무 느립니다 · 1분에 10번 멈춰 끝냈습니다 · 다른 프로그램이 도는지 확인하세요",
  "real:operator_lost": "조종 화면의 신호가 5분 동안 돌아오지 않았거나 다른 화면이 조종권을 받아 끝냈습니다",
  "real:": "실차 쪽에서 임무를 멈췄습니다(사유는 뒤에 붙은 값)",
  // lead 2026-12-23: a wheel that did not turn is told as that, not as a lost position (the board cannot tell it from a
  // stopped encoder)
  "real:odometry_break:wheel_stuck": "바퀴가 안 돌아가 끝냈습니다(바퀴가 걸렸거나 바퀴 엔코더가 멈춤 · 뒤의 l 은 왼쪽, r 은 오른쪽) · 바퀴 둘레를 살핀 뒤 위치를 다시 확인하고 정지를 푼 다음 [시작]을 누르면 됩니다 · 포크가 팔레트에 들어가 있거나 짐이 있으면 [시작] 대신 현장 복구를 따르세요",
  "real:watch:watch_wheel": "바퀴가 명령대로 돌지 않아 끝냈습니다 · 바퀴 둘레를 살핀 뒤 정지를 풀고 [시작]을 누르면 됩니다 · 포크가 팔레트에 들어가 있거나 짐이 있으면 [시작] 대신 현장 복구를 따르세요",
  "real:odometry_break": "바퀴 읽기가 끊겨 지금 위치를 믿을 수 없어 끝냈습니다 · 위치를 다시 확인하고 정지를 푼 뒤 [시작]을 누르면 됩니다 · 포크가 팔레트에 들어가 있거나 짐이 있으면 [시작] 대신 현장 복구를 따르세요",
  "real:prepare:odometry_break": "출발 준비 중에 바퀴 읽기가 끊겨 지금 위치를 믿을 수 없습니다 · 위치를 다시 확인하고 정지를 푼 뒤 [시작]을 누르면 됩니다",
  "real:exception:RealRequireFailed:obstacle_no_progress in insert: blocked": "앞이 1분 동안 막혀 포크를 넣다가 끝냈습니다 · 포크가 팔레트에 걸쳐 있는지 먼저 보세요",
  "real:exception:RealRequireFailed:obstacle_no_progress in approach: blocked": "앞이 1분 동안 막혀 끝냈습니다 · 치운 뒤 정지를 풀고 [시작]을 누르면 됩니다",
  "real:exception:RealRequireFailed:obstacle_no_progress in observe: blocked": "앞이 1분 동안 막혀 끝냈습니다 · 치운 뒤 정지를 풀고 [시작]을 누르면 됩니다",
  "real:exception:RealRequireFailed:obstacle_no_progress in": "1분 동안 나아가지 못해 끝냈습니다 · 바퀴와 앞을 살핀 뒤 정지를 풀고 [시작]을 누르면 됩니다",
  "real:arm_failed": "보드가 출발 허가에 답하지 않아 시작하지 않았습니다 · 정지를 푼 뒤 다시 [시작]을 누르면 됩니다(팔레트와 내려놓을 자리는 그대로입니다)",
  // 2026-12-18 (approach stop replan): what to do -- an approach stop is replanned before the alignment straight only
  "cusp_off_tolerance": "방향 전환 지점에서 허용보다 벗어나 5 초 서 있었고 그 자리에서 다시 계획할 수 없어 끝냈습니다(정렬 직선 위이거나 재계획 횟수를 다 씀) · 포크에 짐이 없으면 주변을 살핀 뒤 정지를 풀고 같은 팔레트로 [시작]을 누르면 지금 자리에서 다시 계획합니다 · 포크에 짐이 있으면 현장에서 내려놓을지 정하세요",
  "real:exception:RealRequireFailed:grid_wait_timeout:stop_replan": "멈춘 자리에서 다시 계획한 길을 제한 시간 안에 찾지 못해 끝냈습니다 · 포크에 짐이 없으면 길을 막는 것을 살핀 뒤 정지를 풀고 같은 팔레트로 [시작]을 누르면 지금 자리에서 다시 계획합니다 · 포크에 짐이 있으면 현장에서 내려놓을지 정하세요",
  "grid_wait_timeout:stop_replan": "멈춘 자리에서 다시 계획한 길을 제한 시간 안에 찾지 못해 끝냈습니다 · 포크에 짐이 없으면 길을 막는 것을 살핀 뒤 정지를 풀고 같은 팔레트로 [시작]을 누르면 지금 자리에서 다시 계획합니다 · 포크에 짐이 있으면 현장에서 내려놓을지 정하세요",
  // PR-b 4+0: a stop the real truck could not replan from (the replans of the mission spent)
  "cross_track_off": "경로에서 옆으로 벗어나 멈췄고 남은 재계획이 없어 끝냈습니다",
  "mid_leg_stall": "주행 중 명령만큼 움직이지 못해 멈췄고 남은 재계획이 없어 끝냈습니다",
  // transport plan PR-b 1/3/4: the planning grid the plan waited for never came in time
  "grid_wait_timeout": "계획에 쓸 새 장애물 지도가 제한 시간 안에 오지 않아 끝냈습니다 (위치 보정이 계속 바뀌면 지도를 그때마다 다시 만듭니다)",
  "registration_changed": "팔레트 등록이 바뀌어 시작하지 않았습니다 · 새 등록으로 다시 제출하세요",
  "c_mission_not_open": "C 작업은 아직 열리지 않았습니다 · B 접근까지만 됩니다",
  "not_at_start": "출발 위치에서 벗어나 시작하지 않았습니다",
  "complete": "운반을 마쳤습니다",
  // the real truck's tick failed while the mission's command was being applied (6a design 5): ended, not resumed
  "tick_failed": "차 쪽 처리 중 오류로 임무를 끝냈습니다 · 정지 상태를 확인하세요",
  // the truth checks (simulation only): the scene is damaged, latched until it is reset
  "Excessive body tilt": "차체가 지나치게 기울었습니다(장면 손상)",
  "Actual truck/load footprint overlap": "차나 짐이 장애물과 겹쳤습니다(장면 손상)",
  "Measured pallet footprint overlap": "팔레트가 다른 물체와 겹쳤습니다(장면 손상)",
  "Measured pallet solid overlap": "팔레트가 다른 물체와 겹쳤습니다(장면 손상)",
  "Pallet dropped during transport": "운반 중 팔레트가 떨어졌습니다(장면 손상)",
  "Pallet slipped off forks": "팔레트가 포크에서 미끄러졌습니다(장면 손상)",
  "Pallet displaced before pickup": "집기 전에 팔레트가 밀렸습니다(장면 손상)",
  "Forbidden fork/pallet contact": "포크가 팔레트의 닿으면 안 되는 곳에 닿았습니다(장면 손상)",
  "Truck body over support": "차체가 받침 위로 들어갔습니다(장면 손상)",
  // the session's own (contracts, localisation, sensors, the body, the setup)
  "near_field_contract": "근접 추적 계약을 어겼습니다",
  "near_field_without_capture": "근접 추적이 촬영 없이 시작됐습니다",
  "near_field_without_hold": "근접 추적이 위치 고정 없이 시작됐습니다",
  "near_field_frame_released": "근접 추적 중 위치 고정이 풀렸습니다",
  "pocket_check_without_capture": "포켓 확인이 촬영 없이 시작됐습니다",
  "perception_capture_failed:invalid_capture_pose": "촬영 자세가 잘못됐습니다(센서·자세 계약)",
  "perception_capture_failed:sensor_metadata_unavailable": "센서 정보를 받지 못했습니다",
  "plan_worker_dead": "계획 작업자를 다시 띄우지 못했습니다",
  "localization_stale": "위치 추정이 오래됐습니다",
  "slam_link_failed": "SLAM 연결이 끊겼습니다",
  "kinematic_refusal": "조향이 그 곡률을 낼 수 없어 멈췄습니다(실차 운동학)",
  "clock_rate_unverified": "보드 시계 속도를 확인하지 못해 출발을 기다리다 임무를 취소했습니다",
  "handover_unconfirmed": "콘솔 인계가 확인되지 않아 출발을 기다리다 임무를 취소했습니다",
  "reverse_notice_unpublished": "후진하는 경로를 화면에 보내지 못해 출발을 기다리다 임무를 취소했습니다",
  "extract_connection": "다시 넣은 뒤 빼는 경로를 잇지 못했습니다",
  "--insert-depth-check redrive does not go with a raised job": "깊이 확인 재진입은 들어 올린 작업과 함께 쓸 수 없는 설정입니다",
  "--steer-half-play-rad": "조향 반유격 설정이 잘못됐습니다",
  "layer_latency_exceeded": "장애물 지도가 정한 시간을 넘겨도 갱신되지 않아 끝냈습니다 · 컴퓨터가 너무 느리거나 라이다 스캔이 오지 않았습니다",
  "layer_first_map_missing": "라이다 값은 오는데 첫 장애물 지도가 10초 안에 나오지 않아 멈췄습니다",
  "--latency-layer declared is not combined with a layer latency budget": "지연 예산과 함께 쓸 수 없는 시험 지연 설정입니다",
  "--layer-worker-k ": "장애물 층 작업자의 지연이 지연 예산을 넘는 설정입니다",
  "sensor_timeout_s ": "센서 시간 한도가 스캔 주기와 지연 예산의 합보다 짧은 설정입니다",
  "slam_prewarm_timeout": "SLAM 준비 시간이 지났습니다",
  "slam_map_mismatch": "지도 묶음이 세션의 지도와 다릅니다",
  "slam_map_not_loaded": "조사 지도를 불러오지 못했습니다",
  "slam_not_localized": "지도에서 위치를 잡지 못했습니다",
  "slam_gyro_fault": "자이로 값을 읽지 못했습니다",
  "gyro_first_bias_timeout": "자이로 정지 편향을 시간 안에 잡지 못했습니다",
  // B-P2 start relocalization (docs/plans/2026-10-29-start-relocalization.md 1.2)
  "reloc_invalid_input": "출발 자리에 차가 제대로 서지 않았습니다(위치 찾기 전 검사)",
  "reloc_needs_operator": "출발 위치를 확정하지 못했고 고를 사람이 없습니다",
  "reloc_failed": "출발 위치 후보가 없어 위치를 정할 수 없습니다",
  "reloc_bridge_timeout": "추정 위치로 SLAM 을 시작하지 못했습니다",
  "reloc_operator_timeout": "후보 고르기·다시 시도를 기다리는 시간이 지났습니다",
  "reloc_cancelled": "출발 위치 찾기가 취소됐습니다",
  "reloc_unsteady": "위치를 찾는 사이에 차가 움직였습니다",
  "reloc_config_error": "출발 위치 찾기 설정이 맞지 않습니다(지도 좌표·LiDAR 장착·장애물 층)",
  // the unconfirmed position check (docs/plans/2026-11-02-unconfirmed-position.md 1.4-1.5)
  "pose_rear_blocked": "뒤에 공간이 없어 출발 위치를 확인할 수 없습니다 · 차를 옮긴 뒤 세션을 다시 시작하세요",
  "pose_twin_preferred": "출발 위치가 닮은 다른 자리로 보입니다 · 세션을 다시 시작하세요",
  "pose_out_of_set": "출발 위치가 다른 곳으로 보입니다 · 세션을 다시 시작하세요",
  "pose_slam_disagree": "확인한 위치와 SLAM 위치가 맞지 않습니다 · 세션을 다시 시작하세요",
  "pose_revoked": "확인한 위치에서 SLAM 보정이 크게 벗어나 권한을 거뒀습니다",
  "pose_worker_dead": "위치 확인 계산을 다시 띄우지 못했습니다",
  "pose_start_failed": "출발 위치 확인 계산을 마치지 못했습니다 · 세션을 다시 시작하세요",
  "pose_ending:": "출발 위치 확인이 끝나 미션을 멈췄습니다 · 차가 서면 세션이 끝납니다",
  "sensor_silence_stopped": "센서가 멈춰 정지했습니다",
  "Camera did not produce RGB": "카메라 영상이 오지 않았습니다",
  "Perception camera did not produce depth": "깊이 영상이 오지 않았습니다",
  "Nonfinite body state": "차체 상태 값이 비정상입니다",
  "Mission exceeded simulation time budget": "미션이 시뮬레이션 시간 한도를 넘었습니다",
  "mission_cancelled": "미션이 취소됐습니다",
  "Cannot open base scene": "기본 장면을 열지 못했습니다",
  "Invalid pallet spawn after settling": "팔레트 배치가 잘못됐습니다",
  "Truck spawn displaced": "차 시작 자리가 밀렸습니다",
  "This adapter requires 120Hz physics": "물리 주기가 120 Hz 가 아닙니다",
  "Settings must be positive finite values": "설정 값이 잘못됐습니다",
  "Camera render product prim is missing": "카메라 렌더 대상이 없습니다",
  "Perception camera intrinsics": "인식 카메라 내부 값이 맞지 않습니다",
  "base scene built from another forklift URDF": "기본 장면이 다른 차체 모형으로 만들어졌습니다",
  "pocket camera intrinsics differ": "포켓 카메라 내부 값이 다릅니다",
  "live video camera intrinsics differ": "영상 카메라 내부 값이 다릅니다",
  "Perception display clipping range": "인식 카메라 표시 범위가 잘못됐습니다",
  "Perception camera local pose differs": "인식 카메라 장착 자세가 다릅니다",
  "--odometry-wheel-radius-m": "주행기록 바퀴 반지름 설정이 잘못됐습니다",
  "--settings:": "시뮬 설정이 이 팔레트 형상의 질량을 정하지 않았습니다",
  "Pallet body mass": "시뮬 팔레트의 질량이 설정값과 다릅니다",
  "probe arm settings": "조향 탐침 전용 설정이 탐침 밖에서 쓰였거나 잘못됐습니다",
  "scene requirements:": "이 장면에 필요한 실행 설정이 빠졌습니다",
  "recognition label target": "장면에 인식 라벨 대상이 없습니다",
  // the delivery verdict (simulation truth): the mission fails, the session goes on
  "Pallet missed the green destination center": "팔레트가 목적지 중심을 벗어났습니다",
  "Delivered pallet is not grounded": "내려놓은 팔레트가 바닥에 닿지 않았습니다",
  "Fork still inside delivered pallet": "내려놓은 뒤에도 포크가 팔레트 안에 남았습니다",
  "Session pallet displaced": "작업하지 않는 팔레트가 밀렸습니다(장면 손상)",
  "Delivered pallet is tilted": "내려놓은 팔레트가 2° 넘게 기울었습니다",
  // the mission's own work
  "session_anchor_unaligned:": "하역 칸 정합 없이 옆 팔레트에 막혀 하역 직선 전에 멈췄습니다",
  "scene_replan_exhausted:": "멈춘 자리에서 다시 계획하는 횟수를 다 써서 멈췄습니다",
  "scene_replan_failed:": "멈춘 자리에서 다시 계획하지 못해 멈췄습니다",
  "scene_replan_refused:": "다시 계획한 경로가 출발 허가를 받지 못해 멈췄습니다",
  "Tracking timeout": "경로 추종 시간이 지났습니다",
  "Tracking failed": "경로 추종에 실패했습니다",
  "obstacle_": "장애물 때문에 멈췄습니다",
  "perception_capture_failed": "팔레트 인식 촬영에 실패했습니다",
  "observation_discarded": "관찰 결과를 버렸습니다",
  "near_capture_": "근접 촬영에 실패했습니다",
  "pocket_check_refused": "포켓 확인에서 삽입을 거절했습니다",
  "pocket_check_missing_at_insert": "포켓 확인 없이 삽입하지 않았습니다",
  "near_field_": "근접 추적에 실패했습니다",
  // docs/plans/2026-10-28-near-front-range.md R2: the front's range ran out before the roof took the tracking over
  "near_field_handoff_missed": "포크가 포켓에 들어가기 전에 상판 추적으로 넘기지 못해 멈췄습니다",
  "observe:": "관찰 경로를 계획하지 못했습니다",
  // the recognition never confirmed the pallet and no observation point is left -- the last ones may also have failed
  // to plan or timed out (core.py: observe:all_candidates_exhausted:perception_<status>:<reason>:<plan statuses>)
  "observe:all_candidates_exhausted:": "인식이 팔레트를 확정하지 못해 관찰 후보를 다 썼습니다",
  "observe:all_candidates_exhausted:perception_no_pallet": "팔레트를 찾지 못해 관찰 후보를 다 썼습니다",
  // far target binding F1 (--far-capture-expected on): no pattern inside the mission's adoption rectangle at any stand
  "observe:all_candidates_exhausted:perception_no_pallet:no_expected_candidate": "지시한 구역 안에서 팔레트를 찾지 못해 관찰 후보를 다 썼습니다",
  "observe_replan_failed": "관찰 경로를 다시 계획하지 못했습니다",
  // docs/plans/2026-10-26-observe-start-backoff.md: the start backoff ended short of a valid start, or its guard stopped it
  "observe_start_backoff_": "관찰 출발 자리에서 비켜선 뒤에도 다시 출발하지 못했습니다",
  "docking_": "도킹에 실패했습니다",
  "slam_release_": "SLAM 고정을 풀지 못했습니다",
  "async_plan_failed": "비동기 계획에 실패했습니다",
  "async_plan_discarded": "비동기 계획을 버렸습니다",
  "async_near_no_fresh_depth": "근접 계획에 쓸 새 깊이 영상이 없습니다",
  "planning_wait_moving": "계획을 기다리는 동안 차가 움직였습니다",
  "Pallet was not lifted": "팔레트를 들지 못했습니다",
  "Pallet did not settle onto destination floor": "팔레트가 목적지 바닥에 놓이지 않았습니다",
  "Fork did not lower": "포크가 내려가지 않았습니다",
  "SLAM position too old: the lift was held for it": "SLAM 위치가 오래되어 포크를 세워 둔 시간이 한도를 넘었습니다",
  "Lift did not reach its position": "포크가 목표 높이에 닿지 않았습니다",
  "Forks are not out (operator)": "운용자가 포크가 빠지지 않았다고 확인했습니다",
  // raised drop (docs/plans/2026-12-17-raised-drop.md 4): the overhang question answered no, the withdrawn question never asked
  "The pallet is not over its support (operator)": "운용자가 팔레트가 받침 위에 제대로 놓이지 않았다고 확인했습니다",
  "The truck did not stand after the withdraw": "포크를 뺀 뒤 차가 멈춰 서지 않아 확인을 받지 못했습니다",
  "withdraw_not_certified": "포크를 빼도 되는지 확인하지 못했습니다",
  "withdraw_tracking_exceeded": "포크를 빼는 동안 추적 한계를 넘었습니다",
  "pocket_stop": "포켓 안에서 멈췄습니다",
  "transport_recovery_after_docking": "도킹 뒤 운반 복구에 실패했습니다",
  "stall_replan_failed": "막힌 뒤 다시 계획하지 못했습니다",
  "Mission planning failed": "미션을 계획하지 못했습니다",
  "approach:": "접근 경로를 계획하지 못했습니다",
  "insert:": "삽입 경로를 계획하지 못했습니다",
  "extract:": "빼기 경로를 계획하지 못했습니다",
  "transport:": "운반 경로를 계획하지 못했습니다",
  "withdraw:": "철수 경로를 계획하지 못했습니다",
  "return_home:": "복귀 경로를 계획하지 못했습니다",
  "cusp_position_stall": "방향을 바꾸는 자리에서 멈췄습니다",
  "return_cusp_replan_failed:": "복귀 중 방향을 바꾸는 자리에서 경로를 다시 계획하지 못했습니다",
  "not_pickable:": "포크 간격이 이 팔레트의 구멍에 맞지 않아 집지 않았습니다",
  "recognition_error:": "팔레트 인식 처리 중 오류가 났습니다",
  "recognition_timeout": "팔레트 인식 판단이 제때 끝나지 않았습니다",
  // docs/plans/2026-10-28-adoption-zone-check.md
  "adoption_outside_zone": "찾은 팔레트가 지시한 구역 밖에 있어 집지 않았습니다",
  "adoption_zone_undefined": "이 팔레트를 집을 구역을 정할 수 없어 집지 않았습니다",
  // the preparation (the first leg, planned when the mission is submitted)
  "prepare:all_candidates_failed": "첫 구간을 계획하지 못했습니다",
  "prepare:timeout": "첫 구간 계획 시간이 지났습니다",
  "prepare:error": "첫 구간 계획 중 오류가 났습니다",
  "prepare:reference": "목적지 기준 스캔을 만들지 못했습니다",
  "prepare:targets": "계획하는 동안 대상 목록이 바뀌었습니다",
  "prepare:correction": "계획하는 동안 위치 보정이 바뀌었습니다",
  "prepare:stopped": "계획하는 동안 STOP 으로 멈췄습니다",
  "prepare:paused": "계획하는 동안 일시정지됐습니다",
  "prepare:teleop": "계획하는 동안 수동 조종으로 바뀌었습니다",
  // a loaded submit (plan D5 6c): the pallet already on the forks, delivered from where the truck stands
  "prepare:loaded:cargo_changed": "준비하는 동안 실린 팔레트의 상태가 바뀌었습니다",
  "prepare:loaded:transport:no_final_straight": "배달 직선이 남지 않았습니다 — 목적지에서 곧게 더 물러난 뒤 다시 내십시오",
  "prepare:loaded:no_final_straight": "배달 직선이 남지 않았습니다 — 목적지에서 곧게 더 물러난 뒤 다시 내십시오",
  "prepare:loaded:start_wait": "출발 준비(승강·첫 구간·도킹)가 60 초 안에 끝나지 않았습니다",
  "prepare:loaded:": "실린 팔레트의 운반을 계획하지 못했습니다",
  // a known-pallet start (design 2026-11-19-known-pallet-start): the operator's map pose, S10 case A
  "prepare:known:blocked_by_pallet:": "다른 팔레트가 길을 막아 시작하지 못했습니다",
  "prepare:known:approach:": "팔레트 앞까지 가는 길이 없어 시작하지 못했습니다",
  "prepare:known:insert:": "포크를 넣을 자리가 막혀 시작하지 못했습니다",
  "prepare:known:extract:": "팔레트를 들고 빠져나올 자리가 막혀 시작하지 못했습니다",
  "prepare:known:transport:": "내릴 곳까지 가는 길이 없어 시작하지 못했습니다",
  "prepare:known:withdraw:": "내려놓고 빠져나올 자리가 막혀 시작하지 못했습니다",
  "prepare:known:return_home:": "처음 자리로 돌아오는 길이 없어 시작하지 못했습니다",
  "prepare:known:": "입력한 팔레트 위치로 시작하지 못했습니다",
  "s10_lifted": "운반 높이 도달 · 현장 복구 필요",
  // docs/plans/2026-12-17-insert-follow-slam.md: the forks beside the pocket, or SLAM answers that never agree -- before
  // the forks go in the truck only has to back off (the pallet and the drop stay placed), inside a person takes them out
  "insert_side_margin:before": "포크가 포켓과 어긋나 넣기 전에 멈췄습니다 · 물러난 뒤 [시작]을 다시 누르면 됩니다",
  "insert_side_margin:inside": "포크가 포켓 여유를 벗어나 멈췄습니다 · 사람이 포크를 빼 주세요",
  "insert_slam_jump:before": "위치가 크게 튀어 포크를 넣기 전에 멈췄습니다 · 물러난 뒤 [시작]을 다시 누르면 됩니다",
  "insert_slam_jump:inside": "포켓 안에서 위치가 크게 튀어 멈췄습니다 · 사람이 포크를 빼 주세요",
  "insert_end:": "삽입 끝 확인(정지·자세·포켓 깊이)에 실패해 들지 않았습니다 · 현장 복구 필요",
  "prepare:": "첫 구간을 준비하지 못했습니다",
  // lift-height surfaces (docs/plans/2026-12-03-lift-height-surfaces.md): refused before the start, or held raised
  "surface_too_high": "집는 면이나 놓는 면이 승강 상한보다 높아 시작하지 않았습니다",
  "surface_invalid": "집는 면이나 놓는 면의 높이가 올바르지 않아 시작하지 않았습니다",
  "lift_target_exceeds_stroke": "운반 높이가 승강 행정을 넘어 시작하지 않았습니다",
  "surface_unsupported:sag_calibration": "승강 처짐 보정이 이 차체 모델과 맞지 않아 시작하지 않았습니다",
  "surface_unsupported:": "이 실행 경로에서는 높은 면 작업을 아직 하지 않습니다",
  "surface:sag_calibration": "승강 처짐 보정이 이 차체 구성과 맞지 않아 시작하지 않았습니다",
  "surface:": "팔레트가 놓인 받침 면을 확인하지 못해 멈췄습니다",
  "support_sweep_close": "승강하는 포크 날이 받침에 너무 가까워져 멈췄습니다",
  "recovery_required:": "높은 면 작업이 승강 높이를 유지한 채 멈췄습니다 — 수동 복구가 필요합니다",
  // A2b-2: the test-only --raised-inject end of a batch run (the operating launchers refuse the argument)
  "raised_inject:": "시험용 실패 주입으로 멈췄습니다 (운영 실행에는 없는 시험 인자입니다)",
  // the recovery of a mission that ended with the forks in a pocket
  "recovery:clear_out:budget": "물러나기 거리(1.0 m)를 다 썼습니다 — 수동 복구가 필요합니다",
  "recovery:clear_out:no_start_within_budget": "1.0 m 안에 다음 출발 자리가 없습니다 — 수동 복구가 필요합니다",
  "recovery:clear_out:hold_released": "물러나는 중 위치 고정이 풀렸습니다 — 수동 복구가 필요합니다",
  "recovery:trace_invalid": "포켓 관계의 증거가 끊겼습니다 — 수동 복구가 필요합니다",
  "recovery:no_pose": "자세를 알 수 없습니다 — 수동 복구가 필요합니다",
  "recovery:no_tracker_config": "추종기 설정이 없습니다 — 수동 복구가 필요합니다",
  "recovery:blocked": "복구 동작이 막혔습니다 — 수동 복구가 필요합니다",
  "recovery:": "스스로 복구하지 못했습니다 — 수동 복구가 필요합니다",
  // the ends that are not failures of the work
  "operator": "운용자가 취소했습니다",
  "session_end": "세션이 끝나 미션도 끝났습니다",
};

const CANDIDATE = { invalid_start: "출발 자세가 막힘", invalid_goal: "도착 자세가 막힘", no_path: "경로 없음",
                    timeout: "시간 초과", expansion_limit: "탐색 한도" };

const HEADS = Object.keys(REASONS).sort((a, b) => b.length - a.length);

export function reasonText(code) {
  if (!code) return { text: "", code: code ?? null };
  const all = "prepare:all_candidates_failed:";
  if (code.startsWith(all)) {
    const counts = new Map();
    const statuses = code.slice(all.length).split(";").filter(Boolean);
    for (const s of statuses) counts.set(s, (counts.get(s) ?? 0) + 1);
    const parts = [...counts].map(([s, n]) => `${CANDIDATE[s] ?? s} ${n}`).join(" · ");
    return { text: `${REASONS["prepare:all_candidates_failed"]} — ${parts} (${statuses.length} 후보)`, code };
  }
  const by = "prepare:known:blocked_by_pallet:";
  if (code.startsWith(by)) return { text: `${REASONS[by]} — ${code.slice(by.length).split(":")[0].split(",").join(", ")}`, code };
  // a leg's failure mid-mission names them too (core.named_failure)
  const leg = /(?:obstacle_live_plan_failed in (\w+)|slam_release_replan_failed|grid_wait_timeout:stop_replan): blocked_by_pallet:([^:]+):/.exec(code);
  if (leg) return { text: `다른 팔레트가 ${{ transport: "운반 ", return_home: "귀환 " }[leg[1]] ?? ""}길을 막았습니다 — ${leg[2].split(",").join(", ")}`, code };
  const head = HEADS.find((h) => code.startsWith(h));
  return { text: head ? REASONS[head] : code, code };
}

// The table entry a reason code falls under (results summary plan D2: codes of one meaning are counted together);
// a code with no entry is its own head.
export function reasonHead(code) {
  const head = HEADS.find((h) => code.startsWith(h));
  return head ? { head, text: REASONS[head] } : { head: code, text: code };
}

// The results book of this session (contract 5.2): the seq counts within a session_epoch only. Every message carries
// the vehicle's whole kept list (its newest 100) and how many are older; the page shows that list as it is -- a long
// session does not grow it (Codex D13 impl round 2) -- and never goes back to an older message arriving late.
export class ResultsBook {
  constructor() { this.epoch = null; this.list = []; this.older = 0; this.recordErrorsOlder = 0; this.seq = 0; this.version = 0; }

  welcome(epoch) {
    if (epoch !== this.epoch) {
      this.epoch = epoch; this.list = []; this.older = 0; this.recordErrorsOlder = 0; this.seq = 0; this.version += 1;
    }
  }

  update(msg) {
    const seq = msg.missions_seq ?? 0;
    if (seq < this.seq) return;
    this.seq = seq;
    this.list = [...(msg.results ?? [])].sort((a, b) => b.seq - a.seq);
    this.older = msg.older ?? 0;
    this.recordErrorsOlder = msg.record_errors_older ?? 0; // U29: record errors of results out of the list
    this.version += 1; // the page redraws the list when this changes
  }

  rows() { return this.list; }
}

const PERMIT = { "recovery:steering": "조향이 곧게 돌아오기를 기다리는 중", ok: "허용", occupied: "앞이나 뒤가 막힘" };

// The manual recovery's guidance (D13 item 4): from the state's recovery and its policy and permit only.
export function recoveryGuide(st) {
  const rec = st?.recovery;
  if (!rec) return null;
  const dirs = st.lift_dirs ?? [];
  let next;
  if (st.drive_mode === "reverse_straight") next = "곧게 후진하세요(0.10 m/s 이하, 조향 0)";
  else if (dirs.includes(-1)) next = "포크를 내리세요(내리기만 허용)";
  else if (st.teleop_forbidden_reason) next = `막힘: ${st.teleop_forbidden_reason}`;
  else next = "다음 동작을 기다리는 중";
  const notes = [];
  notes.push(`단계 ${rec.stage === "manual_clear" ? "빠져나옴 확인 중" : "포크가 포켓 안"}`);
  notes.push(`접지 ${rec.grounded ? "됨" : "안 됨"} · 증거 ${rec.evidence ? "있음" : "없음"} · 정렬 ${rec.aligned ? "맞음" : "어긋남"}`);
  if (Number.isFinite(st.lift_m)) notes.push(`승강 ${Math.round(st.lift_m * 1000)} mm`);
  if (st.stand_waiver === "lower_only") notes.push("서 있음 확인 없이 들어갈 수 있습니다(내리기만)");
  const reason = st.permit?.reason;
  const permit = reason ? `현재 구동 허가: ${PERMIT[reason] ?? reason}` : null;
  return { stage: rec.stage, next, notes, permit };
}

// the arbiter's ACTIVE (src/forklift_core/mission/commands.py)
export const ACTIVE = ["accepted", "preparing", "running", "paused", "resuming", "held", "cancelling", "recovering"];

// The session buttons (D13 item 5), enabled in the arbiter's order; the stand waiver does not apply to them.
export function sessionButtons(st, { hasLease, caps }) {
  let why = "";
  if (!hasLease) why = "조종 권한이 필요합니다";
  else if (st?.feedback_ok === false) why = "차량 피드백이 없습니다";
  else if (st?.stopped_confirmed === false) why = "정지 확인을 기다리는 중";
  else if (st?.mission && ACTIVE.includes(st.mission.status)) why = "진행 중인 미션이 있습니다";
  const enabled = why === "";
  return { end: { shown: true, enabled, why }, reset: { shown: caps?.sim_reset === true, enabled, why } };
}

// The two-step confirm (D13 item 5): a second click from 0.5 s to 5 s after the first sends; it belongs to the
// request kind, session epoch, lease and control generation it was armed under.
export class ConfirmGate {
  constructor(minMs = 500, maxMs = 5000) { this.minMs = minMs; this.maxMs = maxMs; this.armed = null; }

  click(key, nowMs) {
    const a = this.armed;
    if (a && sameKey(a.key, key) && nowMs - a.at <= this.maxMs) {
      if (nowMs - a.at < this.minMs) return "too_soon";
      this.armed = null;
      return "send";
    }
    this.armed = { key: { ...key }, at: nowMs };
    return "armed";
  }

  pending(key, nowMs) {
    const a = this.armed;
    return Boolean(a && sameKey(a.key, key) && nowMs - a.at <= this.maxMs);
  }

  cancel() { this.armed = null; }
}

function sameKey(a, b) {
  // B-P2c: a start candidate's pick is the same only for the same candidate of the same set (absent elsewhere)
  // F1: a placement only for the same placed pose, a confirmation only for the same preview
  const samePose = (p, q) => (p === undefined && q === undefined)
    || (Array.isArray(p) && Array.isArray(q) && p.length === q.length && p.every((v, k) => v === q[k]));
  return a.kind === b.kind && a.epoch === b.epoch && a.leaseId === b.leaseId && a.controlGen === b.controlGen
    && a.generation === b.generation && a.candidate === b.candidate && samePose(a.pose, b.pose)
    && a.preview_id === b.preview_id;
}

// The back-off advice (contract 5.2): a guide from the pose at the failure, not a permit.
export function adviceText(advice) {
  if (!advice) return null;
  if (advice.skipped === "deadline") return "물러날 거리를 계산할 시간이 모자랐습니다";
  if (advice.backoff_m === null || advice.backoff_m === undefined) {
    if (Number.isFinite(advice.blocked_at_m)) return `곧게 물러나는 길이 ${advice.blocked_at_m.toFixed(2)} m 에서 막힙니다`;
    return `곧게 ${(advice.within_m ?? 1.0).toFixed(1)} m 안에는 다음 출발 자리가 없습니다`;
  }
  return `곧게 ${advice.backoff_m.toFixed(2)}–${advice.backoff_max_m.toFixed(2)} m 물러난 뒤 다시 지시하세요(실패 때 자세 기준, 허가 아님)`;
}

const DESTINATIONS = { "D-0": "원래 자리(D-0)", "D-1": "목적지(D-1)" };

export function destinationLabel(id) {
  return DESTINATIONS[id] ?? id;
}

// The supervisor's standby (contract 6, /api/v1/session): what the session is doing while no runner serves the port.
// A start check that failed before the runner's server opened is a "세션 시작 실패" (SLAM localization plan L4).
const STANDBY_END = { map_mismatch: "지도가 맞지 않음", failing: "같은 원인으로 거듭 실패", epoch_limit: "실행 횟수 한도",
                      ended: "끝냄", terminated: "작업이 끝남" };

export function standbyText(s) {
  if (!s || s.standby !== true) return null;
  const last = s.last_exit;
  const parts = [];
  if (last && last.exit_code !== 0 && last.exit_code !== 3) {
    const why = reasonText(last.reason ?? `exit ${last.exit_code}`);
    const shown = why.code && why.text !== why.code ? `${why.text} (${why.code})` : why.text;
    parts.push(`${last.stage === "run" ? "세션이 끊겼습니다" : "세션 시작 실패"}: ${shown}`);
  }
  if (s.phase === "starting") parts.push(`세션을 시작하는 중 (${s.epoch}번째)`);
  else if (s.phase === "cleanup") parts.push("정리 중");
  else if (s.phase === "backoff" && s.retry) parts.push(`${s.next_epoch}번째 세션을 곧 시작합니다`);
  else if (s.phase === "stopped") parts.push(`세션이 멈췄습니다(${STANDBY_END[s.end] ?? s.end})`);
  return parts.length ? parts.join(" · ") : null;
}

// The state's optional slam field (contract 6): a session localizing on a survey map, or one mapping online that
// the launcher named (live-default plan 5d: its choice, "mapping (fallback: ...)" when no accepted survey map was
// there); absent is online mapping or not known. map_loaded is the session's start check, not the localization's
// health now.
export function slamLabel(st) {
  if (!st) return { text: "—", title: "" };
  const slam = st.slam;
  if (!slam && st.slam_pose) {
    // teleop console (f): the teleop bridge sends its SLAM pose's status, not the Isaac console's slam
    const row = slamPoseRow(st.slam_pose);
    return { text: `SLAM 위치 ${row[1]}`, title: `slam_pose ${st.slam_pose.state ?? ""} ${st.slam_pose.why ?? ""}`.trim() };
  }
  if (!slam) return { text: "온라인 작성 또는 모름", title: "상태에 slam 필드가 없음" };
  if (slam.mode === "mapping") {
    const choice = String(slam.choice ?? "");
    return { text: choice.startsWith("mapping (fallback:") ? "지도 작성 · 조사 지도 없음" : "지도 작성", title: choice };
  }
  const id = String(slam.map_id ?? "");
  // lead 2026-10-31 (a): the launcher's reason for keeping the known start on a survey map rides in its choice
  const choice = String(slam.choice ?? "");
  return { text: `지도 ${slam.mode === "localization" ? "위치추정" : slam.mode} · ${id.slice(0, 8)}` +
                 (choice.includes("; start known:") ? " · 알려진 시작" : ""),
           title: `지도 ${id}${slam.map_loaded ? " · 세션 시작 검사 통과" : ""}${choice ? ` · ${choice}` : ""}` };
}

// The session note on screen: the standby's answer (where the session is now) over this page's own waiting note
// (a reset asked for and then a failed start: Codex standby review P2-1).
export function noteText(m) {
  return m.standbyNote ?? m.sessionNote ?? "";
}
