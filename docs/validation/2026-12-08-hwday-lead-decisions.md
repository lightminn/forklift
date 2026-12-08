# 하드웨어 날 거부 항목 네 가지에 대한 총괄 결정 (2026-12-08)

[하드웨어 날 현장 줄](../plans/2026-12-08-real-hwday-operating-lines.md) 5 절에 올렸던 네 가지에 대한 총괄 결정이다. 학교 수준
범위다. 이 문서는 결정과 그 범위만 적는다. 측정 결과는 그날의 C2·C3·C11·C14 근거 문서에 따로 쓴다.

## C2 `s5_safety` — Jetson 강제 재부팅 정지와 주 전원 차단

- 그날 손 절차로 한다. 받침대에 바퀴를 띄우고 최종 이미지로 저속 주행하는 중에 두 가지를 한 번씩 한다.
  1. 주 전원 스위치 차단
  2. 무장 중 Jetson 강제 재부팅(`sudo reboot`)
- 두 경우 모두 바퀴가 멈추는지 영상으로 기록한다. Jetson 쪽은 정상 DISARM 이 아니라 호스트가 갑자기 사라진 경우여야 하므로,
  MCU USB 를 뽑거나 브리지를 SIGKILL 한 뒤 재부팅하고, 주입 직전 `ARMED` STATE 와 같은 `boot_id`·`arm_gen` 에서 `fault_flags` 에 `COMMAND_TIMEOUT` 이 생겼는지로
  확인한다(MCU 재부팅이나 STATE 없음은 판정 보류). 복구 뒤 새 ARM 없이 정지가
  유지되는지와 포크 거동도 남긴다(Codex 결정 PR 1 회차 P2-1).
- 판정은 '바퀴 정지·재무장 안 됨'이다. `fw-open` 받침대 결과로 대신하지 않는다.
- 결정 ID 는 따로 두지 않는다. C2 는 `pass` 만 받는다(`real_preconditions.py` STATUSES·U3e-2). 이 손 절차의 영상과 기록이
  `s5_safety` 근거 문서에 들어간다.

## C3 `fault_detection` — 입력 나이 초과 정지

- 실차에서 일으킬 수단이 없다. 그래서 HIL 근거로 `approved_limited` 를 준다.
- `decision_id: lead-2026-12-08-c3-hil`
- 범위: 입력 나이 초과 정지는 HIL 로 확인한다. 실차 재확인은 도구가 생기면 한다. 엔코더 고장 주입은 그날 실차에서 한다.

## C11 `lift` — 처짐 한도

- 지금 처짐 모델(빈 포크대 3.70 kg, 강성 3838 N/m — `2026-12-03-lift-height-surfaces.md` A2a)로 동봉 팔레트(가벼운 짐)에
  한해 `approved_limited` 로 둔다.
- `sag_limit_decision_id: lead-2026-12-08-c11-sag-light`
- 한도: `sag_limit_cm = (3.70 + pallet_mass_kg) × 9.81 / 3838 × 100`. `pallet_mass_kg` 는 그날 잰 C11 binds 값이다. 0.1 cm
  단위로 올림한다. 예를 들어 1.0 kg 이면 1.3 cm 다. 이 모델은 시뮬 승강 구동의 처짐이고 실차 실측이 아니다. 그래서 가벼운
  짐에 한정한다.
- 더 무거운 짐은 실측한 뒤 다시 정한다.

## C13 `latency_budget`

- 0.10 s(`obstacle_layer.yaml`, provenance `measured: false` 그대로)를 `config_exceptions`
  `{file: budget, key: latency_budget, decision_id: lead-2026-12-08-c13-budget}` 로 승인한다.
- 그날 C14 실행(재생 HIL)에서 층 마감 위반이 0 인지로 확인한다.
- 위반이 나오면 0.15 s 로 올리고, 정지 지연을 다시 계산한 뒤 총괄에 알린다. 예외도 그 값으로 다시 승인받는다.
