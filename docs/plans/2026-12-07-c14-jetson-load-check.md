# C14 `jetson_load` 판정 도구 (2026-12-07)

총괄 2026-12-07: 하드웨어 날 실행 직후 숫자가 나오도록 그 전에 머지한다. s10 순서표 31 행이 요구하는 것을 **한 실행의 `run.jsonl`** 에서 뽑아 판정하고, `config/real/s10_preconditions.yaml` 의 `jetson_load` 에 넣을 binds 를 제안한다. 승인(파일 기입)은 총괄·사용자 몫이고 도구는 쓰지 않는다.

## 1. 어느 실행인가

- 31 행 그대로 **7r 재생 HIL**: 실 관측 기록을 HIL 모델에 재생하며 원천·브리지·실행기를 같은 Jetson 에서 돌린 `tools/real_autonomy.py` 실행. 운영 조립은 C14 가 비어 있으면 거부하고(`real_run.assembly_refusal` → `real_preconditions`), 출력 잠금 공회전은 정상 DRIVE 를 내지 않으므로, 첫 승인에 쓸 수 있는 경로는 이것뿐이다(Codex 계획 r1 P1).
- 도구는 실행 종류를 head 로 가른다: `synthetic` 거짓 → `operating`, 참이고 `hashes.replay_record` 가 있으면 `replay_hil`, 그 밖 → `hil`. 판정 규칙은 같고, 종류는 결과와 제안에 적는다. 운영 실행의 재확인은 승인 뒤 같은 도구로 따로 적는다.
- 원천·브리지·실행기가 한 호스트였는지는 기록에 없다. 운영자 확인으로 남긴다.

## 2. 기록에서 읽는 것

- 기록 완결: 기록의 **마지막 행**이 `end` 이고 `record_incomplete` 값이 null. 판정하는 행과 보고하는 sha256 은 한 번 읽은 같은 바이트에서 낸다.
- 증거가 아닌 기록: head 의 `not_for_judgement`·`synthetic_inputs`(합성 기록이나 `config/real` 밖 설정을 읽은 리허설), `layer_timing` 우회(층 마감을 보지 않은 실행: `end.results[].bypassed` 와, 미션 사이 우회까지 담는 세션 이력 `end.bypass_events` 의 `bypass_on` — 이 PR 이 end 행에 더한다). 읽지 못한 행(쓰다 잘린 마지막 행 포함)이 있어도 판정 불가.
- 끝: `end.reason` 이 `deadline`·`signal`·`replay_eof`·`mission_done` 중 하나이고 `closing == "confirmed"`, `end_fields_error`·`device_lost` 없음.
- 틱: `tick` 행 `ns`(틱 시작)와 `due_ns`(그 틱이 돈 예정 경계, `real_run` 의 `first + k × 20 ms`; 이 PR 이 틱 행에 더한다). `branch == "closing"` 은 닫기의 별도 스케줄이라 뺀다. 이웃 틱의 `due_ns` 가 한 주기보다 더 뛰면 그 사이 경계를 건너뛴 것이다(러너는 틱이 다음 경계를 지나 끝나면 놓친 경계를 건너뛴다). 마지막 틱 뒤의 건너뜀은 end 행의 `end_due_ns`(실행이 끝날 때 다음 틱이 돌 경계)로 센다. 추정하지 않는다: `due_ns` 없는 기록은 건너뜀을 말할 수 없다. 늦음(`ns − due_ns`)·간격·`elapsed_s` 분포는 보고만.
- STATE: `state` 행 `rx_ns`. 틱 안에서 읽은 STATE 는 틱 행보다 먼저 기록되지만 틱 시작 뒤에 받은 것이라, 각 틱의 나이는 **틱 시작 이전에 받은** 가장 새 STATE 로 잰다. 받은 STATE 사이의 간격도 잰다. `cause` 의 `measurement_stale`, `end.reason == "link_lost"` 도 본다. 상한은 head 의 `state_max_age_s`(0.05).
- 관문: `gate` 행(`real_loop.py:6085`). 정상 DRIVE 후보 = `kind == "DRIVE"`, `continuing` 거짓, `ns0` 있음, 같은 16 비트 `seq` 로 **가장 최근에** 쌓인 `frame_queued` 가 `purpose == "drive"`(0 속도·승강 DRIVE 포함). 한 틱의 `gate` 행은 그 틱의 `tick` 행보다 먼저 기록되므로, 후보는 다음 `tick` 행에 속한다. 25 ms 는 `tick_slow` 의 `ns0 − 틱 시작 > SLOW_TICK_S − EVIDENCE_READ_MAX_S`. 시간 거부는 관문의 `tick_slow`·`write_late`·`measurement_stale`·`evidence_slow`, 송신 쪽 `tick.reason` 의 `tick_slow` 모두 센다.
- 층: 첫 정상 DRIVE 후보가 속한 틱 시작 전(기동 중, 층 배치에 필요한 주행 이력이 쌓이는 동안)의 일시 `layer_overdue` 는 따로 세어 보고만 하고 판정하지 않는다. 래치(`layer_latency_exceeded`)·작업자 사망은 시각과 무관하게 센다(계획 스냅숏과 감시는 무장 전에도 돈다). 사용별 "마지막 빔 → 첫 사용" 지연, 감시가 보기 전에 풀린 일시 초과, 승격과 계획용 스냅숏의 동시 실행은 **기록되지 않는다**. 기록된 마감 사건(`cause`·`gate` 판정·`frame_queued.why` 의 `layer_overdue`·`layer_latency_exceeded`·`layer_worker_dead`, 틱의 `overdue_since`)만 센다 — 총괄 결정(2026-12-07, `2026-12-07-scan-standard-mode-c14-key.md` §3) 그대로, 출력은 "기록된 마감 사건 0" 과 "무반사 정책 켜짐" 으로만 말한다.
- binds:
  - `stop_files`: head `hashes` 의 다섯 파일(= `STOP_FILES`).
  - `kernels`: head `kernels.mode` 가 `numba` 여야 한다(총괄 2026-12-07: Jetson venv 에 numba 0.68.1 설치, `real_run` 은 `kernels.prefer_fast` 로 그것을 고른다). 다른 커널로 돈 실행은 다른 부하를 잰 것이라 판정 불가.
  - `no_return_policy_sha256`: head `no_return`(`policy_head(run_no_return_policy(...))`) 을 `real_preconditions.no_return_policy_sha256` 과 같은 규칙으로 해시.
  - `scan_image_tag`·`scan_mode`: 함께 받은 `lidar.yaml`(sha256 이 head `hashes.lidar` 와 같아야 함)의 `scan_image[arch]`·`scan_mode`. arch 는 `--arch`(기본 `arm64`).
  - `scan_image`·`scan_ranges`: **실제로 돈 프레임에서**. 운영·재생 스캔 원천이 층이 받은 프레임마다 `taken_source:<image_id>|<ans_type>|<ranges>` 를 세고(`lidar_cfg.taken_source_key`; 런타임 변경은 이것과 틱 행의 `due_ns` 뿐), 그 카운터가 `end.scan_counts` 에 남는다. 종류가 정확히 하나이고, ans_type 이 `scan_mode` 의 것, ranges 가 그 모드의 기대값(`NR1_ANS` 면 nr1, 아니면 nan0 — `real_preconditions.expected_ranges`), image_id 가 `timing.applies_to.image_id` 일 때만 값을 낸다(Codex 계획 r1 P2-4: 설치 횟수와 경고 부재만으로는 증명이 안 됨).

## 3. 판정

`tools/jetson_load_check.py <실행 폴더 또는 run.jsonl> --lidar <lidar.yaml> [--arch arm64] [--json <out>]`. 종료 0 통과 · 1 불통과 · 2 판정 불가.

- 판정 불가(2): 기록 미완결(마지막 행이 end 가 아님 포함), head 없음, `lidar.yaml` sha 불일치, 리허설 표지, `layer_timing` 우회. 이것이 없고 한계를 어겼으면 binds·`due_ns` 유무와 무관하게 불통과(1). 한계 안이면 건너뜀을 셀 수 있고(`due_ns`) binds 일곱이 모두 정해져야 통과, 아니면 2.
- 불통과(1): 정상 끝이 아님(§2 끝); 건너뛴 경계 ≥ 1; STATE 나이 > 상한인 틱 ≥ 1, STATE 사이 간격 > 상한 ≥ 1, `measurement_stale` ≥ 1, 링크 상실; 정상 DRIVE 후보 < 500(잠정), 후보의 `ns0 − 틱 시작` > 25 ms ≥ 1, 시간 거부 ≥ 1; 기록된 층 마감 사건 ≥ 1, 층이 받은 프레임 0 또는 설치 0, head 무반사 정책 꺼짐.
- 출력 `proposed_entry` 는 도구의 요약(`result`, `kind`, 기록 경로와 sha256, 날짜, binds)이다. YAML 의 실제 항목은 `status: pass` 와 저장소 안의 `evidence` 경로를 받으므로, 총괄·사용자가 옮겨 적는다.

## 4. 하지 않는 것

- `real_loop`·층 코드는 바꾸지 않는다. `real_run` 은 틱 행에 `due_ns`, 끝에 `end_due_ns` 를 남기고, `real_autonomy` 의 end 행이 `end_due_ns`·`bypass_events` 를 싣는다. 사용별 층 지연 기록은 하드웨어 날 기록에서 마감 위반이 보이면 따로 배정(총괄 결정 그대로).
- `s10_preconditions.yaml` 을 쓰지 않는다.

## 5. 시험(먼저)

- `tests/unit/tools/test_jetson_load_check.py`: 합성 `run.jsonl`. 통과 기록과 binds 여섯(정책 해시는 실제 설정으로 `no_return_policy_sha256_of` 와 대조); 위반 하나씩(건너뛴 경계, STATE 나이·간격·`measurement_stale`·`link_lost`, 관문 26 ms·후보 499·네 가지 관문 거부·송신 `tick_slow`, 층 사건 다섯 곳·설치 0·받은 프레임 0·정책 꺼짐); 틱 안에서 받은 STATE 가 음수 나이를 만들지 않음; 닫기 틱은 건너뛴 경계가 아님; 재사용된 seq 가 hold 면 후보 아님; 프레임이 nan0·다른 ans_type·다른 이미지·두 종류면 판정 불가; 실행 종류 셋; CLI 종료 코드.
- `tests/unit/live/test_real_sources.py`, `test_replay_sources.py`: 층에 넘긴(`delivered`) 프레임만 그 이미지·형식 카운터로 세어짐(합 = `delivered`, 호출당 잘린 프레임은 빠짐).
- `tests/integration/test_real_run_hil_replay.py`: 재생 HIL 기록의 모든 본 틱에 `due_ns`, `end.scan_counts` 의 `taken_source` 합 = `delivered`, 도구가 `replay_hil` 로 읽고 합성 고정물이라 판정 불가.

## 6. 자체 검토

- Codex 계획 r1: P1(첫 승인 경로·실행 종류) → §1. P2-1(예약 경계) → 경계 번호. P2-2(STATE 계산) → 틱 시작 이전 수신·간격·stale·link_lost. P2-3(관문 귀속·seq 재사용·숨은 시간 거부) → §2 관문. P2-4(이미지·형식 증명) → `taken_source` 카운터. P2-5(층 표현) → "기록된" 사건·"정책 켜짐". P3(`record_incomplete` 값, 제안 항목 형식, 한 호스트 근거) → 반영.
- Codex 구현 r2: P2-1(건너뜀 추정) → 러너가 틱 행에 `due_ns`, 도구는 그것만 쓴다. P2-2(리허설 기록) → head 표지면 판정 불가. P2-3(층 마감 우회) → `layer_timing` 우회면 판정 불가. P2-4(비정상 끝) → 정상 끝 네 가지·closing confirmed·`end_fields_error`·`device_lost`. P2-5(카운터 위치) → `delivered` 와 같은 갈래에서 센다. P2-6(기동 사건) → 첫 후보 틱 전 사건은 따로 보고. P2-7(마지막 행·이중 읽기) → 마지막 행이 end, 한 번 읽은 바이트. P3(재생 통합 확인) → `test_real_run_hil_replay.py`.
- Codex 구현 r3(마지막 회차): P2-1(무장 전 래치가 기동 사건으로 빠짐) → 기동 예외는 일시 `layer_overdue` 만. P2-2(미션 사이 `layer_timing` 우회) → end 행 `bypass_events`. P2-3(마지막 틱 뒤 건너뜀) → `end_due_ns`. P2-4(잘린 마지막 행이 예외) → 읽지 못한 행은 판정 불가, 종료 코드 2. P3(카운터는 층에 넘긴 프레임) → §2 표현 그대로. PR 당 1–3회 규칙으로 4회차 검토는 하지 않았다.
