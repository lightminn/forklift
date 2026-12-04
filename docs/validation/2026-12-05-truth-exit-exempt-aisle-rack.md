# MODE=truth 의 출구 접두 면제를 aisle_rack 계열 허용 목록으로 (2026-12-05)

총괄 결정 2026-12-05: `deploy/riibotics/riib_scene.sbatch` 의 `EXIT_EXEMPT` 기본값을 MODE=truth 에서도 켜되, 최종 장면 이름(`BASE_NAME`)이 `aisle_rack`·`aisle_rack_level` 일 때만 켠다. 예외 결정이 아니라 장면 허용 목록에 한 줄을 더하는 것이고, 규칙은 `SHORT_CUSP_ARC` 와 같다 — 한 장면은 그 장면의 짝 비교로만 목록에 들어간다. MODE=slam 은 모든 장면에서 그대로 켜고(2026-10-31 배치 규칙 ①), 다른 truth 장면은 그대로 끈다. 러너 기본값(`--exit-prefix-exempt off`)도 그대로다.

## 근거: 같은 스냅숏·장면·seed 의 짝

스냅숏 `la2a_83387ee6`, 장면 `test_runs/riibotics/scenes_la2a_0c7f1e77/`, MODE=truth seed 0, KEEPOUT 0.15, 나머지는 그때의 런처 기본값. ws1 `test_runs/` 아래.

| 장면 | EXIT_EXEMPT | 잡 | 결과 | 폴더 |
|---|---|---|---|---|
| aisle_rack_level | off | 24163 | 실패 — 운반 `Tracking timeout`(출구가 occupied 로 막힘, 높은 작업이라 `recovery_required:` 접두) | `la2a_smoke_83387ee6/aisle_rack_level` |
| aisle_rack_level | on | 24194 | 완주 | `la2a_smoke_83387ee6_exit/aisle_rack_level` |
| aisle_rack(바닥) | off | 24196 | 실패 — 운반 `Tracking timeout` | `la2a_floor_aisle_83387ee6/aisle_rack` |
| aisle_rack(바닥) | on | 24585 | 완주 — 면제가 75.4 s 에 열려 77.8 s 에 `driven` 으로 닫힘(접두 0.35 m), 면제 중 금지 진입 0(`exempt_unpermitted_entries`·`_dir_entries` 0) | `la2a_floor_aisle_83387ee6_exit/aisle_rack` |

- 24585 는 ws1 Isaac 1 회(20 분 17 초, MaxRSS 5.7 GiB, shard:1)다. 러너 인자는 출력 경로를 빼면 24196 과 `--exit-prefix-exempt` 만 다르다(같은 스냅숏·장면 파일·seed·KEEPOUT, 실행 스크립트 `test_runs/la2a_floor_aisle_exit.sh`). 잡 자원 요청만 달랐다: 24196 은 8G·90 분, 24585 는 6G·45 분.
- 근거는 aisle_rack 계열의 off 실패 2 회, on 완주 2 회다. 장면마다 seed 하나다.
- 다른 장면의 truth-on 은 검증하지 않았다(line·random·trailer·conveyor 계열 등). 그 장면들은 자기 짝 비교가 있어야 목록에 들어간다.
- 면제의 안전 판정(정지 부피·주입)은 slam 배치(`docs/validation/2026-10-29-exit-prefix-exempt.md`, `2026-10-31-riib-default-batch2.md`)의 것이고, truth 에서 따로 주입 시험을 하지 않았다.

## 바뀌는 것과 안 바뀌는 것

- 기존 기록의 경계 재생: 바뀌지 않는다. 재생은 런처 기본값이 아니라 `boundary/setup_snapshot.json` 에 저장된 인자를 복원한다(`tools/boundary_replay.py`). runs29·A2a·A2b-2 기록에 새 값이 들어갈 길이 없다(Codex 검토).
- 옛 조건으로 다시 돌릴 때: 이 변경 뒤의 스냅숏에서 A2a truth 스모크(24163·24196 조건)나 이전 truth aisle_rack 배치를 그대로 재현하려면 목록 행·환경에 `EXIT_EXEMPT=off` 를 명시한다(`raised_inject.sbatch` 와 `isaac_bundle` 은 스냅숏의 런처를 그대로 부른다). 비교표에는 양쪽 실행의 실제 `EXIT_EXEMPT` 값(`riib_defaults.txt`)을 적고, 이전 truth aisle_rack 배치(전부 off)와 on 결과를 섞지 않는다.
- `MODE=truth` + `EXTRA_ARGS=--near-tracking` 을 aisle_rack 계열에서 쓰면 이제 런처가 `EXIT_EXEMPT=off` 를 요구한다(러너가 면제와 near-tracking 을 같이 받지 않는다).
- 접두가 없는 장면에서도 면제를 켜면 결과에 `exempt_*` 키가 생긴다. 추적 도구가 이 키의 부재로 truth 를 판별하는 곳은 없다(Codex 검토).

## 검토

- Codex(읽기 전용) 1 차: P1 없음. P2 — truth 전체로 넓히기엔 근거가 얇고 바닥 aisle_rack 의 on 짝이 비었다 → 총괄이 범위를 aisle_rack 계열 허용 목록으로 좁히고 짝 1 회를 추가하기로 결정. P3 두 건(옛 조건 재실행 때 `EXIT_EXEMPT=off` 명시·비교표 실제 값, 시험 단언) → 위 절과 `tests/unit/tools/test_riib_scene_launcher.py` 에 반영.
