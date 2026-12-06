# 판정 실패 조사 지도도 경고와 함께 등록·사용 (2026-12-05)

사용자 결정(2026-12-05, 총괄 전달): 실제 환경은 시뮬보다 오차·노이즈가 크니, 기준 이하라고 거부하지 말고 시나리오를 끝까지 시도한다. 조사 지도에 적용하면, 품질 판정이 떨어져도 지도를 등록하고 운영에서 쓴다. 판정과 사유는 보고서·등록 행·실행 기록·콘솔에 경고로 남긴다.

총괄 확정(2026-12-05): 실차-지도가 12-05 에 보낸 조사 쪽 거부 지점 표를 **그대로 승인**했고, 범위는 넓은 쪽이다.
- 거부는 두 경우에만 남긴다.
  - 지도가 없을 때: `final_build_not_ok`·`no_scans`.
  - 입력·결속이 어긋날 때: 원자료·설정·입력·배치·현장 기록 변경, 해시·`map_id`·S10-A·격자 불일치, `encoder_model`, `mask_inside_zone`.
- C6 의 `lidar`·`chassis`·`vehicle_calibration` 해시 차이는 경고이고, `encoder_model` 은 거부다.
- 하드웨어 날 `lidar.yaml` 확정 전의 첫 조사(L4 `unjudged`)도 경고와 함께 등록된다.
- 파이프라인이 전한 좁은 범위는 Codex 가 `ok=False` 안에 스캔 부재가 섞인 것을 걱정한 것이었다. 이 표에서는 스캔 부재가 거부로 분리되므로 넓은 범위와 충돌하지 않는다(총괄).
- 분담: 원인별 분리는 실차-지도가 맡는다(`real_site`, `slam_bundle_registry`, 조사 빌드, 등록 도구). 파이프라인은 C6(`real_run.prepare_run` 의 `check_site` 호출)과 ④b(`current_site_refusal`)에서 **사유 이름과 경고 형식만 읽는다**. 운반 PR-a 는 이 세 파일을 건드리지 않고, PR-b·c 가 건드리게 되면 착수 전에 알린다(파이프라인, 12-05).

## 0. 지금의 거부 지점

| 위치 | 보는 것 | 지금 |
|---|---|---|
| `real_survey_build.report` | `reasons`(아래 2.1) + 지우기 사유 | `ok = not reasons`. `report_exit` 은 0 등록 가능, 2 입력 변경, 5 보충 가능, 1 그 밖 |
| `deploy/survey/real_survey_build.sh` | `fit` 종료 1(시작 배치·표시 맞춤이 허용차 밖, `problems` 없음) | 빌드 중단(`BUILD_EXIT 1 fit`). 최종 지도가 없다 |
| `real_survey_build.read_fit` | `fit.ok` 거짓 | `fit_not_ok` → 그 패스 거부 |
| `slam_bundle_registry.site_verdicts` | L4·지우기 판정, 세 판정의 `map_id` | `l4_not_passed`·`erase_not_passed`·`check_map_mismatch` |
| `slam_bundle_registry.site_entry` | `ok`, `site_verdicts`, 시작 대 테이프 허용차, 표시 검사 한도 | 하나라도 걸리면 `ValueError` |
| `real_survey_register` 1단계 | `ok`·`encoder_model`·`site_verdicts` | 종료 6 |
| `real_site.resolve_site` | 보고서 `ok` | `report_not_accepted` |
| `real_site.check_site`(C6) | 판정 셋, 시작, 설정 해시 | 모두 `precondition:site_bundle:<what>` 거부 |

## 1. 분류

### 1.1 보고서 사유 (`real_survey_build.report`)

원칙(사용자 결정의 "파일이 깨지거나 서로 맞지 않을 때만 거부"): 경고는 **이 빌드의 입력과 지도에 묶인 판정이 품질 기준을 못 넘었을 때**만이다. 판정이 이 빌드에 묶여 있지 않거나, 블록이 깨졌거나, 판정이 돌지 않았으면 거부한다. 고치는 길은 [다시 만들기](재주행 없음, 약 2 분)다. 총괄이 처음 승인한 표는 판정 없음 네 줄(`l4_inputs_mismatch`·`erase_unbound`·`check_map_mismatch`·`check_layout_mismatch`)을 경고로 두었다. Codex 2 회차 P1-2·P1-3·P2-7 에 따라 이 넷과 `site_check_unbound`·`erase_not_run` 을 거부로 옮겼고, **총괄이 승인했다**(2026-12-05: "파일이 서로 맞지 않을 때"에 해당).

- **거부** `SURVEY_REFUSE`:
  - 지도 없음: `final_build_not_ok`, `no_scans`.
  - 입력 변경: `records_changed`, `settings_changed`, `settings_not_the_copies`, `input_changed`, `site_layout_changed`, `site_record_changed`.
  - `records_settings_mismatch`: 새 이름(Codex 5 회차 P2-1). `check_records` 가 원자료 머리의 설정(`settings_lidar_file`·`settings_chassis_urdf`·`settings_vehicle_calibration`)이 지금 설정과 다르다고 할 때다. 지금은 `records_changed` 에 합쳐져 `rebuild` 안내가 나가지만, 같은 설정으로는 다시 만들어도 풀리지 않는다. 보고서는 이 경우를 따로 적는다.
  - 판정이 이 빌드에 묶여 있지 않음:
    - `l4_inputs_mismatch`, `check_map_mismatch`, `check_layout_mismatch`.
    - L4 결속은 **판정 값과 관계없이** 본다(Codex 3 회차 P1-1). 지금은 `pass` 에만 `_l4_bound`·`_container_bound` 를 적용해(996), 같은 `map_id` 의 다른 레코드·설정에서 나온 `fail`·`unjudged` 가 경고로 새어 나간다.
      - `stage: precheck` 블록(브리지 없음): `_l4_bound`(레코드 해시, 입력, 설정)만 본다.
      - `stage: run` 블록: `_l4_bound` 와 `_container_bound`(그 브리지의 명령·이미지·마운트·레이저)를 함께 본다.
      - 어긋나면 `l4_inputs_mismatch` 다.
      - `stage`·`verdict` 조합도 공용 판정에서 본다(Codex 4 회차 P1). `precheck` 는 `fail`·`unjudged` 만, `run` 은 `pass`·`fail`·`unjudged` 만 된다(`survey_l4` 227). 그 밖의 조합, 없거나 모르는 `stage` 는 `report_unreadable` 거부다. 등록·운영에도 그대로 적용된다.
    - `erase_unbound`: 블록 형식 오류, `evidence.final_map_id` 불일치, `erase_evidence_problem` 의 증거 누락·경로 이탈·파싱 실패·해시 불일치 전부. 지금처럼 한 이름으로 둔다.
    - `site_check_unbound`: 새 이름. 표시 검사의 `problems` 가 있거나 `fit_sha256` 이 이 빌드의 fit 이 아닐 때. 지금은 품질 실패와 같은 `site_check_not_ok` 로 묶인다.
  - 판정이 돌지 않음: `erase_not_run`. 새 이름이다. 단독 `report` 명령은 지우기 검사를 하지 않는다(`erase=None`). 지우기 검사는 마스크·격자·최종 빌드의 결속(`erase_recount_mismatch`)도 확인하므로, 그것 없이 만든 보고서는 등록할 수 없다(Codex 2 회차 P1-3). 단독 `report` 는 진단용이다. L4 블록이 없거나 판정 값이 형식 밖이면 `report_unreadable` 이다.
- **경고** `SURVEY_WARN`, 모두 이 빌드에 묶인 판정이다:
  - `fit_not_ok`
  - `site_check_not_ok`: 이 fit 으로, `problems` 없이 수치만 한도 밖.
  - `l4_not_passed`: `fail` 또는 `unjudged`.
  - `erase_not_passed`: 블록이 묶여 있고 판정이 `fail`.
- **지우기 사유**는 구조로 나눈다.
  - 새 보고서의 `reasons` 는 상위 사유만 담는다.
  - 지우기 사유는 `erase.reasons` 에만 두고, 알려진 일곱(`survey_erase.ERASE_REASONS`)만 `erase_not_passed` 경고의 내용으로 읽는다. 모르는 지우기 사유는 `report_reason_unknown:<r>`.
- **판정 형식 판을 붙인다**(Codex 2 회차 P1-2). 새 보고서에는 `judgement: 2` 를 단다.
  - 이 필드가 없는 옛 보고서는 **옛 규칙 전체**로만 받는다(Codex 3 회차 P1-2): `ok` 가 참이고, 지금의 `site_verdicts` 조건(L4·지우기 명시적 `pass`, 세 블록의 `map_id` 가 이 지도)도 맞아야 한다. 그 조건은 공용 판정 안의 옛 판 분기로 옮긴다.
  - `judgement` 가 있으면 정수 `2` 만 받는다. `null`·문자열·다른 판은 `judgement_unsupported` 거부다.
  - 새 판 전용 필드(`registrable`·`refusals`·`warnings`)가 있는데 `judgement` 가 없으면 `judgement_missing` 거부다.
  - 옛 `erase_unbound`·`site_check_not_ok` 는 형식 오류와 결속 실패를 구별할 수 없기 때문이다(블록이 버려졌음).
  - 옛 보고서는 다시 만들기로 새 판을 만든다. 지금까지 실제 등록된 실차 행은 없다(시험 고정물뿐).
- **블록에서 다시 계산한다**(Codex 2 회차 P2-7). 상위 사유 목록이 비어 있어도 블록이 말하는 것을 따른다.
  - 표시 검사(Codex 3 회차 P2-4):
    - 새 보고서의 `site_check` 블록은 `problems` 를 보존한다. 지금은 바깥 블록에서 사라진다(976).
    - 판 2 에서는 `site_check.fit_sha256` 과 `fit.sha256` 이 둘 다 유효한 64 자 16 진수이고 같아야 하며, `problems` 는 반드시 있는 목록이어야 한다(Codex 4 회차 P2-5: 둘 다 없으면 `None == None`). 아니거나 `problems` 가 비어 있지 않으면 `site_check_unbound` 거부다.
    - LOO·직접·시작 셋 중 하나라도 `ok` 가 아니면 `site_check_not_ok` 경고다. 시작 검사만 실패한 경우도 포함한다. 경고 수치에는 시작 오차(`start_m`·`start_rad`)도 싣는다.
  - 경고: `fit.ok` 거짓 → `fit_not_ok`. `l4.verdict` 가 `pass` 아님(결속 확인 뒤) → `l4_not_passed`. `erase.verdict` 가 `fail` → `erase_not_passed`.
  - 거부: `l4`·`erase`·`site_check` 블록의 `map_id` 가 `report.map_id` 와 다름 → `check_map_mismatch`. `report.map_id` 가 기대 지도와 다름 → `map_id`. `erase.verdict` 가 `not_run`/`unbound` → 해당 거부.
  - 지우기 블록 형식(Codex 5 회차 P2-2): `not_run`·`unbound` 표식이 아니면 공용 판정이 `survey_erase.erase_block_problem` 을 다시 적용한다. 판정 값이 형식 밖이거나 `pass` 에 실패 사유가 붙은 블록 등이 걸리고, 결과는 `erase_unbound` 다. 증거 파일을 다시 읽는 검사(`erase_evidence_problem`)는 빌드 단계에만 있다.
  - 그 결과는 상위 사유와 합친다.
  - L4 결속(레코드·입력·설정·브리지)은 빌드 때만 다시 계산할 수 있다. 등록·운영은 해시로 묶인 보고서의 상위 사유 `l4_inputs_mismatch` 를 따른다. 보고서를 만든 도구의 판정이고, 판정 형식 판으로 그 규칙의 판을 고정한다.
  - 기존 `site_verdicts` 는 호출자(등록부 `site_entry`, 등록 도구, `check_site`)를 옮긴 뒤 **지운다**.
- **모르는 상위 사유는 거부한다**(`report_reason_unknown:<r>`). 새 사유가 생겼을 때 조용히 경고로 새지 않게 하려는 것이다.

- **거부에는 고치는 길을 붙인다**(총괄 12-05). 범위는 공용 판정이 내는 보고서 거부와 등록 도구의 `settings_changed_while_registering` 이다. 보고서 밖의 다른 거부(`no_row`, `mask_inside_zone`, `supplement_end_not_at_start`, 후보 검사의 결속 실패 등)는 지금 메시지 그대로 둔다.
  - `fix` 는 원인별로 정한다(Codex 4 회차 P2-2).

    | `fix` | 사유 | 안내 |
    |---|---|---|
    | `resurvey` | `no_scans` | 주행을 다시 한다 |
    | `restore_settings` | `settings_changed`, `settings_not_the_copies`, `records_settings_mismatch` | 조사 때의 lidar·vehicle 설정으로 되돌린 뒤 [다시 만들기]. 새 설정을 쓰려면 다시 주행 |
    | `restore_record` | `site_record_changed` | 현장 기록(`site_record.yaml`) 원본을 되돌린 뒤 [다시 만들기]. 원본이 없으면 다시 주행. 원자료 머리의 해시와 다르므로 같은 파일로 다시 만들어도 풀리지 않는다(독립 검토 P2-3) |
    | `rebuild` | 그 밖의 입력 변경, 결속, `erase_not_run`, `final_build_not_ok`, 판정 형식(`judgement_*`, `report_unreadable`), 모르는 사유 | [다시 만들기](재주행 없음, 약 2 분) |
    | `reregister` | `settings_changed_while_registering` | 조사 때 설정(보고서의 lidar·chassis 해시, 보정 ID)을 확인·복원한 뒤 등록을 다시. 후보 검사는 조사 때 설정과 비교하므로, 바뀐 설정 그대로는 다시 거부된다 |

  - 거부가 여럿이면 한 줄 안내는 `resurvey` > `restore_settings` > `restore_record` > `rebuild` > `reregister` 순으로 가장 앞선 것을 쓴다. 재주행이 필요한 사유가 `rebuild` 에 가려지지 않게 하려는 것이다.
  - 전달 형식(Codex 4 회차 P2-3):
    - 공용 판정은 `(refusals: list[{"what", "fix"}], warnings: list[dict])` 를 돌려준다.
    - 보고서의 `refusals` 도 같은 목록이다.
    - `report`·`all` 결과 줄은 `refusals`·`fix`(한 줄 안내의 값)·`hint`(사람이 읽는 문장)를 싣는다.
    - 등록 도구는 `Stop` 에 `fix` 를 더해, 종료 6 결과 줄에 `reason`·`fix`·`hint` 를 싣는다.
    - 운영 `resolve_site` 는 `SiteRefused("report_not_accepted:<fix 우선순위로 고른 사유>:fix=<fix>")` 다. `real_run.py` 는 이유 문자열만 넘기므로, 안정된 사유 코드 뒤에 `fix` 를 붙인다.

이 두 목록과 판정 함수는 `forklift_core.live.real_site` 한 곳에 둔다. 조사 빌드·등록 도구·등록부 도구·운영이 같은 정의를 쓴다.

### 1.2 운영 C6 (`check_site`)

- **경고**:
  - `start`: 보고서 시작을 뒷차축으로 옮긴 것과 S10-A 테이프 시작의 차이가 허용차 밖.
  - `lidar`, `chassis`, `vehicle_calibration`: 조사 때와 지금 해시가 다름. 지도는 열리고 오차만 커진다.
  - 1.1 의 경고들: 보고서에서 다시 계산한다.
- **거부 유지**:
  - 조회 키·결속: `s10a_mismatch`, `site_record`, `encoder_model`, `map_id`, `start_pose`(형식), `row_start`(행 ≠ 보고서), `bounds_mismatch`.
  - 보고서 사유에 1.1 의 거부나 모르는 사유가 있을 때.
  - `read_site_map` 의 묶음 파일·격자·`map_id` 불일치(지금 그대로).

### 1.3 등록부 (`site_entry`·`candidate_site_row`)

- 거부(`ValueError`) 유지:
  - 보고서 종류, 현장 기록 해시, 묶음·보고서·S10-A 의 `map_id`, `encoder_model`, 설정 해시 형식, `raw` 목록, 시작 형식.
  - zone 대 현장 기록·S10-A, 고정 물체 해시.
  - 표시 검사의 점 수·한도·관측값이 **없을 때**(형식).
  - `check_site_sources` 전부(원자료·스캔 원천 결속).
- 경고로 바꿈: `ok` 거짓(1.1 의 경고만 있을 때), `site_verdicts` 판정, 시작 대 테이프 허용차 초과(`start`), 표시 검사 관측값의 한도 초과(`site_check_not_ok` 와 같은 내용).

## 2. 설계

### 2.1 공용 판정 (`real_site`)

```python
SURVEY_REFUSE = frozenset({...})            # 1.1
SURVEY_WARN = frozenset({...})              # 1.1
def survey_judgement(report: dict, map_id) -> tuple[list[dict], list[dict]]:
    """(refusals [{what, fix}], warnings [{what, source, ...}]) of a site survey report, from its own blocks;
    refusals empty = registrable."""
```

- `refusals`:
  - 보고서 종류가 아니면 `report_kind`.
  - 사유 목록에서 `SURVEY_REFUSE` 에 든 것.
  - 모르는 사유는 `report_reason_unknown:<r>`.
  - 판정 블록이 사전이 아니거나 사유 목록이 목록이 아니면 `report_unreadable`.
- `warnings`: 사전의 목록이다. 형식은 2.2.
- 보고서의 `ok`·`registrable`·`warnings` 필드는 **믿지 않는다.** 운영과 등록은 해시로 묶인 보고서의 사유 목록과 판정 블록에서 다시 계산한다. 필드는 사람과 콘솔이 보라고 남기는 것이다.
- `slam_bundle_registry.site_verdicts` 는 부르는 곳(등록부 `site_entry`, 등록 도구, `check_site`, 시험의 직접 호출)을 모두 `survey_judgement` 로 옮긴 뒤 지운다.

### 2.2 경고 형식 (파이프라인 C6·④b 가 읽는 것)

경고 하나는 `{"what": <이름>, "source": "survey"|"registry"|"c6", ...수치}` 이다. 수치 단위는 m·rad 이고 필드 이름에 단위를 붙인다.

| `what` | 출처 | 수치 필드 |
|---|---|---|
| `fit_not_ok` | survey | `placement_m`(= hypot(transform x, y)), `placement_rad`(= \|transform yaw\|), `limits {placement_m, placement_rad}` — fit 판정이 실제로 비교하는 값(`survey_site` 96, Codex 1 회차 P3). 한도는 fit 의 `limits.position_m`·`yaw_rad` 를 옮겨 쓴다. LOO·직접 수치는 `site_check_not_ok` 에 둔다 |
| `site_check_not_ok` | survey | `position_max_m`, `yaw_max_rad`, `start_m`, `start_rad`, `limits {position_m, yaw_rad, start_m, start_rad}` |
| `l4_failed` | survey | `reason`(`not_localized`, 원천 fatal …), `stage` |
| `l4_unjudged` | survey | `reason`(`too_few_scene_scans`, `input_left` …), `stage` — L4 가 이 빌드의 입력으로 돌았지만 판정할 만큼 자료가 없음("판정 없음" 경고, 총괄) |
| `erase_not_passed` | survey | `reasons`(지우기 사유 목록), `cells {zone_occupancy_lost, alignment_uncovered, suspects, supplement_cleared_other, mask_residual}`(보고서 블록의 칸·후보 개수, 블록에 없으면 null). 칸 목록 자체는 보고서에 남는다(행이 해시로 묶음) |
| `start` | registry, c6 | `start_m`, `start_rad`, `tol_m`, `tol_rad` |
| `config_changed` | c6 | `which`(`lidar`·`chassis`·`vehicle_calibration`), `survey`·`now`(해시 앞 12 자 또는 보정 ID) |

- 경고는 중복 없이 이 순서로 쌓는다. 운영 기록에 남길 한 줄 요약은 `site_warning:<what>[:<which>]` 이다.
- `fit_not_ok`·`site_check_not_ok` 는 판정이 `false` 이거나 수치가 한도를 넘으면 난다(판정만 믿지 않는다). 판정·수치·한도가 빠지거나 유한한 수가 아니면 `report_unreadable` 거부다(Codex 코드 1 회차 P1-1).
- `l4_not_passed` 는 `l4.verdict` 에 따라 `l4_failed` 나 `l4_unjudged` 로 갈린다. `pass` 가 아닌데 둘 다 아닌 값(형식 오류)은 `report_unreadable` 거부다.

### 2.3 조사 빌드 (`real_survey_build`, 러너)

- `report()`:
  - `ok` 는 지금 그대로(엄격) 둔다.
  - `registrable`(= `survey_judgement` 의 `refusals` 가 빔), `refusals`, `warnings` 를 더한다.
  - `fit` 블록에 2.2 의 한도(`limits`)를 더한다. 수치는 `transform` 에서 계산한다.
  - **세 필드는 마지막 변경 검사 뒤 한 곳에서 계산한다**(Codex 1 회차 P2-5). 바깥 `site_survey_report` 는 안쪽 보고서를 만든 뒤 레코드·`.ok` 교체를 다시 보고 `records_changed` 를 넣는다(764). 그래서 그 뒤에 `finalize_judgement(report)` 를 불러 `ok`·`registrable`·`refusals`·`warnings` 를 함께 정한다. `report` 명령과 `all` 의 결과 줄도 같은 요약 함수를 쓴다(1297·1920).
- `report_exit` 은 공용 분류에서 도출한다(Codex 2 회차 P2-5):
  - 0: `ok`.
  - 2: 거부 사유 중 지도 없음(`final_build_not_ok`·`no_scans`)이 아닌 것이 있을 때. 입력 변경, 결속, `erase_not_run`, 모르는 사유가 해당한다. 원인별 `fix` 를 따른다.
  - 1: 지도 없음이거나 경고만 있을 때. 출력 줄의 `registrable` 이 둘을 가른다.
  - 지도 없음과 다른 거부가 같이 있으면 1 이다(구현 때 정함). 지도가 없으면 블록의 `map_id` 비교가 늘 `check_map_mismatch` 를 따라 내므로, 2 로 보내면 지도 없음이 가려진다. 고치는 길은 결과 줄의 `fix`(우선순위)가 알린다.
  - 5: 경고만 있고(`registrable`) 보충 주행 후보일 때만.
  - `report`·`all` 의 출력 줄에는 늘 `registrable` 이 있다. 보고서를 내지 않고 끝나는 `all` 경로(`build_incomplete`, `supplement_end_not_at_start`, 러너 정지)와 단독 `report` 의 `report_exists` 도 `registrable: false` 를 적는다.
  - **`all` 의 공개 코드**(Codex 3·4 회차 P2-5·P2-4): 보고서를 낸 결과는 위 `report_exit` 다. 보고서를 내지 못하고 멈춘 결과는 지금 코드 그대로 둔다(러너 정지·`mask_inside_zone` 2, 지우기 단계의 `erase_inputs_mismatch`·`erase_recount_mismatch`·IO 3 등). 그 경우 모두 결과 줄에 `registrable: false` 와 멈춘 사유가 있다.
    - 지우기 단계의 결속 실패를 2 로 옮기면 `_read` 가 모든 `OSError` 를 같은 사유로 감싸서, IO 오류와 해시 불일치를 발생 지점에서 나누는 일이 따라온다. 등록 가능 여부는 `registrable` 이 알리므로 이번 범위에서는 코드를 바꾸지 않는다.
- `fit` 종료 1(만들었으나 `ok` 거짓, `problems` 없음):
  - 러너는 **`fit.json` 이 있을 때만** 진행한다(로그에 `fit not ok: warning`). 파일이 없으면 퇴화한 점 배치 등으로 fit 명령이 쓰기 전에 끝난 것이라 `stop 3 fit_error` 다(Codex 1 회차 P2-3: `survey_site` 63 의 예외, 1862).
  - 공용 검사 `usable_fit(fit, start_rear)` 를 만든다. 조건은 다음과 같고, `ok` 는 따지지 않는다.
    - `problems == []`, 유한한 3 원소 `transform`·`origin_rear`.
    - `origin_rear` 가 같은 현장 기록의 테이프 시작에 `transform` 을 적용한 값과 같다(1e-9). mask 는 `transform` 을 쓰고 drive·select 는 `origin_rear` 를 써서, 둘이 어긋나면 같은 fit 해시로 서로 다른 배치가 된다(Codex 2 회차 P2-4).
  - 공용 검사는 세 호출부에서 **`fit.ok is True` 조건 하나만 대신한다**(Codex 3 회차 P2-3). `read_fit` 의 원자료·설정·첫 빌드 결속, `mask_build`(1324)의 첫 빌드 보고서 해시·지도 ID 확인, `select_build`(1492)의 원자료·설정 확인은 그대로 남긴다. `start_rear` 와 현장 기록 해시는 같은 `site_record.yaml` 바이트에서 얻는다(조사 스냅숏, 보충의 `survey_main` 사본). 계산은 fit 을 만들 때와 같은 `survey_site.compose(transform, record.start_rear)` 를 쓴다. select 는 지금의 `take()` 호출을 그대로 써서 `select.inputs` 형식이 바뀌지 않는다. 지금 셋 다 `fit.ok is True` 를 요구해, 러너만 고치면 mask 단계에서 다시 멈춘다. `select` 는 첫 빌드 보고서를 새로 읽지 않으므로 `select.inputs`·`_select_bound` 는 바뀌지 않는다.
  - 그 결과 패스들은 그 변환으로 지도를 만들고, 최종 보고서에 `fit_not_ok` 경고가 남는다.
  - `fit` 종료 2(`problems`)는 지금처럼 멈춘다(결속).
- 보충 빌드의 `supplement_end_not_at_start` 는 그 보충 빌드만 멈춘다(지금 그대로). 앞 빌드는 경고 등록할 수 있다.
- `mask_inside_zone`(종료 4)도 지금 그대로 거부다.
- Slurm 래퍼(`deploy/slurm/real_survey_build.sbatch`)의 머리 주석을 새 종료 코드 뜻(1 = 지도 없음 또는 경고만, 5 = 등록 가능 + 보충 가능)으로 고치고, `SITE_LAYOUT` 누락 때 내는 자체 결과 줄에도 `registrable: false`·`refusals`·`fix`·`hint` 를 싣는다. 현장 작업표(`docs/plans/2026-12-03-real-survey-field-sheet.md`)의 빌드 결과 읽는 법도 같이 고친다(독립 검토 P2-4). 보고서 없는 결과는 지금 싣는 원인(`mark_ids`, `mark_*_no_scan`, `startup_short` 등)을 그대로 둔다(독립 검토 P2-2).

### 2.4 등록부 (`slam_bundle_registry`)

- `site_entry` 가 1.3 대로 바뀐다.
  - 경고를 모아 행의 새 필드 `warnings`(2.2 형식, 출처 `survey`·`registry`)로 싣는다. 깨끗한 행은 `[]` 이다.
  - 행의 `v2`·`site_check_limits` 는 지금처럼 관측값을 싣는다. 한도를 넘어도 쓴다.
- `lookup_site` 와 조회 키는 바뀌지 않는다. 시뮬 등록부(`config/slam_map_bundles.yaml`)는 site 행이 없어 영향이 없다.
- 운영 등록부에 대한 `add-site` 거부(`operating: true`)는 그대로다. 운영 등록부는 등록 도구만 쓴다.

### 2.5 등록 도구 (`real_survey_register`)

- 1단계:
  - 종류가 아니거나 `survey_judgement` 의 `refusals` 가 있으면 종료 6(사유는 그 목록).
  - `encoder_model` 이 실차 키가 아니면 종료 6(지금 그대로).
- 경고는 세 곳에서 생긴다: 1단계(보고서), 후보 행(`candidate_site_row`: 시작 차이 등 `registry` 출처), 후보로 돌린 `prepare_run`(`prep.site.warnings`: C6 출처).
  - 새 등록·복원 등록은 **실제 커밋에 쓴 후보 행과 준비 결과**에서 셋을 모아 커밋 전에 저널과 결과 줄 `warnings` 에 싣는다(Codex 1 회차 P2-6, 2 회차 P2-6). 지금은 `prepare_run` 반환값(470)과 멱등 재실행의 후보 행(415)을 버리므로 그 두 곳에서 경고를 받아 쓰게 바꾼다.
  - 같은 `what`·`which` 는 출처 순서 survey → registry → c6 에서 먼저 온 것 하나만 남긴다(`start` 는 registry 의 것).
  - 등록 때 설정 해시가 다르면 후보 검사(`check_site_sources`, 513)가 지금처럼 거부한다. 그래서 C6 의 `config_changed` 는 등록 시점에는 생기지 않고, 등록 뒤 운영 설정이 바뀐 실행에서만 생긴다.
  - 후보 검사와 `prepare_run` 사이에 설정 파일이 바뀌면, C6 이 그것을 `config_changed` 경고로만 받아 등록될 수 있다(Codex 3 회차 P2-6). 그래서 등록·복원·멱등 재실행은 후보가 확인한 lidar·chassis 해시와 보정 ID 를 `prepare_run` 결과(`prep.hashes`·차량 보정)와 대조한다. 다르면 `settings_changed_while_registering` 으로 거부하고(`fix: reregister`), 등록할 때는 `config_changed` 경고가 생기지 않는다.
  - 멱등 재실행의 결과 줄도 지금 검사로 다시 계산한다. 기존 저널·보고서의 해시는 그대로 둔다.
- 후보 검사(`candidate_site_row`)도 같은 규칙이고, 행에 `warnings` 가 실린다. `warnings` 가 없는 기존 행·저널은 빈 목록으로 읽는다.
- `current_site.json` 포인터 형식은 바꾸지 않는다.
- **경고를 읽는 곳은 둘이고 값이 다를 수 있다**(독립 검토 P2-9). 등록 화면은 등록 결과 줄·저널·행의 `warnings`(등록 시점 값)를 읽는다. 운영 화면·기록은 그 실행의 `SiteBundle.warnings`(보고서와 지금 설정에서 다시 계산한 값)를 읽는다. 등록 뒤 LiDAR 설정을 바꾸면 `config_changed` 는 운영 쪽에만 붙는다.
- `registrable: true` 는 "등록을 시도할 수 있다"는 뜻이다. 등록 완료는 등록 도구의 `committed` 결과다(팔레트·하역 슬롯, 후보 `prepare_run` 의 `check_plan` 은 그 뒤에 따로 본다, 독립 검토 P2-5).

### 2.6 운영 (`real_site`)

- `resolve_site`:
  - 보고서가 종류가 아니거나 `survey_judgement` 의 `refusals` 가 있으면 `report_not_accepted:<사유>:fix=<fix>` 다. 사유는 `fix` 우선순위로 고른 하나이고, `fix` 는 그 사유의 것이다(1.1).
  - 그 밖에는 통과하고, 경고를 `SiteBundle.warnings` 에 담는다.
  - `SiteBundle` 은 frozen dataclass 다. 경고는 새 필드 `warnings: list` 에 담는다. 리스트 자체는 바뀔 수 있어 `check_site` 가 C6 경고를 덧붙인다. 그래서 `real_run.prepare_run` 의 호출(파이프라인 파일)은 바뀌지 않는다.
- `check_site`:
  - 돌려주는 값은 지금처럼 **거부 목록**이다(호출자 불변).
  - 1.2 의 경고는 `site.warnings` 에 덧붙인다(같은 `what`·`which` 는 한 번만, 두 번 불러도 같은 결과).
  - 판정 셋은 `survey_judgement` 로 계산한다.
- 기록·화면은 파이프라인 몫이고 이미 PR-a(`91b0d36b`, `feat/real-transport-pra`, 미머지)에 들어 있다(파이프라인 12-05):
  - `real_run.header_row` 가 head 행에 `"site_warnings": [dict(w) for w in prep.site.warnings]` 를 남긴다.
  - `real_autonomy` CLI(운영·HIL)가 head 행 직후 경고 하나에 한 줄씩 표준 오류에 `site_warning:<what>[:<which>]` 를 쓴다.
  - 둘 다 `getattr(prep.site, "warnings", None)` 로 읽어, PR-a 가 먼저 들어와도 깨지지 않는다.
  - **머지 순서**(Codex 2 회차 P1-1): 이 PR 만 먼저 들어가면 운영이 경고 지도를 받으면서 기록하지 않는다. 그래서 **이 PR 은 PR-a 가 main 에 들어간 뒤에 머지한다.** PR-a 가 먼저 머지되지 않으면 기다린다. 머지 전에 main 을 병합하고, 두 변경이 합쳐진 상태에서 시험한다. C6 경고 없이 조사 경고 하나만 있는 실행의 head 행 `site_warnings` 와 표준 오류 줄을 확인한다.
  - 그래서 이 PR 은 경고를 `SiteBundle` 에 담기만 하고, `real_site` 안에서 표준 오류에 쓰지 않는다(파이프라인 요청). 콘솔·`SLAM_CHOICE` 표시는 PR-c/④b 가 같은 필드를 읽어 붙인다.
- `which` 는 문자열 하나이고 한 줄 요약에 들어가는 것만 담는다(수치는 넣지 않음, 파이프라인 요청).

## 3. 시험 (먼저 쓴다)

- `real_site.survey_judgement`:
  - 사유마다 거부·경고 분류를 확인한다.
  - 모르는 사유는 거부, 지우기 사유는 경고 내용이다. 묶이지 않은 지우기 블록의 사유는 읽지 않는다.
  - L4 `fail`/`unjudged`/형식 오류를 확인한다.
  - 보고서의 `ok`·`registrable` 필드를 바꿔도 결과가 같다(믿지 않음).
- 조사 빌드:
  - `report` 의 `registrable`·`refusals`·`warnings`·`fit` 한도, 상위 `reasons` 에 지우기 사유가 없는지 확인한다.
  - 레코드 교체 시험(1154)에서 `records_changed` 와 `registrable: false` 가 같이 나오는지 확인한다.
  - `report_exit` 코드와 `report`·`all` 두 결과 줄의 `registrable` 을 확인한다.
  - 표시 검사 `fit_sha256` 불일치·`problems` 가 `site_check_unbound` 거부이고, 시작 검사만 실패한 표시 검사는 `site_check_not_ok` 경고인지 확인한다.
  - L4: 정상 사전검사 `unjudged`(컨테이너 없음)는 경고, 같은 지도에서 다른 레코드로 만든 `unjudged`·`fail` 은 `l4_inputs_mismatch` 거부인지 짝으로 확인한다.
  - 보고서 없는 `all` 결과(지우기 단계 정지 포함)와 `report_exists` 에 `registrable: false` 가 있는지 확인한다. `fix` 매핑과 우선순위(`no_scans` 와 결속 사유가 같이 있으면 `resurvey`)를 확인한다.
  - L4 `precheck`/`pass` 조합은 거부, 정상 `precheck`/`unjudged` 는 경고인지 짝으로 확인한다. 판 2 에서 두 fit 해시가 모두 없거나 `problems` 가 빠진 보고서는 `site_check_unbound` 다.
  - 등록 종료 6 과 운영 `report_not_accepted:<r>:fix=<f>` 에 `fix` 가 실려 나오는지 확인한다.
  - `usable_fit`: `ok` 거짓·`problems` 없는 fit 은 받고, `problems`·비유한 변환·다른 원자료는 거부한다. `read_fit`·`mask_build`·`select_build` 셋이 같은 결과를 내는지 본다.
  - 러너: 기존 방식대로 러너 원문에서 fit 단계 구간을 잘라 대역 `TOOL` 로 bash 에서 돌린다. 종료 1 + `fit.json` 있음 → 진행, 종료 1 + 파일 없음 → `stop 3 fit_error`, 종료 2 → `fit_refused` 를 확인한다.
- 등록부: `site_entry` 가 판정 실패·시작 허용차 초과·표시 한도 초과 보고서로 `warnings` 가 실린 행을 만든다. 결속 실패(zone, 고정 물체, `map_id`, 현장 기록, `raw`)는 여전히 `ValueError` 다.
- 등록 도구: 1단계에서 경고 보고서가 진행해 저널·결과 줄에 경고가 남는다. 거부 사유 보고서는 종료 6 이다. 실 등록 시험(후보 → 저널 → 포인터)이 경고 보고서로 끝까지 간다.
- 공용 판정: `judgement` 판이 없는 옛 보고서는 옛 규칙 전체(`ok`, L4·지우기 명시적 `pass`, 세 블록의 `map_id` 가 이 지도)일 때만 받는다. 상위 사유가 비었지만 블록이 실패·불일치를 말하는 보고서는 경고 또는 거부를 낸다. 모르는 상위·지우기 사유는 거부한다. `erase_not_run`(단독 `report`)은 거부한다.
- 등록 도구: 조사·시작 차이(registry) 경고가 새 등록·멱등 재실행·복원 결과 줄과 저널에 남는지, 설정 해시 차이는 등록에서 거부되는지 본다. `config_changed` 는 운영 시험(등록 뒤 설정을 바꾼 실행)에서 본다. `warnings` 없는 기존 행·저널을 읽을 수 있는지 본다.
- 운영:
  - `resolve_site` 가 경고 보고서는 통과(`SiteBundle.warnings`)시키고, 거부 사유 보고서는 `report_not_accepted:<r>:fix=<f>` 로 막는다.
  - `check_site` 가 시작·설정 해시 차이를 경고로 돌리고, 결속 차이(`s10a`, `site_record`, `encoder_model`, `map_id`, `row_start`, `bounds`)는 거부한다. 두 번 불러도 경고가 한 번만 쌓인다. `which` 는 문자열이다.
- 판 1(옛) 보고서·행·저널을 바이트 그대로 둔 채 멱등 재실행·복원이 되는지 본다(독립 검토 P2-12).
- 지금 거부를 고정하던 시험들(`report_not_accepted`, `l4_not_passed`, `erase_not_passed`, `start`, `lidar` …)은 새 규칙으로 바꾼다. 바꾼 목록은 PR 본문에 적는다.

## 4. 범위 밖

- 판정 기준 자체(2 % 규칙, 일대일 0 칸, 보충 엄격 판정, 표시 검사 0.10 m·3°, 시작 허용차)는 그대로다. 하드웨어 날 자료로 정한다.
- 운영 기록·콘솔 배선은 파이프라인 몫이다(PR-c, ④b).
- 콘솔 조사 카드(PR-D)의 경고 화면은 다음 일이다.
- 시뮬 등록부와 시뮬 콘솔은 손대지 않는다.

## 5. 남는 위험

- 경고 지도로 운영하면 위치 추정 오차가 커질 수 있다. 이 전환은 운영 보호를 바꾸지 않는다. 기존 보호가 무엇을 잡고 무엇을 못 잡는지는 다음과 같다(독립 검토 P1-7·P1-8·P2-6). 이 PR 범위 밖이다(총괄 12-05 처리를 각 줄에 적음).
  - `start` 경고 지도: 등록은 되지만 실행의 재위치 판정(테이프 시작 0.10 m·5°)이나 임무 제출 검사에서 `not_at_start` 로 멈출 수 있다. 파이프라인의 거부 전환 묶음 2(자세가 있을 때 잔차는 경고)에서 풀린다.
  - `fit_not_ok`·`l4_failed`·장착 변경(`config_changed`) 지도: 위치 상실 감시는 보정의 신선도와 시작 자세를 본다. 좌표가 틀린 보정이 정상 주기로 들어오면 잡지 못한다. 하드웨어 날 정확도 측정(테이프 시작·표시점 대비 위치 오차)을 경고 지도 주행에서도 하는 것으로 확인한다(파이프라인 하드웨어 날 표에 한 줄 요청함).
  - `zone_wall_lost`·`zone_unknown_new` 지도: 실시간 장애물 레이어는 지금 스캔이 보는 범위만 보완한다. 조사 격자에서 빠진 고정물을 되살리는 경로는 없다. 등록 전 `check_plan` 은 조사 격자의 점유 칸만 본다. 고정물을 빼고 하는 경로 시험은 손작업을 늘리는 안전 쪽 시험이라 하지 않고, 남는 위험으로 둔다(학교 수준 원칙).
- 첫 조사(`lidar.yaml` 미확정)는 SDK 취득 시각이 있는 스캔이면 매핑·경고 등록까지 간다. L4 는 `unjudged` 경고가 될 수 있다. 파일이 없거나 SDK 취득 시각이 없으면 그 앞에서 멈춘다(독립 검토 P2-1, 현장 절차는 조사 카드·작업표 몫).
- 보정 확정 뒤에는 C5·C13 의 운행 증빙도 새 해시에 맞아야 하고, 확정 뒤 처음 등록·복원하면 후보 검사가 조사 때 설정을 요구한다. 순서는 첫 등록 → 보정 확정 → 운행 증빙 갱신이다(독립 검토 P2-3).
- 사유가 하나 새로 생기면 1.1 목록에 넣기 전까지 거부된다(의도된 실패 방향).
- 등록 도구는 커밋 직전 검사부터 커밋 끝까지 라이다·차량 설정을 보정 도구(`patch_config`)와 같은 `<파일>.lock` 으로 잡는다. 차체 URDF 는 개발 checkout 에서 모델 생성기(`build_forklift_model.py`)로만 바뀌고 그 잠금은 없다. 등록과 생성기가 겹치면 등록은 성공해 활성 포인터를 바꾸지만 행의 섀시 해시가 현재와 달라진다. 다음 운영 준비는 C6 `config_changed`(chassis) 경고를 내거나, 형상이 바뀌어 C5 운행 증빙(`inserted_offset_m` 등)이나 `check_plan` 이 맞지 않으면 운행을 거부한다(Codex 코드 3·4 회차). 개발 checkout 과 Jetson 운영 checkout 이 나뉘고 등록 중 운영 URDF 를 갱신하지 않는다는 전제로 생성기 잠금은 이 PR 밖에 둔다.

## 6. 자체 검토

| 검토 | 지적 | 처리 |
|---|---|---|
| ① 파이프라인 형식 확인(12-05) | 형식 동의. `real_site` 안 표준 오류 임시 처리는 넣지 말 것 — PR-a(`91b0d36b`)가 head 행 `site_warnings`·CLI 표준 오류 줄을 이미 넣음. `which` 는 문자열, 수치 넣지 말 것 | 2.6 에서 임시 처리 제거, `which` 규칙 추가 |
| ② Codex 적대적 1 회차 | P1-1 `erase_unbound`·`site_check_not_ok` 안에 결속 실패(증거 해시·fit 불일치)가 섞여 경고로 풀림. P1-2 조사 경고만 있는 경로가 표준 오류에 안 찍힘(덧붙일 때만 출력). P2-3 `mask_build`·`select_build` 도 `fit.ok` 를 요구, fit 명령이 파일 없이 끝날 수 있음, 러너 시험이 실제 흐름을 안 봄. P2-4 평탄한 `reasons` 에서 지우기 사유 분리 규칙 없음. P2-5 바깥 보고서가 나중에 `records_changed` 를 넣어 새 필드가 낡음, `report`·`all` 결과 줄이 따로. P2-6 등록 도구가 후보 행·`prepare_run` 경고를 버림. P3 fit 수치 정의가 판정과 다름 | 1.1 에 `erase_evidence_changed`·`site_check_unbound` 거부 분리. P1-2 는 ①로 임시 처리 자체가 빠져 해당 없음(기록은 PR-a 가 전체 목록을). 2.3 `usable_fit` 공용 검사·러너는 `fit.json` 있을 때만 진행·`fit_error`. 1.1 지우기 사유 구조 분리·옛 형식 호환. 2.3 `finalize_judgement` 를 마지막 검사 뒤 한 곳에서·결과 줄 공용. 2.5 세 출처 경고 모음·멱등·복원. 2.2 fit 수치를 `placement_m`·`placement_rad` 로. 3 시험 추가 |
| ③ Codex 적대적 2 회차 | P1-1 이 PR 만 먼저 배포되면 경고 없이 운영(getattr 은 PR-a 먼저만 보장). P1-2 옛 보고서의 `erase_unbound`·`site_check_not_ok` 는 형식 오류와 결속 실패를 구별 못 함, `erase_block_problem` 안에도 `final_map_id` 결속. P1-3 단독 `report`(`erase=None`)가 마스크·격자 결속 검사(`erase_recount_mismatch`)를 건너뛴 채 경고 등록 경로가 됨. P2-4 `transform` 과 `origin_rear` 관계 미검증. P2-5 새 거부 사유가 종료 2 목록에 없음, 보고서 없는 `all` 경로. P2-6 등록 때 설정 차이는 후보 검사가 거부하므로 C6 `config_changed` 등록 시험은 성립 안 함, 같은 `start` 의 두 출처. P2-7 블록에서 재계산 규칙·`map_id` 비교 이전·`not_run`/`unbound` 처리 미명시. P3 fit 한도 매핑 | 1.1 원칙을 "이 빌드에 묶인 판정의 품질 실패만 경고"로: 판정 없음 네 줄·`site_check_unbound`·`erase_not_run` 을 거부로(총괄 확인 요청), `judgement: 2` 판·옛 보고서는 `ok` 만, 블록 재계산 규칙·`site_verdicts` 삭제. 2.6 머지 순서(PR-a 뒤)·합친 상태 시험. 2.3 `usable_fit(fit, start_rear)` 에 `origin_rear = transform ∘ 테이프 시작`, 종료 코드를 분류에서 도출·보고서 없는 경로도 `registrable: false`. 2.5 커밋에 쓴 결과에서 병합·출처 순서·설정 차이는 등록 거부. 2.2 한도 매핑 |
| ④ 총괄 확인(12-05) | 결속 끊김 여섯 사유의 거부 승인. 거부 화면·메시지에 고치는 길("[다시 만들기], 재주행 없음, 약 2 분")을 바로 보일 것 | 1.1 에 `fix`(`rebuild`·`resurvey`)와 결과 줄·종료 6·`resolve_site` 상세의 한 줄 안내 |
| ⑤ Codex 적대적 3 회차 | P1-1 L4 결속을 `pass` 에만 봄(다른 레코드의 `fail`·`unjudged` 가 경고로). P1-2 옛 보고서를 `ok` 만으로 받으면 옛 결속 조건(L4·지우기 명시 pass·세 `map_id`)이 풀림, 판 값 검증 없음. P2-3 `usable_fit` 이 호출부의 다른 결속 검사까지 대신하는 것으로 읽힘. P2-4 표시 검사 재계산에 `fit_sha256`·`problems`·시작 검사 빠짐. P2-5 `all` 의 erase 결속 실패가 3, 러너 4 는 2 — 공개 코드 미정. P2-6 후보 검사와 `prepare_run` 사이 설정 변경이 `config_changed` 경고로 등록. P3 옛 문구(호환 함수·`erase_evidence_changed`·`load_site`) | 1.1 L4 결속을 판정과 무관하게(precheck 는 `_l4_bound`, run 은 + `_container_bound`). 옛 판은 옛 규칙 전체, `judgement` 는 정수 2 만·`judgement_unsupported`·`judgement_missing`. 2.3 `usable_fit` 은 `fit.ok` 조건만 대신, `survey_site.compose`·같은 현장 기록 바이트. 1.1 표시 검사 `problems` 보존·`fit_sha256`·시작 검사 포함, 2.2 수치 추가. 2.3 공개 종료 코드 표·erase 결속 2. 2.5 후보 대 준비 결과 설정 대조 → `settings_changed_while_registering`. 문구 정리 |
| ⑥ Codex 적대적 4 회차 | P1 `precheck`/`pass` 조합이 브리지 결속을 건너뜀. P2-2 `fix` 가 원인과 안 맞음(설정 변경은 다시 만들기로 안 풀림, 여러 거부의 우선순위). P2-3 `fix` 전달 형식 미정(공용 반환형·`Stop`·`SiteRefused`). P2-4 지우기 결속을 2 로 옮기면 `_read` 의 IO 오류도 2. P2-5 판 2 의 fit 해시 둘 다 없으면 `None == None` 통과, `problems` 필수 아님. P3 시험 문구·`input_changed` | 1.1 `stage`·`verdict` 조합 검사. `fix` 원인별 표(`resurvey`·`restore_settings`·`rebuild`·`reregister`)와 우선순위, 범위는 보고서 거부와 등록 중 설정 변경만. 전달 형식(공용 반환형·결과 줄 `fix`·`hint`·`Stop.fix`·`report_not_accepted:<r>:fix=<f>`). 2.3 지우기 단계 종료 코드는 바꾸지 않음(보고서 없는 결과는 `registrable: false`). 판 2 해시 필수·`problems` 필수. 문구 정리 |
| ⑦ Codex 적대적 5 회차 | P1 없음. P2-1 등록 중 설정 변경 안내("그대로 재등록")는 다시 거부됨, 원자료 머리의 설정 불일치가 `records_changed` 로 합쳐져 `rebuild` 안내. P2-2 판 2 의 지우기 블록 형식 검사가 등록·운영에서 빠짐. P3 반환형·운영 형식 문구 | `reregister` 안내를 조사 때 설정 확인·복원 뒤 재등록으로, `records_settings_mismatch` 를 따로(`restore_settings`). 공용 판정이 `erase_block_problem` 을 다시 적용. 반환형 `list[{what, fix}]`, 운영 `report_not_accepted:<r>:fix=<f>` 로 통일 |
| ⑧ Codex 적대적 6 회차 | **새 P1/P2 없음**. P3 문구 두 곳(운영 거부의 사유 선택, 종료 2 의 고치는 길) | 문구 정리 |
| ⑨ Codex 새 스레드 "적히지 않은 전제"(독립) | P1-7 경고 지도의 틀린 위치를 신선도 감시가 못 잡음. P1-8 실시간 레이어가 빠진 고정물을 되살리지 못함. P1-11 PR-a 와 `real_autonomy.py` 경고 출력·스캔 소켓 구간 충돌, 실행 본문이 보드 열기 전 `current_site_refusal` 을 안 부름. P2-1 첫 조사 전제. P2-2 보고서 없는 결과의 원인 유지. P2-3 `site_record_changed` 는 다시 만들기로 안 풀림, 보정 확정 순서. P2-4 Slurm 래퍼·작업표. P2-5 `registrable` ≠ 등록 완료. P2-6 `start` 경고의 운영 결과. P2-9 경고를 읽는 두 곳. P2-10 태블릿 표시. P2-12 판 1 호환 시험 | `restore_record` fix 추가. 2.3 래퍼·작업표. 2.5 읽는 곳 둘·`registrable` 뜻. 3 판 1 시험. 5 보호 범위와 첫 조사·보정 순서를 적음. P1-7·P1-8 은 이 PR 이 바꾸지 않는 운영 보호의 한계라 5 에 적고 하드웨어 날 인수 시험으로 총괄에 넘김. P1-11·P2-10 은 파이프라인 파일(`real_autonomy.py`, PR-c/④b)이라 파이프라인·총괄에 전달 |
| ⑩ Codex 코드 검토 1 회차 | P1-1 깨진 fit·표시 검사 블록이 품질 경고로 통과, 한도를 넘은 수치에 `ok: true` 면 경고 없음. P1-2 지우기 블록의 `fixed_objects_sha256` 를 보고서 값과 대조 안 함. P1-3 `stage` 를 `precheck` 로 바꾸면 컨테이너 결속을 건너뜀. P1-4 `prepare_run` 뒤·커밋 전 설정 변경을 못 잡음. P2 형 안전(`stage`·`verdict`·경고 키), `report`·`all` 의 파일 읽기 예외, 모르는 지우기 사유, 지우기 경고 요약, 마스크 단계 연쇄 시험. P3 빌드 CLI 설명·작업표 시작 검사 줄 | 공용 판정이 fit(`ok` 불·유한 변환·한도)과 표시 검사(세 하위 블록의 판정·수치·한도) 형식을 먼저 보고 어긋나면 `report_unreadable`, 수치가 한도를 넘으면 판정과 무관하게 경고. 지우기 배치 해시 불일치 `check_layout_mismatch`. 빌드는 `socket`·`bridge_token` 중 하나라도 있으면 `precheck` 라도 컨테이너 결속. 등록 도구가 잠금 안 커밋 직전 라이다·섀시·보정을 다시 읽어 `settings_changed_while_registering`. 모르는 지우기 사유 `report_reason_unknown:<r>`, 지우기 경고에 `cells` 개수 요약, 잘못된 경고 항목은 버림, `report` 의 `input_unreadable`(2)·`all` 의 `environment`(3) 결과 줄. 시험 추가 |
| ⑪ Codex 코드 검토 2 회차 | P1-1 토큰·소켓을 함께 비우면 실행 블록이 여전히 사전검사로 통과. P1-2 마지막 설정 검사 뒤 커밋 사이에 보정 도구(`patch_config`, `<파일>.lock`)가 설정을 바꿀 수 있음. P2 `report` 의 대체 설정·최종·fit JSON, `all` 의 `l4.json` 이 `[]` 일 때 결과 줄 없음. 표시 검사 하위 수치만 넘으면 경고·행에 상위 집계값이 실림. 빌드 경로에서 모르는 지우기 사유가 `erase_unbound` 로만 나옴. 재실행 경로의 늦은 설정 검사 없음, 깨진 YAML 이 종료 3 | 사전검사는 토큰·소켓이 없고 러너의 사전검사 전용 캐시(`b<k>/l4_pre_pycache`)를 쓴 블록만 컨테이너 없이 결속. 등록 도구가 커밋 직전 검사부터 커밋 끝까지 라이다·차량 설정의 `<파일>.lock` 을 공유 잠금(보정 도구는 배타 잠금, `*.yaml.lock` 은 무시 목록). 단계 파일은 JSON 객체여야 하고 아니면 `input_unreadable`(2)·`environment`(3), 대체 설정 읽기 실패도 결과 줄. 상위 `position_max_m`·`yaw_max_rad` 는 두 하위 검사의 최댓값이어야 하고 아니면 `report_unreadable`. 빌드가 `unbound` 블록에 `unknown_reasons` 를 남기고 판정이 `report_reason_unknown:<r>` 로 이름을 붙임. 재실행도 잠금 안에서 설정을 다시 비교, YAML 오류는 바뀐 것으로 봄. 시험 추가 |
| ⑫ Codex 코드 검토 3 회차 | P1-1 컨테이너 기록이 따로 있어도 블록 문자열만으로 사전검사로 받음. P1-2 URDF 생성기가 등록 중 파일을 바꿀 수 있음. P1-3 설정 파일이 심볼릭 링크면 등록(`realpath`)과 보정(주어진 경로)의 잠금 이름이 다름. P2 객체 검사 뒤 안쪽 값의 형 오류·`--site-layout` 없음이 결과 줄 없이 끝남. 깨진 YAML 시험이 파서에 닿지 않음 | 사전검사는 컨테이너 기록이 없을 때만(있는데 못 읽으면 `{}` 로 있는 것으로). 잠금은 주어진 경로(`abspath`)로 `patch_config` 와 같게. `report` 의 보고서 계산과 `all` 래퍼가 `AttributeError`·`TypeError`·`KeyError` 도 결과 줄로. YAML 시험은 유효한 S10-A 로 파서까지 가는지 확인. P1-2 는 반영하지 않고 5 절 남는 위험(개발 도구, 결과는 C6 경고)으로 반박 |
| ⑬ Codex 코드 검토 4 회차 | P1-1 `docker inspect` 실패로 기록이 지워지면 여전히 사전검사로 받음. P1-2 등록은 링크 이름, 보정은 대상 이름으로 잠그면 갈림. P2 `report` 첫 `input_block` 이 예외 처리 밖. URDF 는 범위 밖 동의, 5 절에 "등록 성공 뒤 운행 거부 가능"을 적을 것 | 컨테이너 기록이 없어도 러너가 브리지 직전에 만드는 폴더(`l4_bridge`·`l4_sock`·`l4_pycache`)가 있으면 브리지가 뜬 것으로. 잠금은 주어진 경로와 실제 파일 경로 둘 다. `input_block` 도 `input_unreadable`. 5 절 문구 수정 |
| ⑭ Codex 코드 검토 5 회차 | P1 링크를 두 번 이상 따라가면 중간 링크 교체가 잠금을 우회. P2 단독 `report` 가 `--l4-container` 없을 때 빌드 폴더의 브리지 흔적을 안 봄(진단 사유 차이) | 잠금은 주어진 경로부터 따라가는 모든 링크와 최종 파일 이름 전부. `report` 도 기록이 없으면 `l4_container_record(b<k>)` |
| ⑮ Codex 코드 검토 6 회차 | **새 P2 없음**. P1 상위 디렉터리가 링크이고 상대 대상에 `..` 가 있으면 `abspath` 가 먼저 접어 중간 잠금을 놓침 | 잠금 이름을 단계마다 "실제 디렉터리 + 항목 이름"으로(writer 가 어떤 철자로 받아도 같은 `.lock`), 상대 링크는 링크가 있는 실제 디렉터리 기준으로 따라감. 시험 추가 |
