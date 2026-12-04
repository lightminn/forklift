<!-- 실차 전 과정 계획 21판 7 절 P4b 행의 구현 설계. P4 설계(docs/design/2026-12-03-p4-recovery-record.md, main) §3 을 코드 자리에 붙이고 PR 을 나눈다. Codex P4 스레드 1–8 회차(8 회차 새 P1/P2 없음) + 새 스레드 '적히지 않은 전제' 검토(§7), 콘솔-실차자율 L3 31판 §4 와 맞춤, 2026-12-04. -->

# P4b 실행기 연결 — 설계 (14판) (P4 설계 10판 §3 의 붙일 자리, PR 나눔, 활성화 단위)

기준: `docs/design/2026-12-03-p4-recovery-record.md` §3·§4(10판), 계획 21판 7 절 P4b 행, L3 계획 31판 §4(콘솔-실차자율 답 2026-12-04), origin/main f84a3ad5 줄번호. 1–7판 Codex 지적의 처리는 끝 절.

## 0. 활성화 단위

기록 경로는 **한 번에 켠다.** 켜는 조건: P4b-1(기계 장치) + P4b-2(코어: 삽입 전 내구 기록·기동 복구 대기·'복구 끝') + ④ P1 의 순서판 무구동 '복구 끝'(콘솔이 조립에 실패해도 같은 MCU 잠금 아래서 닫음) + L3 + 벤치 하중 시험의 `open_record("bench_load")` 연결과 벤치 콘솔 화면의 무구동 '복구 끝'(④ 가 주는 함수를 붙임) — 콘솔-실차자율의 '벤치-P4 PR', 그 세션 순서 L1a → L1b → 벤치-P4 → L3 — 그 연결이 없는 커밋이면 활성화 커밋의 벤치 콘솔은 하중 시험(3b)을 열지 않는다(§7 P1-4). 머지 순서: P4b-1(꺼진 채) → ④(P4b-1 의 claim·`_discard_fd` 를 쓰는 무구동 '복구 끝' 함수) → 벤치-P4(그 함수를 벤치 화면에 붙임) → L3 → 활성화. P4b-2 는 P4b-1 뒤 어느 때나(활성화 전) 들어간다.

그 전까지 P4b-1·P4b-2 는 **꺼진 채 머지**한다: 실행기 인자 `recovery_record`(기본 off)가 off 면 claim 을 하지 않고 `ownership` 은 None, 모든 guard 는 건너뛴다(오늘과 바이트 동일). 이유: P4b-1 만 켜면 첫 claim 의 미확인 기록이 모든 무장을 막는데 닫을 길이 없고(1판 P1-5), 닫힌 기록으로 시작한 미션은 삽입 전 기록 없이 삽입해 다음 실행이 끼인 포크로 무장할 수 있다(1판 P1-1).

**활성화 PR 은 끄는 길을 없앤다**(11판, 새 스레드 재검토 2 회차의 활성화 경쟁 셋을 한 번에 닫음). 활성화 커밋에서:
- **실차 운동 링크는 항상 claim 한다.** `recovery_record` 인자는 실차 링크(자율 transport, 텔레옵 운전·조사, 벤치 콘솔, `bringup`, 순서판 자식, L3 의 링크)에서 사라지고, HIL pty·Isaac·리플레이·시험만 기록 없이 돈다(그 판정은 링크 종류로, 인자로 끄지 못함). 그래서 활성화 뒤에는 `off` 로 열린 실차 링크가 생길 수 없고, 정책 파일·승인 MCU·활성화 중 경쟁(두 번째 보드, 재실행으로 승인 덮기)이 따로 필요 없다.
- **상태 폴더는 고정 시스템 경로** `/var/lib/forklift/recovery`(설치기가 `sudo install -d -o <서비스 사용자> -g forklift -m 2770` 으로 만듦, Jetson 로컬 NVMe 의 루트 볼륨)다. 설치기는 `state.lock` 도 `<서비스 사용자>:forklift` 0660 으로 미리 만들고(없을 때만 `O_CREAT|O_EXCL`; 이미 있으면 **그 inode 를 유지한 채** `chown`·`chmod` 만 — 재실행이 잠금 파일을 새로 만들어 쥐고 있는 실행기와 잠금이 갈리는 길이 없다, 13판), 실차 링크는 잠금 파일을 `O_CREAT` 없이 연다(없으면 `recovery_state_missing`). 기록·임시 파일은 만든 뒤 `fchmod(0660)` 으로 umask 와 무관하게 맞춰 setgid 폴더의 `forklift` 그룹이 같이 쓰고 교체한다. 실차 링크는 `euid == 0` 이면 열기를 거부한다(`recovery_run_as_root`; tty 는 `dialout` 그룹으로 연다) — `sudo` 로 띄운 첫 실행이 root 소유 파일로 다른 계정을 막는 길이 없다(12판). `default_paths()` 는 실차 링크에서 `HOME` 을 보지 않는다 — `sudo -H` 나 다른 계정이 다른 폴더를 푸는 경로가 없다(§7 P1-2). 시험만 `FORKLIFT_STATE_DIR` 로 바꾼다(실차 링크는 그 변수가 있으면 열기 거부 `recovery_state_dir_override`).
- **폴더·기록이 없으면 정지 쪽.** 폴더가 없거나 쓸 수 없으면 claim 이 실패해 열기 실패(`recovery_state_missing`, 설치기를 다시 돌리라는 안내). 폴더는 있는데 기록이 없거나 깨졌으면 P4a 대로 claim 이 **미확인 열린 기록**을 만들어 모든 무장을 막고 '복구 끝' 을 기다린다 — 새 설치의 첫 실행도 이 길(P4 §3-8)이라 따로 초기화하는 단계가 없다.
- **닫힌 기록도 MCU 에 묶인다**(12판). `close_record` 는 닫기를 확인한 링크의 `mcu_uid` 를 `closed` 기록에 적고, claim 은 `closed` 의 `mcu_uid` 가 지금 링크의 것과 다르거나 없으면 그 기록을 인수하지 않고 **기록은 그대로 둔 채** 이 소유권을 메모리 안의 미확인 상태로 둔다(`recovery_mcu_changed`, 운동 거부). 디스크에는 아무것도 쓰지 않으므로 뒤이은 제품·펌웨어 검사로 그 링크가 거부되거나 프로세스가 죽어도 A 의 `closed` 가 남는다 — 이 MCU 는 이 시스템 아래서 움직인 적이 없으니 지킬 내구 상태가 없다. 이 상태에서는 운동과 `open_record()` 를 모두 거부하고, 기존 `close_record()` 대신 별도 전이 `rebind_close(recovery_id, *, observed_seq, still_valid)` 만 받는다: 상태 잠금 아래 `rename` 직전에 ⓐ 디스크 기록이 claim 때 읽은 A 의 `closed` 그대로(`seq` 일치) ⓑ 이 claim 의 임시 복구 ID·지금 링크의 `mcu_uid`·부팅이 그대로 ⓒ 같은 부팅의 새 DISARM 응답·현장 확인(`field_recovery`)을 확인한 뒤에만 옛 `closed` 를 `archive/` 에 보존하고 지금 MCU 의 `closed` 를 쓴다. 그 사이 A 가 새 claim 을 얻거나 삽입 기록을 열어 `seq` 가 바뀌었으면 기존 기록을 그대로 두고 `record_close_stale` 로 거부한다(14판; 13판; 12판의 '미확인 열린 기록을 먼저 씀' 은 거부될 링크가 정상 기록을 바꿔 A 를 다시 꽂으면 교체 절차가 필요해지는 문제가 있었다). 정책 파일의 `approved_mcu` 가 막던 '다른 차량의 MCU 가 A 의 닫힌 기록으로 무장' 을 기록 하나로 막는다.
- 기동 점검(`real_autonomy.py` 155)과 DISARM 전용 관측 링크(`real_mcu_link.py` 255)는 송신이 DISARM 으로 제한된 점검 경로라 claim 하지 않는다(읽기 전용).

**활성화 실행표 순서**: ① 운동 실행기와 자동 재시작을 먼저 멈춘다(`forklift-bench-console.service` stop·disable, 순서판·콘솔·텔레옵 종료) ② 옛 사본을 정리한다 — `BENCH_TOOLS` 스냅숏을 활성화 커밋으로 다시 만들고, 벤치 인계 문서가 적은 직접 실행 사본 `~/forklift-fw-bench*` 와 교체 때 보존한 `forklift-bench-console.old`(`docs/plans/2026-11-27-weekend-bench-handoff.md` 4.1·스냅숏 교체 절차)의 실제 잔존을 확인해 지우거나 MCU 를 열 수 없는 보관 위치로 옮긴다(`tools/recovery_install.py check` 가 알려진 경로를 훑어 남은 것을 보고) ③ `tools/recovery_install.py`(sudo: 고정 폴더 생성·권한) ④ 그 커밋으로 실행기를 띄운다 — 벤치 서비스는 systemd 가 부르는 설치본 런처 `~/.config/forklift-bench/bench_console_run.sh`(저장소의 `deploy/bench/bench_console_run.sh` 와 별도 설치본, `deploy/bench/README.md`)를 활성화 커밋 것으로 다시 설치한 뒤 enable·start. 활성화 커밋부터 벤치 스냅숏은 **커밋별 불변 디렉터리** `~/forklift-bench-snapshots/<커밋>/`(만든 뒤 쓰기 권한을 거두고 이름을 바꾸지 않음)에 두고 `BENCH_TOOLS` 는 그 중 하나를 가리키는 심볼릭 링크다 — 교체·되돌리기는 링크만 바꾼다. 설치본 런처는 **시작할 때마다** `readlink -f "$BENCH_TOOLS"` 로 한 번 푼 절대 경로(커밋 디렉터리)만으로 검사와 `exec` 를 한다; 그 디렉터리는 내용도 이름도 바뀌지 않으므로 검사한 코드와 실행하는 코드가 같다(14판; 13판의 `cd` 는 Python 이 상대 경로를 시작 중 절대화해 경쟁이 남았다). 그 디렉터리의 `src` 를 경로로 넣어 `forklift_core.live.recovery_record.REAL_LINKS_ALWAYS_CLAIM` 이 참인지 확인하고, 아니면(활성화 전 스냅숏으로 되돌림, 펌웨어 교체 뒤 옛 체크아웃에서 만든 스냅숏) 콘솔을 띄우지 않고 끝낸다(`bench_snapshot_not_activated`, 12판) ⑤ 첫 무장 전에 각 실행기가 끝 행·상태에 보고한 상태 경로·커밋·claim 여부를 `recovery_install.py check` 로 대조한다(벤치 서비스는 systemd 재시작으로 claim 까지 확인). L3 의 실차 호밍은 이 순서가 끝난 뒤에만 연다.

**남는 위험**: 활성화 전 커밋의 옛 바이너리를 사람이 직접 실행하거나 설치본 런처 자체를 활성화 전 것으로 되돌리면 기록을 보지 않는다. Jetson 에는 이 저장소 체크아웃 하나와 활성화 커밋의 벤치 스냅숏만 두고(②), 실행표의 ⑤ 로 확인한다.

## 1. P4b-1 — 기계 장치(코어 무변경, 꺼진 채)

1. **claim 은 명시적으로.** `RealTtyTransport.open(…, claim=None|run_id)`·`real_mcu_link` 링크의 `open_first(…, claim=…)` 가 claim 을 받을 때만 `before_config` 에서 `lock_fd` 바로 뒤 `claim_ownership(run_id, mcu_lock_of(fd, path))`. 기동 점검(`real_autonomy.py` 155)과 DISARM 전용 관측 링크(`real_mcu_link.py` 255)는 claim 하지 않는다(읽기 전용, P4 §3). claim 실패는 열기 실패. 재연결 claim 은 같은 run_id 로 새 `Ownership`. claim 정책은 링크를 **만들 때** 보관해 첫 열기와 재열기가 공통 `_open()`(`real_mcu_link.py` 477)에서 같게 적용한다 — `bringup` 은 `open_first()` 없이 `cycle()` 의 `service()` 가 처음 연다(`bringup.py` 341, 2판 P1-5). claim 뒤 `_configure()`·장치 검사·생성이 실패하면 그 fd 도 `_discard_fd`(1-5)로 버리고, `Ownership` 은 초기화가 끝난 뒤에만 `ownership` 으로 공개한다(2판 P2).
2. **`ownership` 속성.** transport·링크에 읽기 전용 `ownership`(꺼져 있으면 None). 소비처(`lift_home`, 송신 관문, 쓰기 스레드, '복구 끝')는 동작마다 다시 읽는다.
3. **송신 관문 안의 guard(자율).** guard 는 transport 의 쓰기 함수가 아니라 `real_loop._transmit` 의 `gate()`(3133)에 둔다: `with own.send_guard(actor, **kw) as g:` 를 `send_boundary(…, check=check)` 바깥에 연다(잠금 순서는 P4 상태 잠금 → `channels.lock` 으로 고정, 역순으로 잡는 경로 금지). `check()` 는 먼저 기존 `judge()` 를 끝까지 돌린다(P4 읽기 뒤라 마지막 시각·STOP·lease·마감 검사가 쓰기 직전에 있음). **우선순위**(3판 P1-3): ⓐ STOP 의 직렬 번호 검사(`send_boundary`)와 기존 `alarm` ⓑ P4 `not_owner` → `("send:recovery_owner_lost", "alarm")` — 기존 `wait`·`drop`·`cancel`·`keep` 보다 먼저 ⓒ 기존 `keep`(ARM·호스트 0 의 `write_late` 등, 0 바이트) — P4 `busy`·거부와 겹치면 `keep`(큐 머리, 다음 판정이 P4 를 다시 읽음) ⓓ 기존 `cancel`·`drop`·`wait` ⓔ 기존 통과일 때 아래 P4 결과. P4 결과 표(ⓔ): `ok` → 통과; 뒤 조각의 `busy`·거부 → 쓰지 않음 → 기존 `continuing` 규칙(`link_stuck`, transport 가 반쪽 프레임을 버림); 첫 조각 `busy` → 프레임 종류와 무관하게 `("recovery_busy", "keep")`(0 바이트 재판정, P4 §3-3 계약 — 자기 미션의 삽입 기록 쓰기와 겹치는 정상 경합이 DISARM 이 되지 않게, 4판 P2-1); 첫 조각의 **거부 코드**는 종류별: S10 정지 시퀀스의 `stop` → `("recovery_refused", "drop")`(기존 `write_late` 처럼 새 대기 프레임 없이 S10 의 DISARM 으로), 일반 대기의 `hold`·바퀴 0 `DRIVE`(승강 목표를 담을 수 있음, `real_loop.py` 2879) → `("send:recovery_refused", "alarm")`(① → 즉시 DISARM, 일반 `wait` 로 되돌리지 않음), 그 밖(이동 `DRIVE`·ARM) → `("wait:recovery_record", "wait")`(ARM 이면 기존 `arm_wait:` 규칙). 대상 프레임과 행위자는 `transport._guard_args(f) -> (actor, kwargs) | None`(None = guard 밖): 실행기가 거는 `transport.motion_purpose`(기본 `"autonomy"`; L3 이 `"home"`·`"c11"` 을 더함)와 프레임 종류로 정한다. P4b-1 은 ARM·DRIVE → `"autonomy"` 만. kwargs 에 `run_id`·`recovery_id`·`mission_id` 를 실을 수 있다(C11-b 의 `run_id`). `DISARM`·`STOP`·중단용 `HOME_END` 는 None.
   - transport 자신의 거부(권한 철회 뒤 `_write_rest`, 447–457)는 **거부·미완료·완료** 셋으로 나눈다(2판 P1-2): 기존 `False`(EAGAIN·일부 바이트 — `DISARM` 이어 쓰기 포함)는 미완료로 두어 기존 마감 안에서 이어 쓰고, 철회로 쓰지 않은 경우만 `"refused"` 를 내어 `finish` 가 그것을 전해 resync 한다 — 완료 분기(174–186)는 지금 참·거짓만 보므로 `True`(완료)·`False`(미완료)·`"refused"`(거부)를 따로 본다. P4 거부는 바깥 `gate=False` 로 이미 resync 된다.
4. **링크의 최종 쓰기 경계(텔레옵·벤치·`bringup`).** `real_mcu_link.TtyLink` 의 쓰기(182)와 벤치 링크의 쓰기에 같은 guard 를 둔다: 도구가 링크에 거는 `guard_args(frame)` — 텔레옵 `ARM`·운동 출력 → `"teleop"`, 벤치 `BENCH_ARM`·출력 → `"bench"`(`bench_load` 권한은 활성 시험의 `scope` 를 넘김), 벤치 호밍에 딸린 `BENCH_ARM`·출력 → `"home"`, 운동 가능한 `bringup` 의 일반 `ARM`(`bringup.py` 1025)과 그 출력 → `"bench"`. 활성화 뒤 실차 링크는 항상 claim 하므로 `ownership` 이 None 인 실차 송신은 없다(§0). 큐 적재 지점(`bench_console.py` 1406 `request_bench_arm`)과 `teleop_bridge.py` 729 옆의 미리 보기(`read_record()`+`motion_refusal`)는 운용자 표시용일 뿐, 막는 것은 쓰기 경계다. 조각 결과 처리는 3 과 같은 뜻(첫 조각 거부 → 그 프레임 미송신·도구의 거부 이유, 뒤 조각 → 미송신+resync, `not_owner` → 링크 종료).
5. **해제 경로 하나.** 소유권을 발행한 transport·링크마다 `_discard_fd(why)` 하나: `release(timeout_s=1.0)` 성공 뒤에만 `os.close`; `LockTimeout` 이면 fd 유지·한 번 더; 그래도 실패면 **종결 상태 `abandoned`**(이후 재시도·쓰기·재열기 모두 거부, 끝 행 `release_timeout`, 실행기는 정리 뒤 실패 코드로 종료). 이 함수를 쓰는 곳: `real_autonomy._release_device`(545, 정상 종료와 `finally` 둘 다 — 두 번째 호출은 종결 상태를 보고 아무것도 안 함), `ReconnectingLink` 의 수신·송신 `LinkLost` 닫기(477 부근), 텔레옵·벤치·`bringup` 의 종료 닫기. 꺼져 있으면(`ownership` None) 지금처럼 바로 닫는다.
6. **`boot_id` 변경.** `_check_hil`(437)의 `revoke("boot_changed")` 는 fd 를 닫지 않는다. `real_run.stop_reason()`(1605)이 `lost` 와 함께 `revoked` 도 보아 실행 종료 사유로 올리고, 같은 정리 경로(5)를 탄다. **닫기 권한도 그 순간 끝난다**(2판 P1-4): 쓰기 스레드의 닫기 요청은 수락한 부팅의 `boot_id` 를 지니고, **결정 지점은 상태 잠금 아래 한 곳**이다(3판 P1-1): P4b 는 P4a 의 `close_record` 에 선택 인자 `still_valid: Callable[[], bool]` 을 더해, 상태 잠금을 쥔 채 `rename` 직전에 부른다. 같은 지점에서 콜백 앞에 **요청에 묶인 소유권의 유효성과 fd·장치 경로의 동일성**(P4a 내부 `_owned()` 를 `rename` 직전에 한 번 더 — 공개 `still_current()` 는 재진입이라 쓰지 않음)도 본다(5판 P1-2): 첫 `_owned()` 뒤 임시 파일 `fsync` 동안 재열거되고 수신 루프가 아직 못 봤으면 콜백은 참이어도 이 검사가 `NotOwner` 로 막는다. 쓰기 스레드는 `lambda: tr.revoked is None and tr.last_boot == 요청의 boot_id` 를 넘긴다. 부팅 철회는 `_check_hil` 이 `revoked` 를 세우는 것 하나다. 콜백이 철회를 보면 `StaleRecovery("boot_changed")` 로 끝나고 기록은 열린 채, 콜백이 철회 전에 참을 냈으면 그 닫기는 철회보다 먼저 결정된 것이다 — 잠금 대기 중이던 닫기도 이 콜백을 거치므로 대기 중 철회는 반드시 걸린다. 먼저 결정된 닫기가 서는 근거: 그 순간의 부팅에서 수락 조건(현재 복구 ID·활성 미션 없음·같은 부팅의 새 DISARM 응답·미해결 명령 없음·운용자의 현장 복구)이 모두 충족됐고, 그 뒤의 재부팅은 끝난 물리적 복구를 되돌리지 않는다. `_check_hil` 의 철회는 상태 잠금 밖이므로 콜백 통과와 `rename` 사이의 철회는 막을 수 없다 — 그래서 **모든 닫기의 수락 조건에 같은 부팅의 새 DISARM 응답을 둔다**(4판 P1-1): `withdrawn` 은 `confirm_out()`(정지·포크 하강·운용자 이탈 확인, `core.py` 1180) 때 바로 닫지 않는다(5판 P2-1): 그 이탈 증거를 미션 ID·복구 ID·claim·부팅에 묶어 두고, `return_home` 이 남았으면 같은 무장과 열린 기록(자율 예외의 같은 미션 DRIVE)으로 귀환한 뒤, **미션 종료의 DISARM 응답을 같은 부팅에서 받은 다음** 닫는다. 귀환이 없으면 같은 종료 경로다. 지금 ARM 진입은 `approach` 에 묶여 있고 출발 위치 밖의 ARM 은 관문이 거부하므로(`real_loop.py` 2347·3002), 이탈 직후 DISARM 하면 귀환을 마칠 수 없기 때문이다. 이 닫기가 `LockTimeout`·`rename` 전 오류로 실패하면 `confirm_out()` 이 `pocket_entered` 를 지웠고 화물 관계가 `free` 라 기존 코어는 복구 대기를 만들지 않으므로, 열린 기록의 ID 로 `restore_field_recovery`(§2-8)를 불러 같은 실행에서 '복구 끝' 을 받을 수 있게 한다(5판 P2-2). 미션 종료의 DISARM 이 **미확인으로 확정**돼 닫기가 시작조차 못 한 경우도 같다(6판 P2-1): 전환 기준은 permit 의 `disarm_unconfirmed` 가 처음 참이 되는 순간이다(`real_autonomy.py` 278 — permit 은 그 뒤에도 DISARM 을 재시도한다): 열린 기록 ID 로 복구 대기를 복원하고, '복구 끝' 은 그 뒤 같은 부팅의 새 DISARM 응답을 수락 조건대로 확인한 다음 닫는다. 그러면 두 닫기 모두 '콜백이 참이던 순간의 부팅에서 정지·무장 해제가 확인됐다' 는 같은 근거로, 철회보다 먼저 결정된 닫기가 선다. §3 순서판 자식도 마지막 DISARM 응답부터 닫기까지 자기 링크의 같은 `still_valid`(부팅 동일·철회 없음)를 넘긴다. P4 §3-6 의 '기록은 그대로' 는 '철회 뒤 결정되는 닫기는 없고, 철회 전에 결정된 닫기(같은 부팅의 새 DISARM 응답이 있는 것)만 선다' 로 고치고, §3-5 의 `withdrawn` 수락에 새 DISARM 응답을 더한다. 그 경우 응답은 `closed` 이되 실행은 `boot_changed` 로 끝난다.
7. **같은 상태 폴더.** 자율·텔레옵(운전·조사 모드)·벤치 서비스·`bringup`·순서판 자식이 같은 `default_paths()` 를 푸는지 시험, 각 끝 행에 경로.

## 2. P4b-2 — 코어 연결(꺼진 채, 러너+미션 코어 → 재생 게이트)

8. **기동 복구 대기.** claim 뒤 기록이 열림·없음(→미확인 열림)·깨짐이면 코어를 복구 대기로 시작한다. 기존 `_open_field_recovery`(`core.py` 7067)는 `pocket_entered`·화물 관계 ≠ `free` 일 때만 열므로 재기동 복원용 진입 `restore_field_recovery(record)` 를 따로 둔다(기록의 문자열 `recovery_id` 를 `real_loop` 가 코어의 정수 id 와 짝으로 든다). 제출·텔레옵은 기존 `recovery_required` 거부.
9. **삽입 전 내구 기록.** 미션이 `insert` 에 들 때 쓰기 스레드에 `open_record("insert", context={mission_id, pallet_id, phase, pose, boot_id})`. `judge()` 에 운영·`drive`·속도≠0·`phase=="insert"` 이고 이 미션의 기록이 내구 확인 전이면 `wait:recovery_record`. 큐에 넣는 `DRIVE` 에 `mission_id`·그 미션의 열린 `recovery_id` 를 붙여 3 의 자율 예외를 탄다(기록을 연 미션이 무장한 동안의 그 미션 DRIVE: 삽입·승강·S10 정지·R2 인출). 쓰기 실패 → 삽입 시작 안 함.
10. **'복구 끝'(콘솔).** `real_loop.py` 672 `recovery` 요청을 수락 검사와 상태 변경으로 나눈다(`core.py` 7083). 응답은 즉시 ACK 가 아니라 arbiter 의 `PENDING`/`_settle`(`arbiter.py` 960) 경로다 — 지금 `_real()`(363)에는 지연 응답 분기가 없으므로 핸들러가 `PENDING` 을 돌려주는 분기를 더한다(2판 P2). 원래 요청을 복구 ID·claim(`Ownership`)·`boot_id` 에 묶어 쓰기 스레드의 `close_record(…, "field_recovery")` 를 기다리고, 그 확인 뒤 코어 상태 변경 → `_settle` 응답. **같은 복구 ID·claim 의 진행 중 닫기는 하나**: 같은 토큰·시퀀스의 재전송뿐 아니라 버튼을 다시 눌러 온 새 요청도 진행 중 작업에 붙어 같은 결과를 받는다(`realpanel_dom.js` 204 는 누를 때마다 새 요청). `close_record` 의 상태 잠금 대기가 `LockTimeout` 으로 끝나면 기록은 그대로이고 붙은 요청 모두 재시도 가능한 `record_close_busy` 로 `_settle` 한다(3판 P2-1). 실행이 끝나는 중이면(종료 틱은 DISARM 만 처리하고 `_settle` 응답은 정상 틱의 `Link.end()` 가 보냄, `link.py` 183) 종료 경로가 진행 중 닫기의 결과를 **최대 1.0 s** 기다린다(4판 P2-3): 나오면 끝 행에 남기고 `_settle` 한 뒤 콘솔을 멈추기 전에 서버가 그 응답을 보낼 기회를 최대 0.5 s 준다(`server.py` 152); 기한을 넘기면 끝 행에 `record_close_unresolved` 를 남기고 해제(§1-5, `release` 두 번 → 필요하면 `abandoned`·`release_timeout`)로 넘어간다 — 결과 대기가 종료를 붙잡지 않는다. 1 s 안에 끝나지 않으면 비종결 상태 `real_status` 의 `record_close_pending` 을 보내고 작업은 취소하지 않으며(늦게 닫힐 수 있으므로 '실패'로 응답하지 않음) 끝나는 대로 `_settle` 한다 — 1 s 는 진행 표시의 상한이고 최종 응답의 상한이 아니다(P4 §3-5 의 '응답 상한 1 s' 를 그렇게 고친다). `RecordWriteError` → `record_close_failed`(재시도는 새 요청으로 다시 수락 검사), `RecordUncertain` → `record_close_uncertain`(그 실행 무장 거부), 같은 ID 의 `AlreadyClosed` 는 확정 결과로 돌려주되 코어 상태 변경은 한 번만 적용한다. 닫기 직전 검사(§1-6)의 `NotOwner`(재열거·뒤의 claim) → `record_close_owner_lost`, `StaleRecovery("boot_changed")` → `record_close_boot_changed` 를 **최종 결과**로 붙은 요청 모두에 `_settle` 하고 기존 핸들로 재시도하지 않는다(6판 P2-2): 기록은 열린 채이고, 운동 프레임이 없는 복구 대기에서는 송신 관문의 `not_owner` 처리가 오지 않으므로 이 응답이 운용자에게 가는 유일한 길이다. 그 실행은 그 뒤 소유권 상실·부팅 변경의 기존 종료 경로를 탄다(새 claim 으로 다음 '복구 끝'). `withdrawn` 은 `confirm_out()`(`core.py` 1182) 경로만.
11. **`s10_lifted`** 는 기록을 연 채.

## 3. ④ P1 — 순서판 무구동 '복구 끝'(활성화 의존)

콘솔 조립 실패(지도·센서)와 무관하게 순서판 자식이 같은 MCU 잠금을 claim 하고 DISARM → 응답(`FAULT`·`ESTOP` 이면 `CLEAR_FAULTS` → 같은 부팅 `DISARMED`·`DRIVERS_READY`) → **새 DISARM 의 정확한 응답** → 미해결 명령 없음 → `close_record(…, "field_recovery")` → 결과. 구동 권한 불필요. P4b-1 의 claim·`_discard_fd`·쓰기 경계를 쓴다. 이 계획의 ④(P1+P2)가 맡고, 활성화 PR 의 의존이다.

## 4. L3 접점

`motion_purpose` + `_guard_args(f)`(1-3), `ownership`(1-2), `_discard_fd`(1-5)의 `abandoned` 종결 상태. 꺼져 있는 동안 `ownership` 은 None 이고 L3 의 `lift_home` 도 guard 를 건너뛴다(오늘과 같음).

## 5. 시험

- 각 PR: 꺼진 채 재생 게이트 29/29(바이트 동일).
- P4b-1·P4b-2 각자: guard 를 **켠** 단위·통합 시험 — 열린 기록·기록 없음·깨짐, 첫 조각/뒤 조각의 `busy`·거부·`not_owner`, 마지막 시각 검사가 P4 읽기 뒤에 도는지, 부팅 변경 → 종료 사유 → 같은 정리·대기 중 닫기 `boot_changed`·진행 중 닫기는 결과가 섬, 기존 ① 사유(측정 노후·IMU·lease)가 P4 `busy`·`wait` 보다 우선, 정지·유지 프레임의 P4 거부 → `drop`, `_write_rest` 의 `False`(EAGAIN·일부 바이트, `DISARM` 포함)는 이어 쓰기·`"refused"` 만 반쪽 폐기, 첫 조각 `busy` → 모든 종류 `keep`, 첫 조각 거부: S10 `stop` → `drop`·일반 `hold` → ①·승강 목표를 담은 바퀴 0 `DRIVE` → ①, 기존 `wait` 중 `not_owner` → ①, 기존 `keep` 과 P4 `busy` 겹침 → `keep`, 닫기 잠금 대기 중 부팅 철회 → `boot_changed`·기록 열림, 철회 전 결정된 `field_recovery` 닫기 → 닫힘, `withdrawn` 은 귀환 뒤 미션 종료의 같은 부팅 DISARM 응답 뒤에만 닫힘(귀환 없는 경우도), `withdrawn` 닫기 실패 → 복구 대기 복원 → 같은 실행의 '복구 끝', `fsync` 중 재열거 → `rename` 직전 `_owned()` 가 `NotOwner` → 기록 열림 → 콘솔 `record_close_owner_lost`(붙은 요청 모두), 부팅 철회 → `record_close_boot_changed`, 미션 종료 DISARM 미확인 → 복구 대기 복원 → 새 DISARM 응답 뒤 '복구 끝', 콜백 통과 뒤 철회해도 그 닫기는 섬(두 닫기 모두), 순서판 자식의 닫기도 `still_valid`, 점검·관측 링크는 claim 없이 열림, 종료 중 닫기 결과 1.0 s 기한 → `record_close_unresolved`, 닫기 `LockTimeout` → `record_close_busy`, 종료 중 닫기 결과 → 끝 행·응답, 첫 조각 뒤 기록 열림 → 다음 조각 미기록·반쪽 폐기(L3 요구), claim 뒤 설정 실패 → `_discard_fd`, 같은 복구의 두 번째 버튼 → 같은 작업에 붙음, `release` 시간 초과 → `abandoned`(정상 종료+`finally` 두 번), 텔레옵·벤치·`bringup` 쓰기 경계, 같은 상태 폴더, 잠금·읽기·`stat` 포함 송신 시간(50 Hz 예산).
- 활성화 PR: P4 §4 의 P4b 시험 전체 + 운영 HIL + 실차 링크 종류마다 인자 없이 claim(HIL pty·리플레이는 claim 없음), 고정 폴더 없음 → 열기 실패, 폴더는 있고 기록 없음·깨짐 → 미확인 열린 기록, `FORKLIFT_STATE_DIR` 설정 → 실차 링크 거부, `euid == 0` → 거부, 다른 계정이 만든 기록을 `forklift` 그룹 계정이 교체·잠금, 다른 UID 의 `closed` → 운동 거부·기록 그대로(그 링크가 제품 검사로 거부돼도 A 의 `closed` 유지) → 그 MCU 의 '복구 끝' 뒤에만 보관 + 새 `closed`, UID 없는 `closed` → 같음, 설치기 재실행이 `state.lock` inode 를 유지(쥔 잠금과 새 잠금이 배타), `umask 0077` 에서도 기록이 0660, 설치본 런처가 활성화 전 스냅숏이면 시작 거부, 검사 직후 `BENCH_TOOLS` 링크를 옛 스냅숏으로 바꿔도 검사한 커밋 디렉터리를 실행, 다른 UID 의 메모리 미확인 상태에서 `close_record`·`open_record`·운동 거부 → `rebind_close` 만, A 가 그 사이 `seq` 를 바꾸면 `record_close_stale`·기록 그대로, 벤치 서비스를 systemd 로 다시 띄워 claim 까지 확인.

## 6. 1판 Codex 지적 처리

| 지적 | 처리 |
|---|---|
| P1-1 닫힌 기록으로 삽입 | §0 활성화 단위(삽입 전 기록과 함께 켬) |
| P1-2 guard 위치·`_write_rest` 반환 | §1-3 송신 관문 안, 기존 결함 함께 고침 |
| P1-3 텔레옵·CLI 쓰기 경계 | §1-4 링크 최종 쓰기 경계, 벤치 `scope`·호밍 `home` |
| P1-4 해제 경로 | §1-5 `_discard_fd` 하나·종결 상태, §1-6 부팅 변경은 종료 사유로 |
| P1-5 무구동 '복구 끝' | §3, 활성화 의존 |
| P2 비동기 응답 | §2-10 `PENDING`/`_settle` |
| P2 claim 명시·복원 진입 | §1-1, §2-8 |
| P2 guard 켠 시험 | §5 |
| 2판 P1-1 P4 결과가 기존 ① 를 가림 | §1-3 기존 판정 우선, 정지·유지 프레임은 `drop` |
| 2판 P1-2 `_write_rest` False 전부 resync | §1-3 거부·미완료·완료 셋 |
| 2판 P1-3 활성화는 배포 단위 | §0 `policy.json`·모든 실행기 교체·L3 호밍은 그 뒤 — 11판: 정책 파일을 없애고 활성화 커밋의 실차 링크는 항상 claim(§0) |
| 2판 P1-4 부팅 변경 뒤 늦은 닫기 | §1-6 대기 닫기 취소·진행 중 닫기 결과 확정 |
| 2판 P1-5 `bringup` 첫 열기·일반 ARM | §1-1 공통 `_open()`, §1-4 `bench` |
| 2판 P2 `PENDING` 연결·진행 중 하나·1 s 는 진행 표시 | §2-10 |
| 2판 P2 claim 뒤 초기화 실패 | §1-1 |
| 3판 P1-1 부팅 확인과 닫기 사이 경쟁 | §1-6 `close_record(still_valid=)` 를 상태 잠금 아래 `rename` 직전, `withdrawn` 은 예외 없음, P4 §3-6 문구 수정 |
| 3판 P1-2 기동 뒤 정책·자동 재시작 | §0 열기마다 정책 읽기, 실행표 ①–⑤, 남는 위험 명시 — 11판: 정책 파일을 없애고 활성화 커밋의 실차 링크는 항상 claim(§0) |
| 3판 P1-3 기존 판정이 `not_owner` 를 가림 | §1-3 우선순위 ⓐ–ⓔ, `keep` 포함 |
| 3판 P2-1 `LockTimeout`·종료 중 응답 | §2-10 |
| 3판 P2-2 시험 정의·완료 분기·바퀴 0 `DRIVE` | §1-3, §5 |
| 4판 P1-1 `withdrawn` 이 철회를 넘겨 닫힘 | §1-6 모든 닫기에 같은 부팅의 새 DISARM 응답, 순서판 자식도 `still_valid` |
| 4판 P1-2 활성화 시점의 MCU 쓰기 권한·옛 사본 | §0 `activate` 가 MCU 잠금 아래 기록, 실행표 ② 옛 사본 — 11판: 정책 파일을 없애고 활성화 커밋의 실차 링크는 항상 claim(§0) |
| 4판 P2-1 첫 조각 `busy` 와 거부, `hold`/`stop` 구분 | §1-3, §5 |
| 4판 P2-2 운동·점검 링크 구분, 잠금 범위 | §0 `policy_check` 를 claim 잠금 안 — 11판: 정책 파일을 없애고 활성화 커밋의 실차 링크는 항상 claim(§0) |
| 4판 P2-3 종료 중 결과 대기 상한 | §2-10 1.0 s·0.5 s |
| 5판 P1-1 활성화 중 재열거 | §0 상태 잠금 안 노드 동일성·`held.write_policy` — 11판: 정책 파일을 없애고 활성화 커밋의 실차 링크는 항상 claim(§0) |
| 5판 P1-2 닫기 직전 옛 소유권 | §1-6 `rename` 직전 `_owned()` 재확인 |
| 5판 P2-1 `return_home` 이 남은 R2 | §1-6 귀환 뒤 미션 종료 DISARM 응답에서 닫기 |
| 5판 P2-2 `withdrawn` 닫기 실패 뒤 복구 | §1-6 `restore_field_recovery` |
| 6판 P2-1 종료 DISARM 미확인 | §1-6 복구 대기 복원 |
| 6판 P2-2 닫기 직전 소유권 상실의 콘솔 응답 | §2-10 최종 결과 두 가지 |
| 7판 P2 벤치 설치본 런처의 `on` 전달 / `disarm_unconfirmed` 전환 기준 | §0 ④, §5, §1-6 — 11판: 정책 파일을 없애고 활성화 커밋의 실차 링크는 항상 claim(§0) |

## 7. 적히지 않은 전제(새 스레드 독립 검토, 2026-12-04)

| 전제(지적) | 처리 |
|---|---|
| P1-1 응답한 MCU 가 기록의 차량이다(시험 보드 B 를 꽂으면 A 의 기록을 닫음) | **코드**: 기록에 **MCU 의 네이티브 UID** 를 묶는다 — claim 때 잠근 fd 에서(`before_config` 안, 지금 transport 는 그 뒤에 시리얼을 읽으므로 앞당김) 네이티브 USB CDC 시리얼을 읽고, 빈 값·USB-UART 어댑터(알려진 어댑터 VID)의 시리얼은 UID 로 치지 않는다(`recovery_mcu_unidentified`, 활성화 커밋의 실차 링크에서 운동 거부). `open_record` 의 `context.mcu_uid`, 없음·깨짐 claim 이 만드는 미확인 기록에도. claim·`send_guard`·`close_record` 는 열린 기록의 `mcu_uid` 가 지금 링크의 것과 다르거나 기록에 UID 가 없으면(옛 기록) `recovery_other_mcu` 로 운동과 닫기를 모두 거부(기록은 그대로, MCU 교체 절차로만 넘어감). P4a 모듈에 그 필드와 비교를 더한다 |
| 재검토 P2-1 열린 기록에서 MCU 교체 | `recovery_install.py replace-mcu`: 상태 잠금 + 새 MCU 의 배타 잠금 아래, 옛 기록을 `archive/` 에 보존하고 새 MCU UID 에 묶인 **미확인 열린 기록**을 쓴다. 그 뒤 새 MCU 로 보통의 '복구 끝'(현장 확인·같은 부팅의 새 DISARM 응답) |
| P1-2 활성화 때의 계정·상태 경로가 직접 실행에도 같다(`sudo -H` 의 다른 `HOME`) | **코드**(11판): 실차 링크의 상태 폴더는 `HOME` 과 무관한 고정 경로 `/var/lib/forklift/recovery`(§0), `FORKLIFT_STATE_DIR` 이 있으면 실차 링크 열기 거부. 그 폴더에 쓸 수 없는 계정은 claim 이 실패해 열기 실패 |
| P1-3 정상 형식의 `closed` 가 최신 상태다(옛 디스크 이미지 복원) | **남는 위험**: 같은 계정·경로·MCU 에서 파일 단독으로는 검출할 수 없다. 실행표: 상태 폴더·Jetson 디스크 이미지를 복원하지 않는다. 복원했으면 **MCU 와의 운동 가능한 연결을 모두 끊은 채 부팅**(USB 와 UART7 배선 둘 다, 자동 기동하는 벤치 서비스도 MCU 를 열 수 없음) → `recovery_install.py reopen-unknown`(미확인 열린 기록, UID 는 기존 기록의 `mcu_uid` 를 이어받는다. 기존 기록에 UID 가 없으면 그 기록을 `archive/` 로 옮겨 '기록 없음' 으로 만들고, 첫 연결의 claim 이 그 MCU 에 묶인 미확인 열린 기록을 만든다 — UID 없는 열린 기록은 쓰지 않는다; 내구 쓰기 성공 확인) → MCU 연결. 순서는 배선이 보장한다 |
| 재검토 3 P1-1 다른 MCU 가 닫힌 기록으로 무장 | 12판 §0: `closed` 에도 `mcu_uid`; 13판: 다르거나 없으면 메모리 안 미확인(운동 거부, 디스크 그대로), 그 MCU 의 '복구 끝' 에서만 교체 |
| 재검토 4 P1-1 설치기 재실행이 잠금 파일 교체 | 13판 §0: 있으면 inode 유지 `chown`·`chmod` |
| 재검토 4 P1-2 런처의 검사·실행 스냅숏 불일치 | 13판 §0 실행표 ④: `cd` 뒤 상대 경로로 검사·`exec` |
| 재검토 4 P2-1 거부될 링크가 정상 기록을 바꿈 | 13판 §0: UID 변경은 '복구 끝' 전까지 디스크에 쓰지 않음 |
| 재검토 5 P1 `cd` 뒤에도 Python 이 경로를 절대화 | 14판 §0 실행표 ④: 커밋별 불변 디렉터리 + 링크, 런처는 한 번 푼 절대 경로만 |
| 재검토 5 P2 메모리 미확인을 기존 닫기로 못 끝냄 | 14판 §0: `rebind_close` 전이(`seq`·임시 ID·UID·부팅·DISARM 응답 확인) |
| 재검토 3 P1-2 벤치 서비스가 활성화 전 스냅숏을 자동 실행 | 12판 §0 실행표 ④: 설치본 런처가 시작마다 스냅숏의 활성화 표지 확인 |
| 재검토 3 P2-1 첫 실행 계정이 잠금 파일 독점 | 12판 §0: 설치기가 `state.lock` 0660 을 만들고 실차 링크는 `O_CREAT` 없이 열기, 기록 0660, root 실행 거부 |
| P1-4 벤치 하중 시험의 기록 쓰기가 함께 들어온다 | §0 활성화 조건에 더함(없으면 하중 시험을 열지 않음) |
| P1-5 '복구 끝' 을 누르는 사람이 포크 이탈·하중 제거를 확인했다 | **표시**: '복구 끝' 단추 옆에 기록의 `reason`(`unknown_state`·`insert`·`c11_load`·`bench_load`)·미션·팔레트·연 시각을 보이고 `insert`·`unknown_state` 에는 '포크가 팔레트 밖이고 하중이 없음을 눈으로 확인한 뒤', `bench_load`·`c11_load` 에는 '시험 하중을 내렸음을 확인한 뒤' 를 붙이고, 하드웨어 날 행 1 에도 같은 확인 대상을 적는다. DISARM 응답은 별도 필수 조건 그대로. 확인 절차를 새로 더하지는 않는다. 물리 확인은 운용자 판단으로 남는다(남는 위험) |
| P1-6 깨진 기록 보존 파일명이 매번 다르다 | **코드**: `_keep_broken()` 의 이름을 `broken-<초>-<pid>-<난수 8 hex>` 로 하고 `O_EXCL` 로 만든 뒤 `replace`(충돌이면 새 난수) |
| P2-1 순서판이 복구 때 tty 를 넘겨받는다(벤치 콘솔이 쥠) | '복구 끝' 은 claim 을 쥔 실행기가 받는다: 벤치 콘솔도 같은 무구동 '복구 끝'(§3 순서, 자기 링크)을 제공하고, 순서판은 tty 가 잡혀 있으면 `DeviceBusy.holder`(PID·도구 이름)로 갈라 안내한다: 벤치 콘솔이면 '벤치 콘솔 화면에서 복구 끝', `bringup`·`real_observe` 처럼 그 화면이 없는 도구면 '그 도구를 끝내 잠금을 반납한 뒤 여기서 다시'(재검토 P2-3) |
| P2-2 ④·L3 가 같은 P4b 중간 커밋 기준 | §0 머지 순서 P4b-1 → ④ → 벤치-P4 → L3 → 활성화(P4b-2 는 그 사이 어느 때나) |
| 재검토 P1-1 두 MCU 동시 연결·활성화 중 경쟁 | 11판 §0: 활성화 커밋의 실차 링크는 항상 claim(끄는 인자 없음) — `off` 링크가 없으니 활성화 시점 경쟁이 없다. 다른 보드는 열린 기록의 `mcu_uid` 비교로 막힘 |
| 재검토 P1-2 상태·정책이 사라짐, `/etc` 설정 소실, `activate` 재실행 우회 | 11판 §0: 정책 파일·`/etc` 설정·승인 MCU 를 없앰. 고정 폴더가 없으면 열기 실패, 기록이 없거나 깨졌으면 미확인 열린 기록(정지 쪽) |
| P2-3 상태 저장소 I/O 가 틱 안에 끝난다 | 상태 폴더는 Jetson 로컬 NVMe(네트워크·USB 저장소 금지, 활성화 `check` 가 `statfs` 로 확인). guard 의 잠금·읽기·`stat` 시간을 P4b 시험과 하드웨어 날에 잰다(P4 §5 의 열린 값과 같은 줄). 볼륨 정지로 틱이 늦으면 기존 `tick_late`·`evidence_slow` 가 ① 로 잡지만 I/O 가 돌아온 뒤에야 판정된다 — 남는 위험은 그 지연 동안의 DISARM 지연(MCU 쪽 명령 신선도 감시가 독립으로 멈춤) |
| P2-4 조립 실패해도 MCU 결함은 현장에서 푼다(E-stop·센서 무효면 `CLEAR_FAULTS` 거부) | 의도된 정지. 무구동 '복구 끝' 은 보드의 `fault_flags` 와 `reject_reason` 을 함께 보이고 닫지 않는다 — 현장에서 E-stop 해제·센서 복구 뒤 다시 |
| P3 `time_unix` 로 사건 순서를 읽을 수 있다 | 열기와 닫기 각각에 `wall_trusted`(그 순간의 NTP 동기 여부)를, 기록에 쓰기마다 1 씩 느는 `seq` 를 넣는다(`generation` 은 `run_id` 라 순서가 아님). 사건 순서는 `seq` 로 읽는다 |
