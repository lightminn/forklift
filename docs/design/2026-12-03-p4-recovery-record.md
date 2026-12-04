# P4 내구 복구 기록 — 설계

작성 2026-12-03 · 10판(콘솔-실차자율 의견, 승강 계획 6–15판의 조각 단위 `send_guard`·잠금 아래 기록, 계획 Codex 13·14 회차, P4 Codex 1–6 회차 반영) · 근거: [실차 전 과정 계획](../plans/2026-12-03-real-full-pipeline.md) 3.8·3.3 연결 요구 1·8, 총괄 순서 결정(2026-12-03: P4 를 앞당겨 이 설계가 Codex 에서 수렴하면 바로 구현), 콘솔-실차자율과 맞춘 이름(lift-multiturn 계획 5판 §4).

## 0. 결론

- **두 PR 로 나눈다.**
  - **P4a**: 모듈 `src/forklift_core/live/recovery_record.py` 와 그 단위 시험만 넣는다. 러너는 바꾸지 않으므로 게이트가 없다.
  - **P4b**: 실행기 연결. 첫 바이트 관문, 기동, 해제, 텔레옵·벤치·`bringup` 무장 거부가 여기 든다. 러너 변경이므로 재생 게이트 29/29 와 운영 HIL 을 거친다.
- 승강 L3(콘솔-실차자율)는 P4a 가 main 에 들어가면 머지할 수 있다. L3 이 쓰는 함수는 P4a 에 모두 있다. 기록을 실제로 여는 것은 P4b 이므로, 하드웨어 날 전에 둘 다 머지한다.
- 재부팅을 건너 남아야 하는 사실은 '복구 중, 포크가 끼었을 수 있음' 하나다. 기록은 그것만 담는다. 실행 이력은 각 실행의 기록 폴더에 남는다.

## 1. 기록 파일과 잠금

- 경로는 `RecordPaths(record, lock)` 로 묶는다.
  - `default_paths()` 는 부를 때마다 환경을 읽는다. 기본값은 `~/.local/state/forklift/recovery_record.json` 과 같은 폴더의 `state.lock` 이다. `FORKLIFT_STATE_DIR` 가 있으면 그 폴더를 쓴다(시험용).
  - **한 차량에 상태 폴더는 하나다**(P4 Codex 1 회차 P1-5). 실행 기록(로그) 폴더와 떼어 둔다. 로그 위치를 바꿔도 기록은 옮겨지지 않는다. 서비스·CLI 는 `FORKLIFT_STATE_DIR` 를 설정하지 않는다. 같은 MCU 를 여는 실행들이 서로 다른 기록을 보면 한쪽이 연 기록을 다른 쪽이 못 보고 무장하기 때문이다. P4b 는 모든 무장 경로(자율·텔레옵 다리·벤치 서비스·`bringup`·순서판 자식)가 같은 절대 경로를 푸는지 시험하고, 각 실행 기록에 그 경로를 남긴다.
  - 모든 함수가 `paths` 인자를 받는다. 그래서 시험에서는 tmp 경로의 실물을 쓴다(L3 시험도 같다).
- **잠금.** 잠금 파일에 `flock(LOCK_EX)` 을 건다. 기록 파일은 rename 으로 바뀌므로 잠금은 따로 둔 파일에 건다. 프로세스가 죽으면 커널이 잠금을 푼다.
  - `state_lock(paths, timeout_s)` 는 `LOCK_NB` 를 5 ms 간격으로 다시 시도한다. 시간을 넘기면 `LockTimeout` 이다. 문맥은 `HeldState` 를 내주고, 잠금 안에서는 `held.read()` 로 읽는다(잠금을 다시 얻지 않음).
  - **재진입 금지.** `flock` 은 열린 파일마다 걸리므로 같은 스레드가 잠금을 쥔 채 다시 얻으려 하면 자기 자신을 기다린다. 그래서 스레드마다 쥔 잠금 경로를 들고, 같은 경로를 다시 얻으려 하면 함수와 상관없이 `RuntimeError` 다(`state_lock`·`read_record`·`claim_ownership`·`still_current`·`send_guard`·`open_record`·`close_record`). 다른 스레드는 별도 fd 라 다른 프로세스처럼 기다린다.
  - 장치 노드와 무관하다. USB 재열거로 tty 가 바뀌어도 같은 잠금을 쓴다.
- **쓰기.** 같은 폴더의 임시 파일 → `fsync` → `rename` → 폴더 `fsync` 순서로 쓴다. 잠금 안에서만 쓴다. 실패는 `RecordWriteError` 이고, 호출자는 정지 쪽으로 처리한다.
  - `rename` 전 실패: 이전 기록이 그대로이고 소유자 상태도 그대로다.
  - **`rename` 뒤 폴더 `fsync` 실패**(새 기록은 보이지만 내구성은 모름, P4 Codex 1 회차 P1-3): `RecordUncertain`(`RecordWriteError` 의 하위)을 낸다. 그 소유권을 **무효**로 만든다(그 핸들로는 더 움직이지도 쓰지도 않음, 다음 실행이 디스크를 새로 읽음). 쓰려던 것이 기록을 푸는 쪽(닫기)이면 이전 기록(열림)을 다시 쓰고 나서 오류를 낸다. 여는 쪽이면 보이는 열림을 그대로 둔다(정지 쪽).
  - **받아들인 남는 위험(P4 Codex 2 회차 P1-4).** 닫기의 폴더 `fsync` 와 원복이 모두 실패하면 보이는 기록은 닫힘이고, 다음 실행은 그것을 읽어 무장할 수 있다. 원복이 `rename` 까지 성공해도 재부팅 뒤 어느 쪽이 남을지는 모른다. 받아들이는 근거: 닫기는 코어가 '복구 끝'을 **받아들인 뒤에만** 시도한다(현재 복구 ID, 활성 미션 없음, 같은 부팅의 새 DISARM 응답, 미해결 명령 없음, 운용자의 현장 복구). 그래서 살아남은 닫힘은 실제로 끝난 복구를 적은 것이다. 이 경우에 다음 실행까지 무장을 막으려면 또 하나의 내구 쓰기가 필요한데, 그것도 같은 파일 시스템에서 같은 방식으로 실패할 수 있어 보장을 더하지 못한다. 대신 그 실행은 무효가 되고, P4b 는 `record_close_uncertain` 으로 응답해 콘솔에 저장 장치 오류를 보인다.
- **형식(`schema: 1`, JSON):**

```json
{"schema": 1,
 "status": "open" | "closed",
 "generation": "<마지막 claim 의 run_id>",
 "claim": "<그 claim 의 고유 토큰>",
 "recovery_id": "<32 hex>" | null,
 "opened": {"time_unix": 0.0, "reason": "insert" | "s10_lifted" | "unknown_state" | "c11_load" | "bench_load" | "s9a",
            "unconfirmed": false, "mission_id": null, "pallet_id": null, "phase": null,
            "pose": null, "boot_id": null, "board_serial": null} | null,
 "closed": {"time_unix": 0.0, "how": "field_recovery" | "withdrawn", "by": "<run_id>",
            "recovery_id": "<닫은 복구 ID>", "opened": {...}} | null,
 "grant": null | {"kind": "s9a" | "c11_load" | "bench_load", "run": "<권한을 쓸 실행의 run_id>", "consumed": false,
                  "detail": {"scope": "<bench_load 만: 그 하중 시험 ID>", "claim": "<bench_load 만: 연 claim 의 토큰>"}}}
```

- **`claim`** 은 claim 마다 새로 만든다. 같은 실행이 같은 장치 노드를 닫았다 다시 열면 fd 번호와 `stat` 값까지 같을 수 있어(P4 Codex 1 회차 P1-2, 실험 확인), `generation`·`status`·`recovery_id` 만으로는 옛 핸들을 끝낼 수 없기 때문이다. 손으로 쓴 기록에는 없어도 된다.
- **깨짐**의 판정 기준은 다음과 같다(P4 Codex 1 회차 P1-4: 키만 있고 형이 틀린 기록이 통과하지 않게).
  - JSON 객체로 읽을 수 없다. `schema` 가 1 이 아니다. 필수 키가 없거나 `status` 값이 둘 중 하나가 아니다. `generation` 이 빈 문자열이 아니다.
  - `open`: `recovery_id` 가 32 자 소문자 16 진수다. `opened` 가 객체이고 `time_unix`(유한한 수)·`reason`(빈 문자열 아님)·`unconfirmed`(bool)가 있다. `closed` 는 null 이다. `grant` 는 null 이거나 `kind`(둘 중 하나)·`run`·`consumed`(bool)·`detail`(객체)을 갖춘 객체다.
  - `closed`: `recovery_id`·`opened`·`grant` 는 null 이다. `closed` 가 객체이고 `time_unix`·`how`(`field_recovery`·`withdrawn`)·`by` 가 있다.

  깨짐과 없음은 열린 것과 같이 다룬다(계획 3.8).

## 2. 인터페이스(P4a)

```python
@dataclass(frozen=True)
class RecoveryRecord:
    status: Literal["open", "closed", "missing", "broken"]
    generation: str | None
    recovery_id: str | None
    opened: dict | None
    closed: dict | None
    grant: dict | None   # 열린 기록 위의 실행 한정 시험 권한(S9a 인계, C11-b)
    error: str | None  # broken 일 때 이유

@dataclass(frozen=True)
class McuLock:            # executor_lock 이 잠근 fd 와 그때의 장치 노드
    path: str; fd: int; dev: int; ino: int; rdev: int
def mcu_lock_of(fd: int, path: str) -> McuLock            # lock_fd 직후 fstat 으로 만든다

def default_paths() -> RecordPaths                          # 부를 때마다 환경을 읽음
def state_lock(paths=None, timeout_s: float = 1.0) -> ContextManager[HeldState]     # held.read()
def read_record(paths=None, *, timeout_s: float = 1.0) -> RecoveryRecord   # 잠금을 잡고 읽는다
def motion_refusal(record: RecoveryRecord, actor: Literal["autonomy", "teleop", "home", "bench", "s9a", "c11"],
                   *, run_id: str | None = None) -> str | None
def claim_ownership(run_id: str, mcu_lock: McuLock, paths=None, *, timeout_s: float = 1.0) -> Ownership

@dataclass(frozen=True)
class GuardResult:        # bool(result) == result.ok
    reason: str           # "ok" | "busy" | "not_owner" | motion_refusal 의 이유 코드
    record: RecoveryRecord | None   # 잠금 안에서 읽은 기록(not_owner 여도 읽었으면 있음, busy 면 None)
    current: bool         # 현재성 검사 결과(행위자 거부와 무관) — L3 이 기록을 직접 보려면 record 를 쓴다

class Ownership:          # 읽기 전용 속성: run_id, generation, recovery_id, mcu_lock, record(claim 때의 사본)
    def still_current(self, timeout_s: float = 0.05) -> bool
    def send_guard(self, actor: str, *, run_id: str | None = None, recovery_id: str | None = None,
                   mission_id: str | None = None, scope: str | None = None,
                   timeout_s: float = 0.0) -> ContextManager[GuardResult]   # 한 조각의 write 한 번을 감싼다
    def open_record(self, reason: str, *, recovery_id: str | None = None, context: dict | None = None,
                    grant_scope: str | None = None) -> str
    def close_record(self, recovery_id: str, how: Literal["field_recovery", "withdrawn"]) -> None
```

- **`motion_refusal`** 은 계획 3.8 표를 그대로 옮긴다. 이유 코드는 `recovery_open`·`recovery_record_missing`·`recovery_record_broken` 이다.
  - 닫힘이면 모두 `None` 이다. 원점·승강 조건은 L3 몫이다.
  - 열림이면 `autonomy`·`teleop`·`home`·`bench` 모두 `recovery_open` 이다.
  - 열림이면서 `grant` 가 있는 경우:
    - `grant.kind == "s9a"`: **소비되기 전에는 아무도 움직이지 못한다.** S10-A 가 단 인계 권한은 S9a 실행이 잠금 아래 소비할 때 `run` 을 자기 실행 ID 로, `consumed` 를 참으로, `detail` 에 `boot_id`·복구 ID·승인 ID 를 써서 그 실행의 **시험 권한**으로 바꾼다(소비 함수는 P6c 가 넣는다). 그 뒤 행위자 `s9a` 이고 `run_id == grant.run` 이면 `None` 이다 — S9a 실행의 ARM·주행 조각이 `send_guard("s9a")` 를 조각마다 통과하고, 속도·거리·구역 같은 승인 범위와 `detail` 의 부팅·복구 ID 대조는 S9a 모드의 최종 송신 관문이 한다(계획 Codex 14 회차 P1-5). 다른 실행은 거부되고 '복구 끝'으로 간다.
    - `grant.kind == "c11_load"`: 행위자 `c11` 이고 `run_id == grant.run` 일 때만 `None` 이다. 허용 범위는 바퀴 0 고정과 승강 시험(목표 높이 이동·유지, C11-b 끝의 같은 실행 위치 목표 내리기)이고, 그 범위는 L3 의 `c11` 모드가 강제한다. 재부팅·실행 종료 뒤의 새 실행은 run_id 가 달라 거부되고 '복구 끝'으로 간다(계획 Codex 13 회차 P1-3).
    - `grant.kind == "bench_load"`: 행위자 `bench` 이고 `run_id == grant.run` 이고 `scope` 가 `grant.detail.scope` 와 같을 때만 `None` 이다. 벤치 서비스는 한 프로세스(한 실행 ID)에서 여러 시험(`Run`, `tools/bench_console.py` 1366)을 차례로 받으므로, 권한을 실행이 아니라 **그 하중 시험 하나**에 묶는다(P4 Codex 4 회차 P1). 벤치 하중 시험(계획 5.1 행 3b 의 하중 `kth_burst`)이 하중을 얹기 전에 `open_record("bench_load", grant_scope=<그 시험 ID>)` 로 열고, 그 시험의 출력만 `send_guard("bench", scope=<그 시험 ID>)` 로 보낸다. 시험 ID 는 다시 쓰지 않는다. 권한에는 연 claim 의 토큰도 싣고(`detail.claim`), 기록의 현재 `claim` 과 같을 때만 통과한다 — 링크를 잃어 새 claim 을 얻으면(같은 실행 ID 라도) 그 시험의 권한은 죽는다(벤치 콘솔이 재연결 때 진행 중 시험을 취소하는 것, `bench_console.py` 1178, 과 같은 끝, P4 Codex 5 회차 P2-2). 열린 `bench_load` 기록에 다른 시험 ID 로 `open_record` 하면 `StaleRecovery` 다(그 시험에 기록이 준비됐다고 돌려주지 않는다, 5 회차 P2-1). 자기 권한(`c11_load`·`bench_load`)이 달린 열린 기록을 같은 이유로 다시 열 때는 그 권한이 지금 이 claim 에 유효해야(`motion_refusal(rec, 권한 행위자, run_id=이 실행, scope=…)` 가 `None`) 같은 ID 를 돌려주고, 다른 실행의 권한이나 링크 상실로 끝난 시험의 권한이면 `StaleRecovery` 다(6 회차 P2). `scope`·`claim` 이 없는 `bench_load` 기록은 깨짐으로 읽는다. 벤치 콘솔의 호밍 프레임은 `bench` 가 아니라 `home` 으로 보내므로 하중 중에는 거부된다.
    - 그 밖의 행위자는 `recovery_open` 이다. `home` 도 거부한다(콘솔-실차자율 ③).
  - 없음·깨짐이면 모든 행위자가 거부된다.
- **`claim_ownership`** 은 MCU 잠금(`executor_lock.lock_fd`)을 얻은 직후, 상태 잠금 안에서 기록을 읽고 `generation = run_id` 로 다시 쓴다. 이 둘이 한 전이다.
  - 기록이 없거나 깨졌으면 새 `recovery_id` 의 **미확인 열린 기록**(`reason: "unknown_state"`, `unconfirmed: true`)을 만든다(계획 3.8). 그 실행이 '복구 끝'으로 닫는다.
  - 기동 점검과 `DeviceBusy` 로 거부된 실행은 부르지 않는다. 그런 실행은 `read_record` 만 쓴다.
  - 재열거로 링크를 다시 열면 새 `McuLock` 이 생기므로 다시 claim 한다. 옛 `Ownership` 은 그 순간부터 `still_current()` 가 False 다.
  - claim 은 상태 잠금 안에서 장치 노드가 fd 를 연 그 노드인지(`os.stat(path)` = `os.fstat(fd)` = 잠금 때 값) 먼저 보고, 아니면 `NotOwner` 로 기록을 쓰지 않는다.
- **`release(timeout_s=1.0)`** 는 링크 fd 를 닫기 **전에** 부른다(링크 교체·재연결·`boot_id` 변경·종료). 핸들을 무효로 만든 뒤, 다른 스레드가 guard 안에서 쓰고 있는 조각이 있으면 그것이 끝날 때까지 잠금으로 기다린다. 그 뒤 호출자가 fd 를 닫는다. 같은 노드를 닫고 다시 열면 새 claim 전까지 fd 번호·`stat`·토큰이 모두 옛 것과 같을 수 있어(P4 Codex 2 회차 P1-3, 재현), 닫기 전에 끊지 않으면 옛 핸들이 새 fd 로 쓴다.
  - 진행 중인 조각이 `timeout_s` 안에 끝나지 않으면 `LockTimeout` 을 낸다(P4 Codex 3 회차 P1-1). 이미 `ok` 를 받은 조각은 되돌릴 수 없으므로, 이때 호출자는 fd 를 **닫지도 다시 열지도 않는다**. 다시 `release()` 를 부르고, 그래도 끝나지 않으면 프로세스를 끝낸다(멈춘 송신 스레드와 fd 가 함께 사라지므로 재사용된 fd 로 쓸 수 없다). 핸들은 첫 호출 때 이미 무효라 그동안 새 조각은 나가지 않는다.
- **`still_current(timeout_s=0.05)`** 은 잠금을 못 얻으면 False 다(닫힌 쪽 실패, 첫 바이트 관문에서 부르기 때문). 아래가 모두 맞아야 True 다.
  - 파일의 `generation`·`claim`·`status`·`recovery_id` 가 마지막으로 자기가 쓴 값(claim 또는 자기 `open`·`close`)과 같고, 핸들이 무효가 아니다.
  - 장치 노드가 claim 때 그 노드다: `os.stat(mcu_lock.path)` 의 `st_dev`·`st_ino`·`st_rdev` 가 `os.fstat(mcu_lock.fd)` 와 같다. 열린 fd 는 노드가 지워지고 다시 생겨도 옛 inode 를 가리키므로 fd 만 보면 재열거를 못 잡는다(콘솔-실차자율 의견). 경로 stat 이 실패하면(노드 없음) False, fd 가 닫혔어도 False 다.
- **`send_guard(timeout_s=0.0)`** 는 MCU 로 나가는 **한 조각의 `write` 한 번**을 상태 잠금 안에서 하게 하는 문맥 관리자다(콘솔-실차자율, 승강 계획 6판 Codex r5 P1-3 → r6 P1-2).
  - 왜 조각마다인가: 실차 transport 는 프레임을 조각마다 비차단 `write` 한 번으로 쓰고(`tools/real_loop_transport.py` 446–457 `_write_first`·`_write_rest`), 부분 쓰기·EAGAIN 이면 다음 틱에 관문을 다시 거친다. 첫 바이트 앞에서만 현재성을 보면 첫 조각 뒤에 기록이 열려도 이어 쓴 조각이 그 프레임(예: `HOME_START`)을 완성한다. 반대로 프레임 끝까지 잠금을 쥐면 여러 틱 동안 쓰기 스레드의 `open_record` 가 막히고, `channels.lock` 안에서 기다리는 동안 STOP 전달·lease 재판정이 밀린다.
  - 들어갈 때 잠금을 **기다리지 않고** 한 번 시도한다(기본 `timeout_s=0`). 못 얻으면 `False` 를 내주고 잠금 없이 끝난다.
  - 얻으면 잠금을 쥔 채 기록을 읽고 **그 기록으로 판정한다**(P4 Codex 1 회차 P1-1: 같은 소유자의 다른 스레드가 조각 사이에 기록을 열어도 소유자 기대값이 같이 바뀌므로, 현재성만 보면 반쪽 `HOME_START` 가 완성된다). 결과는 `GuardResult` 다.
    - `not_owner`: 현재성 검사(`claim`·`generation`·`status`·`recovery_id`·장치 노드) 실패, 또는 무효가 된 소유권.
    - `ok`: 현재이고 `motion_refusal(record, actor, run_id=<이 claim 의 run_id>)` 가 없음. 또는 `recovery_id` 를 주고 행위자가 `autonomy` 이며 기록이 정확히 그 복구로 열려 있고, 그 기록이 **이 claim 이 직접 연 확인된 삽입 기록**(`reason: "insert"`, `unconfirmed: false`)임. claim 때 넘겨받은 기록이나 미확인 기록은 ID 를 알아도 통과하지 않는다(P4 Codex 2 회차 P1-1). 권한(`grant`)은 항상 이 claim 의 실행 ID 로 판정하고, `run_id` 인자를 주면 그것이 이 claim 의 실행 ID 여야 한다(아니면 `ValueError`, 2 회차 P1-2).
    - 그 밖에는 `motion_refusal` 의 이유 코드(`recovery_open` 등).
    - `busy`: 잠금을 못 얻음. 아무것도 쓰지 않았으므로 잃은 것은 없다.
  - 잠금은 문맥이 끝날 때 놓는다.
  - 호출자는 `ok` 일 때만 그 조각을 `own.mcu_lock.fd`(검사한 링크)에 `write` 한 번 하고 바로 문맥을 나온다. 아니면 그 조각을 쓰지 않는다. 뒤 조각이면 기존 resync 가 반쪽 프레임을 버리고, 마지막 구분자가 나가지 않았으므로 MCU 는 그 프레임을 받지 않는다.
  - 그래서 기록은 조각 사이에서만 바뀐다. 다른 스레드·프로세스의 `open_record`·`claim_ownership` 은 조각 사이에서 성공하고, 다음 조각의 `send_guard` 는 `not_owner`(다른 claim) 또는 `recovery_open`(같은 소유자가 염)이다.
  - 대상(호출자 몫): 운영 모션 프레임(ARM·DRIVE)과 판정된 `HOME_START`·`HOME_DUTY`·`HOME_END`. 중단용 `HOME_END`·`DISARM`·`STOP` 은 P4 잠금을 거치지 않는다(정지 쪽은 막지 않는다).
  - 조각마다 잠금 한 번, 기록 파일 읽기, `stat` 두 번이 더해진다. `LOCK_NB` 는 잠금 대기만 없애므로 P4b 는 이 셋을 포함한 시간을 50 Hz 송신 예산 안에서 잰다.
  - 재진입은 §1 의 규칙대로 `RuntimeError` 다.
- **`open_record`** 는 자기 세대일 때만 쓴다. 아니면 `NotOwner` 다.
  - 이미 열려 있고 `reason` 과 `context` 의 `mission_id` 가 열린 기록과 같으면 같은 `recovery_id` 를 그대로 돌려준다(삽입 재개는 같은 복구다). 다르면 `StaleRecovery` 다(다른 미션의 삽입, 삽입 기록 위의 `c11_load` 를 같은 복구로 돌려주지 않는다, P4 Codex 3 회차 P2-1). `recovery_id` 를 주면 그것이 열린 것과 같아야 한다.
  - 동기 함수다. 50 Hz 틱에서는 부르지 않는다(P4b 의 쓰기 스레드가 부른다). 콘솔-실차자율의 C11-b 는 `open_record("c11_load")` 로 쓴다.
- **`close_record`** 는 자기 세대이고 열린 `recovery_id` 와 같을 때만 닫는다.
  - 아니면 `StaleRecovery` 를 낸다.
  - 이미 닫혀 있고 닫힌 복구 ID 가 같으면 `AlreadyClosed` 다. 응답 재전송은 호출자가 이 경우만 성공으로 다룬다. 닫힌 상태에서 다른 ID 는 `StaleRecovery` 다.
  - `withdrawn` 은 **이 claim 이 직접 연** 확인된 삽입 기록(`reason: "insert"`, `unconfirmed: false`)만 닫는다. 미확인 기록·`c11_load`·`bench_load` 기록, 그리고 재기동에서 넘겨받은 삽입 기록은 `ValueError` 이고 '복구 끝'(`field_recovery`)으로만 닫힌다(P4 Codex 1 회차 P1-4, 3 회차 P1-2: 실행 A 가 포크를 끼운 채 죽으면 실행 B 는 포크 상태를 모른다).
- **권한 달기.** `open_record("c11_load")`·`open_record("bench_load")` 는 자기 실행(`run_id`)에 같은 이름의 권한을 단 채로 연다. S9a 인계 권한(다른 실행에 주는 `s9a` 권한과 그 소비 `consume_grant`)은 P6c 에서 넣는다. P4a 는 필드, 자기 권한 달기, `motion_refusal` 의 의미를 고정한다.
- **설치기의 자동 '닫힘'은 두지 않는다**(계획 Codex 13 회차 P1-4). 기록이 없어진 기존 장비를 재설치해도 같은 '없음'이라, 그 조건으로 닫힌 기록을 만들면 복구 잠금이 풀린다. 기록이 없으면 claim 이 미확인 열린 기록을 만들고, 닫는 길은 기존 '복구 끝'(DISARM 확인) 하나다. 첫 시운전에서 '복구 끝'을 한 번 누른다.

## 3. 실행기 연결(P4b, 게이트)

1. **소유권.** `tools/real_mcu_link.py` 453 의 `before_config` 에서 `lock_fd` 다음에 `claim_ownership` 을 부른다. `real_loop_transport.py` 389 의 잠금 경로도 같다.
   - claim 이 실패하면 그 열기는 실패다. 정지 쪽이고 운용자에게 이유를 보인다.
   - 재연결 때마다 새 claim 이다. 실행 ID 는 실행기 시작 때 하나 정한다.
   - **한 실행기의 소유권은 하나다.** 실행기가 들고 있는 현재 `Ownership` 을 같은 프로세스의 소비처가 받아 쓰고, 새로 claim 하지 않는다. 소비처는 콘솔 동작 `lift_home`(L3), 첫 바이트 관문, 쓰기 스레드, '복구 끝'이다. 전달은 실행기 객체의 읽기 전용 속성 `ownership` 을 통한다. 재연결로 바뀌면 그 속성이 새 것으로 바뀐다. 소비처는 동작마다 그 속성을 다시 읽고, 진행 중 동작은 `still_current()` 가 False 가 되는 순간 끝난다.
   - P4a 만 있는 동안 L3 은 `lift_home` 실행기가 `executor_lock` 직후 직접 claim 한다. P4b 가 들어오면 그 claim 을 실행기 쪽으로 옮긴다(L3 은 `ownership` 속성을 받는다).
2. **기동.** claim 뒤 기록이 열려 있으면 코어를 **복구 대기**로 시작한다. 기존 `_open_field_recovery` 와 같은 상태지만, 기록의 `recovery_id` 를 운반한다.
   - 코어의 정수 id 와 기록의 문자열 id 는 `real_loop` 가 짝으로 든다.
   - 제출·텔레옵은 기존 `recovery_required` 거부를 그대로 탄다.
3. **첫 바이트 관문(프레임 전체).** `real_loop._transmit` 의 `judge` 에서 운영 실행, `drive`, 속도 ≠ 0, `core.ms.phase == "insert"` 이면 이 미션의 열린 기록이 **내구 확인됐는지** 본다. 근처 3082 행에 같은 꼴의 검사가 있다.
   - 확인 전이면 `wait:recovery_record` 다.
   - 운영 모션 프레임(ARM·DRIVE)의 **조각마다**(`_write_first`·`_write_rest`) `send_guard("autonomy", ...)` 를 비차단으로 거친다. `recovery_id`·`mission_id` 는 **기록을 연 미션이 무장해 있는 동안의 그 미션 `DRIVE` 조각**에 준다 — 삽입뿐 아니라 그 뒤 승강(바퀴 0 이어도 러너는 승강 목표를 `DRIVE` 에 담는다, `real_loop.py` 2879)·S10 정지·R2 의 인출까지. 값은 큐에 넣을 때 그 프레임에 붙인 미션 ID 와 그 미션의 열린 복구 ID 다(P4 Codex 4 회차 P2-1). `ARM` 조각에는 주지 않는다 — 열린 기록 아래의 새 ARM 은 예외 없이 거부되므로 DISARM 뒤에는 같은 미션도 다시 움직이지 못하고, 다른 미션의 `DRIVE` 는 미션 ID 가 달라 거부된다(P4 Codex 3 회차 P2-1). 결과별 처리(P4 Codex 1 회차 P2-1):
     - `busy`(정상 기록 쓰기의 `fsync` 와 겹침): 첫 조각이면 `eagain`(한 바이트도 안 씀, 다음 틱에 다시). 뒤 조각이면 거부와 같이 그 조각을 쓰지 않고 resync 가 반쪽 프레임을 버린다(§2 와 같은 규칙, 이어 쓰기를 미루는 경로는 두지 않는다). 소유권 상실로 다루지 않는다.
     - **순서**(P4 Codex 2 회차 P2-2): guard(잠금·읽기·`stat`) → 그 안에서 기존 마지막 시각 검사(`real_loop.py` 3095 근처의 송신 마감) → `write` 한 번. guard 가 늦어져도 실제 쓰기 직전의 기존 마감이 적용된다.
     - `not_owner`: 그 조각을 쓰지 않고 `send:recovery_owner_lost` 로 ① 처리한다. 뒤 조각이면 resync 가 반쪽 프레임을 버린다.
     - 거부 코드(`recovery_open` 등): 첫 조각이면 `wait:recovery_record` 와 같은 대기, 뒤 조각이면 그 조각을 쓰지 않고 반쪽 프레임을 버린다.
   - 첫 바이트 앞의 검사만으로는 조각 사이에 바뀐 기록을 못 잡기 때문이다. `DISARM`·`STOP` 은 거치지 않는다.
   - 기록 요청은 미션이 `insert` 단계에 들 때 쓰기 스레드에 넣는다. 내용(`context`)은 `mission_id`, 팔레트 ID, 단계, 마지막 자세, `boot_id` 다(복구 ID 는 `open_record` 가 만든다).
4. **S10 의 끝.** `recovery_required/s10_lifted` 는 기록을 연 채 둔다. 해제하지 않는다.
5. **해제.** 두 경우뿐이다.
   - **'복구 끝'.** `real_loop` 의 `recovery` 요청(673)은 코어의 **수락 조건 검사**(현재 복구 ID, 활성 미션 없음, 새 DISARM 응답, 미해결 명령 없음)와 **상태 변경**을 나눈다(지금 `field_recovery_done()` 은 둘을 한 번에 한다, `core.py` 6680–6712). 수락 검사 → 쓰기 스레드의 `close_record(..., "field_recovery")` → 그 확인 뒤에 코어 상태 변경 → 응답 순서다(P4 Codex 1 회차 P1-3).
     - 닫기 실패의 응답은 세 가지다(P4 Codex 3 회차 P2-2, §1 과 같다).
       - `rename` 전 실패(`RecordWriteError`, 불확실 아님): 보이는 기록은 열림, 핸들은 유효. `record_close_failed` 로 응답하고 코어 상태는 그대로다. 운용자가 '복구 끝'을 다시 누를 수 있다.
       - `rename` 뒤 실패, 원복 성공(`RecordUncertain`): 보이는 기록은 열림, 핸들 무효. `record_close_uncertain` 으로 응답하고 콘솔에 저장 장치 오류를 보인다. 그 실행은 더 무장하지 않고, 다음 실행은 열린 기록을 보고 '복구 끝'을 다시 받는다.
       - `rename` 뒤 실패, 원복이 `rename` 전에 실패(`RecordUncertain`): 보이는 기록은 닫힘(§1 의 받아들인 남는 위험), 핸들 무효. 응답과 콘솔 표시는 바로 위와 같다. 다음 실행은 닫힌 기록을 읽는다.
       - `rename` 뒤 실패, 원복은 `rename` 했지만 그 폴더 `fsync` 도 실패(`RecordUncertain`): 지금 보이는 기록은 열림이지만 재부팅 뒤 어느 쪽이 남을지는 모른다(P4 Codex 4 회차 P2-2). 응답과 콘솔 표시는 같다.
     - 응답이 늦어지는 상한은 1 s 다.
   - **`withdrawn` 확인.** 하역 뒤(R2) 기존 코어가 정지·포크 하강 상태에서 운용자의 이탈 확인을 받아 `confirm_out()` 을 수행하는 지점(`core.py` 802 근처)에서만 `close_record(..., "withdrawn")` 를 부른다. 추종기가 끝나 `settle` 에 드는 순간은 아니다(P4 Codex 3 회차 P1-2). 그 기록은 이 실행이 연 것이어야 하고(§2), 넘겨받은 기록은 '복구 끝'이다.
6. **`boot_id` 변경.** 철회하고 실행을 끝낸다(계획 D6). 기록은 그대로 둔다. 링크를 닫기 전에 `release()`.
7. **다른 무장 경로.** 그 경로의 claim 뒤 무장 프레임을 `send_guard("teleop"|"bench")` 로 보낸다. 잠금 없이 미리 보여 줄 때는 `read_record()` + `motion_refusal`, 잠금 안에서는 `with state_lock() as held: held.read()` 를 쓴다(공개 `read_record()` 를 잠금 안에서 부르면 재진입). 열림·없음·깨짐이면 무장 전에 거부한다. 이유 코드는 같다.
   - 서비스와 직접 CLI 가 **같은 계정·같은 상태 폴더**를 푸는지 시험한다(`~` 기본값은 실행 계정에 따라 다르다). Jetson 의 모든 서비스는 한 사용자로 돈다(P1).
   - 대상은 `tools/teleop_bridge.py`(바퀴·조향), `tools/bench_console.py` 2524 와 `tools/bringup.py` 의 무장 경로다.
   - 벤치 서비스와 직접 CLI 양쪽을 시험한다.
8. **설치기는 기록을 만들지 않는다.** 첫 시운전의 첫 실행이 claim 으로 미확인 열린 기록을 만들고, '복구 끝' 한 번으로 닫는다(5.1 행 1).
9. 순서판의 구동 권한 없는 '복구 끝'(DISARM → 필요하면 `CLEAR_FAULTS` → 새 DISARM 응답 → 닫기 → 응답)은 P1 이다. P4b 는 그것이 쓸 함수 `close_record` 만 준다.

## 4. 시험

**P4a(단위, 로컬 한 파일 1 분 안).**
- 쓰기 원자성: rename 전에 죽었다고 가정한 임시 파일만 남은 경우 → 이전 기록이 그대로다.
- 형식 깨짐 다섯 가지 → `broken`. 파일 없음 → `missing`.
- 잠금:
  - 다른 프로세스가 잠금을 잡고 있으면 `still_current(0.05)` 가 False 를 0.1 s 안에 낸다.
  - `read_record` 는 `LockTimeout` 을 낸다.
  - 잡은 프로세스가 죽으면 다음 시도는 성공한다.
- `motion_refusal` 의 표 전체를 매개변수화해 확인한다(여섯 행위자 × 네 상태 × 권한 없음/소비된 `s9a`/`c11_load`/`bench_load`, 다른 실행의 권한, 소비 전 `s9a` 는 모두 거부).
- `open_record("c11_load")` 는 자기 실행 권한을 달고, 다른 run_id 의 claim 뒤에는 그 실행이 `c11` 로 거부된다.
- claim:
  - 없음·깨짐 → 미확인 열린 기록이 생기고 세대는 run_id 다.
  - 열림 → 기록을 그대로 두고 세대만 바꾼다.
  - 두 번째 claim(다른 run_id) 뒤 첫 `Ownership.still_current()` 는 False 다.
- 재열거를 흉내 낸다:
  - 같은 run_id 라도 새 `McuLock` 으로 claim 하면 옛 `Ownership` 은 False 다.
  - tmp 경로에 파일을 열고 지운 뒤 같은 이름으로 다시 만들면 False 다.
  - 경로가 없으면 False, fd 를 닫으면 False 다.
- `open_record`:
  - 다른 세대면 `NotOwner` 다.
  - 열린 상태에서 다시 부르면 같은 id 를 돌려준다.
  - 다른 `recovery_id` 를 주면 거부한다.
- `close_record`: 낡은 id 는 `StaleRecovery`, 이미 닫힘은 `AlreadyClosed` 다.
- 형식: 키는 있지만 형이 틀린 닫힘(`closed: true`)·`how` 미상·`opened` 형 오류·`grant` 형 오류 → `broken`.
- 같은 실행의 같은 노드 재claim → 옛 핸들의 `send_guard` 는 `not_owner`, 옛 `open_record`·`close_record` 는 `NotOwner`.
- `rename` 뒤 폴더 `fsync` 실패(닫기) → `RecordUncertain`, 보이는 기록은 열림, 소유권 무효, 다음 실행은 열린 기록. 원복이 `rename` 전에 실패 → 보이는 기록은 닫힘(받아들인 남는 위험을 고정하는 시험). 원복 `rename` 뒤 `fsync` 실패 → 지금은 열림.
- 자율 예외: 미확인 기록·넘겨받은 삽입 기록·`c11_load` 기록은 ID 를 줘도 거부, 이 claim 이 연 삽입이고 같은 `mission_id` 일 때만 `ok`(미션 없음·다른 미션은 거부). 열린 기록과 다른 `reason`·미션으로 `open_record` → `StaleRecovery`.
- 권한: 새 소유자가 옛 실행 ID 를 주면 `ValueError`, 자기 실행 ID 로는 옛 실행의 권한이 거부.
- `release()`: 뒤의 guard 는 `not_owner`, 같은 노드를 다시 연 fd 로도 쓰지 않음, 진행 중인 조각이 끝날 때까지 기다림, 끝나지 않으면 `LockTimeout`. 노드가 바뀐 fd 로 claim → `NotOwner`.
- `bench_load`: `grant_scope` 없이 열면 `ValueError`, 자기 실행·같은 시험 ID 의 `bench` 만 `ok`(시험 ID 없음·같은 서비스의 다음 시험·같은 실행 ID 의 재claim 뒤에는 원래 시험도 거부; 다른 시험 ID 로 `open_record` → `StaleRecovery`), `home` 은 거부, 새 실행은 거부, `scope` 없는 `bench_load` 기록은 깨짐.
- 삽입 기록을 연 같은 미션의 승강 `DRIVE`(ID 를 줌)는 `ok`, ID 없는 프레임(ARM)은 거부.
- 파서: `schema: true`, `how: []`, `grant.kind: {}`, 문자열 아닌 `status` → `broken`(예외를 내지 않음).
- `withdrawn`: 미확인·`c11_load`·`bench_load`·넘겨받은 삽입 기록은 거부, 이 claim 이 연 확인된 삽입 기록은 닫힘. 닫힌 상태에서 다른 ID 는 `StaleRecovery`.
- 재진입: `state_lock` 안의 `read_record`·`state_lock`·`still_current`·`claim_ownership`, `send_guard` 안의 다섯 호출 모두 `RuntimeError`.
- `default_paths()`: 부를 때 환경을 읽고, 실행 기록 폴더 환경과 무관하다.
- `send_guard`:
  - 현재 소유자면 `ok`, 다른 프로세스가 잠금을 쥐고 있으면 기다리지 않고 `busy`(0.05 s 안), 뒤의 claim 이 있었으면 `not_owner` 다.
  - 같은 소유자가 조각 사이에 기록을 열면 다음 `home` 조각은 `recovery_open`, `autonomy` 는 그 복구 ID 를 줄 때만 `ok`, 다른 ID·다른 행위자는 거부.
  - 한 조각을 쓰는 동안(문맥 안) 다른 프로세스의 claim 은 문맥이 끝난 뒤에야 끝난다(두 프로세스의 단조 시각 비교).
  - 조각 사이에 다른 프로세스가 claim 하면 그 claim 은 성공하고, 다음 조각의 `send_guard` 는 `False` 다(반쪽 프레임 폐기).
  - 경쟁 시험의 다른 프로세스는 guard 에 들어가기 전에 띄운다(fork 가 잠금 fd 를 물려받지 않게).

**P4b(ws1, 게이트 29/29 + 운영 HIL).**
- 삽입 첫 비영 DRIVE 는 기록 확인 전에는 `wait:recovery_record` 다. 확인 뒤에 나간다.
- 쓰기 실패 → 삽입이 시작되지 않는다.
- 삽입 중 SIGKILL → 새 실행이 복구 대기로 시작하고, 자율·텔레옵·호밍을 모두 거부한다.
- '복구 끝' → 닫힘 → 응답. `rename` 전 실패 → `record_close_failed`·같은 실행에서 다시 누르면 닫힘. `rename` 뒤 실패 → `record_close_uncertain`·그 실행 무장 거부·다음 실행이 디스크의 기록대로(원복 성공이면 복구 대기).
- 재기동 뒤 넘겨받은 삽입 기록에 `withdrawn` 요청 → 거부, 호밍도 거부(이탈 확인은 `confirm_out` 경로만).
- 열린 기록 아래 ARM 은 미션·복구 ID 와 무관하게 나가지 않는다. 같은 실행에서 미션 B 의 삽입 `DRIVE` 가 미션 A 의 기록으로 나가지 않는다.
- `s10_lifted` → 기록이 열려 있다.
- 재열거 → 새 claim. 옛 쓰기 스레드의 늦은 쓰기는 `NotOwner` 로 버려진다.
- `boot_id` 변경 → 종료.
- 텔레옵 다리·벤치 콘솔·`bringup` 무장 → 열린 기록이면 거부한다.
- 기록 없음 → 미확인 열린 기록 → 같은 '복구 끝'.
- 재생 게이트: 기록 경로가 꺼진 재생(Isaac·리플레이)에서는 동작이 바이트 단위로 같다. 모듈은 운영 실행에서만 켠다.

## 5. 열린 것

- 복구 기록의 응답 상한 1 s 와 `still_current` 의 0.05 s 는 잠정값이다. 노트북에서 SSD `fsync` 실측(P4a 시험 중 기록)으로 확인하고, Jetson 에서 하드웨어 날에 다시 잰다.
- S9a 인계 권한의 형식은 P6c 상세 설계에서 정한다.
