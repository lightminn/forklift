# 승강 L2a-1 — 꺼진 이미지의 바이트 같음 (2026-12-08)

계획: `docs/plans/2026-12-08-lift-l2a-multiturn-control.md` 5 절. 총괄 결정 (가): 네 항목(`turns_per_m`·`count_sign`·
`duty_sign`·`travel_m`)이 모두 `measured: true` 가 아니면 보드 이미지는 오늘 굽는 bc0f97f8 과 바이트가 같아야 한다.

## 방법

```bash
FW_PYTHON=/home/light/anaconda3/bin/python bash firmware/tools/compare_images.sh <base> <head> <outdir>
```

- 두 커밋을 각각 분리된 worktree 로 꺼내 그 커밋의 `config/real/vehicle.yaml` 로 벤치가 아닌 8 종을 빌드한다.
  Arm GNU Toolchain 13.3.Rel1(`arm-none-eabi-gcc` 13.3.1 20240614).
- 판정 열은 `objcopy -O binary` 적재 바이트다. 이미지에는 vehicle header 의 빌드 커밋(git sha 의 앞부분)이 배너 문자열로
  들어가므로, base 커밋 sha 의 7 자 이상 앞부분을 head 의 같은 길이 앞부분으로 바꾼 뒤 비교한다. 같은 길이 치환이라
  같다고 나오면 다른 곳은 그 문자열 자리뿐이다. `objdump -d` 열은 그 문자열 때문에 늘 `differs` 이며, 차이 줄을 직접
  읽어 커밋 문자열 외의 차이가 없음을 확인했다(아래).
- `allocated sections` 는 `size -A` 의 적재 섹션 이름·크기(디버그 섹션은 줄 번호가 들어가 제외).

## 결과 1 — 오늘 설정(측정 표시 없음): bc0f97f8 → 브랜치 bb0e3b353 (Codex 구현 r3 반영 뒤; 2b3640b9c·61f30555e·77ac0b443 에서도 같은 표). L2a-2 를 합치고 main 을 병합한 a5aaafcfb(L2a-2 Codex r1 반영 뒤)에서도 같은 표, 종료 0

| image | bytes (commit text normalised) | objdump -d | allocated sections | bench symbols (base/head) | text (base -> head) |
|---|---|---|---|---|---|
| normal | same | differs | same | 0/0 | 36972 -> 36972 |
| normal_open | same | differs | same | 0/0 | 37964 -> 37964 |
| commission_locked | same | differs | same | 0/0 | 36988 -> 36988 |
| fw_open | same | differs | same | 0/0 | 37972 -> 37972 |
| fw_single | same | differs | same | 0/0 | 38084 -> 38084 |
| hil | same | differs | same | 0/0 | 37280 -> 37280 |
| uart7 | same | differs | same | 0/0 | 24172 -> 24172 |
| stall | same | differs | same | 0/0 | 37056 -> 37056 |

스크립트 종료 0. 첫 실행(8c4302831, 적재 바이트 열 추가 전)의 `objdump -d` 차이 줄은 8 종 모두 배너 문자열
(`... locked bc0f97f8a0fe` ↔ `... 8c4302831c5e`, `mission OPEN bc0…`, `…a0fe rec=…`)의 데이터 워드뿐이었다.

## 결과 2 — 네 항목을 측정으로 둔 임시 설정: 브랜치 → 임시 커밋(병합하지 않음)

브랜치 2b3640b9c 의 `vehicle.yaml` 을 네 항목 측정 표시 설정으로 바꾼 임시 커밋 f2bf994b(푸시하지 않음)과 비교.
다회전 코드가 들어가므로 모두 `differs` 가 기대값이고(스크립트 종료 1), 볼 것은 크기와 벤치 기호다.

| image | text (off -> on) | data (off -> on) | bss (off -> on) | bench symbols (off/on) |
|---|---|---|---|---|
| normal | 36972 -> 37576 | 152 -> 152 | 5336 -> 5352 | 0/0 |
| normal_open | 37964 -> 38568 | 160 -> 160 | 5352 -> 5376 | 0/0 |
| commission_locked | 36988 -> 37584 | 152 -> 152 | 5336 -> 5352 | 0/0 |
| fw_open | 37972 -> 38568 | 160 -> 160 | 5352 -> 5376 | 0/0 |
| fw_single | 38084 -> 38696 | 160 -> 160 | 5368 -> 5384 | 0/0 |
| hil | 37280 -> 38072 | 152 -> 152 | 5544 -> 5600 | 0/0 |
| uart7 | 24172 -> 24776 | 112 -> 112 | 3844 -> 3864 | 0/0 |
| stall | 37056 -> 37660 | 152 -> 152 | 5336 -> 5352 | 0/0 |

text 는 약 0.6 KB(`hil` 은 모형의 다회전 프레임까지 약 0.8 KB) 늘고, 벤치 기호는 0 이다.

r3 뒤(bb0e3b353) 같은 임시 설정으로 다시 빌드한 `normal`·`fw_single` 의 제품 문자열: `forklift-mcu normal locked <describe> lift=mt`, `forklift-mcu commission OPEN <describe> rec=1f4207f4 lift=mt lim=lr1 sa1` — 다회전 표지가 들어가고 도구가 접미사로 읽는 `lim=lr1 sa1` 은 끝에 남는다. `fw_single` FLASH 39624 B.

## 읽는 법

- 결과 1 이 L2a-1 의 완료 조건이다. 측정 전 굽는 이미지는 이 브랜치를 머지해도 bc0f97f8 과 같다.
- 결과 2 는 측정 뒤(vehicle.yaml PR → L2a 이미지 빌드) 커지는 크기와 벤치 기호가 0 으로 남는지를 보인다. 임시 설정은
  `turns_per_m` 40·`count_sign` −1·`duty_sign` −1·`travel_m` [−0.01, 0.25] 로, 부호가 모두 바뀐 경우를 일부러 골랐다
  (실측값이 아님).
