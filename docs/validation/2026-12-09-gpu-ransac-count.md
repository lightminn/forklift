# RANSAC 인라이어 세기 GPU 옵션: ws1 예행 (2026-12-09)

계획 `docs/plans/2026-12-09-gpu-ransac-count.md` 5절의 Jetson 절차를 ws1 GPU 에서 먼저 돌렸다. 채택 판단은 Jetson 결과로 한다. 이 기록은 절차와 도구가 도는지와 해시 동일성만 보인다.

## 조건

- **잡과 트리**: ws1 Slurm 26453, 트리 cda0871ff
- **장치와 판**: RTX 5070 Ti, 드라이버 580.178.04. Jetson 판(python 3.12, numpy 2.5.5, cupy-cuda13x 14.2.0, NVRTC·runtime 13.2.86 휠)으로 만든 venv 를 썼다.
- **자료**: 리허설 기록 `rehearsal_20261207_1940/cap`
- **원자료 위치**: ws1 `/home/projects/forklift/artifacts/20261209_gpu_count/`. `out/*.json`, `26453.log`, 잡 스크립트가 있다.
- **시간은 참고값**: 같은 때 다른 pytest 잡 두 개가 돌았다(겹침).

## 결과

| 단계 | 결과 |
|---|---|
| operate off/on, BLAS 1 | 읽기 50, `different: 0`. on: GPU 호출 1,329, 후보 240,043, 띠 후보 0, CPU 대체 0 |
| `--verify-counts` | 1,329 호출의 개수 벡터가 모두 CPU 원래 식과 같음(불일치 0) |
| `pool`(자식 3, 실제 stall 한도) | 창 20 개 모두 풀이 읽음. 프레임 해시가 부모 CPU 읽기와 모두 같음. 자식 셋 모두 GPU 사용(대체 0). 첫 창 2.7 s, 가장 긴 창 7.1 s |

읽기 시간 비(on/off, BLAS 1, 겹침): B640 0.56, C640 0.51, B848 0.52, C848 0.58.

## 남은 것

- Jetson 측정: `tools/hwday/jetson_gpu_count.sh`. BLAS 기본 스레드 compare 와 Jetson 메모리·시간이 채택 근거다.
- 기본값을 켤지는 그 표와 `gpu_smoke` 1·3 프로세스 메모리를 보고 총괄이 정한다.
