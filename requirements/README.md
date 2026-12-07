# 재현용 Python lock

`model_py311.txt`는 CPython 3.11 / Linux x86_64 원격 모델 검사 전용 lock이다.
프로젝트 전체 머신 환경을 `pip freeze`한 파일이 아니다. `pyproject.toml`의 기본
의존성과 `test`, `model` extra를 2026-09-10에 해결한 뒤 실제 내려받은 wheel 하나씩의
SHA-256을 기록했다.

최초 해결 입력과 원본 wheel은 실행 기록
`artifacts/20260910T125341Z_remote_model_smoke_01/`에 보관했다. 입력 제약은 NumPy
2.4.6, pytest 9.1.0, MuJoCo 3.10.0, PyYAML 6.0.3, Pillow 12.2.0이었고,
`pip-compile --extra=model --extra=test` 결과에서 Linux x86_64 / CPython 3.11용
wheel을 선택해 해시를 고정했다. lock을 갱신할 때도 같은 대상에서 새 wheel을 별도
디렉터리에 다운로드하고 각 파일 해시를 확인한 뒤, 이 설명의 생성일과 입력 제약을
함께 갱신한다.

이미 준비된 Python 3.11 환경에는 다음처럼 설치한다.

```bash
python -m pip install --require-hashes -r requirements/model_py311.txt
python -m pip check
```

프로젝트 자체 wheel 또는 source snapshot은 이 lock과 별도로 설치·검증한다. 이
lock을 ARM64 Jetson, 다른 Python minor, ROS/Gazebo 컨테이너에 재사용하지 않는다.

## Jetson GPU 휠 (`jetson-gpu.txt`, `jetson-gpu-ctk.txt`)

Jetson(Orin Nano Super, JetPack 7.2.1, CPython 3.12, aarch64)의 `~/forklift/.venv` 에 read_frame GPU 경로용
CuPy 를 넣는 고정 목록이다. 이 두 파일은 venv 전체 lock 이 아니고 GPU 휠만 담는다. 그래서 반드시
`--only-binary=:all: --no-deps --require-hashes` 로 설치한다. 이렇게 하면 numpy 는 venv 의 2.5.5 그대로 남는다.
`jetson-gpu-ctk.txt`(NVRTC·runtime 휠)도 늘 같이 설치한다. 시스템 툴킷은 헤더·builtins 가 빠져 있을 수 있다.
설치는 `tools/hwday/jetson_gpu.sh install`(Jetson 에서는 `tools/hwday/gpu_setup.sh install`)로 하고, 단계와 근거는
`docs/plans/2026-12-07-read-frame-speed.md` 12 절에 있다.
해시는 2026-12-08 에 PyPI JSON 과 대조했고, `pip download --platform manylinux2014_aarch64 --python-version 3.12`
로 실제 휠을 받아 다시 확인했다. x86_64 나 다른 Python minor 에 재사용하지 않는다.
