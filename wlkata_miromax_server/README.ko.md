# wlkata_miromax_server

언어: [English](README.md) | [中文](README.zh-CN.md) | [한국어](README.ko.md)

WLKATA MiroMax 로봇 팔의 시리얼 서버입니다. GUI, MoveIt, 사용자 노드는 시리얼 포트를 직접 열지 않고 이 노드와 통신합니다.

실제 로봇 모드는 공식 Python SDK **wlkatapython 1.0.0**에 의존합니다.

실제 로봇 없이 GUI와 RViz 실행:

```bash
ros2 launch wlkata_miromax_server bringup_sim.launch.py
```

GUI, RViz, 실제 로봇 실행:

```bash
ros2 launch wlkata_miromax_server bringup_real.launch.py
```

시리얼 포트를 지정하려면:

```bash
ros2 launch wlkata_miromax_server bringup_real.launch.py serial_port:=/dev/ttyACM0
```

먼저 스위트 의존성을 설치하십시오. 설치 명령, 빌드, 하드웨어, 인터페이스 설명은 스위트 [README](../README.ko.md)를 참고하십시오.

## 라이선스

저작권은 WLKATA에 있습니다. Apache License 2.0. [LICENSE](LICENSE)를 참고하십시오. 라이선스 원문은 영어이며, 영어 텍스트가 기준입니다.
