# Product

<!-- impeccable:product-schema 1 -->

## Platform

web

## Users

- **작업자 (Primary)**: 협동로봇(Hanwha HCR-3A) 셀 앞에서 3D 디지털 트윈 화면을 통해 물체 이송·장애물 배치·로봇 직접 조그/수치 제어·반복 작업을 수행하는 현장/실습실 오퍼레이터.
- **엔지니어 (Secondary)**: 카메라·캘리브레이션·준비 점검(D1~D8)과 6단계 경로 좌표 표·장비 상태를 진단하는 기술 담당자.
- **관리자 (Secondary)**: `demo_log.csv`·`app_log.csv` 누적 실행 기록과 성공률·소요 시간 요약을 확인하는 운영 담당자.

## Product Purpose

카메라 인식과 전신 충돌·IK 검증을 결합한 3D 디지털 트윈 HMI를 제공해, 작업자가 코드나 펜던트 수동 티칭 없이도 안전하게 로봇 자세를 제어하고 장애물을 편집하며 단일·반복 이송 작업을 실행할 수 있게 한다.

## Positioning

브라우저 3D 뷰와 Python 단일 진실 공급원(HCR-3A DH 역기구학·전신 링크/그리퍼 충돌 검사·실장비 `moveLinear` 안전 인터록)을 결합해, 시뮬레이션(`sim`)에서 즉시 검증·조그·반복 테스트한 작업 흐름을 실장비(`real`) 안전 규칙을 유지한 채 그대로 운영할 수 있다.

## Operating Context

- 로컬 PC(`127.0.0.1:8765`, `python code/D9/9_app.py sim|real`)의 밝은 실습실·작업장 조명 환경에서 데스크톱 모니터 또는 태블릿 터치 화면으로 장시간 조작한다.
- 3D 뷰포트가 화면의 주 작업 공간이며, 우측 패널은 좌측 경계의 물리 책갈피 탭 3장(`로봇` / `장애물` / `작업`)으로 전환되고 하단에는 항상 비상정지 확인 및 실행 바가 고정된다.

## Capabilities and Constraints

- 빌드 도구 없는 정적 HTML/CSS/Vanilla ES 모듈 + 로컬 Three.js(`code/D9/app/`).
- 모든 IK·충돌·작업 범위(`workspace_mm`, `z_min_mm`) 검증은 Python 백엔드(`twin_planner.py`, `9_app.py`)에서만 수행한다.
- `real` 모드에서는 안전 확인 없이 로봇을 움직이지 않으며(`moveLinear` + 비상정지 확인 필수), 단독 그리퍼 DO 출력은 비활성화한다.
- 바닥 IK 도달 불가 영역은 백엔드 캐시 맵(`ik_reach_map`)을 3D 작업대 바닥에 빨간 빗금으로 사전 표시한다.

## Product Principles

- **글보다 즉시 동작**: 긴 설명문 대신 실시간 수치·명확한 상태·1클릭 제어로 작업자가 3초 안에 다음 동작을 알 수 있어야 한다.
- **안전 상태의 즉각적 가독성**: 정상·경고·충돌·도달 불가·비상 실행은 색과 위치로 오해 없이 구분되어야 한다.
- **3D 직접 조작과 수치 정밀도의 조화**: 3D 드래그/클릭과 우측 패널의 고정폭 수치·조그 제어가 항상 동기화되어야 한다.
- **시뮬 민첩성과 실장비 안전의 일관성**: `sim`은 팝업 없이 매끄럽게 검증·조그하고, `real`은 동일한 화면 구조 안에서 안전 확인 게이트를 강제한다.

## Accessibility & Inclusion

- 한국어 HMI, 키보드 접근성(`role="tablist"`, 방향키 전환, `focus-visible`, `Delete`/`Backspace` 안전 가드), `prefers-reduced-motion` 존중, 고대비 텍스트 및 고정폭 숫자(`tabular-nums`).
