---
version: 1
slug: "code-d9-app-index-html"
primary_target: "code/D9/app/index.html"
related_targets: ["code/D9/app/app.css"]
---

# Surface Brief — D9 협동로봇 작업자 디지털 트윈 HMI

- **Scope**: `code/D9/app/index.html`, `code/D9/app/app.css` (작업자 3D 워크벤치 중심 리디자인, 엔지니어·관리자 공통 토큰 조화)
- **Visitor Mode**: Operate (code-led)
- **Audience & Task**: 밝은 실습실·현장 조명 아래 HCR-3A 협동로봇 오퍼레이터가 3D 화면과 우측 책갈피 패널로 로봇 직교/관절 조그·수치 이동, 장애물 본체 드래그/수치/삭제, 순서·자동 수거 반복 작업을 안전하게 수행한다.

## Direction contract

- **THESIS**: 작업자 화면은 설명문을 읽는 문서가 아니라 3D 작업대가 주도하고 우측 경계의 물리 책갈피 3장(`로봇` / `장애물` / `작업`)이 필요한 제어기만 즉시 펼쳐 주는 정밀 로봇 티치 펜던트 워크벤치다. 구형 다단 카드 스택과 상단 장식 배지·아이브로우를 전면 거부한다.
- **OWN-WORLD**: 밝은 작업장 조명에 맞춘 쿨 뉴트럴 라이트 표면(`#f4f6f8` 스테이지, `#ffffff` 제어 패널, `#f8fafc` 계측 트레이), 슬림 다크 슬레이트 헤더(`#0f172a`), 1px 헤어라인 구분(`#dce3eb`), 단일 정밀 블루 포인트(`#0284c7`), 안전·비상·충돌·IK 불가 전용 시그널 레드(`#dc2626`), 모든 좌표·관절 수치 고정폭 모노스페이스(`tabular-nums`), 통일된 1.75px 선형 SVG 아이콘 시스템.
- **STORY**: 오퍼레이터는 화면을 열자마자 3D 작업대 위 물체·장애물·빨간 IK 불가 구역을 한눈에 파악하고, 좌측 책갈피를 눌러 로봇 자세 조그/수치 이동·장애물 직접 편집/삭제·순서/자동 수거 반복을 망설임 없이 실행하며 하단 고정 안전 바로 최종 확정한다.
- **FIRST VIEWPORT**: 상단 50px 헤더 아래 좌측 전체(1fr)를 3D 캔버스·상단 플로팅 도구/시점 바·하단 재생 바·좌하단 IK 범례가 채우고, 우측 388px 패널 왼쪽 경계에 세로 인덱스 책갈피 3장(`로봇`, `장애물`, `작업`)이 밀착 돌출되며, 우측 하단에 안전 확인란과 시그널 레드 실행 버튼(`#op-go`)이 고정된다.
- **FORM**: Operate code-led split-workbench with left-edge physical index bookmarks (`seed: none (pinned)` — user pinned: "3개 탭 분리... A형식 좌측 세로 인덱스 책갈피", "로봇/장애물/작업", "모던 정밀 제어기 스타일").
- **FINISH**: unreviewed and undocumented is unfinished; this build ends with the finish review, the verdict, DESIGN.md, and every shipping raster carrying its provenance
