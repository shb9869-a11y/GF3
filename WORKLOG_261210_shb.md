# GF3 작업 기록 — 브랜치 `261210_shb`

작업: 손희범 (with Claude) · 기간: 2026-12-10 ~ 2026-12-18
기반 브랜치: `GF3_USBcontrol01` (main은 건드리지 않음)

목표: 홍콩 현장에서 디버그하고 컨트롤할 수 있도록, 양팔(모터 1–12) Teensy 펌웨어와
PC 컨트롤 프로그램(카메라 트래킹 → 시뮬레이터 → 실제 로봇 동기화)을 완성한다.

---

## 1. 모터 구성 (robot-hospital 기준)

| 팔 | CAN 버스 | Moteus ID | 펌웨어 인덱스 |
|---|---|---|---|
| 왼팔 | Bus 1 | 1–6 | M1–M6 |
| 오른팔 | Bus 2 | 7–12 | M7–M12 |

- 관절: M1/M7 = 어깨 앞뒤(Z), M2·M3 / M8·M9 = 어깨 X·Y, M4·M5 / M10·M11 = 팔꿈치 디퍼런셜(X 비틀기, Y 굽힘), M6/M12 = 손목.
- 4–6, 10–12번: 홍콩 현장은 C1 기판 + 5008 또는 4108 (robot-hospital 실행 시 선택).
- 목 13/14는 미구현.
- 모든 모터는 robot-hospital로 펌웨어 업데이트(0x010100, moteus-fw-1.2.1) → conf 업로드까지 진행.
  캘리브레이션은 외부 엔코더 없이 진행하고, 0점은 로봇에 결착한 뒤 잡는다.

## 2. Teensy 펌웨어 (`src/`, `platformio.ini`)

- 양팔 제어: Bus1 왼팔, Bus2 오른팔. 오른팔 ID를 7–12로 변경 (`config.h`, 주석 포함).
- `platformio.ini`: Moteus Arduino 라이브러리 1.0.2를 GitHub에서 받음, Windows 포트 자동 감지.
- M7 방향 반전: `SingleMotorConfig.invert_direction` 추가, M7만 `true`.
  목표값·현재값·텔레메트리·디스플레이가 모두 같은 방향을 따름 (`controlDirectionForMotor()`).
- 팔꿈치 외부 엔코더 실험(`motor_uses_external_encoder_primary=false`)은 되돌림.
- ⚠️ 이 브랜치의 펌웨어는 PlatformIO로 컴파일·업로드해서 확인해야 함.

## 3. 컨트롤 프로그램 (`Host/usb_control_gui.py`)

실행:
```
C:\Users\woozo\moteus-env\Scripts\activate
cd C:\Users\woozo\Documents\GitHub\GF3\Host
python usb_control_gui.py
```

### 카메라 트래킹
- 소스 선택: **BodyTracker3D**(기본) / Webcam(MediaPipe).
  - BodyTracker3D: `~/Desktop/BodyTracker3D` (환경변수 `BODYTRACKER3D_DIR`로 변경 가능).
    컨트롤 프로그램이 서버를 자동 실행(창 없음, 로그 `server_from_gf3.log`)하고, 끌 때 같이 종료.
    WebSocket `ws://127.0.0.1:8765`의 3D world landmark 사용. 미리보기 960px / JPEG 85.
- 양팔 동시 추적 (Drive arm 기본 `LR`): 로봇 왼팔 ← 사람 오른팔, 로봇 오른팔 ← 사람 왼팔(미러).
- **0점 = T자세(양팔을 옆으로 벌린 상태)**. 여기서 팔을 내리고 올린다.
- Shoulder Y 매핑 (실제 로봇 기준, + = 내림 / − = 올림):
  `Sh Y In Min` 20(팔 위) → −90, `Sh Y In Zero` 90(T자세) → 0, `Sh Y In Max` 180(팔 아래) → +90.
- M1/M7(앞뒤): 3D 모드에서는 팔의 앞쪽 성분으로 swing 계산, 2D 모드에서는 화면상 팔 길이 단축(foreshortening).
  신뢰도 < 0.55면 0으로, 속도 제한(`Sh Z Max deg/s` 60), 기본은 뒤로 안 감(`Sh Z Allow Back` 0), `Sh Z Gain` −1.
  몸을 옆으로 돌리면 0 유지.
- 팔꿈치: 2D/3D 혼합 (팔이 카메라를 향할 때 3D 비중 증가).
- **Calibrate T-pose** 버튼: 3초 카운트다운 → T자세를 0.5초 유지하면 캡처(최대 10초 대기).
  팔별 0점 오프셋, `Sh Y In Zero`, swing 기준 길이를 잡고 슬라이더·시뮬레이터를 T자세로 맞춤.

### 시뮬레이터 (`Host/arm_simulator.py`)
- GF-3 모양(기둥, 가슴, 머리, 손) 3D 표시, 보기 전용.
- `SHOULDER_LIFT_SIGN = +1` (2026-12-18 실제 로봇과 대조해서 확정).
- `ELBOW_STRAIGHT_AT = 100` (Elbow Y 100 = 팔 펴짐).

## 4. robot-hospital (별도 저장소, 이 브랜치에는 포함 안 됨)

노트북 `C:\Users\woozo\Documents\GitHub\robot-hospital` 에서 수정한 내용:
- Windows 통신 수정, `retarget(can_id)`, drain 타임아웃.
- `factory_reset_keep_id`: `conf default` 후 ID가 1로 바뀌어도 원래 ID로 바로 다시 붙음.
- 캘리브레이션 중 외부 엔코더 설정을 잠시 끄고 끝나면 복원 (외부 엔코더 없이 캘리브레이션이 기본).
- 4–6, 10–12번: `small_c1_4108_24v` / `c1_5008_24v` 중 선택 (`--profile`로 지정 가능).
- `aux2_encoder_fix.cfg` 공통 레이어 추가, 레지스트리 태그 중복 방지.
- 테스트 52개 통과.

알려진 문제(권병준 쪽 전달용):
- 캘리브레이션 후 verify에서 PLL 값 1개 불일치 → 정상으로 간주하고 진행.
- `--tag` 없이 verify 하면 "❌ None" 출력.
- 펌웨어 업로드 중 "Writing config 0%"에서 멈추는 경우 있음 (전원 재투입 → ID 확인 → 재실행).
- Moteus fault 96–103은 "제한 걸림" 표시인데 Teensy 코드는 오류로 취급함 (미수정).

## 5. 남은 일

- [ ] Teensy 펌웨어 컴파일·업로드 후 확인 (M7 반전, 오른팔 ID 7–12).
- [ ] 로봇에서 방향 확인: M1/M7 앞뒤, Elbow Y 100 = 펴짐인지.
- [ ] 외부 엔코더 다시 연결 후 팔꿈치 디퍼런셜 확인 (없으면 M4/M5, M10/M11 NaN + DIFF-STUCK).
- [ ] 6번 모터: 팬 연결 후 재시험 (팬이 빠진 채 과열됨). 12번, 7번 설정 마무리.
- [ ] 오른팔 부호 / 0점 / 리밋 캘리브레이션.
- [ ] robot-hospital 레지스트리 태그 정리.
