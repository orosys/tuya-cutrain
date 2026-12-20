# 빌드 · 플래싱 · 사용법

> v12.3.2는 가상 레일과 STM8 시뮬레이터에서 시험했습니다. v12.3.1은 실제 기판에서 이미지 기록과 Zigbee 설정을 검증했습니다. 레일 구동은 아직 검증하지 않았습니다. 아래에는 이전 버전에서 사용한 기판 작업 기록도 포함됩니다. 하드웨어 없이 시험하려면 [PC 모의시험](testing.md)부터 확인하세요. 전원을 인가하면 학습 동작이 시작될 수 있습니다.

역회전 시간은 v12.3.1 이상과 [Zigbee2MQTT 변환기](protocol.md#zigbee2mqtt-외부-컨버터)를 설치한 뒤 `clutch_release_ms`로 바꿀 수 있습니다. 변경할 때마다 기판을 다시 기록할 필요는 없습니다.

## 준비물

- ST-LINK V2 (SWIM), 기판 뒷면 SWIM 패드(PD1/SWIM, GND, NRST, VDD)
- 24V DC 전원 1.5A 이상 (헤드 AC 전원부는 분리)
- [SDCC](https://sdcc.sourceforge.net/) 4.6.0, [stm8flash](https://github.com/vdudouyt/stm8flash), libusb-1.0 (SWIM 도구용)

## 빌드

```sh
SDCC_BIN=/path/to/sdcc/bin ./firmware/build.sh
```

`build.sh`는 SDCC의 `--code-size`가 CODE 영역만 검사하는 문제 때문에 **벡터 + 초기화 데이터 + 코드 전체**가 8KB(0xA000) 안에 드는지 따로 검사합니다.
(개발 중 CODE는 8104B로 통과했지만 전체 이미지가 8287B여서 stm8flash가 거부한 일이 있었습니다.)

## 옵션 바이트 (최초 1회)

PC5를 TIM2_CH1로 쓰기 위해 OPT2 = 0x01, NOPT2 = 0xFE로 설정합니다.

```sh
stm8flash -c stlinkv2 -p stm8s003f3 -s opt -r opt-backup.bin     # 백업
python3 -c "d=bytearray(open('opt-backup.bin','rb').read()); d[3]=0x01; d[4]=0xFE; open('opt.bin','wb').write(d)"
stm8flash -c stlinkv2 -p stm8s003f3 -s opt -w opt.bin
stm8flash -c stlinkv2 -p stm8s003f3 -R
```

## 플래싱

```sh
stm8flash -c stlinkv2 -p stm8s003f3 -s flash -r backup.bin            # 현재 펌웨어 백업 (원래 투야 펌웨어는 읽기 보호로 불가)
stm8flash -c stlinkv2 -p stm8s003f3 -s flash -w firmware/build/curtain.ihx
stm8flash -c stlinkv2 -p stm8s003f3 -s flash -v firmware/build/curtain.ihx
stm8flash -c stlinkv2 -p stm8s003f3 -R                                 # 필수: 쓰기/검증 후 CPU가 정지 상태로 남음
```

- 플래싱 중 **기판 버튼을 누르지 마세요** (SWIM 핀 공유 → 쓰기 실패. 실패해도 다시 쓰면 됩니다).
- 학습값(EEPROM)은 플래싱해도 유지됩니다.
- 플래싱(SWIM 리셋) 직후에는 전원 인가 초기화가 자동 실행되지 않습니다. `ctl2 init`으로 실행할 수 있습니다.

## 이전 개발판의 설치 기록

1. 펌웨어와 옵션 바이트를 쓴 뒤 레일에 설치하고 전원을 넣습니다.
2. 3초 후 자동으로 양쪽 끝단을 찾아 학습합니다 (LED 1 Hz 깜빡임). 처음에는 닫힘 끝 → 열림 끝 → 닫힘.
3. Zigbee 페어링: Zigbee2MQTT "Permit join"을 켜고 버튼을 10초(딸깍 3번) 누른 뒤 놓습니다.
4. 열림/닫힘 방향이 반대면 버튼 6초(딸깍 2번) 또는 Zigbee2MQTT `reverse_direction`.

## 외부 제어 잭 (헤드 하단 RJ 잭)

DS82 판매 페이지의 잭 결선도를 따릅니다.

| 잭 핀 | 기능 |
|---|---|
| 1 | +24 V 출력 (외부 스위치·제어기 공통) |
| 2 | GND |
| 1+3 연결 | 한 방향 (시계) — 펌웨어에서 **열기** (기판 표기 OPEN/B, PA3) |
| 1+4 연결 | 반대 방향 (반시계) — 펌웨어에서 **닫기** (기판 표기 CLOSE/A, PA2) |
| 1+3+4 연결 | 정지 |

- 3번/4번 핀은 10 kΩ을 거쳐 MCU로 들어가고 기판에 풀다운(약 100 kΩ)이 있습니다. 그래서 **24 V가 들어오면 입력(HIGH)**입니다. GND에 붙이는 방식이 아닙니다. 내부 풀업을 끄면 평소에 LOW로 읽히는 것을 실기기에서 확인했습니다.
- 접점이 **새로 붙을 때** 끝까지 이동하고, 떼어도 계속 움직입니다(짧은 펄스로도 됨). 멈추려면 1+3+4입니다. 3+4에서 한쪽만 떼는 것은 무시합니다.
- 열기/닫기는 방향 반전 설정을 따릅니다. 3번이 닫기로 동작하면 방향 반전을 바꾸세요.
- 전원을 켤 때 이미 붙어 있던 접점은 기준 상태로만 기억합니다 (그 대신 전원 인가 초기화 실행).
- **릴레이 하나로 제어하기 (ESP 등):** 1c(SPDT) 릴레이의 COM을 1번, NO를 3번, NC를 4번에 연결하면 켜짐 = 열기, 꺼짐 = 닫기입니다. 전환할 때 생기는 수 ms 끊김은 디바운스(50 ms)보다 짧아 무시됩니다.
- 잭 입력에는 길게 누르기 메뉴가 없습니다. 설정은 기판 버튼으로만 합니다.

## 기판 버튼 (헤드 하단, LED 옆)

**끼임 차단 중에는 약 3초부터 누르고 있는 동안 모터가 움직이며 양 끝을 다시 찾습니다.** 버튼을 놓으면 출력이 꺼집니다. 먼저 장애물을 제거한 뒤 [하단 버튼 복구 조건](board-button.md)을 확인하세요. 아래 표는 차단이 없는 평상시 조작입니다.

| 조작 | 동작 |
|---|---|
| 짧게 (3초 미만, 뗄 때) | 토글: 열림 끝 → 닫기, 닫힘 끝 → 열기, 중간 → 마지막 반대 방향 |
| 이동 중 누름 | 정지 |

길게 누름 — 누르고 있으면 3초·6초·10초가 될 때마다 릴레이가 한 번씩 딸깍합니다:

| 누른 채 | 딸깍 | 그때 놓으면 | LED 확인 |
|---|---|---|---|
| 3초 | 1번째 | 목적지 감속 켜기/끄기 | 1.5초 켜짐 = 켜짐, 깜빡임 = 꺼짐 |
| 6초 | 2번째 | 방향 반전 | 깜빡임 |
| 10초 | 3번째 | Zigbee 페어링 | 2 Hz 깜빡임 (가입되면 꺼짐) |

평상시에는 전원 인가 초기화 또는 `ctl2 init`으로 양 끝을 탐색합니다. 중단된 차단 복구는 전원을 다시 넣어도 자동으로 계속하지 않습니다.

## LED

| 패턴 | 의미 |
|---|---|
| 꺼짐 | 대기 |
| 켜짐 | 이동 중 / 기판 버튼 누르는 중 |
| 빠른 깜빡임 | 끼임 정지 또는 고장 잠금. 고장 잠금은 버튼으로 해제 불가 |
| 1 Hz | 전원 인가 초기화 또는 차단 후 재학습 중 |
| 2 Hz | 페어링 중 |
| 1/2/3회 펄스 | 길게 누름 메뉴 단계 |

## SWIM 도구 `ctl2`

CPU를 멈추거나 리셋하지 않고 RAM 상태 블록(0x0280)을 읽고 씁니다.

v12.2부터 `ctl2 status`와 `watch`에 가장 최근에 차단된 이유와 위치가 남습니다. 예를 들어 `last_block=OVERLOAD@36`은 펌웨어가 36카운트 지점에 있다고 판단할 때 과부하로 차단됐다는 뜻입니다. 후속 명령으로 `why=BLOCKED`가 떠도 이 기록은 유지됩니다. 다음 차단이나 리셋 때 갱신 또는 삭제됩니다. 하단 버튼은 SWIM과 핀을 공유하므로 디버깅과 버튼 조작을 동시에 하지 마세요.

```
ctl2 status                 상태 한 번
ctl2 watch [초]             이동을 따라가며 출력
ctl2 open | close | stop | goto <0-100>
ctl2 init                   정상 대기 상태에서 전원 인가 초기화 실행
ctl2 flip | pair | report | clear | forget
ctl2 set <이름> <값>        설정 (docs/firmware.md 설정값 표), 예: set back 0 = 클러치 풀기 끔
ctl2 gpio [초]              GPIO 입력 변화 관찰 (핀 탐색용)
ctl2 poke <주소hex> <값hex> 레지스터 직접 쓰기 (주의)
```

출력 예 (일부 줄 생략):

```
IDLE   why=SOFT_END    pos=343 target=343 travel=346 pct=100 duty=0% hall=1 adc=0 flags=CAL POS OPEN=CCW opening seat speed=255 keys=0 zb[net=1 rx=61 tx=61 err=0 last=06 dp1=0]
 last move: run=2834ms edges=343 adc_max=4 coast_est=7 moves=12 bad_hall=0 tx_drop=0 reset=08 tick=10918
 cfg: load=16 hand=12 opts=handpull obstlock handassist bootinit slow init=0
```

## 시험 스크립트 (`tools/`)

`repro-hand.c`와 `verify-hand-stm8.py`는 [하드웨어 없이 실행하는 시험](testing.md)입니다. 아래 Zigbee2MQTT 스크립트는 실제 모터를 구동합니다. 시험용 기기만 지정하세요. 원격 연결에는 인증과 암호화를 사용하고 기기 주소와 자격 증명은 저장소에 기록하지 마세요.

Zigbee2MQTT 프론트엔드 웹소켓으로 **지정한 한 기기에만** 명령을 보냅니다.

```sh
pip install websocket-client
export DS82_DEVICE=<friendly_name 또는 IEEE>  Z2M_WS=ws://<host>:<port>/api
python tools/z2m.py open 50 close        # 명령 + 상태 출력
python tools/railtest.py 6               # 왕복·랜덤 위치·정지·역방향·중복 명령 시험 (ctl2 필요)
python tools/dirtest.py                  # reverse_direction 시험 (ctl2 필요)
```
