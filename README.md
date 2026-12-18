# Fabless Intership Project

TOPST(D3-G, VCP-G, AI-G) 플랫폼을 기반으로 차량용 SoC 개발 환경을 구성하고, FreeRTOS를 적용하여 동작을 검증합니다.

**[개인 이력서](https://github.com/REDNeOnSpade/-)**

**[기획 및 추진 프로젝트(접근권한필요-접속요청 바람)](https://github.com/Fabless-Academy/FI-05-11_LYM-TC-PRJ-CORE)**

## 활동 내역
- WSL2 및 Ubuntu 기반 Linux 개발 환경 세팅
- 크로스 컴파일 툴체인 및 `FreeRTOS-VCP` 프로젝트 구성
- Git / GitHub을 활용한 환경 세팅 및 실습 기록 관리


<details>
  <summary><b>I2C / SPI / PDM 주변장치 제어 (1602 LCD, MAX7219 도트 매트릭스, B10K 가변저항)</b></summary>
  <br>

- **개발 환경**: Telechips TOPST (TCC70xx / VCP), C, MobaXterm
- **통신 및 제어 인터페이스**: I2C, SPI, PDM, GPIO

#### 1. 시스템 개요
- 임베디드 버스 프로토콜(I2C, SPI)을 활용해 외부 디스플레이 및 매트릭스 출력 모듈을 제어하는 기초 드라이버/애플리케이션 동작을 구현했습니다.

#### 2. 구현 내용
| 구성 요소 | 역할 및 구현 사항 |
| :--- | :--- |
| **I2C 1602 LCD 제어** | 루프 카운트 출력 및 일정 주기(3초) 화면 전환 로직 구현 |
| **SPI MAX7219 도트 매트릭스** | 도트 매트릭스 출력 제어 |
| **PDM B10K 가변저항** | 출력 조정 및 기록 |

가변저항 범위: 0~4095[Ω]
<img width="1917" height="1027" alt="ADC_Pot" src="https://github.com/user-attachments/assets/d8b5d5ae-3028-434f-a28f-d013d188bc4e" />



</details>

<details>
  <summary><b>Zonal Architecture 기반 D3-G ↔ VCP-G CAN 통신 및 구동·조향 제어</b></summary>
  <br>

- **개발 환경**: Telechips TOPST (D3-G / VCP-G, TCC70xx MCU BSP V1.0.0), FreeRTOS, C / Python, Qt
- **통신 및 제어 인터페이스**: CAN (Transceiver 연동), PDM/PWM, GPIO, UART (MobaXterm)

#### 1. 시스템 개요
- 상위 제어기(D3-G)에서 CAN 버스로 주행·조향 제어 명령을 송신하고, 하위 존 제어기(VCP-G)가 FreeRTOS 태스크 및 메시지 큐(`xQ_MotorSpeed`, `xQ_MotorWheel`)를 통해 DC 모터와 서보 모터를 실시간 제어하는 프로토타입을 구현했습니다.

#### 2. 구현 내용
| 구성 요소 | 역할 및 구현 사항 |
| :--- | :--- |
| **CAN 송수신 연동** | D3-G 측 `IPC_Example.py` 스크립트로 CAN 프레임 송신 및 트랜시버 경유 VCP-G 연동 구성 |
| **구동 모터 제어** | `MotorSpeedTask`, `ESC_SetAngle256`, `MotorA_Set` / `MotorB_Set` 기반 속도·듀티 및 방향 제어 |
| **조향 서보 제어** | `MotorWheelTask`, `ConfigureServoPWM` 기반 입력값 매핑 및 50Hz(20ms) PWM 펄스 출력 |

</details>

<details>
  <summary><b>CNN 경량화 및 정확도 튜닝 (MNIST)</b></summary>
  <br>

- **실습 환경**: Google Colab / TensorFlow (Keras)
- **실습 자료**: [Colab에서 열기](https://colab.research.google.com/drive/1Pohbtm0vZiJonpCf-VilCamU6s-Fud5W)


#### 1. 실험 개요
- 기본 3단 `Conv2D + MaxPool2D` 구조에서 모델 경량화(파라미터 수 최소화)를 시도하고, 극단적 축소 시 발생하는 학습 저하 원인을 분석하여 적정 균형점을 도출했습니다.

#### 2. 주요 트러블슈팅 및 실험 결과
| 모델 구성 | 총 파라미터 | 정확도(Acc) | 분석 내용 |
| :--- | :---: | :---: | :--- |
| **원본 모델** (`filters=32, k=3`) | 21,706개 | ~99% | 충분한 특징 추출로 높은 정확도 확보 |
| **극소형 모델** (`filters=1, k=3`) | 130개 | 11.24% | 채널 수 부족으로 Dying ReLU 발생 및 특징 표현력 한계로 무작위 예측 수준에 머묾 |
| **최소 유효 모델** (`filters=4, k=3`) | 706개 | 정상 수렴 | 최소한의 다중 필터 확보 및 입력 정규화(`1/255`)로 학습 정상화 |

#### 3. 핵심
- **Dying ReLU 방지**: 단일 필터(`filters=1`) 구조에서는 초기 가중치가 음수로 밀릴 경우 전체 활성값이 `0`이 되어 기울기 전파가 중단됨을 확인
- **정확도 확보 조건**: 다중 채널(`filters ≥ 4~16`)을 통한 특징 분리, 입력 데이터 정규화(`0~1` 스케일링), 라벨 형태에 맞는 손실 함수(`sparse_categorical_crossentropy`) 매칭이 필수적임

## 손글씨 기본 데이터
<img width="1448" height="650" alt="image" src="https://github.com/user-attachments/assets/d165ace9-18fc-4904-94fe-c2297cab9575" />

## 결과
<img width="1448" height="650" alt="image" src="https://github.com/user-attachments/assets/6191d68e-b306-4b32-b7ba-66e2f5fc0017" />

## 훈련 정확도
<img width="1010" height="470" alt="image" src="https://github.com/user-attachments/assets/6f9bf77d-6f01-4f38-a16e-9030ad49bf80" />


</details>

<details>
  <summary><b>NPU 다중 모델 병렬 추론 및 CAN-대시보드 통합 연동</b></summary>
  <br>

- **개발 환경**: Telechips TOPST (D3-G / AI-G, Zonal Education kit), C / Python, Qt

#### 1. 구현 목표
- NPU 추론 서버, AP 브리지 애플리케이션, CAN 통신, Qt 기반 클러스터 대시보드를 연결하여 실시간 AI 인지 결과가 차량 통신 및 HMI까지 전달되는 통합 파이프라인 구축

#### 2. 주요 수행 내용
- **Qt 대시보드 빌드 및 시나리오 설정 (`TOPST_DashBoard`)**
  - `qmake` 및 `make`로 대시보드 애플리케이션을 빌드·실행하고 `Scenario > Selection`으로 주행 시나리오 구성
- **NPU 다중 모델 병렬 추론 서버 구동 (`topst-nn-server`)**
  - TCP 프레임 입력 모드(`-i tcp`)로 `yolov8s_quantized`(객체 검출)와 `laneAF_quantized`(차선 인식) 두 모델을 동시에 추론하도록 설정
- **브리지 앱 연동 및 주기적 CAN 송신 (`Bridge_App/zonal_app.py`)**
  - 주행 영상 데이터(`test_01.mp4`, `test_02.mp4`)를 추론 서버로 스트리밍하고, 추론 결과를 받아 100ms 주기의 CAN 메시지(`--can-enable --can-period-ms 100`)로 송출 및 대시보드 시각화 연동

<img width="1400" height="1050" alt="KakaoTalk_20261127_144701985" src="https://github.com/user-attachments/assets/0e385cdd-c47b-46bc-9b67-552d46e88ec0" />

#### 3. 실행 파이프라인 요약

NPU 병렬 추론 서버 실행 (YOLOv8s + LaneAF)
```bash
./topst-nn-server -N yolov8s_quantized/ -N laneAF_quantized/ -i tcp
```

브리지 앱 실행 (영상 스트리밍 및 100ms 주기 CAN 출력 활성화)
```bash
sudo zonal python3 zonal_app.py --video splite_out/test_02.mp4 --can-enable --can-period-ms 100
```
</details>

[텔레칩스 개인 프로젝트](https://github.com/Fabless-Academy/FI-05-11_LYM-TC-PRJ-CORE)

[넥스트칩 팀 프로젝트(Dashboard Part)](https://github.com/Fabless-Academy/FI-05-T03-Project)

**추가 업데이트(첨부 폴더 참고)**

기존 팀 프로젝트에 사용된 대시보드에 지평선 및 도로 ROI 갱신기능, 최소 RPM 수치를 0으로 조정, 위협감지 시스템 추가
최좌측/좌측/중앙/우측/최우측 기준으로 영역을 나눈 후, 중앙에 가까워 질 시 경고문구 변경 UI 업데이트
- 안전 상태 시 SAFE TO PROCEED
- 차량 접근 시 VEHICLE APPROACHING WARNING
- 충돌 임박 시 CRASH IMMINENT WARNING

## Location
### PIXELPLUS


경기도 성남시 수정구 금토로 40번길 30
## Term
2026.11.16 - 2026.12.23



