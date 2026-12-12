<div align="center">

# Singlecopter Attitude Control

### Slipstream Deflection Vane–Based Attitude Control for a Single-Rotor UAV

**후류 편향 베인을 이용한 단일 로터 무인기의 자세 제어**

![MATLAB](https://img.shields.io/badge/MATLAB-R2024a-0076A8)
![Simulink](https://img.shields.io/badge/Simulink-Control%20Model-ED8B00)
![ESP32](https://img.shields.io/badge/ESP32-Embedded%20Control-323232)
![C/C++](https://img.shields.io/badge/C%2FC%2B%2B-Firmware-00599C)
![Project](https://img.shields.io/badge/Project-Academic%20Prototype-2E8B57)

**2026 · Automatic Control Programming · Undergraduate Team Project**

### [🇰🇷 한국어](#한국어)　|　[🇺🇸 English](#english)

</div>

---

<div align="center">

## Prototype Demo / 실기체 시연



https://github.com/user-attachments/assets/bbeacfa7-b060-44e3-9814-79abd38c4254



</div>

---

## 한국어

### 초록

본 학부 팀 프로젝트에서는 4개의 후류 편향 베인을 갖춘 단일 로터 무인기(싱글콥터)의 자세 제어를 연구하였다. 일반적인 멀티콥터와 달리 여러 로터의 추력 차를 이용한 자세 제어가 어려우며, 특히 주 로터의 반토크가 요 방향 외란을 발생시키므로 공력 제어를 통해 대응할 필요가 있다.

MATLAB/Simulink에서 롤·피치 각도 추종, 요 각속도 제어, 구동기 동역학 및 베인 믹싱을 포함하는 이산시간 폐루프 자세 제어 모델을 개발하였다. 이후 이륙, 호버링, 전진, 제동 시나리오에 따른 기체 응답을 관찰하기 위해 MATLAB 기반 3D 시각화를 구성하였다. 제어 개념은 ESP32에서 C/C++로 구현하여 IMU 측정값, 조종기 입력, 구동기 출력, 보정 및 지상 시험 인터페이스와 통합하였다.

본 프로젝트는 비행 인증을 받은 제어기나 정량적으로 최적화된 제어기의 완성을 주장하기보다, **제어 시스템 모델링부터 임베디드 구현 및 프로토타입 평가까지의 공학적 개발 과정**에 중점을 둔다.

### 1. 프로젝트 개요

#### 연구 배경

싱글콥터는 하나의 주 로터를 사용하여 추력을 생성하는 비행체다. 일반적인 멀티콥터와 달리 여러 로터의 상대적인 추력 변화만으로 자세를 제어할 수 없으며, 단일 로터의 회전에 따른 기체 반토크(Reaction Torque)가 요 방향의 지속적인 외란으로 작용할 수 있다.

본 프로젝트는 로터 아래에 배치된 **4개의 후류 편향 베인**을 이용하여 후류의 방향을 변화시키고, 이를 통해 롤(Roll), 피치(Pitch), 요(Yaw) 방향의 제어 모멘트를 생성하는 방식을 학습하기 위해 진행하였다.

#### 프로젝트 목표

| 목표 | 설계 방향 |
| :--- | :--- |
| 자세 안정화 | 폐루프 제어를 통해 롤·피치 목표 자세를 추종하고 요 회전속도를 제어 |
| 반토크 대응 | 요 외란이 존재하는 조건에서 제어 응답을 관찰 |
| 제어기 모델링 | MATLAB/Simulink에서 제어기, 베인 변환, 서보 응답 및 기체 동역학을 분리하여 모델링 |
| 시각적 검증 | 시뮬레이션 신호를 이용한 3D 기체·조종 스틱 시연 |
| 임베디드 구현 | 시뮬레이션에서 설계한 제어 개념을 ESP32 기반 C/C++ 코드로 옮기고 실측 IMU 및 RC 입력과 통합 |
| 실물 프로젝트 | 기체 제작과 지상 검증을 통해 이론적 제어와 실제 하드웨어의 차이를 확인 |

> 핵심 목표는 완성형 자율비행기를 만드는 것이 아니라, **제어 이론 → 시스템 모델링 → 시뮬레이션 → 임베디드 구현 → 실기체 검증**으로 이어지는 개발 과정을 경험하는 것이다.

### 2. 제어 시스템 설계

#### 2.1 전체 제어 구조

```mermaid
flowchart TD
    A["RC 입력<br/>목표값"] --> B["자세 제어기"]
    B --> C["베인 믹서<br/>4개 명령"]
    C --> D["서보 모델<br/>구동 응답"]
    D --> E["베인 효과"]
    E --> F["기체 모델<br/>자세 응답"]
    F --> G["자세·각속도<br/>피드백"]
    G --> B
    H["로터 반토크<br/>외란"] -.-> F
```

제어기는 조종기로부터 목표값을 받아 측정된 자세 및 각속도와 비교하고, 오차를 줄이기 위한 제어 명령을 생성한다. 이후 베인 믹서와 서보 모델을 통해 기체의 응답을 계산하고, 결과를 다시 제어기로 전달하는 폐루프 구조를 사용하였다.

#### 2.2 축별 제어 개념

| 제어축 | 주요 제어 목표 | 피드백 상태 |
| :---: | :--- | :--- |
| Roll | 목표 롤 각도 추종 및 자세 안정화 | 롤 각도, 롤 각속도 |
| Pitch | 목표 피치 각도 추종 및 전후 방향 자세 변화 | 피치 각도, 피치 각속도 |
| Yaw | 원하지 않는 요 회전 억제 및 목표 요 각속도 추종 | 요 각속도 |

- 롤과 피치는 각도 오차에 기반한 PID 계열의 구조로 구성하였으며, 각속도 피드백을 통해 감쇠를 고려하였다.
- 요는 각속도 제어를 기본으로 하며, 3D 시연용 임시 모델에서 적분 및 방위 피드백을 추가한 경우도 비교할 수 있도록 구성하였다.
- 베인 명령의 포화와 서보 구동 응답을 모델에 포함하여 이상적인 즉시 응답만을 가정하지 않았다.
- 펌웨어의 롤·피치 제어에는 출력 포화에 따른 적분 누적을 제한하는 추적 기반 보정 개념을 반영하였다.

#### 2.3 Simulink 모델 구성

| 블록 | 역할 |
| :--- | :--- |
| `RC command` | 조종기 입력을 목표 자세 및 요 각속도 등의 참조 신호로 변환 |
| `Attitude Controller` | Roll / Pitch / Yaw Rate 제어기를 각각 구성하고 피드백 오차 계산 |
| `Vane Mixer` | 각 축의 제어 명령을 4개 베인에 대응하는 명령으로 변환 |
| `Servo Model` | 이산 전달함수 기반 서보 구동기 응답 모델링 |
| `Vane Effect` | 베인 변위에 따른 축별 제어 효과 모델링 |
| `Roll / Pitch / Yaw Plant` | 제어 입력과 감쇠를 반영한 축별 자세·각속도 동역학 |

이 모델은 개별 모듈의 역할을 확인할 수 있게 구성되어 있으며, 축마다 제어 응답을 비교하고 제어기와 구동기 모델을 독립적으로 학습할 수 있다.

### 3. MATLAB/Simulink 기반 시뮬레이션

#### 3.1 이산 제어 모델

- **개발 환경:** MATLAB R2024a 및 Simulink
- **솔버:** Fixed-step discrete
- **설계 샘플링 간격:** 5 ms (명목상 200 Hz)
- **모델 파일:** `singlecopter_control_Final.slx`

Simulink에서 기본 제어 블록을 이용하여 자세 제어와 기체 응답을 모델링하였다. 서보 모델을 별도로 구성한 것은 실제 구동기의 응답 지연이 제어 성능에 미치는 영향을 고려하기 위함이다.

#### 3.2 3D 비행 시연

`run_singlecopter_simulink_3d.m`은 Simulink의 신호 데이터를 이용하여 3D 기체의 자세, 위치 및 조종기 입력을 시각화한다.

| 시나리오 | 확인하고자 한 내용 |
| :--- | :--- |
| 초기 평형 상태 | 시연 시작 전 모델의 평형 응답 |
| 이륙 및 호버링 | 기준 고도에 대한 시각화 및 중립 자세 유지 |
| 지속적인 요 외란 | 잔류 반토크 조건에서 요 응답의 변화 |
| 전진 및 제동 | 피치 목표값 변화에 따른 자세·이동 응답 |
| 3D 애니메이션 | 자세, 베인 모델 및 조종 스틱 입력의 관계 |

시연 스크립트는 원본 SLX 모델을 직접 변경하지 않고 임시 사본을 생성하여 시연용 입력과 신호 기록을 구성한다. 요 관련 응답도 로그로 기록하여 최대 방위 오차 및 요 각속도를 확인할 수 있도록 작성하였다.

**모델 범위:** 3D 병진운동과 고도 유지 시각화는 자세 응답을 바탕으로 계산하는 단순화 모델이다. 실제 공력계수, 복잡한 유동장 및 모든 6자유도 결합효과를 검증한 고충실도 비행 시뮬레이터는 아니다. 시연에서 추가한 방위·고도 보정은 실제 펌웨어에 동일한 기능이 구현되었다는 의미가 아니다.

#### 3.3 시뮬레이션 실행

MATLAB R2024a와 Simulink가 설치된 환경에서 저장소의 [`simulation/`](./simulation/) 폴더를 현재 작업 폴더로 지정한다. SLX 모델과 MATLAB 스크립트는 이 폴더에 함께 들어 있다.

MATLAB Command Window에서 다음 함수를 실행한다.

```matlab
run_singlecopter_simulink_3d
```

원본 블록 다이어그램을 확인하려면 `singlecopter_control_Final.slx`를 Simulink에서 직접 연다. 3D 시연 스크립트는 해당 모델을 사용하여 시뮬레이션 및 애니메이션을 구성한다.

### 4. ESP32 기반 임베디드 구현

시뮬레이션에서 설계한 제어 개념을 실제 하드웨어와 연동할 수 있도록, 제어 계산과 입출력 처리 기능을 분리하여 C/C++로 구현하였다.

```mermaid
flowchart TD
    A["RC 입력"] --> C["참조 신호<br/>처리"]
    B["IMU<br/>가속도·각속도"] --> D["자세 추정"]
    C --> E["임베디드<br/>제어기<br/>C/C++"]
    D --> E
    E --> F["베인 출력<br/>처리"]
    F --> G["서보 구동기"]
    H["보정 및<br/>상태 확인"] -.-> E
    I["시리얼<br/>진단 출력"] -.-> H
```

#### 주요 구성 요소

| 항목 | 프로젝트 내 역할 |
| :--- | :--- |
| ESP32 | 센서·조종기 입력, 제어 계산 및 구동기 출력의 통합 |
| MPU-6050 계열 IMU | 가속도 및 각속도 측정 |
| 상보 필터(Complementary Filter) | 자이로와 가속도계의 정보를 결합한 롤·피치 추정 |
| RC 입력(CRSF) | 조종기 채널 데이터의 수신과 참조 신호 처리 |
| MCPWM | 서보 및 ESC에 대한 출력 인터페이스 |
| 독립 C 제어기 | 제어 계산과 상태를 하드웨어 처리부에서 분리 |
| Calibration / FlightGate | 센서·조종기·출력 보정, 준비 상태 및 모드 전이 관리 |
| Serial Diagnostics | 상태, 센서 및 제어 루프 관련 정보를 관찰하기 위한 진단 출력 |

펌웨어에서는 제어기 계산의 명목 샘플링 간격을 5 ms로 정의하였으며, 실제 실행 시간은 하드웨어 및 통신 처리에 따라 달라질 수 있다. 시뮬레이션 모델의 단순화된 상태와 실제 IMU 실측 상태를 구분하여 다루고, 지상 시험용 인터페이스와 정상 동작 모드를 분리하였다.

### 5. 개발 과정 및 검증

| 단계 | 수행 내용 | 결과물 |
| :---: | :--- | :--- |
| 01 | 단일 로터의 반토크 및 자세 제어 문제 정의 | 제어 목표 및 시스템 구성 정리 |
| 02 | 축별 제어기·베인 믹서·기체 모델 구성 | Simulink 폐루프 모델 |
| 03 | 서보 응답과 출력 제한 반영 | 이산 구동기 모델 및 제어 구조 |
| 04 | 자세 제어 시나리오 및 외란 반영 | 신호 기록, 3D 시연 스크립트 |
| 05 | 모델 기반 제어 개념의 임베디드 구현 | ESP32 C/C++ 펌웨어 |
| 06 | 센서, 조종기, 서보 및 실기체 통합 | 프로토타입 및 지상 시험 기능 |
| 07 | 제어 응답과 프로젝트 결과 정리 | 기말 프로젝트 발표 및 개발 결과 분석 |

#### 구현 및 평가 상태

- [x] Simulink 기반 자세 제어 모델 구성
- [x] 베인 및 서보 응답 모델링
- [x] 외란을 포함하는 3D 시연 코드 작성
- [x] ESP32용 제어기와 센서·RC·출력 처리 구현
- [x] 실기체 제작 및 프로젝트 시연 단계 수행
- [ ] 정량적인 실비행 로그를 이용한 모델-실기체 응답 비교
- [ ] 실제 공력 파라미터 식별 및 고충실도 비행 동역학 모델 검증

프로젝트에서 확인한 핵심 학습 성과는 제어기의 수학적 구조를 설계하는 것과 실제 하드웨어에서 센서 지연, 구동기 응답, 입력 보정 및 장비 상태를 함께 고려하는 것이 서로 다른 문제라는 점이다.

시뮬레이션과 임베디드 소스는 개발 결과물이며, 독립적으로 검증된 실비행 성능 수치나 인증 수준의 안전성을 주장하지 않는다.

### 6. 프로젝트 파일 구성

[펌웨어](./firmware/Singlecopter/)와 [시뮬레이션 파일](./simulation/)은 다음과 같이 구성되어 있다.

```text
Singlecopter-Attitude-Control/
├── README.md
├── firmware/Singlecopter/
│   ├── Singlecopter.ino
│   ├── singlecopter_controller.c
│   ├── singlecopter_controller.h
│   ├── Model.h
│   ├── Calibration.h
│   ├── FlightGate.h
│   └── LevelTrimCapture.h
└── simulation/
    ├── singlecopter_control_Final.slx
    ├── run_singlecopter_simulink_3d.m
    └── README.txt
```

| 파일 | 설명 |
| :--- | :--- |
| [`singlecopter_control_Final.slx`](./simulation/singlecopter_control_Final.slx) | 이산시간 폐루프 자세 제어 및 베인·서보·기체 모델의 최종 Simulink 모델 |
| [`run_singlecopter_simulink_3d.m`](./simulation/run_singlecopter_simulink_3d.m) | 모델 출력에 기반한 3D 비행 시나리오 및 조종 스틱 시각화 |
| [`Singlecopter.ino`](./firmware/Singlecopter/Singlecopter.ino) | ESP32의 전체 입출력과 자세 추정·제어 루프 통합 |
| [`singlecopter_controller.c`](./firmware/Singlecopter/singlecopter_controller.c)<br>[`singlecopter_controller.h`](./firmware/Singlecopter/singlecopter_controller.h) | 하드웨어 독립적인 C 제어기 구현 및 인터페이스 |
| [`Model.h`](./firmware/Singlecopter/Model.h) | 제어 관련 자료구조와 단순화된 모델 및 변환 함수 |
| [`Calibration.h`](./firmware/Singlecopter/Calibration.h) | 프로젝트 기체에 대한 보정 파라미터 |
| [`FlightGate.h`](./firmware/Singlecopter/FlightGate.h) | 동작 준비 상태 및 운용 모드 관리 로직 |
| [`LevelTrimCapture.h`](./firmware/Singlecopter/LevelTrimCapture.h) | 정지 상태의 롤·피치 기준 자세 수집 및 관리 |
| [`README.txt`](./simulation/README.txt) | MATLAB 시뮬레이션 실행 안내 |

> 발표용 PPT와 원본 제출 ZIP은 공개 저장소의 소스 구성에서 제외한다.

### 7. 개발 환경 및 외부 의존성

| 구분 | 환경 / 라이브러리 |
| :--- | :--- |
| 모델 기반 설계 | MATLAB R2024a, Simulink |
| 시각화 | MATLAB 3D Graphics |
| 임베디드 개발 | ESP32, Arduino framework, C/C++ |
| 센서 라이브러리 | [Adafruit_MPU6050](https://github.com/adafruit/Adafruit_MPU6050), [Adafruit Unified Sensor](https://github.com/adafruit/Adafruit_Sensor) |
| 하드웨어 API | [Arduino-ESP32](https://github.com/espressif/arduino-esp32), [ESP-IDF](https://github.com/espressif/esp-idf) |

외부 라이브러리는 각 공식 배포처의 조건을 따른다. MATLAB/Simulink 및 별도의 외부 라이브러리 원본은 이 프로젝트의 자체 개발 소스와 구분되며, 의존성의 라이선스는 해당 프로젝트에서 확인할 수 있다.

이 저장소는 학습 및 연구 포트폴리오를 위한 프로젝트 기록이다. 실제 하드웨어 적용 전에는 해당 기체, 센서 및 구동기의 특성에 대한 별도 검증이 필요하다.

### 8. 기여 및 프로젝트 정보

**프로젝트:** 자동제어 프로그래밍 기말 팀 프로젝트 (2026년 12월)

**권혁진 (Hyeokjin Kwon)** — 제어 시스템 모델링, MATLAB/Simulink 기반 자세 제어기 설계, 시뮬레이션 및 3D 시각화, 제어기와 임베디드 구현의 연계 검토.

실기체 제작·하드웨어 통합과 프로젝트 평가에는 팀원이 함께 기여하였다.

[↑ 언어 선택으로 돌아가기](#singlecopter-attitude-control) · [English version ↓](#english)

---

## English

### Abstract

This undergraduate team project investigates the attitude control of a single-rotor unmanned aerial vehicle (singlecopter) equipped with four slipstream deflection vanes. Unlike a conventional multirotor, the vehicle cannot rely on differential rotor thrust for attitude stabilization. In particular, rotor reaction torque creates a yaw disturbance that must be addressed through aerodynamic control.

A discrete-time closed-loop attitude-control model was developed in MATLAB/Simulink, incorporating roll and pitch angle tracking, yaw-rate control, actuator dynamics, and vane mixing. A MATLAB-based 3D visualization was added to study the vehicle response during a representative takeoff, hover, forward-motion, and braking sequence. The control concept was subsequently implemented in C/C++ on an ESP32, integrating IMU measurements, pilot commands, output generation, calibration, and bench-test interfaces.

The project emphasizes the engineering workflow from control-system modeling to embedded implementation and prototype evaluation, rather than a claim of a flight-certified or quantitatively optimized controller.

### 1. Project Overview

#### Background

A singlecopter generates thrust using a single main rotor. Unlike a conventional multirotor, it cannot control attitude through differences in thrust across multiple rotors. The reaction torque from the rotating main rotor can act as a persistent disturbance about the yaw axis.

This project investigates how **four slipstream deflection vanes** beneath the rotor can redirect its airflow to generate control moments about the roll, pitch, and yaw axes.

#### Project Objectives

| Objective | Design Approach |
| :--- | :--- |
| Attitude stabilization | Track desired roll and pitch angles and regulate yaw rate with closed-loop control |
| Reaction-torque response | Examine control response in the presence of a yaw disturbance |
| Controller modeling | Separately model the controller, vane mixing, servo response, and vehicle dynamics in MATLAB/Simulink |
| Visual evaluation | Visualize the simulated vehicle and pilot-stick inputs in 3D |
| Embedded implementation | Translate the control concept into ESP32-based C/C++ and integrate measured IMU and RC data |
| Physical prototype | Explore the differences between theoretical control and real hardware through prototype construction and ground evaluation |

> The aim is not to build a finished autonomous aircraft, but to experience the development workflow from **control theory → system modeling → simulation → embedded implementation → prototype evaluation**.

### 2. Control System Design

#### 2.1 Overall Control Architecture

```mermaid
flowchart TD
    A["RC input<br/>Reference"] --> B["Attitude<br/>controller"]
    B --> C["Vane mixer<br/>4 commands"]
    C --> D["Servo model<br/>Response"]
    D --> E["Vane effect"]
    E --> F["Vehicle<br/>plant"]
    F --> G["Attitude<br/>Rate feedback"]
    G --> B
    H["Rotor torque<br/>Disturbance"] -.-> F
```

The controller receives pilot reference commands, compares them with measured attitudes and angular rates, and calculates control commands to reduce tracking error. The vane mixer and servo model determine the vehicle response, which is fed back to the controller in a closed loop.

#### 2.2 Axis-Specific Control Concept

| Axis | Primary Control Objective | Feedback State |
| :---: | :--- | :--- |
| Roll | Track the desired roll angle and stabilize attitude | Roll angle and roll rate |
| Pitch | Track the desired pitch angle and control fore-aft attitude changes | Pitch angle and pitch rate |
| Yaw | Suppress unintended yaw rotation and track the desired yaw rate | Yaw rate |

- Roll and pitch use PID-family control structures based on attitude error, with angular-rate feedback to account for damping.
- Yaw uses rate control as its baseline. The temporary model used for the 3D demonstration also supports a case with additional integral and heading feedback.
- Vane-command saturation and servo response are included rather than assuming ideal instantaneous actuator behavior.
- The embedded roll and pitch controller incorporates tracking-based compensation to limit integral accumulation when the output saturates.

#### 2.3 Simulink Model Components

| Block | Function |
| :--- | :--- |
| `RC command` | Converts pilot inputs into reference signals such as desired attitude and yaw rate |
| `Attitude Controller` | Contains independent roll, pitch, and yaw-rate control subsystems |
| `Vane Mixer` | Maps axis-level control commands to the four vane commands |
| `Servo Model` | Represents actuator response using discrete transfer functions |
| `Vane Effect` | Models axis-specific control effects from vane displacement |
| `Roll / Pitch / Yaw Plant` | Models attitude and angular-rate dynamics with control input and damping |

The modular structure makes it possible to inspect individual subsystem behavior, compare the responses of the three axes, and study the controller and actuator model separately.

### 3. MATLAB/Simulink Simulation

#### 3.1 Discrete-Time Control Model

- **Development environment:** MATLAB R2024a and Simulink
- **Solver:** Fixed-step discrete
- **Design sample interval:** 5 ms (nominally 200 Hz)
- **Model file:** `singlecopter_control_Final.slx`

The attitude-control system and vehicle response were modeled using standard Simulink control blocks. A separate servo model was included to account for the effect of actuator response delay on control performance.

#### 3.2 3D Flight Demonstration

`run_singlecopter_simulink_3d.m` visualizes the vehicle attitude, position, and pilot-stick inputs using signal data from Simulink.

| Scenario | Evaluation Objective |
| :--- | :--- |
| Initial equilibrium | Observe the model's settling response before the demonstration |
| Takeoff and hover | Visualize tracking of a reference altitude and neutral attitude |
| Persistent yaw disturbance | Observe yaw response in the presence of residual reaction torque |
| Forward motion and braking | Examine attitude and translational response as the pitch reference changes |
| 3D animation | Visualize relationships among vehicle attitude, vane behavior, and pilot-stick inputs |

The demonstration script creates a temporary copy of the original SLX model to configure demonstration inputs and signal logging without modifying the original file. Yaw-related responses are logged so that maximum heading error and yaw rate can be examined.

**Model scope:** The 3D translational motion and altitude-hold visualization use a simplified model driven by simulated attitude responses. This is not a high-fidelity flight simulator validated against real aerodynamic coefficients, complex flow fields, or all coupled six-degree-of-freedom dynamics. Heading and altitude compensation added for the demonstration do not imply that identical functions are implemented in the physical firmware.

#### 3.3 Running the Simulation

In MATLAB R2024a with Simulink installed, set the repository’s [`simulation/`](./simulation/) directory as the current folder. It contains both the SLX model and the MATLAB script.

Run the following function in the MATLAB Command Window:

```matlab
run_singlecopter_simulink_3d
```

Open `singlecopter_control_Final.slx` directly in Simulink to examine the original block diagram. The 3D demonstration script uses this model for simulation and animation.

### 4. ESP32-Based Embedded Implementation

The control concept developed in simulation was implemented in C/C++ with separate control calculations and input/output processing so it could be integrated with physical hardware.

```mermaid
flowchart TD
    A["RC input"] --> C["Reference<br/>processing"]
    B["IMU<br/>Accel / Gyro"] --> D["Attitude<br/>estimation"]
    C --> E["Embedded<br/>controller<br/>C/C++"]
    D --> E
    E --> F["Vane output<br/>processing"]
    F --> G["Servo<br/>actuators"]
    H["Calibration<br/>Readiness"] -.-> E
    I["Serial<br/>diagnostics"] -.-> H
```

#### Major Components

| Component | Role in the Project |
| :--- | :--- |
| ESP32 | Integrates sensor and pilot inputs, control computation, and actuator outputs |
| MPU-6050 family IMU | Measures acceleration and angular velocity |
| Complementary filter | Estimates roll and pitch by combining gyroscope and accelerometer information |
| RC input (CRSF) | Receives pilot-channel data and processes reference signals |
| MCPWM | Provides an output interface for servos and the ESC |
| Standalone C controller | Separates control calculation and state from hardware-handling code |
| Calibration / FlightGate | Manages sensor, pilot-input, and output calibration, readiness, and operating-mode transitions |
| Serial diagnostics | Provides diagnostic information on status, sensors, and control-loop behavior |

The firmware defines a nominal 5 ms controller sample interval; actual execution timing can vary with hardware and communication processing. The implementation distinguishes simplified simulated states from physical IMU measurements, and separates ground-test interfaces from normal operating modes.

### 5. Development Process and Evaluation

| Stage | Work Performed | Deliverable |
| :---: | :--- | :--- |
| 01 | Define the single-rotor reaction-torque and attitude-control problem | Control objectives and system architecture |
| 02 | Develop axis-specific controllers, vane mixer, and vehicle models | Closed-loop Simulink model |
| 03 | Account for servo response and output limits | Discrete-time actuator model and control structure |
| 04 | Incorporate attitude-control scenarios and disturbances | Signal logging and 3D demonstration script |
| 05 | Implement the model-based control concept in embedded code | ESP32 C/C++ firmware |
| 06 | Integrate sensors, pilot inputs, servos, and the prototype | Prototype and ground-test interfaces |
| 07 | Organize controller responses and project findings | Final project presentation and engineering analysis |

#### Implementation and Evaluation Status

- [x] Developed a Simulink-based attitude-control model
- [x] Modeled vane behavior and servo response
- [x] Developed a 3D demonstration with an imposed disturbance
- [x] Implemented the ESP32 controller, sensor and RC inputs, and actuator-output interfaces
- [x] Constructed a physical prototype and conducted the project demonstration stage
- [ ] Quantitative comparison of simulated and physical responses using measured flight logs
- [ ] Identification of physical aerodynamic parameters and validation of a high-fidelity flight dynamics model

A major learning outcome was recognizing that designing the mathematical structure of a controller is distinct from accounting for sensor delay, actuator response, input calibration, and system readiness on physical hardware.

The simulation and firmware are academic development artifacts. No independently verified numerical flight-performance results or flight-certified safety claims are made.

### 6. Project File Structure

The repository contains the [firmware](./firmware/Singlecopter/) and [simulation files](./simulation/) shown below.

```text
Singlecopter-Attitude-Control/
├── README.md
├── firmware/Singlecopter/
│   ├── Singlecopter.ino
│   ├── singlecopter_controller.c
│   ├── singlecopter_controller.h
│   ├── Model.h
│   ├── Calibration.h
│   ├── FlightGate.h
│   └── LevelTrimCapture.h
└── simulation/
    ├── singlecopter_control_Final.slx
    ├── run_singlecopter_simulink_3d.m
    └── README.txt
```

| File | Description |
| :--- | :--- |
| [`singlecopter_control_Final.slx`](./simulation/singlecopter_control_Final.slx) | Final discrete-time closed-loop attitude-control model, including vane, servo, and vehicle models |
| [`run_singlecopter_simulink_3d.m`](./simulation/run_singlecopter_simulink_3d.m) | 3D flight scenario and pilot-stick visualization based on model outputs |
| [`Singlecopter.ino`](./firmware/Singlecopter/Singlecopter.ino) | ESP32 integration of input/output processing, attitude estimation, and the control loop |
| [`singlecopter_controller.c`](./firmware/Singlecopter/singlecopter_controller.c)<br>[`singlecopter_controller.h`](./firmware/Singlecopter/singlecopter_controller.h) | Hardware-independent C controller implementation and interface |
| [`Model.h`](./firmware/Singlecopter/Model.h) | Control data structures, simplified models, and transformation functions |
| [`Calibration.h`](./firmware/Singlecopter/Calibration.h) | Calibration parameters for the project vehicle |
| [`FlightGate.h`](./firmware/Singlecopter/FlightGate.h) | System readiness and operating-mode management logic |
| [`LevelTrimCapture.h`](./firmware/Singlecopter/LevelTrimCapture.h) | Acquisition and management of stationary roll and pitch reference attitude |
| [`README.txt`](./simulation/README.txt) | MATLAB simulation instructions |

> The presentation PPT and original submission ZIP are excluded from the public source repository.

### 7. Development Environment and External Dependencies

| Category | Environment / Library |
| :--- | :--- |
| Model-based design | MATLAB R2024a, Simulink |
| Visualization | MATLAB 3D Graphics |
| Embedded development | ESP32, Arduino framework, C/C++ |
| Sensor libraries | [Adafruit_MPU6050](https://github.com/adafruit/Adafruit_MPU6050), [Adafruit Unified Sensor](https://github.com/adafruit/Adafruit_Sensor) |
| Hardware APIs | [Arduino-ESP32](https://github.com/espressif/arduino-esp32), [ESP-IDF](https://github.com/espressif/esp-idf) |

External libraries are governed by the terms of their respective official distributions. MATLAB/Simulink and third-party libraries are distinct from the source code developed for this project; dependency license information is available in the linked upstream projects.

This repository documents an academic project for learning and research-portfolio purposes. Application to physical hardware requires separate evaluation of the vehicle, sensors, and actuators.

### 8. Contributions and Project Information

**Project:** Automatic Control Programming — final undergraduate team project (December 2026)

**Hyeokjin Kwon** — Control-system modeling, MATLAB/Simulink attitude-controller design, simulation and 3D visualization, and review of the transition from the control model to embedded implementation.

The team also contributed to physical prototype construction, hardware integration, and project evaluation.

[↑ Back to language selection](#singlecopter-attitude-control) · [한국어 버전 ↑](#한국어)

---

<div align="center">

**From Control Theory to Embedded Systems**

*An undergraduate engineering project exploring model-based attitude control and practical implementation.*

</div>

