# 코드 관계 {#code_relationships}

이 C 라이브러리는 상속을 사용하지 않습니다. 구조체는 값을 포함하여 상태를 소유하고, 함수는 공개 API를 호출하여 합성합니다. 아래 관계도는 빌드 시 현재 헤더·소스에서 추출합니다. F32 구조를 표시하며 F64는 동일한 소유 관계를 갖습니다.

## 모듈 의존성

<img src="diagrams/modules.svg" alt="Module dependencies">

점선 A → B는 A의 헤더 또는 구현이 B의 공개 헤더를 직접 포함함을 뜻하며 함수 호출이나 실행 순서 자체를 나타내지는 않습니다. 모든 모듈의 공통 상태·수치 형식 계약인 pelib_status.h는 반복 간선을 줄이기 위해 생략했습니다.

## 상태 소유 관계

채워진 마름모는 소유 객체 쪽에 위치합니다. 선 위의 이름은 실제 구조체 멤버입니다. 설정 사본과 스칼라 이력은 생략하고 포함된 상태 객체·각도 값만 표시합니다. 포인터 참조·호출 관계를 소유 관계로 취급하지 않습니다.

### pelib_sensor

<img src="diagrams/owns_sensor.svg" alt="pelib_sensor state ownership">

@ref pelib_sensor.h

### pelib_filter

<img src="diagrams/owns_filter.svg" alt="pelib_filter state ownership">

@ref pelib_filter.h

### pelib_pid

<img src="diagrams/owns_pid.svg" alt="pelib_pid state ownership">

@ref pelib_pid.h

### pelib_pll

<img src="diagrams/owns_pll.svg" alt="pelib_pll state ownership">

@ref pelib_pll.h

## 공개 API 합성 경로

| 호출자 | 직접 사용하는 공개 연산 |
| --- | --- |
| @ref stepSensorF32 | @ref stepLpf1F32 |
| @ref stepPidCtrlF32 | @ref computePTermF32, @ref stepITermF32, @ref stepDTermF32 |
| @ref stepSogiFllF32 | @ref stepSogiF32, @ref stepFllF32, @ref updateSogiFrequencyF32 |
| @ref stepDsogiFllF32 | @ref stepSogiF32 × 2, @ref extractSequenceF32, @ref stepFllF32, @ref updateSogiFrequencyF32 × 2 |
| @ref stepPllF32 | @ref stepPiCtrlF32, @ref stepLpf1F32, @ref limitF32 |
| @ref stepSogiPllF32 | @ref stepSogiF32, @ref stepSrfPllF32, @ref updateSogiFrequencyF32 |
| @ref stepDsrfPllF32 | @ref parkF32, @ref parkNegativeF32, @ref decoupleRotatingSinCosF32, @ref stepLpf1F32 × 4, @ref stepPllF32 |

소유 관계도와 제어 블록도를 함께 읽으면 객체 배치와 신호 연결을 구분할 수 있습니다. 응용은 독립 SOGI·FLL 인스턴스를 직접 연결하거나 제공된 합성 객체를 선택할 수 있습니다.
