# 제어 블록도 {#control_blocks}

사각형은 연산·전달 블록, 원은 합산점, z⁻¹은 한 표본 지연입니다. 실선은 값 흐름, 점선은 설정·다음 표본 피드백·명시적 적용을 뜻합니다. 그림은 수학적 구조를 설명하며 API의 유효성 검사·포화·실패 계약은 각 함수 설명을 따릅니다. F32를 대표로 표시하며 활성화된 F64에도 같은 구조가 적용됩니다.

블록은 연속시간 근사가 아닌 구현된 이산 연산을 기준으로 합니다. 직교·위상 기호와 수식은 두 언어에서 동일합니다.

## 스칼라 유틸리티 {#block_util}

<img src="diagrams/util.svg" alt="스칼라 유틸리티">

실수·정수 매핑은 두 끝점을 연결합니다. 정수 매핑은 0 방향으로 절삭하며, 별도 양자화 연산은 포화와 0 방향 절삭을 적용합니다. 상수에는 실행 블록이 없습니다.

@ref pelib_util.h · @ref mapF32

## 제한과 주기 래핑 {#block_limit}

<img src="diagrams/limit.svg" alt="제한과 주기 래핑">

상한·하한 전용 제한은 한쪽 경계만 사용합니다. 래핑의 상한은 제외하고 포화 제한은 양 끝점을 포함합니다.

@ref pelib_limit.h · @ref limitF32

## 비대칭 변화율 램프 {#block_ramp}

<img src="diagrams/ramp.svg" alt="비대칭 변화율 램프">

목표와 이전 출력의 차이 부호로 상승·하강 변화율을 선택하며 목표를 지나치지 않습니다.

@ref pelib_ramp.h · @ref stepRampF32

## 센서 환산·보정·NTC {#block_sensor}

<img src="diagrams/sensor.svg" alt="센서 환산·보정·NTC">

보정은 독립된 쌍선형 1차 필터와 명시적 표본 수를 사용합니다. 결과 오프셋은 setSensorOffsetF32로 적용합니다. NTC 환산은 물리 전압과 베타 모델 매개변수를 사용하며 표본을 직접 취득하지 않습니다.

@ref pelib_sensor.h · @ref stepSensorF32

## 지수형 LPF1 {#block_lpf}

<img src="diagrams/lpf.svg" alt="지수형 LPF1">

매칭 극점 계수는 쌍선형 1차 필터 계열과 구분됩니다. 초기화 시 이전 출력은 0입니다.

@ref pelib_filter.h · @ref stepLpf1F32

## 쌍선형 LPF1·HPF1·APF1 {#block_first_order}

<img src="diagrams/first_order.svg" alt="쌍선형 LPF1·HPF1·APF1">

동일한 점화식과 이력 자료형을 공유합니다. 차단 주파수에 사전 왜곡을 적용하며 시드 설정으로 이전 입력·출력을 지정합니다.

@ref pelib_filter.h · @ref stepFirstOrderF32

## 2차 필터와 사용자 계수 {#block_biquad}

<img src="diagrams/biquad.svg" alt="2차 필터와 사용자 계수">

LPF2·HPF2·BPF2·노치·APF2는 직접형 I을 공유합니다. 대역 경계 설계와 사용자 계수도 같은 상태를 사용합니다. 피드백 계수 a1·a2는 빼며, 계수 갱신은 이력을 보존합니다.

@ref pelib_filter.h · @ref stepBiquadF32

## 독립 SOGI {#block_sogi}

<img src="diagrams/sogi.svg" alt="독립 SOGI">

두 이산 전달 경로는 분모를 공유합니다. 공개 주파수 갱신 API는 이력을 지우지 않고 계수를 변경합니다. 직교 출력은 중심 주파수에서 위상이 지연됩니다.

@ref pelib_filter.h · @ref stepSogiF32

## 독립 FLL {#block_fll}

<img src="diagrams/fll.svg" alt="독립 FLL">

FLL은 SOGI를 소유하지 않고 오차 곱과 신호 전력을 입력받습니다. 전력은 적응 여부만 결정하며 오차를 나누는 데 사용하지 않습니다. 저전력에서는 이전 주파수를 유지합니다.

@ref pelib_filter.h · @ref stepFllF32

## SOGI-FLL 합성 {#block_sogi_fll}

<img src="diagrams/sogi_fll.svg" alt="SOGI-FLL 합성">

검출기가 독립 SOGI·FLL 연산을 연결합니다. 주파수 갱신은 다음 표본부터 적용하며, 합성 연산 실패 시 일부 상태만 반영하지 않습니다.

@ref pelib_filter.h · @ref stepSogiFllF32

## DSOGI-FLL과 정상·역상 분리 {#block_dsogi_fll}

<img src="diagrams/dsogi_fll.svg" alt="DSOGI-FLL과 정상·역상 분리">

두 SOGI가 하나의 FLL을 공유합니다. 정상·역상 분리는 extractSequenceF32로 독립 호출할 수도 있습니다. 그림의 d·q는 회전 좌표가 아니라 SOGI 동상·직교 출력입니다.

@ref pelib_filter.h · @ref stepDsogiFllF32

## 독립 P·I·D 항 {#block_pid_terms}

<img src="diagrams/pid_terms.svg" alt="독립 P·I·D 항">

I는 자체 한계와 시드 값을 갖습니다. D는 오차 또는 음의 측정값 등 별도 입력을 받으며 선택적 LPF는 공통 필터 구현을 사용합니다.

@ref pelib_pid.h · @ref computePTermF32

## P·PI·PD·PID 합성 {#block_pid}

<img src="diagrams/pid.svg" alt="P·PI·PD·PID 합성">

P는 P, PI는 P+I, PD는 P+D, PID는 전체 항을 사용합니다. 이득·보정은 매 호출 입력입니다. 적분 한계와 선택적 최종 출력 한계는 독립적입니다. 조건부 적분은 이득을 곱한 적분 변화량으로 판단합니다. 간단한 stepPiF32 API는 자체 한계·와인드업 방지 계약을 가진 별도 PI 상태입니다.

@ref pelib_pid.h · @ref stepPidCtrlF32

## 간단 PI {#block_pi}

<img src="diagrams/pi.svg" alt="간단 PI">

간단 PI는 하나의 스칼라 적분 상태를 소유하며 독립 적분 한계나 출력 이득·보정 입력은 없습니다.
후보 출력이 한계를 넘고 적분 증가량이 포화를 심화하면 증가량을 거부한 뒤 최종 출력을 제한합니다.
설정 가능한 PI 합성과 구분되는 별도 API입니다.

@ref pelib_pid.h · @ref stepPiF32

## 좌표·각도·정규화 {#block_frame}

<img src="diagrams/frame.svg" alt="좌표·각도·정규화">

좌표 변환은 상태를 소유하지 않는 값 연산입니다. 각도 갱신은 각도 값을 명시적으로 입력·출력합니다. 선간 전압 복원은 공통 모드를 0으로 가정합니다. 회전 좌표 디커플링도 각도 또는 미리 계산된 삼각함수를 받는 독립 API를 제공합니다.

@ref pelib_frame.h · @ref clarkeF32

## 검출기 독립 PLL {#block_pll}

<img src="diagrams/pll.svg" alt="검출기 독립 PLL">

PI 출력은 각주파수 보정값입니다. LPF 처리 후 Hz로 환산하고 공칭 주파수를 더합니다. 위상 출력은 다음 표본의 값입니다.

@ref pelib_pll.h · @ref stepPllF32

## SRF-PLL·SOGI-PLL {#block_srf_sogi_pll}

<img src="diagrams/srf_sogi_pll.svg" alt="SRF-PLL·SOGI-PLL">

SRF-PLL은 α·β 입력부터 시작하며 SOGI-PLL은 단상 입력용 SOGI를 앞에 연결합니다. 진폭 임계값 미만에서는 보정 상태를 유지하고 유지된 주파수로 위상을 계속 진행합니다.

@ref pelib_pll.h · @ref stepSogiPllF32

## DSRF-PLL {#block_dsrf_pll}

<img src="diagrams/dsrf_pll.svg" alt="DSRF-PLL">

디커플링은 이전에 필터링한 반대 상순 값을 사용합니다. 검출기는 현재 디커플링된 정상 q를 필터링된 정상 크기로 나눕니다. 입력과 정상 크기가 모두 임계값을 만족해야 하며 네 필터와 루프 상태는 함께 반영됩니다.

@ref pelib_pll.h · @ref stepDsrfPllF32

## SVPWM·3고조파 주입 {#block_svpwm}

<img src="diagrams/svpwm.svg" alt="SVPWM·3고조파 주입">

정지 좌표 입력은 역 Park를 생략하며 회전 좌표 입력은 spaceVectorRotatingF32를 사용합니다. SVPWM과 thirdHarmonicInjectionF32는 직렬 단계가 아니라 별도 선택입니다. 두 방식 모두 정규화 듀티와 포화 표시를 반환합니다.

@ref pelib_svpwm.h · @ref spaceVectorStationaryF32
