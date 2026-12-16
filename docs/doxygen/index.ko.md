# pelib C API

전력전자와 제어를 위한 이식 가능한 C11 수치 라이브러리입니다.
**파일** 목록에서 공개 헤더를 선택하면 설정·상태·출력 자료형과 함수를
찾을 수 있습니다. 각 함수는 단위, 입력 조건과 실패 시 동작을 설명합니다.

- **신호 처리:** 스칼라 계산, 제한기, 램프, 센서 환산·보정과 NTC.
- **필터:** 1·2차 필터, SOGI, 독립 FLL과 합성 객체.
- **제어:** P/I/D 항, PI/PD/PID, 좌표 변환, PLL과 SVPWM.

객체의 저장 공간은 호출자가 소유합니다. 연산 전에 초기화하고 설정 변경에는
해당 API를 사용하십시오. 연산 실패 시 상태와 출력이 보존됩니다.
설정·객체·출력의 저장 공간은 각 함수의 계약에 따라 분리해야 합니다.
코어는 메모리를 동적으로 할당하거나 주변장치에 접근하지 않습니다.
취득, 실행 주기와 보호 동작은 응용 프로그램이 담당합니다.

`PELIB_ENABLE_F64`: binary64 공개 API를 활성화합니다. 사용 코드에도 동일한 설정을 적용하십시오.

`float`는 binary32, `double`은 binary64여야 합니다. F32와 F64 API는
서로 다른 자료형과 함수명을 사용합니다. F64 API를 제외하려면 라이브러리와
사용 코드에 모두 `PELIB_ENABLE_F64=0`을 정의하십시오. 이때도 계수 계산에는
binary64가 필요합니다. 이 문서는 두 정밀도를 모두 표시하며 배포하는 C28x
라이브러리는 F64 활성화·비활성화 구성을 각각 제공합니다.

## 빌드와 사용

```sh
cmake -S . -B build/host -DCMAKE_BUILD_TYPE=Release
cmake --build build/host --parallel
ctest --test-dir build/host --output-on-failure
```

CMake의 `pelib::pelib` 대상을 링크하거나 `pelib/pelib_<module>.h`를 포함하고
라이브러리와 표준 수학 런타임을 링크하십시오. 배포하는 C28x 라이브러리는
TI CGT 25.11.1.LTS, EABI, C11과 엄격한 부동소수점 모드를 사용합니다.
Debug/Release × F64 ON/OFF × softlib/fpu32/fpu64의 12개 구성 중 하나를 선택하십시오.
사용 코드의 설정도 일치해야 하며 FPU 구성은 해당 기능을 지원하는 MCU가 필요합니다. 실제 메모리 배치와 주변장치 연결은 응용에서 설정합니다.

현재 리비전의 개별 시험 결과와 대상 빌드·링크 근거는 @ref verification 에서
확인할 수 있습니다. 호스트 시험은 MCU 실행, 인터럽트 타이밍, 주변장치 동작이나
전력단 보호를 검증하지 않습니다.

[English](../en/index.html) · [다운로드](../index.html) ·
[소스와 통합 예제](https://github.com/uoohyo/c2000-pelib)

@ref control_blocks 에서 신호 흐름을, @ref code_relationships 에서 C 상태 소유·의존 관계를 확인하십시오. [PDF 다운로드](../pelib-ko.pdf).

제어 블록도는 실행 함수의 상세 설명 안에 표시됩니다. 자료형 페이지에는 Doxygen 멤버 관계도, 파일 페이지에는 헤더 의존 관계가 표시됩니다.
