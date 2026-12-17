# 소형 선점형 RTOS 스케줄러 — EDF

시스템 소프트웨어 과제 3. 제공된 Rate Monotonic 스케줄러(`rm_sched_hw.c`)를 EDF(Earliest Deadline First)로 고친 코드입니다.

- 소스: [`edf_sched_hw.c`](edf_sched_hw.c) (CPUlator에 그대로 붙여 넣어 실행하는 파일 하나)
- 고친 곳: `[과제 3] EDF` 주석이 붙은 네 곳 (`tcb_t`, `higher_prio`, `release_tasks`, `create_task`)과 `main`의 태스크 집합

## 실행 방법

1. https://cpulator.01xz.net/?sys=rv32-de10-lite 를 엽니다.
2. Editor의 Language를 **C**로 바꾸고 `edf_sched_hw.c` 전체를 붙여 넣습니다.
3. Settings → Debugging Checks에서 다음 다섯 항목을 끕니다.
   Interrupt clobbered sp, ra, or bad return / Interrupt clobbered a register / Interrupt handler executed too long / Interrupt nesting too deep / Memory access to unallocated stack space
4. Compile and Load (F5) → Continue (F3)

## 태스크 집합 고르기

파일 위쪽의 `#define TASK_SET` 값을 바꿉니다.

| TASK_SET | 집합 (주기/실행시간, 틱) | U |
|---|---|---|
| 1 | 24/5, 29/5, 34/6, 40/9 (과제 2의 집합 A) | 0.782 |
| 2 | 70/24, 80/20, 90/16, 105/17 (주기가 서로 배수가 아님) | 0.933 |
| 0 | 80/20, 40/8, 20/3, 10/1 (원본 기본 집합) | 0.70 |

## 과제 2 코드 (RM, 비교용)

`rm_과제2/` 폴더. 스케줄러 코드는 원본 그대로이고 main의 create_task 네 줄만 바꿨습니다.

| 파일 | 집합 (주기/실행시간, 틱) | U | RM 결과 |
|---|---|---|---|
| rm_sched_hw.c | 원본 (80/20, 40/8, 20/3, 10/1) | 0.70 | miss 없음 |
| rm_setA.c | 집합 A: 24/5, 29/5, 34/6, 40/9 | 0.782 | 틱 40에 태스크 4 miss |
| rm_setB.c | 집합 B: 60/14, 120/30, 120/29, 120/27 | 0.950 | miss 없음 |
