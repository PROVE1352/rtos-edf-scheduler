/* 시스템 소프트웨어 과제 3: 소형 선점형 RTOS 스케줄러 - EDF 판 (RISC-V, DE10-Lite)
 *
 * 원본 rm_sched_hw.c (Rate Monotonic) 를 EDF (Earliest Deadline First) 로 고친 파일이다.
 * 고친 곳은 "[과제 3] EDF" 주석이 붙은 네 곳과 main 의 태스크 집합뿐이다.
 *   1. tcb_t          : 지금 하는 일의 절대 deadline 을 담는 deadline 필드 추가
 *   2. higher_prio()  : 비교 기준을 주기(period) 에서 절대 deadline 으로 변경
 *   3. release_tasks(): 새 일이 생길 때마다 deadline = release 틱 + 주기 로 갱신
 *   4. create_task()  : 첫 일(틱 0 에 release) 의 deadline = 주기
 * pick_task, tick, trap_handler, 문맥 교환 코드는 그대로다.
 * "준비된 태스크 가운데 우선순위가 가장 높은 것을 고른다" 는 틀은 같고,
 * "높다" 의 기준만 바뀌기 때문이다.
 *
 * 태스크 집합은 아래 TASK_SET 값으로 고른다. (main 참고)
 *
 * 실행 방법
 *   1. https://cpulator.01xz.net/?sys=rv32-de10-lite 를 연다.
 *   2. Editor 창의 Language 를 C 로 바꾸고, 이 파일 전체를 붙여 넣는다.
 *   3. Settings 의 Debugging Checks 에서 다음 다섯 항목의 체크를 끈다. (끄지 않으면 실행 직후 멈춘다)
 *        - Interrupt clobbered sp, ra, or bad return
 *        - Interrupt clobbered a register
 *        - Interrupt handler executed too long
 *        - Interrupt nesting too deep
 *        - Memory access to unallocated stack space
 *   4. Compile and Load (F5) 를 누른 뒤 Continue (F3) 로 실행한다.
 *
 * 실행하면 보이는 것
 *   - VGA pixel buffer : 태스크별 실행 그래프. 가로 한 칸이 1 틱이고, 위에서부터 태스크 1, 2, 3, 4 이다.
 *   - JTAG UART        : 실행 기록. 줄 앞의 [nnnn] 은 틱 번호이다.
 *   - Seven-segment    : HEX0 ~ HEX3
 *
 * "내부를 이해할 필요 없음" 이라고 표시한 두 부분(화면 출력, JTAG UART 출력)의 함수들은
 * 무엇을 하는 함수인지만 알고 쓰면 된다. 그 밖의 코드는 모두 이해해야 한다.
 */

#define TIMER_BASE      0xFF202000
#define MSWI_BASE       0xFF202110
#define HEX3_0_BASE     0xFF200020
#define JTAG_UART_BASE  0xFF201000
#define PIXEL_BUF_BASE  0x08000000
#define IRQ_TIMER       16
#define IRQ_MSWI        3
#define MCAUSE_INT      0x80000000u

#define TICK_PERIOD     20000000
#define TASK_SET        1       /* 실행할 태스크 집합: 1 = 집합 A, 2 = U 가 1 에 가까운 비배수 집합, 0 = 원본 기본 집합 */
#define MAX_TASK        4
#define STACK_SIZE      2048
#define FRAME_WORDS     32

#define SCREEN_W        160
#define SCREEN_H        120
#define X_MAX           (SCREEN_W - 1)
#define TASK_PITCH      15
#define RUN_RAISE       10
#define WHITE           0xFFFF

enum { T_NONE = 0, T_READY, T_RUNNING, T_WAITING };

typedef struct {
    unsigned int period;
    unsigned int exec;
    unsigned int exec_ticks;
    unsigned int remain;
    int state;
    int pending;
    unsigned int sp;
    unsigned int miss;
    /* [과제 3] EDF: 지금 하는 일의 절대 deadline (틱 번호).
     * deadline = 그 일이 release 된 틱 + 주기.
     * RM 이 비교하던 period 는 태스크마다 고정된 값이지만, deadline 은 일이 새로 생길 때마다
     * 바뀌는 값이라 태스크별로 따로 기억해야 한다. 그래서 TCB 에 둔다. */
    unsigned int deadline;
} tcb_t;

tcb_t tcb[MAX_TASK + 1];
static unsigned char stacks[MAX_TASK][STACK_SIZE] __attribute__((aligned(16)));

int                   num_task = 0;
volatile int          current_task = 0;
volatile unsigned int tick_count = 0;
int                   scheduler_started = 0;

volatile int *timer_ptr = (int *)TIMER_BASE;
volatile int *mswi_ptr  = (int *)MSWI_BASE;
volatile int *uart_ptr  = (int *)JTAG_UART_BASE;

extern void trap_entry(void);
unsigned int trap_handler(unsigned int sp);
void task_exit(void);

asm(
    ".section .text\n"
    ".align 2\n"
    ".globl trap_entry\n"
    "trap_entry:\n"
    "    addi  sp, sp, -128\n"
    "    sw    ra,    4(sp)\n"
    "    sw    t0,   20(sp)\n"
    "    sw    t1,   24(sp)\n"
    "    sw    t2,   28(sp)\n"
    "    sw    s0,   32(sp)\n"
    "    sw    s1,   36(sp)\n"
    "    sw    a0,   40(sp)\n"
    "    sw    a1,   44(sp)\n"
    "    sw    a2,   48(sp)\n"
    "    sw    a3,   52(sp)\n"
    "    sw    a4,   56(sp)\n"
    "    sw    a5,   60(sp)\n"
    "    sw    a6,   64(sp)\n"
    "    sw    a7,   68(sp)\n"
    "    sw    s2,   72(sp)\n"
    "    sw    s3,   76(sp)\n"
    "    sw    s4,   80(sp)\n"
    "    sw    s5,   84(sp)\n"
    "    sw    s6,   88(sp)\n"
    "    sw    s7,   92(sp)\n"
    "    sw    s8,   96(sp)\n"
    "    sw    s9,  100(sp)\n"
    "    sw    s10, 104(sp)\n"
    "    sw    s11, 108(sp)\n"
    "    sw    t3,  112(sp)\n"
    "    sw    t4,  116(sp)\n"
    "    sw    t5,  120(sp)\n"
    "    sw    t6,  124(sp)\n"
    "    csrr  t0, mepc\n"
    "    sw    t0,    0(sp)\n"
    "    mv    a0, sp\n"
    "    call  trap_handler\n"
    "    mv    sp, a0\n"
    "    lw    t0,    0(sp)\n"
    "    csrw  mepc, t0\n"
    "    lw    ra,    4(sp)\n"
    "    lw    t0,   20(sp)\n"
    "    lw    t1,   24(sp)\n"
    "    lw    t2,   28(sp)\n"
    "    lw    s0,   32(sp)\n"
    "    lw    s1,   36(sp)\n"
    "    lw    a0,   40(sp)\n"
    "    lw    a1,   44(sp)\n"
    "    lw    a2,   48(sp)\n"
    "    lw    a3,   52(sp)\n"
    "    lw    a4,   56(sp)\n"
    "    lw    a5,   60(sp)\n"
    "    lw    a6,   64(sp)\n"
    "    lw    a7,   68(sp)\n"
    "    lw    s2,   72(sp)\n"
    "    lw    s3,   76(sp)\n"
    "    lw    s4,   80(sp)\n"
    "    lw    s5,   84(sp)\n"
    "    lw    s6,   88(sp)\n"
    "    lw    s7,   92(sp)\n"
    "    lw    s8,   96(sp)\n"
    "    lw    s9,  100(sp)\n"
    "    lw    s10, 104(sp)\n"
    "    lw    s11, 108(sp)\n"
    "    lw    t3,  112(sp)\n"
    "    lw    t4,  116(sp)\n"
    "    lw    t5,  120(sp)\n"
    "    lw    t6,  124(sp)\n"
    "    addi  sp, sp, 128\n"
    "    mret\n"
);

/* ===== 화면 출력 (VGA pixel buffer) : 내부를 이해할 필요 없음 ===== */
static inline volatile short *pixel_addr(int x, int y)
{
    return (volatile short *)(PIXEL_BUF_BASE + (y << 9) + (x << 1));
}

void plot_pixel(int x, int y, short color)
{
    *pixel_addr(x, y) = color;
}

void draw_vline(int x, int y1, int y2, short color)
{
    for (int y = y1; y <= y2; y++)
        plot_pixel(x, y, color);
}

void clear_screen(void)
{
    for (int y = 0; y < SCREEN_H; y++) {
        volatile int *p = (volatile int *)pixel_addr(0, y);
        for (int i = 0; i < SCREEN_W / 2; i++)
            p[i] = 0;
    }
}

void scroll_left(int y_top, int y_bottom)
{
    for (int y = y_top; y <= y_bottom; y++) {
        volatile unsigned int *p = (volatile unsigned int *)pixel_addr(0, y);
        unsigned int cur = p[0];
        for (int i = 0; i < SCREEN_W / 2 - 1; i++) {
            unsigned int next = p[i + 1];
            p[i] = (cur >> 16) | (next << 16);
            cur = next;
        }
        p[SCREEN_W / 2 - 1] = cur >> 16;
    }
}

static void draw_column(int col, int prev, int cur)
{
    int x = (col <= X_MAX) ? col : X_MAX;

    for (int id = 1; id <= num_task; id++) {
        int base = id * TASK_PITCH;
        if (id != cur)        plot_pixel(x, base, WHITE);
        else if (prev != cur) draw_vline(x, base - RUN_RAISE, base, WHITE);
        else                  plot_pixel(x, base - RUN_RAISE, WHITE);
    }
    if (prev > 0 && prev != cur && x > 0)
        draw_vline(x - 1, prev * TASK_PITCH - RUN_RAISE, prev * TASK_PITCH, WHITE);
}

/* ===== JTAG UART 출력 : 내부를 이해할 필요 없음 ===== */
void put_jtag(char c)
{
    while ((uart_ptr[1] & 0xFFFF0000) == 0) ;
    uart_ptr[0] = c;
}

void put_str(const char *s) { while (*s) put_jtag(*s++); }

void put_dec(unsigned int v)
{
    char buf[10];
    int n = 0;
    do { buf[n++] = '0' + v % 10; v /= 10; } while (v);
    while (n) put_jtag(buf[--n]);
}

void log_line(const char *pre, int n, const char *post, int m)
{
    unsigned int mie;
    asm volatile("csrrci %0, mstatus, 0x8" : "=r"(mie) : : "memory");
    unsigned int t = tick_count;
    put_jtag('[');
    for (unsigned int d = 1000; d; d /= 10) put_jtag('0' + (t / d) % 10);
    put_str("] ");
    put_str(pre);
    if (n >= 0) put_dec((unsigned int)n);
    put_str(post);
    if (m >= 0) { put_jtag(' '); put_dec((unsigned int)m); }
    put_jtag('\n');
    if (mie & 0x8) asm volatile("csrsi mstatus, 0x8" : : : "memory");
}

/* ===== 여기부터는 모두 이해해야 한다 ===== */
static int higher_prio(int a, int b)
{
    /* [과제 3] EDF: a 가 b 보다 우선이면 1.
     * 기준 1. 절대 deadline 이 이른(작은) 쪽이 우선이다. 주기는 더 이상 보지 않는다. */
    if (tcb[a].deadline != tcb[b].deadline) return tcb[a].deadline < tcb[b].deadline;

    /* 기준 2. deadline 이 같으면 지금 실행 중인 태스크를 그대로 둔다.
     * deadline 이 같은 둘은 어느 쪽을 먼저 해도 둘 다 같은 시각까지만 끝나면 되므로,
     * 굳이 CPU 를 빼앗아 문맥 교환을 한 번 더 할 이유가 없다. */
    if (tcb[a].state == T_RUNNING) return 1;
    if (tcb[b].state == T_RUNNING) return 0;

    /* 기준 3. 둘 다 실행 중이 아니면 번호가 작은 쪽. (결과가 항상 하나로 정해지게 한다) */
    return a < b;
}

static void release_tasks(void)
{
    /* [과제 3] EDF: 새 일이 생기는 두 갈래에서 deadline 을 갱신한다.
     * 이 함수는 tick() 안에서 tick_count++ 다음에 불리므로, 여기서의 tick_count 가 release 틱이다.
     *
     * miss 판정(tick_count % period == 0 인데 일이 남아 있음) 은 고치지 않았다.
     * 이 과제에서는 deadline = 다음 주기의 시작이므로, 주기의 경계가 곧 그 일의 절대 deadline 이다.
     * "deadline 까지 못 끝냈는가" 는 스케줄링 방식(RM/EDF) 과 무관한 판정이라 RM 때와 같다. */
    for (int id = 1; id <= num_task; id++) {
        tcb_t *t = &tcb[id];
        if (t->state == T_NONE || tick_count % t->period != 0) continue;
        if (t->state == T_WAITING) {
            /* 지난 일을 끝내고 기다리던 태스크: 새 일 시작 */
            t->state  = T_READY;
            t->remain = t->exec_ticks;
            t->deadline = tick_count + t->period;
        } else if (t->remain == 0) {
            /* 지난 일을 바로 이 틱에 끝냈고 아직 wait_next_period 를 부르기 전:
             * 새 일이 예약된다(pending). 지난 일은 이미 끝났으니 deadline 은 새 일의 것으로 바꾼다.
             * remain 은 wait_next_period 가 다시 채운다. */
            t->pending = 1;
            t->deadline = tick_count + t->period;
        } else {
            /* deadline miss: 지난 일이 아직 안 끝났다. 원본 규칙대로 이번 주기의 새 일은 만들지 않는다.
             * 새 일이 없으므로 deadline 도 그대로 둔다. 그 값(= 지금 틱) 은 앞으로 올 어떤 deadline 보다도
             * 이르므로, 늦은 일이 가장 먼저 실행되어 빨리 끝난다. */
            t->miss++;
            log_line("TASK ", id, " DEADLINE MISS-MISS-MISS-MISS-MISS-MISS-MISS", (int)t->miss);
        }
    }
}

static int pick_task(void)
{
    int best = 0;
    for (int id = 1; id <= num_task; id++) {
        if (tcb[id].state != T_READY && tcb[id].state != T_RUNNING) continue;
        if (best == 0 || higher_prio(id, best)) best = id;
    }
    return best;
}

static int tick(void)
{
    static int prev_owner = -1;
    int cur = current_task;
    int finishing = 0;

    *timer_ptr = 0;
    tick_count++;

    if (cur != 0 && tcb[cur].remain > 0 && --tcb[cur].remain == 0)
        finishing = 1;
    release_tasks();

    int col = (int)tick_count - 1;
    if (col > X_MAX)
        scroll_left(0, num_task * TASK_PITCH);
    draw_column(col, prev_owner, cur);
    prev_owner = cur;

    return finishing;
}

unsigned int trap_handler(unsigned int sp)
{
    unsigned int mcause;
    asm volatile("csrr %0, mcause" : "=r"(mcause));

    if (mcause == (MCAUSE_INT | IRQ_TIMER)) {
        if (tick()) return sp;
    } else if (mcause == (MCAUSE_INT | IRQ_MSWI)) {
        *mswi_ptr = 0;
    } else {
        put_str("TRAP !!!");
        for (;;) ;
    }

    int prev = current_task;
    int next = pick_task();
    tcb[prev].sp = sp;
    if (next != prev) {
        log_line("CONTEXT SWITCH TO ", next, "", -1);
        if (tcb[prev].state == T_RUNNING) tcb[prev].state = T_READY;
        tcb[next].state = T_RUNNING;
        current_task = next;
    }
    return tcb[next].sp;
}

static void yield(void)
{
    *mswi_ptr = 1;
    while (*mswi_ptr & 1) ;
}

void wait_next_period(void)
{
    asm volatile("csrci mstatus, 0x8" ::: "memory");
    tcb_t *t = &tcb[current_task];
    if (t->pending) {
        t->pending = 0;
        t->remain  = t->exec_ticks;
    } else {
        t->state = T_WAITING;
    }
    asm volatile("csrsi mstatus, 0x8" ::: "memory");
    yield();
}

void task_exit(void)
{
    asm volatile("csrci mstatus, 0x8" ::: "memory");
    tcb[current_task].state = T_NONE;
    asm volatile("csrsi mstatus, 0x8" ::: "memory");
    yield();
    for (;;) ;
}

void hex_step(int id)
{
    static unsigned int  hex_shadow;
    static unsigned char pos[MAX_TASK + 1];
    if (id < 1 || id > 4) return;

    int shift = (id - 1) * 8;
    unsigned int mie;
    asm volatile("csrrci %0, mstatus, 0x8" : "=r"(mie) : : "memory");
    hex_shadow = (hex_shadow & ~(0xFFu << shift)) | ((1u << pos[id]) << shift);
    *(volatile unsigned int *)HEX3_0_BASE = hex_shadow;
    if (mie & 0x8) asm volatile("csrsi mstatus, 0x8" : : : "memory");
    pos[id] = (pos[id] + 1) % 6;
}

void task_body(int id, unsigned int exec_ticks)
{
    for (;;) {
        unsigned int seen = tick_count;
        unsigned int used = 0;

        log_line("TASK ", id, " START", -1);
        hex_step(id);

        while (used < exec_ticks) {
            unsigned int now = tick_count;
            if (now != seen) {
                used++;
                seen = now;
            }
        }

        log_line("TASK ", id, " END", -1);
        wait_next_period();
    }
}

int create_task(void (*func)(int, unsigned int), unsigned int period_ticks, unsigned int exec_cycles)
{
    if (func == 0 || period_ticks == 0 || exec_cycles == 0) return 0;
    if (num_task >= MAX_TASK || scheduler_started) return 0;

    int id = ++num_task;
    tcb_t *t = &tcb[id];
    t->period = period_ticks;
    t->exec   = exec_cycles;
    t->exec_ticks = (exec_cycles + TICK_PERIOD - 1) / TICK_PERIOD;
    t->remain = t->exec_ticks;
    t->pending = 0;
    t->state  = T_READY;
    t->miss   = 0;
    /* [과제 3] EDF: 모든 태스크의 첫 일은 틱 0 에 release 된다. (start_scheduler 가 tick_count 를 0 으로 둔다)
     * 그래서 첫 deadline = 0 + 주기. 이후로는 release_tasks 가 갱신한다. */
    t->deadline = period_ticks;

    unsigned int *frame = (unsigned int *)&stacks[id - 1][STACK_SIZE] - FRAME_WORDS;
    for (int i = 0; i < FRAME_WORDS; i++) frame[i] = 0;
    frame[0]  = (unsigned int)func;
    frame[1]  = (unsigned int)task_exit;
    frame[10] = (unsigned int)id;
    frame[11] = t->exec_ticks;
    t->sp = (unsigned int)frame;

    put_str("TASK ");        put_dec((unsigned int)id);
    put_str(" CREATED period="); put_dec(period_ticks);
    put_str(" ticks, exec=");    put_dec(t->exec_ticks);
    put_str(" ticks\n");
    return id;
}

void start_scheduler(void)
{
    scheduler_started = 1;
    tcb[0].state = T_RUNNING;
    current_task = 0;
    tick_count = 0;

    asm volatile("csrw mtvec, %0" :: "r"(trap_entry));

    *mswi_ptr = 0;
    *(timer_ptr + 1) = 0x8;
    *timer_ptr = 0;
    *(timer_ptr + 2) = (TICK_PERIOD - 1) & 0xFFFF;
    *(timer_ptr + 3) = ((TICK_PERIOD - 1) >> 16) & 0xFFFF;
    *(timer_ptr + 1) = 0x7;

    asm volatile("csrs mie, %0" :: "r"((1 << IRQ_TIMER) | (1 << IRQ_MSWI)));
    asm volatile("csrsi mstatus, 0x8");

    yield();
}

int main(void)
{
    clear_screen();

    put_str("RTOS SCHEDULER (EDF)\n");
    put_str("TICK_PERIOD = ");      put_dec(TICK_PERIOD);       put_str(" counts\n");

    /* 태스크 집합: create_task(task_body, 주기(틱), TICK_PERIOD * 실행시간(틱)) */
#if TASK_SET == 1
    /* 확인 1. 과제 2 의 집합 A: U 가 1 보다 한참 작은데 RM 에서는 miss 가 나는 집합.
     * U = 5/24 + 5/29 + 6/34 + 9/40 = 0.208 + 0.172 + 0.176 + 0.225 = 0.782
     * RM : 틱 40 에 태스크 4 가 miss (1 틱 남음).  EDF: miss 없음. */
    put_str("TASK SET 1 (A): 24/5 29/5 34/6 40/9, U = 0.782\n");
    create_task(task_body, 24, TICK_PERIOD * 5);
    create_task(task_body, 29, TICK_PERIOD * 5);
    create_task(task_body, 34, TICK_PERIOD * 6);
    create_task(task_body, 40, TICK_PERIOD * 9);
#elif TASK_SET == 2
    /* 확인 2. U 가 1 에 가깝고 주기가 서로 배수 관계가 아닌 집합. (70, 80, 90, 105)
     * U = 24/70 + 20/80 + 16/90 + 17/105 = 0.343 + 0.250 + 0.178 + 0.162 = 0.933
     * RM : 틱 105 에 태스크 4 가 miss.  EDF: miss 없음.
     * 주기를 길게 잡은 이유: 이 시스템에서는 일 하나가 실제로 최대 1 틱을 더 쓴다
     * (틱 중간에 CPU 를 받으면 그 틱은 task_body 의 used 에 세어지지 않는다).
     * 일마다 1 틱씩 더해도 (25/70 + 21/80 + 17/90 + 18/105 = 0.980) 1 을 넘지 않게 골랐다. */
    put_str("TASK SET 2: 70/24 80/20 90/16 105/17, U = 0.933\n");
    create_task(task_body,  70, TICK_PERIOD * 24);
    create_task(task_body,  80, TICK_PERIOD * 20);
    create_task(task_body,  90, TICK_PERIOD * 16);
    create_task(task_body, 105, TICK_PERIOD * 17);
#else
    /* 원본의 기본 집합. U = 0.25 + 0.20 + 0.15 + 0.10 = 0.70 (RM, EDF 모두 miss 없음) */
    put_str("TASK SET 0: 80/20 40/8 20/3 10/1, U = 0.70\n");
    create_task(task_body, 80, TICK_PERIOD * 20);
    create_task(task_body, 40, TICK_PERIOD * 8);
    create_task(task_body, 20, TICK_PERIOD * 3);
    create_task(task_body, 10, TICK_PERIOD * 1);
#endif

    put_str("SCHEDULER START\n");
    start_scheduler();

    for (;;)
        ;
}