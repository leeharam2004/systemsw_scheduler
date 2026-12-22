/* 시스템 소프트웨어 과제: 소형 선점형 RTOS 스케줄러 (RISC-V, DE10-Lite)
 *
 * 실행 방법
 *   1. https://cpulator.01xz.net/?sys=rv32-de10-lite 를 연다.
 *   2. Editor 창의 Language 를 C 로 바꾸고, 이 파일 전체를 붙여 넣는다.
 *   3. Settings 의 Debugging Checks 에서 다음 다섯 항목의 체크를 끈다. (끄지 않으면 실행 직후 멈춘다)
 *        - Interrupt clobbered sp, ra, or bad return   ->해결
 *        - Interrupt clobbered a register              ->At pc=000102c4: Interrupt clobbered register(s): t0 t1 s0 s1 a0 a2 a5 a6 s3
 *          (3번째 create task후 다음 li 명령어에서)
 *        - Interrupt handler executed too long         ->이거도 기본 TASK로는 안뜨는듯
 *        - Interrupt nesting too deep                  ->일단 기본task들로는 안뜸
 *        - Memory access to unallocated stack space    ->컴파일타임시 랜덤으로 나옴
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
    int state;      //enum T_XXX
    int pending;    //bool
    unsigned int sp;
    unsigned int miss;
    /* [과제 3] EDF: 여기를 수정 */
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
    "    call  trap_handler\n"  //IntrClobbered ra, sp
    "    mv    sp, a0\n"
    "    lw    t0,    0(sp)\n"  //frame[0]?, 이거+mret때문에 IntrClobbered mepc
    "    csrw  mepc, t0\n"
    "    lw    ra,    4(sp)\n"  //frame[1]? IntrClobbered ra
    "    lw    t0,   20(sp)\n"
    "    lw    t1,   24(sp)\n"
    "    lw    t2,   28(sp)\n"
    "    lw    s0,   32(sp)\n"
    "    lw    s1,   36(sp)\n"
    "    lw    a0,   40(sp)\n"  //frame[10]?
    "    lw    a1,   44(sp)\n"  //frame[11]?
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
    "    addi  sp, sp, 128\n"   //그럼 프로그램이 실행되지 않을때(실행종료/첫 실행 전/대기) stack의 마지막에 이걸 쌓네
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

void log_line(const char *pre, int n, const char *post, int m) //log_line을 부르면 현재 tick까지 나옴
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
    //
    /* [과제 3] EDF: 여기를 수정 */
    if (tcb[a].period != tcb[b].period) return tcb[a].period < tcb[b].period;   //a가 period(주기) 더 작으면 1
    if (tcb[a].exec   != tcb[b].exec)   return tcb[a].exec   < tcb[b].exec;     //a가 실행시간 더 작으면 1
    return a < b;   //a의id가 더 작으면 1
}

static void release_tasks(void) //tick이 돌면 실행되는 함수
{
    put_str("\nrelease_tasks\n");
    /* [과제 3] EDF: 여기를 수정 */
    for (int id = 1; id <= num_task; id++) {// (tick은 current task만 만지지만 이건 모든 task(0빼고))
        tcb_t *t = &tcb[id];
        if (t->state == T_NONE || tick_count % t->period != 0) continue;
        //끝난 task거나 아직 주기가 안 돈건 여기서 건들지 않음
        if (t->state == T_WAITING) { // 끝나서 wait_next_period에서 waiting된 task 주기가 돌면
            t->state  = T_READY; //한번더 돌림
            t->remain = t->exec_ticks;
        } else if (t->remain == 0) { // 아직 돌고있으면 여기까지 내려오고
            t->pending = 1;
            //다 돌았으면(주기와 딱 맞게 돌았으면) pending이 켜짐
            //다음 실행시(현재 코드에서는 같은 tick에 바로 실행됨(finishing이 1이므로))
            //task_body -> wait_next_period -> if(t->pending)으로 들어감
        } else { //이게 아니면 아직 끝나지 않았는데 주기가 돌았으므로 deadline miss임
            t->miss++;
            log_line("TASK ", id, " DEADLINE MISS-MISS-MISS-MISS-MISS-MISS-MISS", (int)t->miss);
        }
    }
}

static int pick_task(void)
{
    put_str("\npick_task\n");
    int best = 0;
    for (int id = 1; id <= num_task; id++) {
        if (tcb[id].state != T_READY && tcb[id].state != T_RUNNING) continue;
        if (best == 0 || higher_prio(id, best)) best = id;
    }
    return best;
    // 모든 task의 state가 ready, running이 아니면 task가 0이 될 수 있음, 혹은 num_task가 0이거나
    //아니면 higher_prio(1. 주기 짧은순, 2. 실행시간 짧은순, 3. id 오름차순) 순서
}

static int tick(void)
{
    
    put_str("\ntick\n");
    static int prev_owner = -1;
    int cur = current_task;
    int finishing = 0;

    *timer_ptr = 0;
    tick_count++;

    if (cur != 0 && tcb[cur].remain > 0 && --tcb[cur].remain == 0) //이 if문 조건이 충족되지 않더라도(앞 두 조건이 참이면) --tcb.remain은 돌아감!!!!
        finishing = 1;
    release_tasks();
    //remain이 0일 경우 finishing,
    //이거 + 주기 돌았을경우 tcb->pending이 켜짐(task miss가 안 뜸)
    //현재 task은 tick과 동일한 머신 타이머 기반이므로,
    //remain이 0이 됐다는 것은 task를 실행했을때 바로 used == exec_ticks가 충족되어 task end된다는 의미
    //따라서 task가 항상 바로 종료되므로 trap_handler에서 무조건 현재 task 실행

    int col = (int)tick_count - 1;
    if (col > X_MAX)
        scroll_left(0, num_task * TASK_PITCH); //self-explanatory
    draw_column(col, prev_owner, cur); //prev랑 cur가 바뀌었으면 바뀌는 그림, 아니면 한 픽셀씩
    prev_owner = cur;

    return finishing;
}

unsigned int trap_handler(unsigned int sp)
{
    
    put_str("\ntrap_handler\n");
    unsigned int mcause;
    asm volatile("csrr %0, mcause" : "=r"(mcause));

    unsigned int mstatus;
    asm volatile("csrr %0, mstatus" : "=r"(mstatus));
    if(!(mstatus & 0x8)) {
        put_str("toldya!!!!!!!!!!\n");
        for(;;) ;
    }

    if (mcause == (MCAUSE_INT | IRQ_TIMER)) {       //timer일때 여기로 가는거 알아보기!!
        if (tick()) return sp;  //남은게 1이면 무조건 현재 task 실행(왜???->tick() 참고)
    } else if (mcause == (MCAUSE_INT | IRQ_MSWI)) { //SWI일때 -> 항상 pick_task 부름
        *mswi_ptr = 0;
    } else {                                        //모르는 trap로 가면 busy wait로 stall시킴
        put_str("TRAP !!!");
        for (;;) ;
    }

    int prev = current_task;
    int next = pick_task();
    tcb[prev].sp = sp;      //현재sp저장
    if (next != prev) {     //계속 같은거 실행할경우 skip
        log_line("CONTEXT SWITCH TO ", next, "", -1);
        if (tcb[prev].state == T_RUNNING) tcb[prev].state = T_READY;
        tcb[next].state = T_RUNNING;    //next의 state 안보고 running 시키네?? 근데 pick_task에서 이미 함
        current_task = next;
    }
    return tcb[next].sp;
}

static void yield(void) //SWI 켜고 대기(busy wait) - 따라서 trap_entry -> trap handler로 감(현294줄)
{
    put_str("\nyield\n");
    *mswi_ptr = 1;
    while (*mswi_ptr & 1) ;
}

void wait_next_period(void)
{
    put_str("\nwait_next_period\n");
    asm volatile("csrci mstatus, 0x8" ::: "memory");
    //임계 구역 진입(context switch가 일어날수 없도록 전역 MIE를 끔)
    tcb_t *t = &tcb[current_task];
    if (t->pending) {
        // pending일 경우 이미 tick_count % t->period == 0임
        // 따라서 waiting으로 변경했을 시 다음 tick에선 !=0이므로 release_tasks에서 READY로 변경할 수 없음
        // 현재 task가 계속 돌아가는 상태이므로(READY변경은 어짜피 trap_handler에서 하는게 올바른 동작)
        // 여기서는 READY로 변경하지 않음
        // 그리고 pending을 끄고 다시 remain을 exec_tasks로 변경
        // (pending이 0이라면 yield -> 프로그램 돌다가 tick -> release_tasks에서 하는 일을 여기서 함)
        t->pending = 0;
        t->remain  = t->exec_ticks;
    } else { // 아님말고(그냥 waiting처리만 하면 주기 돌때 앞서 말한 경로로 reset됨)
        t->state = T_WAITING;
    }
    asm volatile("csrsi mstatus, 0x8" ::: "memory");
    yield(); //임계 구역 해제 및 yield
}

void task_exit(void)
{
    put_str("\ntask_exit\n");
    //현재 코드에서는 task_exit이 안 불린다는 확인을 위해 삼입함
    //task exit은 어떤 이유에서 task가 끝났을때만 return으로 불림
    //T_NONE인 task은 스케줄러가 실행하지 않음. 모든 task가 NONE일때, 프로그램은 영원히 wait함.

    asm volatile("csrci mstatus, 0x8" ::: "memory");
    tcb[current_task].state = T_NONE;
    asm volatile("csrsi mstatus, 0x8" ::: "memory");
    yield();
        for (;;) ;
}

void hex_step(int id) //현재 id번째 7세그먼트 디스플레이 한칸 움직이는 코드
{
    static unsigned int  hex_shadow;
    static unsigned char pos[MAX_TASK + 1];
    if (id < 1 || id > 4) return; //ID 4까지만(현재 주소로 액세스 가능한 세그먼트가 4개)

    int shift = (id - 1) * 8; //원 주소로부터 8만큼씩 offset

    unsigned int mie;
    asm volatile("csrrci %0, mstatus, 0x8" : "=r"(mie) : : "memory"); //0x8(MIE 전역변수 끄면서 기존 MIE값 변수에 저장)

    hex_shadow = (hex_shadow & ~(0xFFu << shift)) | ((1u << pos[id]) << shift);
    // 1. shift 만큼 비트쉬프트를 통해 원하는 ID의 자리로 이동
    // 2. ~(0xFFu << shift)): int중 현재 자리의 모든 비트를 끄고, 다른 자리의 모든 비트를 켬
    //    이와 hex_shadow와의 and를 통해 현재 자리에 켜져있던 세그먼트를 모두 끔
    // 3. ((1u << pos[id]): 1을 현재 pos만큼 비트쉬프트하여 현재 pos 세그먼트 비트를 켬
    *(volatile unsigned int *)HEX3_0_BASE = hex_shadow; // 값 업데이트

    if (mie & 0x8) asm volatile("csrsi mstatus, 0x8" : : : "memory");
    //기존에 MIE 켜져있었으면 MIE 켜진 상태, 아니면 꺼진 상태로 복원
    //MIE가 켜져있다고 가정하지 않고, 상태 저장 후 복원

    pos[id] = (pos[id] + 1) % 6; // 0~5(바깥쪽 6개 세그먼트) 순환
}

void task_body(int id, unsigned int exec_ticks)
{
    put_str("\nstart of task_body\n");
    for (;;) {
        unsigned int seen = tick_count;
        unsigned int used = 0;

        log_line("TASK ", id, " START", -1);
        hex_step(id); //7세그먼트 디스플레이 1픽셀 움직임

        while (used < exec_ticks) {
            unsigned int now = tick_count;
            if (now != seen) {  //(타이머 인터럽트에 의한)틱이 움직였는지
                used++;
                seen = now;
            }
        }

        log_line("TASK ", id, " END", -1);
        //task가 끝나면
        //보통 tick == 1(fininshing이 1), 주기와 완료시간이 같다면 tcb->pending == 1인 상태로
        //trap_handler에서 pick_task 없이 바로 task_body가 실행됨
        //이전 실행에 비해 timer가 1 증가했으므로 while문 1회만에 used == exec_ticks가 되어 반복문 빠져나옴
        //이 상태로(주기와 실행시간이 같다면 tcb->pending == 1) wait_next_period 들어감
        wait_next_period();
    }
}

// SCHEDULER START                                                                                     
// [0000] CONTEXT SWITCH TO 4                                                                          
// [0000] TASK 4 START                                                                                 
// tick() returned 1!                                                                                  
// [0001] TASK 4 END
// SCHEDULER START                                                                                     
// [0000] CONTEXT SWITCH TO 4                                                                          
// tick() returned 1!                                                                                  
// [0001] TASK 4 START                                                                                 
// [0002] TASK 4 END          

int create_task(void (*func)(int, unsigned int), unsigned int period_ticks, unsigned int exec_cycles)
{
    put_str("\ncreate_task\n");
    if (func == 0 || period_ticks == 0 || exec_cycles == 0) return 0;
    if (num_task >= MAX_TASK || scheduler_started) return 0;

    int id = ++num_task;        //num_task는 유일하게 여기서 업데이트함(당연히), id 1!! 부터 시작
    tcb_t *t = &tcb[id];        //id 0은 생성하지 않음, 1부터 task에 할당
    t->period = period_ticks;   //주기
    t->exec   = exec_cycles;    //실제실행사이클
    t->exec_ticks = (exec_cycles + TICK_PERIOD - 1) / TICK_PERIOD;  //period 단위로 변경 + ceiling 함수
    t->remain = t->exec_ticks;
    t->pending = 0;             //bool
    t->state  = T_READY;        //ready로 초기화됨
    t->miss   = 0;
    /* [과제 3] EDF: 여기를 수정 */

    //stack은 위에서 아래로(큰 수에서 작은 수로) 자란다
    //stack 가장 윗부분에 frame 128 바이트 초기화
    unsigned int *frame = (unsigned int *)&stacks[id - 1][STACK_SIZE] - FRAME_WORDS;
    //id 0의 stack은 없음
    //배열의 값 젒근(역참조)시에는 이러한 접근이 불가함.
    //주소 저장이므로 배열의 size번째 index에 접근하여 배열의 끝 바로 다음 주소를 받고, 저장할 수 있음
    //결론: 현재 id의 stack 시작지점 바로 다음 주소 기준, FRAME_WORDS 만큼 할당후 초기화
    for (int i = 0; i < FRAME_WORDS; i++) frame[i] = 0; //frame(32*4 = 128 바이트) 초기화
    frame[0]  = (unsigned int)func;         //func(int, uint) -> void
    frame[1]  = (unsigned int)task_exit;    //return시 task_exit(SWI 거는 코드) 근데 지금 task는 ret하지 않음(무한루프)
    frame[10] = (unsigned int)id;           //func의 1번째 인자
    frame[11] = t->exec_ticks;              //func의 2번째 인자
    t->sp = (unsigned int)frame;            //위의 tcb 초기화 마저함

    //단순 출력
    put_str("TASK ");        put_dec((unsigned int)id);
    put_str(" CREATED period="); put_dec(period_ticks);
    put_str(" ticks, exec=");    put_dec(t->exec_ticks);
    put_str(" ticks\n");
    return id;  //a0가지고 놀지않는이상 리턴값 안쓰임
}

void start_scheduler(void)
{
    put_str("\nstart_scheduler\n");
    //init(안 만든 0번 task로)
    //근데 0번 task 실제로 초기화는 하지 않음..?
    scheduler_started = 1;
    tcb[0].state = T_RUNNING;
    current_task = 0;

    tick_count = 0; //인터벌타이머 tick 여기서 초기화되는듯

    asm volatile("csrw mtvec, %0" :: "r"(trap_entry));
    //mtvec: 인터럽트시 CPU가 실행하는 함수: trap_entry
    //이거때문에 trap_entry align 2(4바이트)이 중요하다네요
    //주소 끝이 0이 아니라 2진수로 …00, 즉 16진수로 끝자리가 0, 4, 8, C 중 하나
    //mtvec의 하위 2비트가 MODE 필드라서 그 2비트가 0이어야 Direct 모드

    *mswi_ptr = 0;  //MSWI 레지스터의 비트 0(MSIP, 소프트웨어 인터럽트 대기 비트)을 0으로 지움

    //여기서부터 인터벌 타이머
    *(timer_ptr + 1) = 0x8;                                 //STOP
    *timer_ptr = 0;
    *(timer_ptr + 2) = (TICK_PERIOD - 1) & 0xFFFF;          //타이머 lower bit
    *(timer_ptr + 3) = ((TICK_PERIOD - 1) >> 16) & 0xFFFF;  //타이머 upper bit
    *(timer_ptr + 1) = 0x7;                                 //ITO(인터럽트 허용)|CONT|START

    //이 시점으로부터 타이머 인터럽트가 켜짐 (타이머 mcause: 상위 1, 하위 16(0x80000010))

    asm volatile("csrs mie, %0" :: "r"((1 << IRQ_TIMER) | (1 << IRQ_MSWI)));    //'s': SET CSR(OR)
    //원래 mie(machine interrupt enable?)에다가 타이머, SWI 추가
    asm volatile("csrsi mstatus, 0x8"); //인터럽트 허용
    //이 시점으로부터 CPU가 인터럽트를 받아들이며, mtvec == trap_entry 실행함.

    yield();    //Software Interrupt 걸기
}

int main(void)
{
    put_str("\nmain\n");
    clear_screen();

    put_str("RTOS SCHEDULER\n");
    put_str("TICK_PERIOD = ");      put_dec(TICK_PERIOD);       put_str(" counts\n");

    //여기서부터 분석 시작
    create_task(task_body, 80, TICK_PERIOD * 20);
    create_task(task_body, 40, TICK_PERIOD * 8);
    create_task(task_body, 20, TICK_PERIOD * 3);
    create_task(task_body, 10, TICK_PERIOD * 1);

    put_str("SCHEDULER START\n");
    start_scheduler();

    put_str("\ntask0?\n");
    for (;;)
        ;
}




















































/*
main                                                                                                
RTOS SCHEDULER                                                                                      
TICK_PERIOD = 20000000 counts                                                                       
                                                                                                    
create_task                                                                                         
TASK 1 CREATED period=80 ticks, exec=20 ticks

create_task                                                                                         
TASK 2 CREATED period=40 ticks, exec=8 ticks                                                        
                                                                                                    
create_task                                                                                         
TASK 3 CREATED period=20 ticks, exec=3 ticks                                                        
                                                                                                    
create_task                                                                                         
TASK 4 CREATED period=10 ticks, exec=1 ticks             
                                           
SCHEDULER START                                                                                     
                                                                                                    
start_scheduler                                                                                     
                                                                                                    
yi                                                                                               
                                                                                                    
trap_handler 	                                                                            
                                                                                                    
tick                                                                                                
                                                                                                    
release_tasks                                                                                       
                                                                                                    
pick_task                                                                                           
[0001] CONTEXT SWITCH TO 4                                                                          
                                                                                                    
start of task_body                                                                                  
[0001] TASK 4 START       
                                                                          
trap_handler                                                                                        
                                                                                                    
tick                                                                                                
                                                                                                    
release_tasks                                                                                       
[0002] TASK 4 END               

wait_next_period                                                                                    
                                                                                                    
yield                                                                                               
                                                                                                    
trap_handler                                                                                        
pick_task                                                                                           
[0002] CONTEXT SWITCH TO 3                                                                          
                                                                                                    
start of task_body                                                                                  
[0002] TASK 3 START                                                                                 
                                                                                                    
trap_handler                                                                                        
                                                                                                    
tick   
*/