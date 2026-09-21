/* MinGW-w64 longjmp() unwinds through SEH by default; leaving the noreturn
 * firmware frames that way dies with STATUS_BAD_STACK once they are optimised. */
#define __USE_MINGW_SETJMP_NON_SEH
#include <setjmp.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"line %d: %s\n",__LINE__,#x); return 1; } } while(0)
/* Fake peripherals. Register bit values (RCC_CSR_*, IWDG_*, DBGMCU_*) are passed
 * in with -D by test_reset_guard.py, which reads them from the vendor header. */
typedef struct { volatile uint32_t CSR; } RCC_TypeDef;
typedef struct { volatile uint32_t KR,PR,RLR,SR,WINR; } IWDG_TypeDef;
typedef struct { volatile uint32_t IDCODE,CR,APB1FZR1,APB1FZR2,APB2FZ; } DBGMCU_TypeDef;
static RCC_TypeDef rcc;
static IWDG_TypeDef iwdg;
static DBGMCU_TypeDef dbgmcu;
#define RCC (&rcc)
#define IWDG (&iwdg)
#define DBGMCU (&dbgmcu)
#define GUARD_BYTES 16
static unsigned char *record_mem;
#define RESET_GUARD_RECORD_PTR ((volatile reset_guard_record_t *)(void *)(record_mem+GUARD_BYTES))
static uint16_t key_log[64];
static int key_count;
/* Checks the retained record at every key write; defined below the module. */
static void on_key(uint32_t key);
#define RESET_GUARD_IWDG_KEY(key) (key_log[key_count++ % 64]=(uint16_t)(key), on_key(key), IWDG->KR=(key))
static jmp_buf reset_jmp;
static int system_resets,bootloader_requests,irq_disables;
static int cs_depth,cs_enters;
static uint32_t critical_section_enter(void) { cs_enters++; return (uint32_t)cs_depth++; }
static void critical_section_exit(uint32_t p) { (void)p; cs_depth--; }
static void __disable_irq(void) { irq_disables++; }
static void __DSB(void) {}
static _Noreturn void NVIC_SystemReset(void) { system_resets++; longjmp(reset_jmp,1); }
static void Request_Affine_Bootloader_And_Reset(void) { bootloader_requests++; longjmp(reset_jmp,2); }
/* FIRMWARE_MODULE */
#define POR (RCC_CSR_BORRSTF|RCC_CSR_PINRSTF)
#define WDG (RCC_CSR_IWDGRSTF|RCC_CSR_PINRSTF)
#define SFT (RCC_CSR_SFTRSTF|RCC_CSR_PINRSTF)
#define REC RESET_GUARD_RECORD_PTR
#define RAW (record_mem+GUARD_BYTES)
#define ALL RESET_GUARD_TASK_ALL
#define BUSY (IWDG_SR_PVU|IWDG_SR_RVU)
#define ARMED RESET_GUARD_RECORD_ARMED
static int armed(void) { return reset_guard_record_valid(REC) && (REC->pending_fault_reason&ARMED)!=0; }
/* The bootloader removes the reset flags, so a watchdog that is started or
 * reloaded while the record is not marked would reset the board uncounted. */
static int unmarked_keys,feed_total;
static void on_key(uint32_t key) {
    if((key==0xCCCCu || key==0xAAAAu) && !armed()) unmarked_keys++;
    if(key==0xAAAAu) feed_total++;
}
/* A reset: startup zeroes .bss and the IWDG is stopped, the retained record and
 * the reset flags survive. Returns 0 when the app carries on, 2 when it asked
 * for the bootloader. */
static int boot(uint32_t flags) {
    memset(&reset_guard_info,0,sizeof(reset_guard_info));
    memset(&reset_guard_supervisor,0,sizeof(reset_guard_supervisor));
    reset_guard_seen_mask=0; memset(&iwdg,0,sizeof(iwdg)); dbgmcu.APB1FZR1=0; key_count=0;
    rcc.CSR=flags;
    switch(setjmp(reset_jmp)) { case 0: reset_guard_boot(); return 0; case 1: return 1; default: return 2; }
}
static int fault(uint8_t reason,uint32_t pc,uint32_t lr) {
    switch(setjmp(reset_jmp)) { case 0: reset_guard_fault(reason,pc,lr); case 1: return 1; default: return 2; }
}
static int assert_fail(void) {
    switch(setjmp(reset_jmp)) { case 0: reset_guard_assert_failed(); case 1: return 1; default: return 2; }
}
/* One UsbTx_Task pass at `now`, after the tasks in `bits` ran their loop top. */
static void pass(uint8_t bits,uint32_t now) {
    for(uint8_t bit=1;bit<=RESET_GUARD_TASK_USBTX;bit<<=1) if(bits&bit) reset_guard_checkin(bit);
    reset_guard_supervise(now);
}
static int feeds(void) { int n=0; for(int i=0;i<key_count && i<64;i++) n+=(key_log[i]==0xAAAA); return n; }
static reset_guard_info_t info(void) { reset_guard_info_t out; reset_guard_get_info(&out); return out; }
/* Runs the supervisor to the point where the watchdog is armed and reloaded. */
static uint32_t arm(uint32_t now) { pass(ALL,now++); pass(0,now++); return now; }
/* One task stays away for longer than the 4 s timeout. On the target that ends
 * in an IWDG reset; here it must end without a single reload. */
static int starved(uint8_t missing,uint32_t *now) {
    int before=feed_total;
    for(int i=0;i<5000;i++) pass(ALL&~missing,(*now)++);
    return feed_total==before;
}
/* The real boot chain: every boot arrives with RCC->CSR == 0. */
#define CHAIN 0u
static int guards_intact(void) {
    for(int i=0;i<GUARD_BYTES;i++) if(record_mem[i]!=0xEE || record_mem[GUARD_BYTES+16+i]!=0xEE) return 0;
    return 1;
}
int main(int argc,char **argv) {
    int test=(argc>1)?atoi(argv[1]):-1; uint32_t t=1000;
    record_mem=malloc(GUARD_BYTES*2+16); if(!record_mem) return 3;
    memset(record_mem,0xEE,GUARD_BYTES*2+16);
    if(test==0) {
        /* Power-on RAM garbage, including near misses, must read as "no history". */
        static const unsigned char fills[]={0x00,0xFF,0xA5,0x47};
        for(unsigned i=0;i<sizeof(fills);i++) {
            memset(RAW,fills[i],16); CHECK(!reset_guard_record_valid(REC));
            CHECK(boot(WDG)==0); CHECK(info().consecutive_unhealthy==1 && info().last_fault_reason==0);
            CHECK(!info().safe_mode && reset_guard_record_valid(REC));
        }
        memset(RAW,0,16); REC->magic=RESET_GUARD_RECORD_MAGIC; REC->consecutive_unhealthy=200;
        REC->pending_fault_reason=RESET_GUARD_FAULT_HARDFAULT; REC->check=0x12345678;
        CHECK(boot(SFT)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_SOFTWARE);
        CHECK(info().consecutive_unhealthy==0 && !info().safe_mode && bootloader_requests==0);
        reset_guard_record_write(REC,200,0,0,0); REC->magic=0x5248;
        CHECK(boot(WDG)==0); CHECK(info().consecutive_unhealthy==1);
        /* Self-consistent check word but foreign magic: another layout, not ours. */
        reset_guard_record_write(REC,200,0,0,0); REC->magic=0x5248; REC->check=reset_guard_record_check(REC);
        CHECK(boot(WDG)==0); CHECK(info().consecutive_unhealthy==1);
        /* A fault recorded on top of garbage starts counting from zero. */
        memset(RAW,0xC3,16); CHECK(fault(RESET_GUARD_FAULT_BUSFAULT,1,2)==1);
        CHECK(boot(SFT)==0); CHECK(info().consecutive_unhealthy==1 && info().last_fault_reason==RESET_GUARD_FAULT_BUSFAULT);
        CHECK(guards_intact());
    } else if(test==1) {
        /* Power-on wipes history even if the record happened to survive. */
        reset_guard_record_write(REC,2,0,0,0);
        CHECK(boot(POR)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_POWER_ON);
        CHECK(info().consecutive_unhealthy==0 && !info().safe_mode && REC->consecutive_unhealthy==0);
        CHECK((rcc.CSR&RCC_CSR_RMVF)!=0);
        /* BOR outranks a watchdog flag that accumulated before it. */
        reset_guard_record_write(REC,2,0,0,0);
        CHECK(boot(POR|RCC_CSR_IWDGRSTF)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_POWER_ON);
        CHECK(info().consecutive_unhealthy==0);
    } else if(test==2) {
        /* Three watchdog boots: the third runs without a watchdog, in the app. */
        CHECK(boot(POR)==0);
        for(int n=1;n<=3;n++) {
            CHECK(boot(WDG)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_WATCHDOG);
            CHECK(info().consecutive_unhealthy==n && info().safe_mode==(n>=3));
        }
        CHECK(bootloader_requests==0 && system_resets==0);
        for(int i=0;i<70000;i++) pass(ALL,t++);
        CHECK(key_count==0 && iwdg.KR==0 && iwdg.PR==0 && iwdg.RLR==0 && dbgmcu.APB1FZR1==0);
        CHECK(!info().watchdog_running && info().safe_mode);
        /* Safe mode still proves itself healthy, so it does not outlive this boot. */
        CHECK(reset_guard_record_valid(REC) && REC->consecutive_unhealthy==0);
        CHECK(boot(WDG)==0); CHECK(info().consecutive_unhealthy==1 && !info().safe_mode);
    } else if(test==3) {
        /* Three fault boots: hand over to the bootloader with a clean record. */
        CHECK(boot(POR)==0);
        for(int n=1;n<=2;n++) {
            CHECK(fault(RESET_GUARD_FAULT_HARDFAULT,0x08006100u+n,0x08006200u)==1);
            CHECK(boot(SFT)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_FAULT);
            CHECK(info().consecutive_unhealthy==n && !info().safe_mode && bootloader_requests==0);
        }
        CHECK(fault(RESET_GUARD_FAULT_HARDFAULT,0x08006103u,0x08006200u)==1);
        CHECK(boot(SFT)==2); CHECK(bootloader_requests==1);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_FAULT && info().last_fault_pc==0x08006103u);
        CHECK(reset_guard_record_valid(REC) && REC->consecutive_unhealthy==0 && REC->pending_fault_reason==0);
        /* The image flashed next is not judged by this one's history. */
        CHECK(boot(SFT)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_SOFTWARE);
        CHECK(info().consecutive_unhealthy==0 && !info().safe_mode && bootloader_requests==1);
    } else if(test==4) {
        /* 60 s of on-time rounds clears the count; not a millisecond earlier. */
        CHECK(boot(POR)==0); CHECK(boot(WDG)==0); CHECK(boot(WDG)==0); CHECK(info().consecutive_unhealthy==2);
        uint32_t start=t; t=arm(t);
        while((uint32_t)(t-start)<60000u) { pass(ALL,t++); CHECK(REC->consecutive_unhealthy==2); }
        pass(ALL,t++); CHECK(reset_guard_record_valid(REC) && REC->consecutive_unhealthy==0);
        CHECK(info().consecutive_unhealthy==2);
        CHECK(boot(WDG)==0); CHECK(info().consecutive_unhealthy==1 && !info().safe_mode);
    } else if(test==5) {
        /* An intentional software reset between two watchdog resets clears the count. */
        CHECK(boot(POR)==0); CHECK(boot(WDG)==0); CHECK(boot(WDG)==0); CHECK(info().consecutive_unhealthy==2);
        CHECK(boot(SFT)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_SOFTWARE && info().consecutive_unhealthy==0);
        CHECK(boot(WDG)==0); CHECK(info().consecutive_unhealthy==1 && !info().safe_mode);
        CHECK(boot(RCC_CSR_PINRSTF)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_PIN && info().consecutive_unhealthy==0);
    } else if(test==6) {
        /* Fault record round-trips and is consumed exactly once. */
        CHECK(boot(POR)==0); CHECK(boot(WDG)==0);
        CHECK(fault(RESET_GUARD_FAULT_STACK_OVERFLOW,0x20001234u,0x63756F54u)==1);
        CHECK(system_resets==1 && irq_disables==1 && bootloader_requests==0);
        CHECK(reset_guard_record_valid(REC) && REC->consecutive_unhealthy==1);
        CHECK(boot(SFT)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_FAULT);
        CHECK(info().last_fault_reason==RESET_GUARD_FAULT_STACK_OVERFLOW);
        CHECK(info().last_fault_pc==0x20001234u && info().last_fault_lr==0x63756F54u);
        CHECK(info().consecutive_unhealthy==2 && REC->pending_fault_reason==0);
        CHECK(boot(SFT)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_SOFTWARE);
        CHECK(info().last_fault_reason==0 && info().last_fault_pc==0 && info().last_fault_lr==0);
        CHECK(info().consecutive_unhealthy==0);
        /* Reason 0 / out of range must not read back as a clean software reset. */
        CHECK(fault(0,5,6)==1); CHECK(boot(SFT)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_FAULT && info().last_fault_reason==RESET_GUARD_FAULT_UNKNOWN);
        CHECK(fault(200,5,6)==1); CHECK(boot(SFT)==0); CHECK(info().last_fault_reason==RESET_GUARD_FAULT_UNKNOWN);
        /* configASSERT path records a call site. */
        CHECK(boot(POR)==0); CHECK(assert_fail()==1); CHECK(boot(SFT)==0);
        CHECK(info().last_fault_reason==RESET_GUARD_FAULT_ASSERT && info().last_fault_pc!=0);
        /* A recorded fault followed by a watchdog reset is still unhealthy, once. */
        CHECK(boot(POR)==0); CHECK(fault(RESET_GUARD_FAULT_NMI,7,8)==1); CHECK(boot(WDG|RCC_CSR_SFTRSTF)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_WATCHDOG && info().consecutive_unhealthy==1);
        CHECK(info().last_fault_reason==RESET_GUARD_FAULT_NMI && REC->pending_fault_reason==0);
        reset_guard_get_info(NULL);
        CHECK(guards_intact());
    } else if(test==7) {
        /* Start sequence and the check-in mask. */
        CHECK(boot(POR)==0);
        /* Touch and Button sleep 1 s before their loops: nothing may be armed yet. */
        for(int i=0;i<1100;i++) pass(ALL&~(RESET_GUARD_TASK_TOUCH|RESET_GUARD_TASK_BUTTON),t++);
        CHECK(key_count==0 && !info().watchdog_running && iwdg.PR==0);
        iwdg.SR=BUSY; pass(RESET_GUARD_TASK_TOUCH|RESET_GUARD_TASK_BUTTON,t++);
        CHECK(key_count==2 && key_log[0]==0xCCCC && key_log[1]==0x5555);
        CHECK(iwdg.PR==IWDG_PR_PR_2 && iwdg.RLR==1999u && iwdg.WINR==0);
        CHECK((dbgmcu.APB1FZR1&DBGMCU_APB1FZR1_DBG_IWDG_STOP)!=0);
        CHECK(info().watchdog_running==1 && reset_guard_seen_mask==0);
        /* No reload while PR/RLR are still crossing clock domains. */
        for(int i=0;i<10;i++) { pass(ALL,t++); CHECK(key_count==2); }
        iwdg.SR=0; pass(0,t++); CHECK(key_count==3 && key_log[2]==0xAAAA);
        pass(ALL,t++); CHECK(feeds()==2 && reset_guard_seen_mask==0);
        /* Any one task missing for longer than the timeout: never a feed. */
        for(uint8_t missing=1;missing<=RESET_GUARD_TASK_USBTX;missing<<=1) {
            int before=feeds();
            for(int i=0;i<5000;i++) pass(ALL&~missing,t++);
            CHECK(feeds()==before);
            pass(missing,t++); CHECK(feeds()==before+1 && reset_guard_seen_mask==0);
            key_count=0;
        }
        /* Tasks run at different rates: the feed comes with the last bit, once. */
        for(uint8_t bit=1;bit<RESET_GUARD_TASK_USBTX;bit<<=1) { pass(bit,t++); CHECK(feeds()==0); }
        pass(RESET_GUARD_TASK_USBTX,t++); CHECK(feeds()==1);
        pass(0,t++); CHECK(feeds()==1);
        /* Bits outside the task set cannot stand in for a task. */
        reset_guard_checkin(0xE0); pass(ALL&~RESET_GUARD_TASK_LED,t++); CHECK(feeds()==1);
        CHECK(system_resets==0 && bootloader_requests==0);
    } else if(test==8) {
        /* A missed window restarts the healthy timer. */
        CHECK(boot(POR)==0); CHECK(boot(WDG)==0); CHECK(boot(WDG)==0);
        t=arm(t);
        for(int i=0;i<59000;i++) pass(ALL,t++);
        for(int i=0;i<2000;i++) pass(ALL&~RESET_GUARD_TASK_COMMAND,t++);
        uint32_t resumed=t;
        while((uint32_t)(t-resumed)<60000u) { pass(ALL,t++); CHECK(REC->consecutive_unhealthy==2); }
        pass(ALL,t++); CHECK(REC->consecutive_unhealthy==0);
        /* A gap inside the late-round limit (flash erase, USB hold) does not. */
        CHECK(boot(WDG)==0); CHECK(boot(WDG)==0); t=arm(t); uint32_t start=t;
        for(int i=0;i<30000;i++) pass(ALL,t++);
        t+=900; while((uint32_t)(t-start)<60100u) pass(ALL,t++);
        CHECK(REC->consecutive_unhealthy==0);
    } else if(test==9) {
        /* Stuck status flags: bounded wait, then carry on; across the tick wrap. */
        CHECK(boot(POR)==0); t=UINT32_MAX-20u; iwdg.SR=BUSY;
        pass(ALL,t++); CHECK(key_count==2);
        for(int i=0;i<49;i++) { pass(ALL,t++); CHECK(key_count==2); }
        pass(ALL,t++); CHECK(key_count==3 && key_log[2]==0xAAAA);
        for(int i=0;i<10;i++) pass(ALL,t++);
        CHECK(feeds()==11 && t<1000u);
    } else if(test==10) {
        /* Classification precedence, saturation and mixed unhealthy causes. */
        CHECK(reset_guard_classify(WDG|RCC_CSR_SFTRSTF,0)==RESET_GUARD_CAUSE_WATCHDOG);
        CHECK(reset_guard_classify(RCC_CSR_WWDGRSTF|RCC_CSR_PINRSTF,0)==RESET_GUARD_CAUSE_WATCHDOG);
        CHECK(reset_guard_classify(SFT,0)==RESET_GUARD_CAUSE_SOFTWARE);
        CHECK(reset_guard_classify(SFT,1)==RESET_GUARD_CAUSE_FAULT);
        CHECK(reset_guard_classify(POR|RCC_CSR_SFTRSTF,1)==RESET_GUARD_CAUSE_POWER_ON);
        CHECK(reset_guard_classify(RCC_CSR_PINRSTF,1)==RESET_GUARD_CAUSE_PIN);
        CHECK(reset_guard_classify(0,0)==RESET_GUARD_CAUSE_OTHER);
        CHECK(reset_guard_classify(RCC_CSR_OBLRSTF,0)==RESET_GUARD_CAUSE_OTHER);
        CHECK(reset_guard_classify(RCC_CSR_LPWRRSTF|RCC_CSR_RMVF,0)==RESET_GUARD_CAUSE_OTHER);
        reset_guard_record_write(REC,2,0,0,0); CHECK(boot(0)==0); CHECK(info().consecutive_unhealthy==0);
        reset_guard_record_write(REC,254,0,0,0);
        CHECK(boot(WDG)==0); CHECK(info().consecutive_unhealthy==255 && info().safe_mode);
        CHECK(boot(WDG)==0); CHECK(info().consecutive_unhealthy==255 && REC->consecutive_unhealthy==255);
        /* watchdog, watchdog, fault -> bootloader */
        CHECK(boot(POR)==0); CHECK(boot(WDG)==0); CHECK(boot(WDG)==0);
        CHECK(fault(RESET_GUARD_FAULT_ERROR_HANDLER,1,0)==1); CHECK(boot(SFT)==2); CHECK(bootloader_requests==1);
        /* fault, fault, watchdog -> safe mode in the app, no bootloader */
        CHECK(boot(POR)==0);
        CHECK(fault(RESET_GUARD_FAULT_MALLOC_FAILED,1,0)==1); CHECK(boot(SFT)==0);
        CHECK(fault(RESET_GUARD_FAULT_MALLOC_FAILED,1,0)==1); CHECK(boot(SFT)==0);
        CHECK(boot(WDG)==0); CHECK(info().safe_mode && info().consecutive_unhealthy==3 && bootloader_requests==1);
        /* a fault while in safe mode is the fourth unhealthy boot -> bootloader */
        CHECK(fault(RESET_GUARD_FAULT_HARDFAULT,1,0)==1); CHECK(boot(SFT)==2); CHECK(bootloader_requests==2);
    } else if(test==11) {
        /* A task that never reaches its loop: armed after the grace period and
         * left to expire, instead of staying unprotected for the whole boot. */
        CHECK(boot(POR)==0); t=5;
        for(int i=0;i<10000;i++) { pass(ALL&~RESET_GUARD_TASK_TOUCH,t++); CHECK(key_count==0); }
        pass(ALL&~RESET_GUARD_TASK_TOUCH,t++);
        CHECK(key_count==2 && key_log[0]==0xCCCC && key_log[1]==0x5555 && info().watchdog_running);
        pass(ALL&~RESET_GUARD_TASK_TOUCH,t++); CHECK(key_count==3 && key_log[2]==0xAAAA);
        for(int i=0;i<5000;i++) pass(ALL&~RESET_GUARD_TASK_TOUCH,t++);
        CHECK(key_count==3);
        /* It was only slow: feeding resumes with the first full round. */
        pass(RESET_GUARD_TASK_TOUCH,t++); CHECK(feeds()==2 && reset_guard_seen_mask==0);
        /* Safe mode never arms, however long a task stays away. */
        CHECK(boot(WDG)==0); CHECK(boot(WDG)==0); CHECK(boot(WDG)==0); CHECK(info().safe_mode);
        for(int i=0;i<30000;i++) pass(ALL&~RESET_GUARD_TASK_BUTTON,t++);
        CHECK(key_count==0 && !info().watchdog_running && iwdg.PR==0);
    } else if(test==12) {
        /* Real chain, fault loop: FAULT, FAULT, FAULT -> bootloader, clean record. */
        memset(RAW,0xA5,16); CHECK(boot(CHAIN)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_OTHER && info().consecutive_unhealthy==0);
        for(int n=1;n<=2;n++) {
            /* First one dies in init, before the watchdog exists; the next after arming. */
            if(n>1) { t=arm(t); CHECK(armed()); }
            CHECK(fault(RESET_GUARD_FAULT_HARDFAULT,0x08006100u+n,0x08006200u)==1);
            CHECK(boot(CHAIN)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_FAULT);
            CHECK(info().last_fault_reason==RESET_GUARD_FAULT_HARDFAULT && info().last_fault_pc==0x08006100u+n);
            CHECK(info().consecutive_unhealthy==n && !info().safe_mode && bootloader_requests==0);
        }
        t=arm(t); CHECK(fault(RESET_GUARD_FAULT_HARDFAULT,0x08006103u,0x08006200u)==1);
        CHECK(boot(CHAIN)==2); CHECK(bootloader_requests==1);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_FAULT && info().last_fault_pc==0x08006103u);
        CHECK(info().consecutive_unhealthy==3 && key_count==0);
        CHECK(reset_guard_record_valid(REC) && REC->consecutive_unhealthy==0 && REC->pending_fault_reason==0);
        CHECK(REC->fault_pc==0 && REC->fault_lr==0);
        /* The image flashed next is not judged by this one's history. */
        CHECK(boot(CHAIN)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_OTHER);
        CHECK(info().consecutive_unhealthy==0 && !info().safe_mode && bootloader_requests==1);
        /* watchdog, watchdog, fault -> bootloader as well */
        for(int n=1;n<=2;n++) { t=arm(t); CHECK(starved(RESET_GUARD_TASK_LED,&t)); CHECK(boot(CHAIN)==0); }
        CHECK(info().consecutive_unhealthy==2);
        t=arm(t); CHECK(fault(RESET_GUARD_FAULT_ERROR_HANDLER,1,0)==1); CHECK(boot(CHAIN)==2); CHECK(bootloader_requests==2);
        CHECK(guards_intact());
    } else if(test==13) {
        /* Real chain, hung task: WATCHDOG x3, third boot is safe mode in the app. */
        static const uint8_t hung[]={RESET_GUARD_TASK_TOUCH,RESET_GUARD_TASK_COMMAND,RESET_GUARD_TASK_USBTX};
        memset(RAW,0xA5,16); CHECK(boot(CHAIN)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_OTHER);
        for(int n=1;n<=3;n++) {
            if(n==2) {
                /* This one never reaches its loop: armed by the grace period instead. */
                for(int i=0;i<=10000;i++) pass(ALL&~hung[n-1],t++);
                CHECK(key_count==2 && key_log[0]==0xCCCC);
                pass(ALL&~hung[n-1],t++); CHECK(key_count==3 && key_log[2]==0xAAAA);
            } else {
                t=arm(t);
            }
            CHECK(armed() && REC->consecutive_unhealthy==n-1 && info().watchdog_running);
            CHECK(starved(hung[n-1],&t));
            CHECK(boot(CHAIN)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_WATCHDOG);
            CHECK(info().consecutive_unhealthy==n && info().safe_mode==(n>=3) && info().last_fault_reason==0);
            CHECK(!armed() && REC->pending_fault_reason==0 && REC->consecutive_unhealthy==n);
        }
        CHECK(bootloader_requests==0 && system_resets==0);
        /* Safe mode: playable, and the same hang no longer resets anything. */
        for(int i=0;i<30000;i++) pass(ALL&~RESET_GUARD_TASK_TOUCH,t++);
        for(int i=0;i<70000;i++) pass(ALL,t++);
        CHECK(key_count==0 && iwdg.KR==0 && iwdg.PR==0 && iwdg.RLR==0 && dbgmcu.APB1FZR1==0);
        CHECK(!info().watchdog_running && info().safe_mode && bootloader_requests==0);
        /* It proved itself healthy without a watchdog: count gone, and no marker,
         * or unplugging a safe-mode board would read as a watchdog reset. */
        CHECK(reset_guard_record_valid(REC) && REC->consecutive_unhealthy==0 && REC->pending_fault_reason==0);
        CHECK(boot(CHAIN)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_OTHER && !info().safe_mode);
        /* fault, fault, watchdog -> safe mode, never the bootloader */
        CHECK(fault(RESET_GUARD_FAULT_MALLOC_FAILED,1,0)==1); CHECK(boot(CHAIN)==0);
        t=arm(t); CHECK(fault(RESET_GUARD_FAULT_MALLOC_FAILED,1,0)==1); CHECK(boot(CHAIN)==0);
        t=arm(t); CHECK(starved(RESET_GUARD_TASK_BUTTON,&t)); CHECK(boot(CHAIN)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_WATCHDOG && info().consecutive_unhealthy==3);
        CHECK(info().safe_mode && bootloader_requests==0);
        /* Safe mode left by unplugging (SRAM may survive): back to normal. */
        CHECK(boot(CHAIN)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_OTHER);
        CHECK(info().consecutive_unhealthy==0 && !info().safe_mode);
        CHECK(guards_intact());
    } else if(test==14) {
        /* Real chain: intentional resets while armed are announced, never counted. */
        memset(RAW,0xA5,16); CHECK(boot(CHAIN)==0);
        for(int n=0;n<5;n++) {
            t=arm(t); for(int i=0;i<200;i++) pass(ALL,t++);
            CHECK(armed()); int disables=irq_disables;
            reset_guard_prepare_intentional_reset();
            CHECK(irq_disables==disables+1 && cs_depth==0);
            CHECK(reset_guard_record_valid(REC) && REC->pending_fault_reason==0 && REC->consecutive_unhealthy==0);
            CHECK(boot(CHAIN)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_OTHER);
            CHECK(info().consecutive_unhealthy==0 && !info().safe_mode && info().last_fault_reason==0);
        }
        /* The hook only drops the marker; it is the clean boot that clears a count. */
        t=arm(t); CHECK(starved(RESET_GUARD_TASK_LED,&t)); CHECK(boot(CHAIN)==0);
        t=arm(t); CHECK(starved(RESET_GUARD_TASK_LED,&t)); CHECK(boot(CHAIN)==0); CHECK(info().consecutive_unhealthy==2);
        t=arm(t); reset_guard_prepare_intentional_reset();
        CHECK(reset_guard_record_valid(REC) && REC->pending_fault_reason==0 && REC->consecutive_unhealthy==2);
        CHECK(boot(CHAIN)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_OTHER && info().consecutive_unhealthy==0);
        /* Before arming, twice in a row, and on top of garbage: all harmless. */
        reset_guard_prepare_intentional_reset(); reset_guard_prepare_intentional_reset();
        CHECK(boot(CHAIN)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_OTHER);
        memset(RAW,0x3C,16); reset_guard_prepare_intentional_reset(); CHECK(reset_guard_record_valid(REC));
        CHECK(boot(CHAIN)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_OTHER && info().consecutive_unhealthy==0);
        /* A reset site without the hook is fail-safe: one WATCHDOG count, nothing else. */
        t=arm(t); CHECK(boot(CHAIN)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_WATCHDOG);
        CHECK(info().consecutive_unhealthy==1 && !info().safe_mode);
        CHECK(bootloader_requests==0 && system_resets==0 && guards_intact());
    } else if(test==15) {
        /* Real chain: the 60 s healthy mark forgives the count, not the marker. */
        memset(RAW,0xA5,16); CHECK(boot(CHAIN)==0);
        for(int n=1;n<=2;n++) { t=arm(t); CHECK(starved(RESET_GUARD_TASK_COMMAND,&t)); CHECK(boot(CHAIN)==0); }
        CHECK(info().consecutive_unhealthy==2);
        /* Both task-context record updates happen inside a critical section:
         * five check-ins per round, plus one for the marker / the healthy mark. */
        uint32_t start=t; int enters=cs_enters; t=arm(t); CHECK(cs_enters==enters+6);
        while((uint32_t)(t-start)<60000u) {
            enters=cs_enters; pass(ALL,t++); CHECK(cs_enters==enters+5);
            CHECK(REC->consecutive_unhealthy==2 && armed());
        }
        enters=cs_enters; pass(ALL,t++); CHECK(cs_enters==enters+6);
        CHECK(armed() && REC->consecutive_unhealthy==0 && REC->pending_fault_reason==ARMED);
        for(int i=0;i<5000;i++) pass(ALL,t++);
        /* A hang after the first minute is still a watchdog reset, counted from zero. */
        CHECK(starved(RESET_GUARD_TASK_BUTTON,&t));
        CHECK(boot(CHAIN)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_WATCHDOG);
        CHECK(info().consecutive_unhealthy==1 && !info().safe_mode && info().last_fault_reason==0);
        /* ... and an announced reset after the first minute is still clean. */
        start=t; t=arm(t); while((uint32_t)(t-start)<60100u) pass(ALL,t++);
        CHECK(armed() && REC->consecutive_unhealthy==0);
        reset_guard_prepare_intentional_reset(); CHECK(boot(CHAIN)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_OTHER && info().consecutive_unhealthy==0);
        CHECK(bootloader_requests==0 && guards_intact());
    } else if(test==16) {
        /* Real chain: a fault while armed is a FAULT, and the marker bit never
         * shows up as (part of) a fault reason. */
        memset(RAW,0xA5,16); CHECK(boot(CHAIN)==0); t=arm(t); CHECK(armed());
        CHECK(fault(RESET_GUARD_FAULT_USAGEFAULT,0x08007000u,0x08007100u)==1);
        CHECK(reset_guard_record_valid(REC) && REC->pending_fault_reason==RESET_GUARD_FAULT_USAGEFAULT);
        CHECK(boot(CHAIN)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_FAULT);
        CHECK(info().last_fault_reason==RESET_GUARD_FAULT_USAGEFAULT && info().consecutive_unhealthy==1);
        CHECK(info().last_fault_pc==0x08007000u && info().last_fault_lr==0x08007100u);
        CHECK(REC->pending_fault_reason==0 && REC->fault_pc==0);
        /* The next clean boot is clean, armed or not when it was reset. */
        CHECK(boot(CHAIN)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_OTHER);
        CHECK(info().consecutive_unhealthy==0 && info().last_fault_reason==0 && info().last_fault_pc==0);
        t=arm(t); CHECK(fault(RESET_GUARD_FAULT_ASSERT,3,4)==1); CHECK(boot(CHAIN)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_FAULT);
        t=arm(t); reset_guard_prepare_intentional_reset(); CHECK(boot(CHAIN)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_OTHER && info().consecutive_unhealthy==0);
        /* A caller cannot forge the marker through the reason argument. */
        CHECK(fault(ARMED,5,6)==1); CHECK(REC->pending_fault_reason==RESET_GUARD_FAULT_UNKNOWN);
        CHECK(boot(CHAIN)==0); CHECK(info().last_fault_reason==RESET_GUARD_FAULT_UNKNOWN);
        /* Marker and reason sharing the byte: masked for the test and the report. */
        reset_guard_record_write(REC,0,ARMED|RESET_GUARD_FAULT_BUSFAULT,0x11,0x22);
        CHECK(boot(CHAIN)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_FAULT);
        CHECK(info().last_fault_reason==RESET_GUARD_FAULT_BUSFAULT && info().last_fault_pc==0x11 && REC->pending_fault_reason==0);
        reset_guard_record_write(REC,0,ARMED|RESET_GUARD_FAULT_BUSFAULT,0x11,0x22);
        CHECK(boot(SFT)==0); CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_FAULT);
        CHECK(info().last_fault_reason==RESET_GUARD_FAULT_BUSFAULT && REC->pending_fault_reason==0);
        /* Reset flags present (debugger start, flag-preserving bootloader): they
         * decide, and the marker alone is not a pending fault. */
        reset_guard_record_write(REC,1,ARMED,0,0); CHECK(boot(SFT)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_SOFTWARE && info().consecutive_unhealthy==0 && info().last_fault_reason==0);
        reset_guard_record_write(REC,1,ARMED,0,0); CHECK(boot(RCC_CSR_PINRSTF)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_PIN && info().consecutive_unhealthy==0);
        reset_guard_record_write(REC,1,ARMED,0,0); CHECK(boot(POR)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_POWER_ON && info().consecutive_unhealthy==0);
        reset_guard_record_write(REC,1,ARMED,0,0); CHECK(boot(RCC_CSR_OBLRSTF)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_OTHER && info().consecutive_unhealthy==0);
        reset_guard_record_write(REC,1,ARMED,0,0); CHECK(boot(WDG)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_WATCHDOG && info().consecutive_unhealthy==2 && info().last_fault_reason==0);
        /* Each reset flag ALONE keeps CSR authoritative (NRST as GPIO would drop
         * the PINRSTF that normally accompanies it): an armed record must not
         * turn a lone software / power / low-power flag into WATCHDOG, and an
         * unarmed record must not turn a lone watchdog flag into OTHER. */
        reset_guard_record_write(REC,1,ARMED,0,0); CHECK(boot(RCC_CSR_SFTRSTF)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_SOFTWARE && info().consecutive_unhealthy==0);
        reset_guard_record_write(REC,1,ARMED,0,0); CHECK(boot(RCC_CSR_BORRSTF)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_POWER_ON && info().consecutive_unhealthy==0);
        reset_guard_record_write(REC,1,ARMED,0,0); CHECK(boot(RCC_CSR_LPWRRSTF)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_OTHER && info().consecutive_unhealthy==0);
        reset_guard_record_write(REC,1,0,0,0); CHECK(boot(RCC_CSR_IWDGRSTF)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_WATCHDOG && info().consecutive_unhealthy==2);
        reset_guard_record_write(REC,1,0,0,0); CHECK(boot(RCC_CSR_WWDGRSTF)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_WATCHDOG && info().consecutive_unhealthy==2);
        /* RMVF is not a reset flag: still the flag-less chain. */
        reset_guard_record_write(REC,1,ARMED,0,0); CHECK(boot(RCC_CSR_RMVF)==0);
        CHECK(info().last_reset_cause==RESET_GUARD_CAUSE_WATCHDOG && info().consecutive_unhealthy==2 && !armed());
        /* Marker updates keep count, reason and addresses, and the check word. */
        reset_guard_record_write(REC,2,RESET_GUARD_FAULT_NMI,7,8); reset_guard_record_set_armed(REC,ARMED);
        CHECK(reset_guard_record_valid(REC) && REC->pending_fault_reason==(ARMED|RESET_GUARD_FAULT_NMI));
        CHECK(REC->consecutive_unhealthy==2 && REC->fault_pc==7 && REC->fault_lr==8);
        reset_guard_record_set_armed(REC,0);
        CHECK(reset_guard_record_valid(REC) && REC->pending_fault_reason==RESET_GUARD_FAULT_NMI);
        CHECK(REC->consecutive_unhealthy==2 && REC->fault_pc==7 && REC->fault_lr==8);
        CHECK(bootloader_requests==0 && guards_intact());
    } else if(test==17) {
        /* Each IWDG status flag on its own holds the first reload back, bounded. */
        static const uint32_t busy[]={IWDG_SR_PVU,IWDG_SR_RVU,IWDG_SR_WVU};
        CHECK(RESET_GUARD_IWDG_SR_BUSY==(IWDG_SR_PVU|IWDG_SR_RVU|IWDG_SR_WVU));
        for(unsigned f=0;f<sizeof(busy)/sizeof(busy[0]);f++) {
            CHECK(boot(CHAIN)==0); iwdg.SR=busy[f]; pass(ALL,t++);
            CHECK(key_count==2 && key_log[0]==0xCCCC && key_log[1]==0x5555 && armed());
            for(int i=0;i<10;i++) { pass(ALL,t++); CHECK(key_count==2); }
            iwdg.SR=0; pass(0,t++); CHECK(key_count==3 && key_log[2]==0xAAAA);
            /* Stuck for good: carry on after the settle bound, not before. */
            reset_guard_prepare_intentional_reset();
            CHECK(boot(CHAIN)==0); iwdg.SR=busy[f]; pass(ALL,t++); CHECK(key_count==2);
            for(int i=0;i<49;i++) { pass(ALL,t++); CHECK(key_count==2); }
            pass(ALL,t++); CHECK(key_count==3 && key_log[2]==0xAAAA);
            reset_guard_prepare_intentional_reset();
        }
        /* Status bits outside the mask do not delay it. */
        CHECK(boot(CHAIN)==0); iwdg.SR=~(uint32_t)RESET_GUARD_IWDG_SR_BUSY; pass(ALL,t++); CHECK(key_count==2);
        pass(0,t++); CHECK(key_count==3 && key_log[2]==0xAAAA);
    } else {
        return 2;
    }
    /* Whatever the scenario: the watchdog never ran against an unmarked record,
     * and every task-context record update left its critical section. */
    CHECK(unmarked_keys==0 && cs_depth==0);
    free(record_mem);
    return 0;
}
