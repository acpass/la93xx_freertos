/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * Copyright 2026 LA9310 UE BSP
 *
 * Thin strict no-PCIe runtime FreeRTOS entry point (LA9310_NO_PCIE_RUNTIME=1):
 *   - Zero vMemlogWrite(), zero mem_log.c, zero PCIe Outbound/MSI, zero Host HIF wait.
 *   - Places exclusive la9310_vlink_region_t in TCMU .vlink_ring (0x2000_D000..0x2000_DFFF).
 *   - Runs autonomous DCS / PhyTimer / AVI init while keeping VSPA provably quiescent.
 *   - Runs a single FreeRTOS protocol task driving bsp/firmware/la9310/m4_freertos/.
 */

#include <stdint.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "common.h"
#include "config.h"
#include "debug_console.h"
#include "exceptions.h"
#include "immap.h"
#include "la9310.h"
#include "la9310_avi.h"
#include "drivers/avi/la9310_avi_ds.h"
#include "la9310_dcs_api.h"
#include "la9310_gpio.h"
#include "la9310_main.h"
#include "la9310_pinmux.h"
#include "phytimer.h"
#include "soc.h"

#include "la9310_proto/vlink_ring.h"
#include "m4_link_transport.h"
#include "m4_om_agent.h"
#include "m4_proto_core.h"
#include "m4_rtx_ctrl.h"

#if !defined(LA9310_NO_PCIE_RUNTIME) || (LA9310_NO_PCIE_RUNTIME != 1)
#error "strict_vlink_main.c requires LA9310_NO_PCIE_RUNTIME=1"
#endif

#define STRICT_VLINK_GPIO_DATA_READY 18u
#define STRICT_VLINK_GPIO_BUSY 19u
#define STRICT_VLINK_TASK_STACK_WORDS 1024u
#define STRICT_VLINK_TASK_PRIO (tskIDLE_PRIORITY + 2u)
#define STRICT_VLINK_DEFAULT_ADC_MASK 0x0Fu
#define STRICT_VLINK_DEFAULT_DAC_MASK 0x01u
#define STRICT_VLINK_RSTSR_MAX_POLLS 10000000u

extern uint32_t __bss_start__[];
extern uint32_t __bss_end__[];
int main(void);

/*
 * Freestanding M4 entry replacing newlib crt0/exit/stdio so strict_vlink links
 * with -nostartfiles and zero hosted-runtime syscall warnings.
 * BootROM loads .startup/.interrupts/.text/.data directly into TCML; zero .bss here.
 */
void _start(void) __attribute__((noreturn));
void _start(void)
{
    uint32_t * p = __bss_start__;
    while (p < __bss_end__) {
        *p++ = 0u;
    }
    dsb();
    (void)main();
    for (;;) {
    }
}

/* Global symbol required by upstream drivers (la9310_avi.c checks NULL stats safely). */
struct la9310_info * pLa9310Info = NULL;

/* Exclusive 4 KiB TCMU vlink ring placed at exact BAR2 offset 0x0000_D000. */
volatile la9310_vlink_region_t g_vlink_region
    __attribute__((section(".vlink_ring"), aligned(64), used));

/* Static caller-owned runtime structures (zero post-init heap allocation). */
typedef struct {
    m4_vlink_adapter_t vlink;
    m4_proto_ctx_t proto;
    m4_om_agent_t om;
    m4_rtx_ctrl_t rtx;
    m4_rtx_hw_ops_t rtx_ops;
    m4_vlink_hooks_t vlink_hooks;
    uint32_t m4_flags;
    uint8_t rx_buf[LA9310_VLINK_RING_SIZE];
} strict_vlink_rt_t;

static struct la9310_info g_la9310_info_stub;
static strict_vlink_rt_t g_rt;

static void strict_tmu_init(void)
{
    int idx;
    TmuRegs_t * pTmuHandle = (TmuRegs_t *)TMU_BASE_ADDR;

    out_le32(&pTmuHandle->tmr, TMU_TMR_DISABLE);

    out_le32(&pTmuHandle->ttrcr[0], TMU_TTRCR0_INIT);
    for (idx = 0; idx < TMU_TTRCR0_POINT; idx++) {
        out_le32(&pTmuHandle->ttcfgr, (TMU_TTCFGR_INIT0 + (idx * TMU_TTCFGR_DIFF)));
        if ((idx % 2) == 0) {
            out_le32(&pTmuHandle->tscfgr,
                     (TMU_TSCFGR_INIT0 + (((idx / 2) * TMU_TSCFGR_DIFF0) +
                                          ((idx / 2) * (TMU_TSCFGR_DIFF0 + 1)))));
        } else {
            out_le32(&pTmuHandle->tscfgr,
                     (TMU_TSCFGR_INIT0 + ((((idx + 1) / 2) * TMU_TSCFGR_DIFF0) +
                                          ((idx / 2) * (TMU_TSCFGR_DIFF0 + 1)))));
        }
    }

    out_le32(&pTmuHandle->ttrcr[1], TMU_TTRCR1_INIT);
    for (idx = 0; idx < TMU_TTRCR1_POINT; idx++) {
        out_le32(&pTmuHandle->ttcfgr, (TMU_TTCFGR_INIT1 + (idx * TMU_TTCFGR_DIFF)));
        out_le32(&pTmuHandle->tscfgr, (TMU_TSCFGR_INIT1 + (idx * TMU_TSCFGR_DIFF1)));
    }

    for (idx = 0; idx < TMU_TTRCR2_POINT; idx++) {
        out_le32(&pTmuHandle->ttcfgr, (TMU_TTCFGR_INIT2 + (idx * TMU_TTCFGR_DIFF)));
        out_le32(&pTmuHandle->tscfgr, (TMU_TSCFGR_INIT2 + (idx * TMU_TSCFGR_DIFF2)));
    }

    out_le32(&pTmuHandle->ttrcr[3], TMU_TTRCR3_INIT);
    for (idx = 0; idx < TMU_TTRCR3_POINT; idx++) {
        out_le32(&pTmuHandle->ttcfgr, (TMU_TTCFGR_INIT3 + (idx * TMU_TTCFGR_DIFF)));
        if (idx == (TMU_TTRCR3_POINT - 1)) {
            out_le32(&pTmuHandle->tscfgr, (TMU_TSCFGR_INIT3 + (idx * TMU_TSCFGR_DIFF3) + 1));
        } else {
            out_le32(&pTmuHandle->tscfgr, (TMU_TSCFGR_INIT3 + (idx * TMU_TSCFGR_DIFF3)));
        }
    }

    out_le32(&pTmuHandle->teumr[0], TMU_TEUMR0_ENABLE);
    out_le32(&pTmuHandle->tdemar, TMU_TDEMAR_ENABLE);
    out_le32(&pTmuHandle->tmtmir, TMU_TMTMIR_ENABLE);
    out_le32(&pTmuHandle->monitoringSite[0].tmsar, TMU_TMSAR0_INIT);
    out_le32(&pTmuHandle->monitoringSite[1].tmsar, TMU_TMSAR1_INIT);
    out_le32(&pTmuHandle->monitoringSite[2].tmsar, TMU_TMSAR2_INIT);
    out_le32(&pTmuHandle->tmrtrcr, TMU_TMRTRCTR_INIT);
    out_le32(&pTmuHandle->tmftrcr, TMU_TMFTRCTR_INIT);
    out_le32(&pTmuHandle->tsr, TMU_TSR_INIT);

    for (idx = 0; idx < 10000; idx++) {
        __asm__ volatile("nop");
    }
    out_le32(&pTmuHandle->tmr, TMU_TMR_ENABLE);
}

static int strict_gpio_init(void)
{
    vGpioSetPinMuxSingle(STRICT_VLINK_GPIO_DATA_READY, SET_MUX_GPIO_MODE);
    if (iGpioInit(STRICT_VLINK_GPIO_DATA_READY, output, false) != 0) {
        return -1;
    }
    if (iGpioSetData(STRICT_VLINK_GPIO_DATA_READY, 0u) != 0) {
        return -1;
    }

    vGpioSetPinMuxSingle(STRICT_VLINK_GPIO_BUSY, SET_MUX_GPIO_MODE);
    if (iGpioInit(STRICT_VLINK_GPIO_BUSY, output, false) != 0) {
        return -1;
    }
    if (iGpioSetData(STRICT_VLINK_GPIO_BUSY, 0u) != 0) {
        return -1;
    }
    return 0;
}

static void strict_vlink_set_data_ready(void * hw_ctx, int level)
{
    (void)hw_ctx;
    (void)iGpioSetData(STRICT_VLINK_GPIO_DATA_READY, (level != 0) ? 1u : 0u);
}

static void strict_vlink_set_busy(void * hw_ctx, int level)
{
    (void)hw_ctx;
    (void)iGpioSetData(STRICT_VLINK_GPIO_BUSY, (level != 0) ? 1u : 0u);
}

static void strict_vlink_mem_barrier(void * hw_ctx)
{
    (void)hw_ctx;
    dsb();
    dmb();
}

static uint32_t strict_om_get_uptime_ms(void * hw_ctx)
{
    (void)hw_ctx;
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static int32_t strict_om_get_temp_mc(void * hw_ctx)
{
    TmuRegs_t * pTmu = (TmuRegs_t *)TMU_BASE_ADDR;
    uint32_t val;

    (void)hw_ctx;
    val = IN_32(&pTmu->site[0].tritsr);
    if ((val & 0x80000000u) != 0u) {
        uint32_t deg_c = val & 0x1FFu;
        if (deg_c <= 150u) {
            return (int32_t)(deg_c * 1000u);
        }
    }
    return M4_OM_DEFAULT_TEMP_MC;
}

static int strict_rtx_init_dcs(void * hw_ctx)
{
    (void)hw_ctx;
    return (xDcsInitChecked(STRICT_VLINK_DEFAULT_ADC_MASK, 0, STRICT_VLINK_DEFAULT_DAC_MASK, 0) ==
            pdPASS)
               ? 0
               : -1;
}

static int strict_rtx_init_phytimer(void * hw_ctx)
{
    (void)hw_ctx;
    vPhyTimerReset();
    vPhyTimerEnable(PHY_TMR_DIVISOR);
    vPhyTimerComparatorForce(PHY_TIMER_COMP_R01, ePhyTimerComparatorOut1);
    return 0;
}

static int strict_rtx_init_avi(void * hw_ctx)
{
    (void)hw_ctx;
    /* AVI queues/mutexes are allocated once at boot; skip re-init on PM resume (zero post-init heap). */
    if (iLa9310AviHandle() != NULL) {
        return 0;
    }
    if (iLa9310AviInit() == NULL) {
        return -1;
    }
    return iLa9310AviConfig();
}

static int strict_rtx_verify_vspa_quiescent(void * hw_ctx)
{
    struct vspa_regs * pVspaRegs = (struct vspa_regs *)VSPA_BASE_ADDR;
    uint32_t vcpu_ctrl;
    uint32_t dma_go;

    (void)hw_ctx;
    /* P1-B guarantee: keep VSPA IRQ disabled and verify VCPU/DMA remain quiescent. */
    NVIC_DisableIRQ(IRQ_VSPA);
    OUT_32(&pVspaRegs->vspa_irqen, 0u);
    dsb();

    vcpu_ctrl = IN_32(&pVspaRegs->vcpu_ctrl);
    dma_go = IN_32(&pVspaRegs->dma_go_stat);
    return ((vcpu_ctrl & 0x1u) == 0u && dma_go == 0u) ? 1 : 0;
}

static int strict_rtx_quiesce_rf(void * hw_ctx)
{
    int dcs_ok;

    vPhyTimerReset();
    dcs_ok = (xDcsQuiesceAll() == pdPASS) ? 1 : 0;
    if (strict_rtx_verify_vspa_quiescent(hw_ctx) == 0) {
        return -1;
    }
    return (dcs_ok != 0) ? 0 : -1;
}

static int strict_proto_tx_write_cb(void * user_ctx, const uint8_t * data, size_t len)
{
    strict_vlink_rt_t * rt = (strict_vlink_rt_t *)user_ctx;
    return m4_vlink_write_tx(&rt->vlink, data, len);
}

static int strict_proto_passthrough_cb(void * user_ctx, uint16_t seq, const uint8_t * rx_payload,
                                       uint16_t rx_len, uint8_t * tx_payload, uint16_t tx_cap,
                                       uint16_t * tx_len)
{
    strict_vlink_rt_t * rt = (strict_vlink_rt_t *)user_ctx;
    (void)seq;
    return m4_om_agent_transform_payload(&rt->om, rx_payload, rx_len, tx_payload, tx_cap, tx_len);
}

static int strict_boot_clock_handshake(void)
{
    struct ccsr_dcr * pxDcr = (struct ccsr_dcr *)DCR_BASE_ADDR;

    /*
     * Advertise BOOTING in the vlink header before requesting clock config so an
     * already-bound Host immediately observes an autonomous M4 restart. Keep waiting
     * cleanly in BOOTING rather than latching permanent FAULT if Host is momentarily
     * busy or suspended; Host-side boot/monitor logic owns its own deadlines.
     */
    g_vlink_region.ring.ctrl.m4_state = (uint32_t)LA9310_VLINK_STATE_BOOTING;
    dsb();
    OUT_32(&pxDcr->ulScratchrw[LA9310_BOOT_HSHAKE_SCRATCH_REG], LA9310_HOST_START_CLOCK_CONFIG);
    dsb();

    while (IN_32(&pxDcr->ulScratchrw[LA9310_BOOT_HSHAKE_SCRATCH_REG]) !=
           LA9310_HOST_COMPLETE_CLOCK_CONFIG) {
        dmb();
    }

    if (iSocResetHandshakeBounded(STRICT_VLINK_RSTSR_MAX_POLLS) != 0) {
        return -1;
    }
    dsb();

    xDebugConsoleInit((void *)UART_BASEADDR, FINAL_UART_CLOCK_FREQUENCY, UART_BAUDRATE);
    return 0;
}

static void vStrictVlinkProtoTask(void * pvParameters)
{
    strict_vlink_rt_t * rt = (strict_vlink_rt_t *)pvParameters;
    struct ccsr_dcr * pxDcr = (struct ccsr_dcr *)DCR_BASE_ADDR;

    /*
     * Publish STRICT_READY and LA9310_HOST_START_DRIVER_INIT only after FreeRTOS
     * vTaskStartScheduler() has created the idle/timer tasks and started this task (W4).
     */
    if (m4_vlink_init(&rt->vlink, &g_vlink_region, rt->m4_flags, &rt->vlink_hooks) != M4_PROTO_OK) {
        g_vlink_region.ring.ctrl.m4_state = (uint32_t)LA9310_VLINK_STATE_FAULT;
        dsb();
        for (;;) {
            vTaskDelay(pdMS_TO_TICKS(10u));
        }
    }
    OUT_32(&pxDcr->ulScratchrw[LA9310_BOOT_HSHAKE_SCRATCH_REG], LA9310_HOST_START_DRIVER_INIT);
    dsb();

    for (;;) {
        uint32_t new_epoch = 0u;
        int ep_rc;
        int did_work = 0;

        m4_om_agent_refresh(&rt->om, &rt->proto);

        ep_rc = m4_vlink_poll_epoch(&rt->vlink, &new_epoch);
        if (ep_rc == (int)M4_VLINK_EVT_RESET_PENDING) {
            int q_rc;
            m4_proto_reset(&rt->proto);
            q_rc = m4_rtx_ctrl_quiesce(&rt->rtx);
            (void)m4_vlink_enter_quiesced(&rt->vlink, (q_rc == M4_PROTO_OK) ? 1 : 0);
            vTaskDelay(pdMS_TO_TICKS(5u));
            continue;
        } else if (ep_rc == (int)M4_VLINK_EVT_PARK_REQ) {
            m4_proto_reset(&rt->proto);
            (void)m4_vlink_enter_parked(&rt->vlink);
            did_work = 1;
            continue;
        } else if (ep_rc == (int)M4_VLINK_EVT_RESUME_REQ) {
            m4_proto_reset(&rt->proto);
            if (m4_rtx_ctrl_init(&rt->rtx, &rt->rtx_ops) != M4_PROTO_OK ||
                m4_rtx_ctrl_is_vspa_quiescent(&rt->rtx) == 0) {
                g_vlink_region.ring.ctrl.m4_flags &= ~LA9310_VLINK_M4_FLAG_VSPA_QUIESCENT;
                g_vlink_region.ring.ctrl.m4_state = (uint32_t)LA9310_VLINK_STATE_FAULT;
                dsb();
                vTaskDelay(pdMS_TO_TICKS(5u));
                continue;
            }
            (void)m4_vlink_enter_parked(&rt->vlink);
            did_work = 1;
            continue;
        } else if (ep_rc == (int)M4_VLINK_EVT_EPOCH) {
            (void)m4_proto_set_session_epoch(&rt->proto, new_epoch);
            did_work = 1;
        } else if (ep_rc < 0) {
            vTaskDelay(pdMS_TO_TICKS(5u));
            continue;
        }

        if (m4_vlink_is_active(&rt->vlink) != 0) {
            size_t peeked;
            size_t consumed = 0u;

            if (m4_proto_has_pending_tx(&rt->proto) != 0) {
                if (m4_proto_pump_tx(&rt->proto) == M4_PROTO_OK) {
                    did_work = 1;
                }
            }

            peeked = m4_vlink_peek_rx(&rt->vlink, rt->rx_buf, sizeof(rt->rx_buf));
            if (peeked > 0u || m4_link_decoder_has_pending(&rt->proto.decoder) != 0 ||
                m4_proto_has_pending_tx(&rt->proto) != 0) {
                (void)m4_proto_feed_bytes_ex(&rt->proto, (peeked > 0u) ? rt->rx_buf : NULL,
                                             peeked, &consumed);
                if (consumed > 0u) {
                    (void)m4_vlink_consume_rx(&rt->vlink, consumed);
                    did_work = 1;
                }
            }

            m4_vlink_update_status(&rt->vlink, rt->om.last_uptime_ms,
                                   m4_proto_has_pending_tx(&rt->proto));
        }

        if (did_work == 0) {
            vTaskDelay(pdMS_TO_TICKS(1u));
        }
    }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char * pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    g_vlink_region.ring.ctrl.m4_state = (uint32_t)LA9310_VLINK_STATE_FAULT;
    dsb();
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}

void vApplicationMallocFailedHook(void)
{
    g_vlink_region.ring.ctrl.m4_state = (uint32_t)LA9310_VLINK_STATE_FAULT;
    dsb();
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}

int main(void)
{
    m4_om_agent_hooks_t om_hooks;
    m4_proto_cfg_t proto_cfg;
    uint32_t m4_flags;
    int gpio_ok;
    BaseType_t task_rc;

    vSocInit();
    xDebugConsoleInit((void *)UART_BASEADDR, EARLY_UART_CLOCK_FREQUENCY, UART_BAUDRATE);
    vEnableExceptions();

    memset(&g_la9310_info_stub, 0, sizeof(g_la9310_info_stub));
    g_la9310_info_stub.itcm_addr = (void *)TCML_PHY_ADDR;
    g_la9310_info_stub.dtcm_addr = (void *)TCMU_PHY_ADDR;
    g_la9310_info_stub.pxDcr = (void *)DCR_BASE_ADDR;
    pLa9310Info = &g_la9310_info_stub;

    if (strict_boot_clock_handshake() != 0) {
        goto fault_halt;
    }
    strict_tmu_init();
    gpio_ok = (strict_gpio_init() == 0) ? 1 : 0;

    memset(&g_rt.rtx_ops, 0, sizeof(g_rt.rtx_ops));
    g_rt.rtx_ops.init_dcs = strict_rtx_init_dcs;
    g_rt.rtx_ops.init_phytimer = strict_rtx_init_phytimer;
    g_rt.rtx_ops.init_avi = strict_rtx_init_avi;
    g_rt.rtx_ops.verify_vspa_quiescent = strict_rtx_verify_vspa_quiescent;
    g_rt.rtx_ops.quiesce_rf = strict_rtx_quiesce_rf;
    if (m4_rtx_ctrl_init(&g_rt.rtx, &g_rt.rtx_ops) != M4_PROTO_OK) {
        goto fault_halt;
    }

    memset(&om_hooks, 0, sizeof(om_hooks));
    om_hooks.get_uptime_ms = strict_om_get_uptime_ms;
    om_hooks.get_temp_mc = strict_om_get_temp_mc;
    if (m4_om_agent_init(&g_rt.om, &om_hooks) != M4_PROTO_OK) {
        goto fault_halt;
    }

    memset(&proto_cfg, 0, sizeof(proto_cfg));
    proto_cfg.tx_cb = NULL;
    proto_cfg.passthrough_cb = strict_proto_passthrough_cb;
    proto_cfg.user_ctx = &g_rt;
    if (m4_proto_init_ex(&g_rt.proto, &proto_cfg, strict_proto_tx_write_cb, NULL) != M4_PROTO_OK) {
        goto fault_halt;
    }

    memset(&g_rt.vlink_hooks, 0, sizeof(g_rt.vlink_hooks));
    if (gpio_ok != 0) {
        g_rt.vlink_hooks.set_data_ready = strict_vlink_set_data_ready;
        g_rt.vlink_hooks.set_busy = strict_vlink_set_busy;
    }
    g_rt.vlink_hooks.mem_barrier = strict_vlink_mem_barrier;

    m4_flags = LA9310_VLINK_M4_FLAG_NO_PCIE_RT | LA9310_VLINK_M4_FLAG_NO_MEMLOG |
               LA9310_VLINK_M4_FLAG_NO_OUTBOUND | LA9310_VLINK_M4_FLAG_NO_MSI |
               LA9310_VLINK_M4_FLAG_PARK_REBASE;
    if (gpio_ok != 0) {
        m4_flags |= LA9310_VLINK_M4_FLAG_GPIO_HANDSHAKE;
    }
    if (m4_rtx_ctrl_is_vspa_quiescent(&g_rt.rtx) != 0) {
        m4_flags |= LA9310_VLINK_M4_FLAG_VSPA_QUIESCENT;
    }
    g_rt.m4_flags = m4_flags;

    /* Create FreeRTOS task and start scheduler; STRICT_READY is published inside running task. */
    task_rc = xTaskCreate(vStrictVlinkProtoTask, "vlink_proto", STRICT_VLINK_TASK_STACK_WORDS,
                          &g_rt, STRICT_VLINK_TASK_PRIO, NULL);
    if (task_rc != pdPASS) {
        goto fault_halt;
    }

    vTaskStartScheduler();

fault_halt:
    g_vlink_region.ring.ctrl.m4_state = (uint32_t)LA9310_VLINK_STATE_FAULT;
    dsb();
    for (;;) {
    }
}
