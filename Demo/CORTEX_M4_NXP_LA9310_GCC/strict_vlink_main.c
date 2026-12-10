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
#include "fsl_dspi.h"
#include "m4_dspi_proxy.h"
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
#include "m4_no_pcie_policy.h"
#include "m4_vspa_phy_bridge.h"

#if !defined(LA9310_NO_PCIE_RUNTIME) || (LA9310_NO_PCIE_RUNTIME != 1)
#error "strict_vlink_main.c requires LA9310_NO_PCIE_RUNTIME=1"
#endif

#define STRICT_VLINK_GPIO_DATA_READY 18u
#define STRICT_VLINK_GPIO_BUSY 19u
#define STRICT_VLINK_TASK_STACK_WORDS 1024u
#define STRICT_VLINK_ACTIVE_BURST_POLLS 4000u
#define STRICT_VLINK_TASK_PRIO (tskIDLE_PRIORITY + 2u)
#define STRICT_VLINK_DEFAULT_ADC_MASK 0x0Fu
#define STRICT_VLINK_DEFAULT_DAC_MASK 0x01u
#define STRICT_VLINK_RSTSR_MAX_POLLS 10000000u
#define STRICT_VSPA_BOOT_TIMEOUT_MS 200u
#define STRICT_VSPA_STOP_TIMEOUT_MS 10u
#define STRICT_VSPA_BOOT_QUIESCE_MAX_POLLS 100000u
#define STRICT_VSPA_OUT1_FULL (1u << 1u)
#define STRICT_VSPA_IN1_VALID (1u << 3u)
#define STRICT_VSPA_RESET (1u << 16u)
#define STRICT_VSPA_CTRL_CLEAR 0x000100FFu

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
    m4_dspi_proxy_t dspi;
    m4_proto_ctx_t proto;
    m4_om_agent_t om;
    m4_rtx_ctrl_t rtx;
    m4_vspa_phy_bridge_t vspa_bridge;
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

/* LA9310RM pp. 528-529: comparator 19 drives RFCTL-4 (LNA1_EN, M15/GPIO11).
 * The receive LNA stays disabled for both analog TX and digital loopback. */
#define STRICT_LNA1_GPIO 11u
static int strict_rtx_set_rfctl_tx(void *hw_ctx, int tx_enable)
{
    (void)hw_ctx;
    vPhyTimerComparatorForce(PHY_TIMER_COMP_RFCTL_4, ePhyTimerComparatorOut0);
    vPhyTimerComparatorForce(PHY_TIMER_COMP_CH5_TX_ALLOWED,
                             tx_enable ? ePhyTimerComparatorOut1 : ePhyTimerComparatorOut0);
    dsb();
    return 0;
}

static int strict_rtx_init_phytimer(void * hw_ctx)
{
    (void)hw_ctx;
    vPhyTimerReset();
    vPhyTimerEnable(PHY_TMR_DIVISOR);
    vPhyTimerComparatorForce(PHY_TIMER_COMP_R01, ePhyTimerComparatorOut1);
    vPhyTimerComparatorForce(PHY_TIMER_COMP_CH1_RX_ALLOWED, ePhyTimerComparatorOut1);
    vPhyTimerComparatorForce(PHY_TIMER_COMP_CH3_RX_ALLOWED, ePhyTimerComparatorOut1);
    vPhyTimerComparatorForce(PHY_TIMER_COMP_CH4_RX_ALLOWED, ePhyTimerComparatorOut1);
    strict_rtx_set_rfctl_tx(hw_ctx, 0);
    vGpioSetPinMuxSingle(STRICT_LNA1_GPIO, SET_MUX_NON_GPIO_MODE);
    return 0;
}

static void strict_vspa_read_quiesce_snap(void *hw_ctx, m4_vspa_hw_quiesce_snap_t *snap)
{
    struct vspa_regs *regs = (struct vspa_regs *)VSPA_BASE_ADDR;

    (void)hw_ctx;
    snap->vspa_status = IN_32(&regs->vspa_status);
    snap->vcpu_ctrl = IN_32(&regs->vcpu_ctrl);
    snap->vspa_irqen = IN_32(&regs->vspa_irqen);
    snap->ext_go_ena = IN_32(&regs->ext_go_ena);
    snap->axislv_goen0 = IN_32(&regs->axislv_goen0);
    snap->axislv_goen1 = IN_32(&regs->axislv_goen1);
    snap->dma_stat_abort = IN_32(&regs->dma_stat_abort);
    snap->dma_xrun_stat = IN_32(&regs->dma_xrun_stat);
    snap->dma_go_stat = IN_32(&regs->dma_go_stat);
}

static int strict_rtx_verify_vspa_quiescent(void *hw_ctx)
{
    m4_vspa_hw_quiesce_snap_t snap;
    strict_vspa_read_quiesce_snap(hw_ctx, &snap);
    return m4_rtx_vspa_hw_is_quiescent(&snap);
}

static int strict_rtx_quiesce_rf(void * hw_ctx)
{
    int dcs_ok;

    strict_rtx_set_rfctl_tx(hw_ctx, 0);
    vPhyTimerReset();
    dcs_ok = (xDcsQuiesceAll() == pdPASS) ? 1 : 0;
    if (strict_rtx_verify_vspa_quiescent(hw_ctx) == 0) {
        return -1;
    }
    return (dcs_ok != 0) ? 0 : -1;
}

static int strict_rtx_set_axiq_loopback(void *hw_ctx, int enable)
{
    if (!enable) {
        strict_rtx_set_rfctl_tx(hw_ctx, 0);
    }
    vAxiqLoopbackSet(enable != 0, enable != 0 ? SET_AXIQ_LOOPBACK_MASK_ALL : 0u);
    dsb();
    return enable ? strict_rtx_set_rfctl_tx(hw_ctx, 1) : 0;
}

static int strict_vspa_mbox1_try_recv(void *hw_ctx, uint32_t *msb, uint32_t *lsb)
{
    struct vspa_regs *regs = (struct vspa_regs *)VSPA_BASE_ADDR;
    (void)hw_ctx;
    if (!(IN_32(&regs->host_mbox_status) & STRICT_VSPA_IN1_VALID)) {
        return 0;
    }
    *msb = IN_32(&regs->host_in_1_msb);
    *lsb = IN_32(&regs->host_in_1_lsb);
    OUT_32(&regs->vspa_status, VSPA_MBOX1_STATUS);
    dsb();
    return 1;
}

static int strict_vspa_mbox1_send(void *hw_ctx, uint32_t msb, uint32_t lsb)
{
    struct vspa_regs *regs = (struct vspa_regs *)VSPA_BASE_ADDR;
    (void)hw_ctx;
    if (IN_32(&regs->host_mbox_status) & STRICT_VSPA_OUT1_FULL) {
        return -1;
    }
    OUT_32(&regs->host_out_1_msb, msb);
    dmb();
    OUT_32(&regs->host_out_1_lsb, lsb);
    dsb();
    return 0;
}

static int strict_rtx_start_vspa(void *hw_ctx)
{
    struct vspa_regs *regs = (struct vspa_regs *)VSPA_BASE_ADDR;
    uint32_t msb, lsb;
    NVIC_DisableIRQ(IRQ_VSPA);
    OUT_32(&regs->vspa_irqen, 0u);
    (void)strict_vspa_mbox1_try_recv(hw_ctx, &msb, &lsb);
    OUT_32(&regs->vspa_status, VSPA_MBOX_MASK);
    OUT_32(&regs->vcpu_ctrl, (IN_32(&regs->vcpu_ctrl) & ~STRICT_VSPA_CTRL_CLEAR) | M4_VSPA_CTRL_HOST_GO);
    dsb();
    return 0;
}

static int strict_rtx_wait_vspa_boot_mbox1(void *hw_ctx, uint32_t *msb, uint32_t *lsb,
                                           uint32_t timeout_ms)
{
    uint32_t start = strict_om_get_uptime_ms(hw_ctx);
    do {
        if (strict_vspa_mbox1_try_recv(hw_ctx, msb, lsb) == 1) {
            return 0;
        }
        vTaskDelay(1u);
    } while (strict_om_get_uptime_ms(hw_ctx) - start < timeout_ms);
    return -1;
}

static void strict_vspa_request_stop(void *hw_ctx)
{
    uint16_t seq = ++g_rt.vspa_bridge.vspa_seq;
    uint32_t expected = la9310_vspa_mbox1_header(LA9310_VSPA_MBOX1_TAG_RESP,
                                                LA9310_M4_VSPA_STATUS_OK, seq);
    uint32_t cmd_msb, cmd_lsb, resp_msb, resp_lsb;
    uint32_t start = strict_om_get_uptime_ms(hw_ctx);
    int sent = 0;

    la9310_vspa_mbox1_pack_cmd(LA9310_M4_VSPA_OP_STOP, seq, 0u, 0u, &cmd_msb, &cmd_lsb);
    do {
        if (!sent) {
            sent = strict_vspa_mbox1_send(hw_ctx, cmd_msb, cmd_lsb) == 0;
        }
        if (strict_vspa_mbox1_try_recv(hw_ctx, &resp_msb, &resp_lsb) == 1 &&
            sent && resp_msb == expected) {
            return;
        }
        vTaskDelay(1u);
    } while (strict_om_get_uptime_ms(hw_ctx) - start < STRICT_VSPA_STOP_TIMEOUT_MS);
}

static void strict_vspa_write_quiesce_regs(void *hw_ctx)
{
    struct vspa_regs *regs = (struct vspa_regs *)VSPA_BASE_ADDR;
    uint32_t ctrl;

    (void)hw_ctx;
    NVIC_DisableIRQ(IRQ_VSPA);
    OUT_32(&regs->vspa_irqen, 0u);
    OUT_32(&regs->ext_go_ena, 0u);
    OUT_32(&regs->axislv_goen0, 0u);
    OUT_32(&regs->axislv_goen1, 0u);
    ctrl = IN_32(&regs->vcpu_ctrl) & ~(STRICT_VSPA_CTRL_CLEAR | M4_VSPA_CTRL_WAKE_MASK);
    OUT_32(&regs->vcpu_ctrl, ctrl);
    OUT_32(&regs->dma_stat_abort, UINT32_MAX);
    OUT_32(&regs->vcpu_ctrl, ctrl | STRICT_VSPA_RESET);
    dsb();
    OUT_32(&regs->vcpu_ctrl, ctrl);
    OUT_32(&regs->dma_go_stat, UINT32_MAX);
    OUT_32(&regs->axislv_flags0, UINT32_MAX);
    OUT_32(&regs->axislv_flags1, UINT32_MAX);
    OUT_32(&regs->vspa_status, VSPA_MBOX_MASK);
    dsb();
}

static void strict_boot_disable_axiq(void *hw_ctx)
{
    (void)hw_ctx;
    vAxiqLoopbackSet(false, 0u);
    dsb();
}

static void strict_boot_cpu_relax(void *hw_ctx)
{
    (void)hw_ctx;
    __asm__ volatile("nop");
}

static int strict_rtx_init_avi_boot(void *hw_ctx)
{
    static const m4_vspa_boot_quiesce_ops_t ops = {
        .disable_axiq_loopback = strict_boot_disable_axiq,
        .force_quiesce_regs = strict_vspa_write_quiesce_regs,
        .read_quiesce_snap = strict_vspa_read_quiesce_snap,
        .relax = strict_boot_cpu_relax
    };
    (void)hw_ctx; /* Register addresses are fixed on this chip. */
    return m4_rtx_vspa_boot_quiesce(&ops, STRICT_VSPA_BOOT_QUIESCE_MAX_POLLS);
}

static int strict_vspa_force_quiesce_rtos(void *hw_ctx)
{
    uint32_t start;
    strict_vspa_write_quiesce_regs(hw_ctx);
    start = strict_om_get_uptime_ms(hw_ctx);
    while (!strict_rtx_verify_vspa_quiescent(hw_ctx)) {
        if (strict_om_get_uptime_ms(hw_ctx) - start >= STRICT_VSPA_STOP_TIMEOUT_MS) {
            return M4_PROTO_ERR_IO;
        }
        vTaskDelay(1u);
    }
    return M4_PROTO_OK;
}

static int strict_rtx_init_avi_rtos(void *hw_ctx)
{
    strict_boot_disable_axiq(hw_ctx);
    return strict_vspa_force_quiesce_rtos(hw_ctx);
}

static int strict_rtx_stop_vspa(void *hw_ctx)
{
    /* The running PHY clears HOST_GO and wakes on MBOX1. */
    if (g_rt.rtx.vspa_state == M4_VSPA_STATE_ACTIVE) {
        strict_vspa_request_stop(hw_ctx);
    }
    return strict_vspa_force_quiesce_rtos(hw_ctx);
}

/* SHM offsets are word-aligned. Check the complete bus footprint, including a partial tail. */
static int strict_vspa_dmem_valid(uint32_t off, uint32_t len)
{
    return !(off & 3u) && off < LA9310_VSPA_VCPU_DMEM_SIZE && len != 0u &&
           len <= LA9310_VSPA_VCPU_DMEM_SIZE - off &&
           m4_no_pcie_is_addr_allowed(LA9310_VSPA_VCPU_DMEM_BASE + off, (len + 3u) & ~3u) == M4_POLICY_OK;
}

static int strict_vspa_dmem_write(void *hw_ctx, uint32_t off, const void *src, uint32_t len)
{
    const uint8_t *bytes = src;
    (void)hw_ctx;
    if (!strict_vspa_dmem_valid(off, len) || src == NULL) {
        return -1;
    }
    volatile uint32_t *dst = (volatile uint32_t *)(LA9310_VSPA_VCPU_DMEM_BASE + off);
    while (len != 0u) {
        uint32_t count = len < 4u ? len : 4u;
        uint32_t word = count < 4u ? *dst : 0u;
        memcpy(&word, bytes, count);
        *dst++ = word;
        len -= count;
        bytes += count;
    }
    dsb();
    return 0;
}

static int strict_vspa_dmem_read(void *hw_ctx, uint32_t off, void *dst, uint32_t len)
{
    uint8_t *bytes = dst;
    (void)hw_ctx;
    if (!strict_vspa_dmem_valid(off, len) || dst == NULL) {
        return -1;
    }
    volatile const uint32_t *src = (volatile const uint32_t *)(LA9310_VSPA_VCPU_DMEM_BASE + off);
    while (len != 0u) {
        uint32_t count = len < 4u ? len : 4u;
        uint32_t word = *src++;
        memcpy(bytes, &word, count);
        len -= count;
        bytes += count;
    }
    dsb();
    return 0;
}

static int strict_proto_tx_write_cb(void * user_ctx, const uint8_t * data, size_t len)
{
    m4_vspa_phy_bridge_t *bridge = user_ctx;
    strict_vlink_rt_t *rt = bridge->ops.hw_ctx;
    return m4_vlink_write_tx(&rt->vlink, data, len);
}

static uint32_t strict_vspa_prepare_epoch(void *ctx, uint32_t host_flags, uint32_t flags)
{
    strict_vlink_rt_t *rt = ctx;
    return m4_rtx_ctrl_prepare_vlink_epoch(&rt->rtx, host_flags, STRICT_VSPA_BOOT_TIMEOUT_MS,
                                           flags);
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

static void strict_resume_parked(strict_vlink_rt_t *rt)
{
    m4_proto_reset(&rt->proto);
    if (m4_rtx_ctrl_init(&rt->rtx, &rt->rtx_ops) != M4_PROTO_OK) {
        g_vlink_region.ring.ctrl.m4_flags =
            m4_rtx_ctrl_compose_vlink_flags(&rt->rtx, rt->vlink.m4_flags);
        dsb();
        g_vlink_region.ring.ctrl.m4_state = (uint32_t)LA9310_VLINK_STATE_FAULT;
        dsb();
        return;
    }
    rt->vlink.m4_flags = strict_vspa_prepare_epoch(rt, g_vlink_region.ring.ctrl.host_flags,
                                                  rt->vlink.m4_flags);
    (void)m4_vlink_enter_parked(&rt->vlink);
}

static void vStrictVlinkProtoTask(void * pvParameters)
{
    strict_vlink_rt_t * rt = (strict_vlink_rt_t *)pvParameters;
    struct ccsr_dcr * pxDcr = (struct ccsr_dcr *)DCR_BASE_ADDR;
    uint32_t active_burst_polls = 0u;

    rt->rtx_ops.init_avi = strict_rtx_init_avi_rtos;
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

        m4_om_agent_refresh(&rt->om, &rt->proto);

        ep_rc = m4_vlink_poll_epoch(&rt->vlink, &new_epoch);
        if (ep_rc != (int)M4_VLINK_EVT_NONE) {
            active_burst_polls = 0u;
        }
        if (ep_rc == (int)M4_VLINK_EVT_RESET_PENDING) {
            int q_rc;
            m4_vspa_bridge_on_session_reset(&rt->vspa_bridge);
            m4_proto_reset(&rt->proto);
            q_rc = m4_rtx_ctrl_quiesce(&rt->rtx);
            rt->vlink.m4_flags = m4_rtx_ctrl_compose_vlink_flags(&rt->rtx, rt->vlink.m4_flags);
            (void)m4_vlink_enter_quiesced(&rt->vlink, (q_rc == M4_PROTO_OK) ? 1 : 0);
            vTaskDelay(pdMS_TO_TICKS(5u));
            continue;
        } else if (ep_rc == (int)M4_VLINK_EVT_PARK_REQ) {
            m4_vspa_bridge_on_session_reset(&rt->vspa_bridge);
            m4_proto_reset(&rt->proto);
            rt->vlink.m4_flags = m4_rtx_ctrl_compose_vlink_flags(&rt->rtx, rt->vlink.m4_flags);
            (void)m4_vlink_enter_parked(&rt->vlink);
            continue;
        } else if (ep_rc == (int)M4_VLINK_EVT_RESUME_REQ) {
            strict_resume_parked(rt);
            continue;
        } else if (ep_rc == (int)M4_VLINK_EVT_EPOCH) {
            m4_vspa_bridge_on_session_reset(&rt->vspa_bridge);
            (void)m4_proto_set_session_epoch(&rt->proto, new_epoch);
        } else if (ep_rc < 0) {
            m4_vspa_bridge_on_session_reset(&rt->vspa_bridge);
            g_vlink_region.ring.ctrl.m4_flags =
                m4_rtx_ctrl_compose_vlink_flags(&rt->rtx, rt->vlink.m4_flags);
            dsb();
            vTaskDelay(pdMS_TO_TICKS(5u));
            continue;
        }

        if (m4_vlink_is_active(&rt->vlink)) {
            if (m4_vspa_bridge_service_vlink(&rt->vspa_bridge, &rt->vlink, rt->rx_buf,
                                             sizeof(rt->rx_buf)) != 0u) {
                active_burst_polls = STRICT_VLINK_ACTIVE_BURST_POLLS;
                continue;
            }
            if (active_burst_polls > 0u) {
                --active_burst_polls;
                continue;
            }
        } else {
            active_burst_polls = 0u;
        }
        vTaskDelay(pdMS_TO_TICKS(1u));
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

void vApplicationGetIdleTaskMemory(StaticTask_t **task, StackType_t **stack, uint32_t *words)
{
    static StaticTask_t idle_task;
    static StackType_t idle_stack[configMINIMAL_STACK_SIZE];
    *task = &idle_task;
    *stack = idle_stack;
    *words = configMINIMAL_STACK_SIZE;
}

void vApplicationGetTimerTaskMemory(StaticTask_t **task, StackType_t **stack, uint32_t *words)
{
    static StaticTask_t timer_task;
    static StackType_t timer_stack[configTIMER_TASK_STACK_DEPTH];
    *task = &timer_task;
    *stack = timer_stack;
    *words = configTIMER_TASK_STACK_DEPTH;
}

static uint32_t strict_dspi_read32(void *ctx, uint32_t offset)
{
    (void)ctx;
    return in_dspile32((volatile uint32_t *)((uintptr_t)(DSPI_REG_BASE_ADDRESS) + offset));
}

static void strict_dspi_write32(void *ctx, uint32_t offset, uint32_t value)
{
    (void)ctx;
    out_le32((volatile uint32_t *)((uintptr_t)(DSPI_REG_BASE_ADDRESS) + offset), value);
    dsb();
}

static uint32_t strict_dspi_read_devdisr4(void *ctx)
{
    const struct ccsr_dcr *dcr = (const struct ccsr_dcr *)DCR_BASE_ADDR;
    (void)ctx;
    return IN_32(&dcr->ulDevdisr4);
}

static uint32_t strict_dspi_read_pmuxcr(void *ctx, uint8_t index)
{
    (void)ctx;
    return readPMUX(index);
}

static void strict_dspi_mem_barrier(void *ctx)
{
    (void)ctx;
    dsb();
}

static int strict_init_protocol(void)
{
    const m4_dspi_hw_ops_t dspi_ops = {
        .dspi_read32 = strict_dspi_read32, .dspi_write32 = strict_dspi_write32,
        .read_devdisr4 = strict_dspi_read_devdisr4, .read_pmuxcr = strict_dspi_read_pmuxcr,
        .mem_barrier = strict_dspi_mem_barrier
    };
    const m4_om_agent_hooks_t om_hooks = {
        .get_uptime_ms = strict_om_get_uptime_ms,
        .get_temp_mc = strict_om_get_temp_mc
    };
    const m4_vspa_bridge_ops_t bridge_ops = {
        .mbox1_send = strict_vspa_mbox1_send, .mbox1_try_recv = strict_vspa_mbox1_try_recv,
        .dmem_write = strict_vspa_dmem_write, .dmem_read = strict_vspa_dmem_read,
        .get_now_ms = strict_om_get_uptime_ms, .hw_ctx = &g_rt
    };
    const m4_proto_cfg_t proto_cfg = {.user_ctx = &g_rt.vspa_bridge};
    int rc = m4_om_agent_init(&g_rt.om, &om_hooks);
    if (rc != M4_PROTO_OK) {
        return rc;
    }
    rc = m4_vspa_bridge_init(&g_rt.vspa_bridge, &g_rt.proto, &g_rt.om, &g_rt.rtx, &bridge_ops);
    if (rc != M4_PROTO_OK) {
        return rc;
    }
    rc = m4_dspi_proxy_init(&g_rt.dspi, &dspi_ops);
    if (rc != M4_PROTO_OK) return rc;
    m4_vspa_bridge_attach_dspi(&g_rt.vspa_bridge, &g_rt.dspi);
    return m4_proto_init_ex(&g_rt.proto, &proto_cfg, strict_proto_tx_write_cb,
                            m4_vspa_bridge_async_submit_cb);
}

int main(void)
{
    uint32_t m4_flags;
    int gpio_ok;
    static StaticTask_t proto_task;
    static StackType_t proto_stack[STRICT_VLINK_TASK_STACK_WORDS];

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
    g_rt.rtx_ops.init_avi = strict_rtx_init_avi_boot;
    g_rt.rtx_ops.verify_vspa_quiescent = strict_rtx_verify_vspa_quiescent;
    g_rt.rtx_ops.quiesce_rf = strict_rtx_quiesce_rf;
    g_rt.rtx_ops.start_vspa = strict_rtx_start_vspa;
    g_rt.rtx_ops.stop_vspa = strict_rtx_stop_vspa;
    g_rt.rtx_ops.wait_vspa_boot_mbox1 = strict_rtx_wait_vspa_boot_mbox1;
    g_rt.rtx_ops.set_axiq_loopback = strict_rtx_set_axiq_loopback;
    g_rt.rtx_ops.set_rfctl_tx = strict_rtx_set_rfctl_tx;
    if (m4_rtx_ctrl_init(&g_rt.rtx, &g_rt.rtx_ops) != M4_PROTO_OK) {
        goto fault_halt;
    }

    if (strict_init_protocol() != M4_PROTO_OK) {
        goto fault_halt;
    }

    memset(&g_rt.vlink_hooks, 0, sizeof(g_rt.vlink_hooks));
    if (gpio_ok != 0) {
        g_rt.vlink_hooks.set_data_ready = strict_vlink_set_data_ready;
        g_rt.vlink_hooks.set_busy = strict_vlink_set_busy;
    }
    g_rt.vlink_hooks.mem_barrier = strict_vlink_mem_barrier;
    g_rt.vlink_hooks.pre_activate_cb = strict_vspa_prepare_epoch;
    g_rt.vlink_hooks.hw_ctx = &g_rt;

    m4_flags = LA9310_VLINK_M4_BASE_STRICT_FLAGS;
    if (gpio_ok != 0) {
        m4_flags |= LA9310_VLINK_M4_FLAG_GPIO_HANDSHAKE;
    }
    g_rt.m4_flags = m4_rtx_ctrl_compose_vlink_flags(&g_rt.rtx, m4_flags);

    /* Create FreeRTOS task and start scheduler; STRICT_READY is published inside running task. */
    if (xTaskCreateStatic(vStrictVlinkProtoTask, "vlink_proto", STRICT_VLINK_TASK_STACK_WORDS,
                          &g_rt, STRICT_VLINK_TASK_PRIO, proto_stack, &proto_task) == NULL) {
        goto fault_halt;
    }

    vTaskStartScheduler();

fault_halt:
    g_vlink_region.ring.ctrl.m4_state = (uint32_t)LA9310_VLINK_STATE_FAULT;
    dsb();
    for (;;) {
    }
}
