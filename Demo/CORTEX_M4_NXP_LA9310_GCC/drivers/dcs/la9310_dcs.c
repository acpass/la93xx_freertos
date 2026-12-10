/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * Copyright 2017-2018, 2021, 2024 NXP
 */

#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "common.h"
#include "immap.h"
#include "debug_console.h"
#include "la9310_irq.h"
#include "config.h"
#include "la9310_dcs.h"

/* ADC enable, reset, ready and gate registers use the same channel bits. */
static uint32_t prvAdcBit( LA9310XcvrDCS_t dcs )
{
    if( dcs < XCVR_TRX_RX1_ADC || dcs > XCVR_RO2_ADC )
    {
        return 0;
    }
    return 1u << ( dcs - XCVR_TRX_RX1_ADC );
}

static BaseType_t prvDcsPoll( uintptr_t uxReg, uint32_t ulMask,
                              uint32_t ulExpected, uint32_t ulRetries,
                              const char * pcCaller )
{
    while( ulRetries-- != 0u )
    {
        if( ( IN_32( uxReg ) & ulMask ) == ulExpected )
        {
            return pdPASS;
        }
    }

    log_err( "%s: DCS timeout at 0x%x (mask 0x%x, expected 0x%x)\n",
             pcCaller, ( unsigned ) uxReg, ( unsigned ) ulMask, ( unsigned ) ulExpected );
    return pdFAIL;
}

static BaseType_t prvDcsSync( uint32_t ulSyncBit, uint32_t ulRetries,
                              const char * pcCaller )
{
    /* Trigger only this domain; hardware owns any bits still pending. */
    OUT_32( REG_SPACE_SYNC, ulSyncBit );
    return prvDcsPoll( REG_SPACE_SYNC, ulSyncBit, 0u, ulRetries, pcCaller );
}

BaseType_t xLa9310AdcDacPowerUp( LA9310XcvrDCS_t dcs )
{
    uint32_t ulBit = prvAdcBit( dcs );

    if( dcs == XCVR_TRX_TX_DAC )
    {
        OUT_32( HSDAC_ENCTL, TX_DAC_POWERCTL );
        return prvDcsSync( TRGR_DAC_SYNC, ADC_POWERON_SYNC_RETRY, __func__ );
    }
    if( ulBit == 0u )
    {
        return pdFAIL;
    }
    OUT_32( HSADC_ENCTL, IN_32( HSADC_ENCTL ) | ulBit );
    return prvDcsSync( TRGR_ADC_SYNC, ADC_POWERON_SYNC_RETRY, __func__ );
}

BaseType_t xLa9310ConfigAdcDacClock( LA9310XcvrDCS_t dcs,
                                     int freq )
{
    uint32_t ulClkCfgRegVal, ulClkCtrlRegVal;

    ulClkCfgRegVal = IN_32( ( uint32_t * ) ( ADC_DAC_CLKCFG ) );
    ulClkCtrlRegVal = IN_32( ( uint32_t * ) ( ADC_DAC_CLKCTRL ) );

    if( dcs == XCVR_TRX_TX_DAC )
    {
        ulClkCfgRegVal = ( freq == Full_Freq ) ?
                         ( ulClkCfgRegVal & TX_Full_Freq_MASK ) :
                         ( ulClkCfgRegVal | TX_Half_Freq_SET );
        ulClkCtrlRegVal |= TX_DAC_CLK_CTRL;
    }
    else if( dcs == XCVR_TRX_RX1_ADC )
    {
        ulClkCfgRegVal = ( freq == Full_Freq ) ?
                         ( ulClkCfgRegVal & RX1_Full_Freq_MASK ) :
                         ( ulClkCfgRegVal | RX1_Half_Freq_SET );
        ulClkCtrlRegVal |= RX1_ADC_CLK_CTRL;
    }
    else if( dcs == XCVR_TRX_RX2_ADC )
    {
        ulClkCfgRegVal = ( freq == Full_Freq ) ?
                         ( ulClkCfgRegVal & RX2_Full_Freq_MASK ) :
                         ( ulClkCfgRegVal | RX2_Half_Freq_SET );
        ulClkCtrlRegVal |= RX2_ADC_CLK_CTRL;
    }
    else if( dcs == XCVR_RO1_ADC )
    {
        ulClkCfgRegVal = ( freq == Full_Freq ) ?
                         ( ulClkCfgRegVal & RO1_Full_Freq_MASK ) :
                         ( ulClkCfgRegVal | RO1_Half_Freq_SET );
        ulClkCtrlRegVal |= RO1_ADC_CLK_CTRL;
    }
    else if( dcs == XCVR_RO2_ADC )
    {
        ulClkCfgRegVal = ( freq == Full_Freq ) ?
                         ( ulClkCfgRegVal & RO2_Full_Freq_MASK ) :
                         ( ulClkCfgRegVal | RO2_Half_Freq_SET );
        ulClkCtrlRegVal |= RO2_ADC_CLK_CTRL;
    }
    else
    {
        return pdFAIL;
    }

    OUT_32( ADC_DAC_CLKCFG, ulClkCfgRegVal );
    OUT_32( ADC_DAC_CLKCTRL, ulClkCtrlRegVal );

    return prvDcsSync( TRGR_CLKDIV_SYNC, ADC_DAC_SYNC_RETRY, __func__ );
}

BaseType_t xLa9310ResetAdcDac( LA9310XcvrDCS_t dcs )
{
    uintptr_t uxReg = HSADC_RSTCTL;
    uint32_t ulBit = prvAdcBit( dcs );
    uint32_t ulSyncBit = TRGR_ADC_SYNC;

    if( dcs == XCVR_TRX_TX_DAC )
    {
        uxReg = HSDAC_RSTCTL;
        ulBit = TX_DAC_RST;
        ulSyncBit = TRGR_DAC_SYNC;
    }
    if( ulBit == 0u || prvDcsPoll( uxReg, ulBit, 0u, ADC_RST_SYNC_RETRY, __func__ ) != pdPASS )
    {
        return pdFAIL;
    }

    OUT_32( uxReg, ulBit );
    if( prvDcsSync( ulSyncBit, ADC_RST_SYNC_RETRY, __func__ ) != pdPASS )
    {
        return pdFAIL;
    }
    return prvDcsPoll( uxReg, ulBit, 0u, ADC_RST_SYNC_RETRY, __func__ );
}

BaseType_t xLa9310AdcDacPowerDown( LA9310XcvrDCS_t dcs )
{
    uint32_t ulBit = prvAdcBit( dcs );

    if( dcs == XCVR_TRX_TX_DAC )
    {
        OUT_32( HSDAC_ENCTL, 0u );
        return prvDcsSync( TRGR_DAC_SYNC, ADC_POWERON_SYNC_RETRY, __func__ );
    }
    if( ulBit == 0u )
    {
        return pdFAIL;
    }
    OUT_32( HSADC_ENCTL, IN_32( HSADC_ENCTL ) & ~ulBit );
    return prvDcsSync( TRGR_ADC_SYNC, ADC_POWERON_SYNC_RETRY, __func__ );
}

BaseType_t xLa9310AdcDacOpModeCtrl( LA9310XcvrDCS_t dcs, AdcDacOPMConfig_t OPM )
{
    static const uintptr_t uxAdcConfigRegs[] = {
        HS_RX_ADC0_CFGCTL, HS_RX_ADC1_CFGCTL, HS_RXO_ADC0_CFGCTL, HS_RXO_ADC1_CFGCTL
    };
    uintptr_t uxCfgReg, uxStatReg;
    uint32_t ulSyncBit, ulOpmMask, ulMode, ulReadyBit, ulReadyRetries, ulVal;

    if( dcs == XCVR_TRX_TX_DAC )
    {
        uxCfgReg = HSDAC_CFGCTL1;
        uxStatReg = HSDAC_STAT;
        ulSyncBit = TRGR_DAC_SYNC;
        ulReadyBit = HSDAC_STAT_RDY;
        ulReadyRetries = DAC_RDY_RETRY;
        ulOpmMask = DAC_OPM_MASK;
        ulMode = OPM == OPM_DISABLE ? DAC_OPM_POWERDN : DAC_OPM_STNDBY;
        if( OPM == OPM_ENABLE )
        {
            ulVal = IN_32( uxCfgReg ) & ~( DAC_OPM_MASK | DAC_EMAP_MASK );
            if( ( ulVal & DAC_GAIN_MASK ) == 0u )
            {
                ulVal |= DAC_GAIN_DEFAULT;
            }
            OUT_32( uxCfgReg, ulVal | DAC_SELIF_CTRL );
            ulMode = DAC_OPM_POWERUP;
        }
    }
    else
    {
        ulReadyBit = prvAdcBit( dcs );
        if( ulReadyBit == 0u )
        {
            return pdFAIL;
        }
        uxCfgReg = uxAdcConfigRegs[ dcs - XCVR_TRX_RX1_ADC ];
        uxStatReg = HSADC_STAT;
        ulSyncBit = TRGR_ADC_SYNC;
        ulReadyRetries = ADC_RDY_RETRY;
        ulOpmMask = ADC_OPM_MASK;
        ulMode = OPM == OPM_DISABLE ? ADC_OPM_POWERDN : ADC_OPM_POWERSLEEP;
        if( OPM == OPM_ENABLE )
        {
            ulVal = IN_32( uxCfgReg ) & ~( ADC_OPM_MASK | ADC_I2C_ADDR_MASK );
            ulVal |= ADC_SELOF_CTRL | ADC_VCMOUT_CTRL | ADC_CPLING_CTRL;
            OUT_32( uxCfgReg, ulVal | ( ulReadyBit << ADC_I2C_ADDR_SHIFT ) );
            ulMode = ADC_OPM_POWERUP;
        }
    }

    /* Latch configuration while powered down before requesting active mode. */
    if( OPM == OPM_ENABLE && prvDcsSync( ulSyncBit, ADC_POWERON_SYNC_RETRY, __func__ ) != pdPASS )
    {
        return pdFAIL;
    }

    OUT_32( uxCfgReg, ( IN_32( uxCfgReg ) & ~ulOpmMask ) | ulMode );
    if( prvDcsSync( ulSyncBit, ADC_POWERON_SYNC_RETRY, __func__ ) != pdPASS )
    {
        return pdFAIL;
    }
    return prvDcsPoll( uxStatReg, ulReadyBit, OPM == OPM_ENABLE ? ulReadyBit : 0u,
                       ulReadyRetries, __func__ );
}

static BaseType_t prvDcsWaitGateIdle( const char * pcCaller )
{
    return prvDcsPoll( REG_SPACE_SYNC, TRGR_GATE_RDY_SYNC, 0u, ADC_DAC_SYNC_RETRY, pcCaller );
}

static BaseType_t prvDcsGateReady( LA9310XcvrDCS_t dcs, BaseType_t xGate,
                                   const char * pcCaller )
{
    uint32_t ulBit = dcs == XCVR_TRX_TX_DAC ? TX_DAC_GATE_RDY : prvAdcBit( dcs );
    uint32_t ulVal;

    if( ulBit == 0u || prvDcsWaitGateIdle( pcCaller ) != pdPASS )
    {
        return pdFAIL;
    }
    ulVal = IN_32( GATE_READY );
    OUT_32( GATE_READY, xGate ? ( ulVal | ulBit ) : ( ulVal & ~ulBit ) );
    return prvDcsSync( TRGR_GATE_RDY_SYNC, ADC_DAC_SYNC_RETRY, pcCaller );
}

BaseType_t xLa9310AdcDacSetGateReady( LA9310XcvrDCS_t dcs )
{
    return prvDcsGateReady( dcs, pdFALSE, __func__ );
}

BaseType_t xLa9310AdcDacClearGateReady( LA9310XcvrDCS_t dcs )
{
    return prvDcsGateReady( dcs, pdTRUE, __func__ );
}

static BaseType_t prvDcsPowerOff( LA9310XcvrDCS_t dcs )
{
    BaseType_t xResult = xLa9310AdcDacOpModeCtrl( dcs, OPM_DISABLE );
    if( xLa9310AdcDacPowerDown( dcs ) != pdPASS )
    {
        xResult = pdFAIL;
    }
    return xResult;
}

static BaseType_t prvDcsQuiesce( LA9310XcvrDCS_t dcs )
{
    BaseType_t xResult = xLa9310AdcDacClearGateReady( dcs );
    if( prvDcsPowerOff( dcs ) != pdPASS )
    {
        xResult = pdFAIL;
    }
    return xResult;
}

/* Attempt every selected shutdown independently of gate synchronization. */
static BaseType_t prvDcsPowerOffMask( uint32_t ulMask )
{
    BaseType_t xResult = pdPASS;
    LA9310XcvrDCS_t dcs;
    for( dcs = XCVR_TRX_TX_DAC; dcs <= XCVR_RO2_ADC; dcs++ )
    {
        uint32_t ulBit = dcs == XCVR_TRX_TX_DAC ? TX_DAC_GATE_RDY : prvAdcBit( dcs );
        if( ( ulMask & ulBit ) != 0u && prvDcsPowerOff( dcs ) != pdPASS )
        {
            xResult = pdFAIL;
        }
    }
    return xResult;
}

static BaseType_t prvDcsStart( LA9310XcvrDCS_t dcs, int freq )
{
    if( xLa9310ConfigAdcDacClock( dcs, freq ) != pdPASS ||
        xLa9310AdcDacPowerUp( dcs ) != pdPASS ||
        xLa9310ResetAdcDac( dcs ) != pdPASS )
    {
        return pdFAIL;
    }
    return xLa9310AdcDacOpModeCtrl( dcs, OPM_ENABLE );
}

static BaseType_t prvDcsHoldReadyGroup( uint32_t ulHold )
{
    if( prvDcsWaitGateIdle( __func__ ) != pdPASS )
    {
        return pdFAIL;
    }
    if( ulHold == 0u )
    {
        return pdPASS;
    }
    /* The programming register alone cannot confirm the converter-domain gates. */
    OUT_32( GATE_READY, IN_32( GATE_READY ) | ulHold );
    return prvDcsSync( TRGR_GATE_RDY_SYNC, ADC_DAC_SYNC_RETRY, __func__ );
}

static BaseType_t prvDcsReleaseReadyGroup( uint32_t ulReleaseMask )
{
    const uint32_t ulAdcs = ulReleaseMask & RX_ADC_GATE_RDY;
    if( prvDcsWaitGateIdle( __func__ ) != pdPASS ||
        ( IN_32( HSADC_STAT ) & ulAdcs ) != ulAdcs ||
        ( ( ulReleaseMask & TX_DAC_GATE_RDY ) && !( IN_32( HSDAC_STAT ) & HSDAC_STAT_RDY ) ) )
    {
        return pdFAIL;
    }
    OUT_32( GATE_READY, IN_32( GATE_READY ) & ~ulReleaseMask );
    return prvDcsSync( TRGR_GATE_RDY_SYNC, ADC_DAC_SYNC_RETRY, __func__ );
}

BaseType_t xDcsInitChecked( int adc_mask, int adc_freq_mask, int dac_mask, int dac_freq_mask )
{
    uint32_t ulReleaseMask = ( uint32_t ) adc_mask & RX_ADC_GATE_RDY;
    uint32_t ulEnabled = IN_32( HSADC_ENCTL ) & RX_ADC_GATE_RDY;
    uint32_t ulStarted = 0u;
    LA9310XcvrDCS_t dcs;

    if( ( dac_mask & 1 ) != 0 )
    {
        ulReleaseMask |= TX_DAC_GATE_RDY;
    }
    if( ( IN_32( HSDAC_ENCTL ) & TX_DAC_POWERCTL ) != 0u )
    {
        ulEnabled |= TX_DAC_GATE_RDY;
    }
    /* A warm start can inherit open gates, even for a now-deselected converter. */
    if( prvDcsHoldReadyGroup( ulReleaseMask | ulEnabled ) != pdPASS )
    {
        ( void ) prvDcsPowerOffMask( ulEnabled );
        return pdFAIL;
    }
    if( prvDcsPowerOffMask( ulEnabled ) != pdPASS )
    {
        return pdFAIL;
    }

    for( dcs = XCVR_TRX_RX1_ADC; dcs <= XCVR_RO2_ADC; dcs++ )
    {
        uint32_t ulBit = prvAdcBit( dcs );
        if( ( ulReleaseMask & ulBit ) != 0u )
        {
            ulStarted |= ulBit;
            if( prvDcsStart( dcs, ( adc_freq_mask & ulBit ) ? Half_Freq : Full_Freq ) != pdPASS )
            {
                goto fail;
            }
        }
    }
    if( ( ulReleaseMask & TX_DAC_GATE_RDY ) != 0u )
    {
        ulStarted |= TX_DAC_GATE_RDY;
        if( prvDcsStart( XCVR_TRX_TX_DAC, dac_freq_mask == Half_Freq ? Half_Freq : Full_Freq ) != pdPASS )
        {
            goto fail;
        }
    }
    if( ulReleaseMask != 0u && prvDcsReleaseReadyGroup( ulReleaseMask ) != pdPASS )
    {
        goto fail;
    }
    return pdPASS;

fail:
    ( void ) prvDcsPowerOffMask( ulStarted );
    return pdFAIL;
}

void vDcsInit( int adc_mask, int adc_freq_mask, int dac_mask, int dac_freq_mask )
{
    if( xDcsInitChecked( adc_mask, adc_freq_mask, dac_mask, dac_freq_mask ) != pdPASS )
    {
        log_err( "%s: DCS init failed\n", __func__ );
    }
}

BaseType_t xDcsQuiesceAll( void )
{
    uint8_t dcs;
    BaseType_t ok = pdPASS;

    for( dcs = XCVR_TRX_TX_DAC; dcs <= XCVR_RO2_ADC; dcs++ )
    {
        if( prvDcsQuiesce( dcs ) != pdPASS )
        {
            ok = pdFAIL;
        }
    }
    return ok;
}

BaseType_t vLa9310DCSClockSwitch( LA9310XcvrDCS_t dcs,  DCSFreq_t freq )
{
    BaseType_t xRet;

    do
    {
        /* Power down the DAC */
        xRet = xLa9310AdcDacOpModeCtrl( dcs, OPM_DISABLE );

        if( pdPASS != xRet )
        {
            log_err( "%s: DCS (%d) power down failed.\n\r", dcs, __func__ );
            break;
        }

        /* Configure the clock */
        xRet = xLa9310ConfigAdcDacClock( dcs, freq );

        if( pdPASS != xRet )
        {
            log_err( "%s: DCS (%d) clk config failed.\n\r", dcs, __func__ );
            break;
        }

        /* Power up the DAC */
        xRet = xLa9310AdcDacOpModeCtrl( dcs, OPM_ENABLE );

        if( pdPASS != xRet )
        {
            log_err( "%s: DCS (%d) power up failed.\n\r", dcs, __func__ );
            break;
        }
    } while( false );

    return xRet;
}
