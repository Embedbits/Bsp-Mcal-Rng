/**
 * \author Mr.Nobody
 * \file Test_Rng.c
 * \ingroup Rng
 * \brief Unit tests of Random Number Generator (RNG) module.
 *
 * Rng.c is compiled unchanged with real LL drivers. RNG registers are emulated
 * by RegMem, RCC and NVIC modules are mocked by CMock.
 *
 * \note Emulated registers are plain RAM: status flags (DRDY, SEIS, CEIS, SECS)
 *       are preset by tests. Flags are cleared by writing inverted mask (rc_w0),
 *       emulated SR therefore contains the remaining bits set.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "RegMem.h"                         /* Register memory emulation      */
#include "CmsisHost.h"                      /* Core intrinsics emulation      */
#include "Rng_Port.h"                       /* Module under test              */
#include "MockRcc_Port.h"                   /* RCC module mock                */
#include "MockNvic_Port.h"                  /* NVIC module mock               */
#include "Stm32_rng.h"                      /* RNG registers definition       */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

static nvic_RequestState_t  Ut_Rng_NvicSetHandlerStub   ( nvic_PeriphIrqList_t irqId, const nvic_IsrCallback_t irqHandler, int callCnt );
static void                 Ut_Rng_DataRdyCallback      ( rng_RandomData_t value );
static void                 Ut_Rng_ErrorCallback        ( rng_Error_t errMask );
static rng_ConfigStruct_t   Ut_Rng_Get_Config           ( rng_TransferStyle_t transferStyle );
static void                 Ut_Rng_Init                 ( rng_TransferStyle_t transferStyle );
static void                 Ut_Rng_Init_Running         ( rng_TransferStyle_t transferStyle );
static void                 Ut_Rng_Expect_PrevClock     ( rcc_PeriphId_t rccId, rcc_FunctionState_t clockState );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Interrupt priority used by tests */
#define UT_RNG_IRQ_PRIO                     ( 3u )

/** Random value preset in data register */
#define UT_RNG_DATA                         ( 0xA5C3E1F7u )

/** RNG interrupt */
#define UT_RNG_NVIC_IRQ                     ( NVIC_PERIPH_IRQ_RNG )

/* ========================== LOCAL VARIABLES =============================== */

/** ISR registered in NVIC */
static nvic_IsrCallback_t   utRng_Isr;

/** Count of data ready callback calls */
static uint32_t             utRng_DataCnt;

/** Data passed to the last data ready callback */
static rng_RandomData_t     utRng_LastData;

/** Count of error callback calls */
static uint32_t             utRng_ErrorCnt;

/** Error mask passed to the last error callback */
static rng_Error_t          utRng_LastError;

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );

    utRng_Isr       = RNG_NULL_PTR;
    utRng_DataCnt   = 0u;
    utRng_ErrorCnt  = 0u;
    utRng_LastError = RNG_ERROR_NONE;

    for( uint32_t index = 0u; RNG_FIFO_LEN > index; index ++ )
    {
        utRng_LastData.Value[ index ] = 0u;
    }

    Nvic_Set_PeriphIrq_Handler_Stub( Ut_Rng_NvicSetHandlerStub );
}


void tearDown( void )
{
    /* Mocks are verified by generated runner */
}

/* ========================== MODULE VERSION ================================ */

/**
 * \brief   Rng_Get_ModuleVersion() returns version of the module.
 *
 * \par Expected results
 * - Version is 1.0.0.
 */
void Ut_Rng_Get_ModuleVersion_ReturnsVersion( void )
{
    rng_ModuleVersion_t version = Rng_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( 1u, version.Major );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Patch );
}

/* =========================== DEFAULT CONFIG =============================== */

/**
 * \brief   Rng_Get_DefaultConfig() fills default configuration.
 *
 * \par Expected results
 * - RNG_REQUEST_OK, peripheral 1, HSI48, NIST (fixed), blocking, priority 0, no callbacks.
 * - RNG_NULL_PTR pointer: RNG_REQUEST_ERROR.
 */
void Ut_Rng_Get_DefaultConfig_ReturnsDefaults( void )
{
    rng_ConfigStruct_t config;

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_DefaultConfig( &config ) );

    TEST_ASSERT_EQUAL( RNG_PERIPH_1,              config.PeriphId );
    TEST_ASSERT_EQUAL( RNG_CLK_SOURCE_HSI48,      config.ClkSource );
    TEST_ASSERT_EQUAL( RNG_CONFIG_SELECTION_NIST, config.ConfigSelection );
    TEST_ASSERT_EQUAL( RNG_TRANSFER_BLOCKING,     config.TransferStyle );
    TEST_ASSERT_EQUAL_UINT32( 0u,                 config.IrqPrio );
    TEST_ASSERT_NULL( config.DataRdyCallback );
    TEST_ASSERT_NULL( config.ErrorCallback );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_DefaultConfig( RNG_NULL_PTR ) );
}

/* ============================ INITIALIZATION ============================== */

/**
 * \brief   Rng_Init() with blocking style stops generator and interrupt.
 *
 * \details State of previous initialization (RNGEN, IE) is preset.
 *
 * \par Expected results
 * - RNG_REQUEST_OK, NVIC IRQ deactivated, RCC clock of RNG (HSI48) activated.
 * - Generator and peripheral interrupt disabled, no ISR registered.
 */
void Ut_Rng_Init_Blocking_StopsGenerator( void )
{
    rng_ConfigStruct_t config = Ut_Rng_Get_Config( RNG_TRANSFER_BLOCKING );

    RNG->CR = RNG_CR_RNGEN | RNG_CR_IE;    /* State of previous initialization */

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( UT_RNG_NVIC_IRQ, NVIC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RNG_HSI48, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Init( &config ) );

    TEST_ASSERT_BITS_LOW( RNG_CR_RNGEN | RNG_CR_IE, RNG->CR );
    TEST_ASSERT_NULL( utRng_Isr );
}


/**
 * \brief   Rng_Init() with interrupt style configures NVIC and peripheral interrupt.
 *
 * \par Expected results
 * - NVIC priority, handler and activation requested, peripheral IE set.
 */
void Ut_Rng_Init_Interrupt_ActivatesIrq( void )
{
    Ut_Rng_Init( RNG_TRANSFER_INTERRUPT );

    TEST_ASSERT_NOT_NULL( utRng_Isr );
    TEST_ASSERT_BITS_HIGH( RNG_CR_IE, RNG->CR );
    TEST_ASSERT_BITS_LOW( RNG_CR_RNGEN, RNG->CR );
}


/**
 * \brief   Rng_Init() rejects invalid configuration without HW access.
 *
 * \details RNG_NULL_PTR pointer, invalid peripheral, transfer style and clock source.
 *
 * \par Expected results
 * - RNG_REQUEST_ERROR, no RCC / NVIC call, registers untouched.
 */
void Ut_Rng_Init_InvalidConfig_ReturnsError( void )
{
    rng_ConfigStruct_t config = Ut_Rng_Get_Config( RNG_TRANSFER_BLOCKING );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Init( RNG_NULL_PTR ) );

    config.PeriphId = RNG_PERIPH_CNT;
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Init( &config ) );

    config = Ut_Rng_Get_Config( RNG_TRANSFER_CNT );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Init( &config ) );

    config = Ut_Rng_Get_Config( RNG_TRANSFER_BLOCKING );
    config.ClkSource = RNG_CLK_SOURCE_CNT;
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, RNG->CR );
}


/**
 * \brief   Rng_Init() fails when the clock is not activated.
 *
 * \details Generator and interrupt are stopped before the clock selection.
 *
 * \par Expected results
 * - RNG_REQUEST_ERROR, NVIC IRQ deactivated, registers untouched.
 */
void Ut_Rng_Init_RccFailure_ReturnsError( void )
{
    rng_ConfigStruct_t config = Ut_Rng_Get_Config( RNG_TRANSFER_BLOCKING );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( UT_RNG_NVIC_IRQ, NVIC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RNG_HSI48, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, RNG->CR );
}


/**
 * \brief   Rng_Init() rejects AIS-31 configuration (not available on STM32G4).
 *
 * \par Expected results
 * - RNG_REQUEST_ERROR, callbacks are not stored, interrupt is not configured.
 */
void Ut_Rng_Init_Ais31Config_ReturnsError( void )
{
    rng_ConfigStruct_t     config    = Ut_Rng_Get_Config( RNG_TRANSFER_INTERRUPT );
    rng_DataRdyCallback_t *dataRdyCb = Ut_Rng_DataRdyCallback;

    config.ConfigSelection = RNG_CONFIG_SELECTION_AIS_31_SPEED;

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_DataRdyCallback( RNG_PERIPH_1, RNG_NULL_PTR ) );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( UT_RNG_NVIC_IRQ, NVIC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RNG_HSI48, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Init( &config ) );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_DataRdyCallback( RNG_PERIPH_1, &dataRdyCb ) );
    TEST_ASSERT_NULL( dataRdyCb );
    TEST_ASSERT_BITS_LOW( RNG_CR_IE, RNG->CR );
    TEST_ASSERT_NULL( utRng_Isr );
}


/**
 * \brief   Rng_Deinit() releases interrupt, generator, reset and clock.
 *
 * \details Initializes with interrupt style, starts the generator and
 *          deinitializes the module.
 *
 * \par Expected results
 * - RNG_REQUEST_OK, NVIC deactivated, RCC reset pulse and clock disable,
 *   RNGEN and IE cleared, callbacks removed.
 * - RNG_NULL_PTR pointer / invalid peripheral: RNG_REQUEST_ERROR.
 */
void Ut_Rng_Deinit_ReleasesResources( void )
{
    rng_ConfigStruct_t     config      = Ut_Rng_Get_Config( RNG_TRANSFER_INTERRUPT );
    rng_DataRdyCallback_t *dataRdyCb   = Ut_Rng_DataRdyCallback;
    rng_ErrCallback_t     *errorCb     = Ut_Rng_ErrorCallback;

    Ut_Rng_Init_Running( RNG_TRANSFER_INTERRUPT );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( UT_RNG_NVIC_IRQ, NVIC_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAndReturn( RCC_PERIPH_RNG_HSI48, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( RCC_PERIPH_RNG_HSI48, RCC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_RNG_HSI48, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Deinit( &config ) );

    TEST_ASSERT_BITS_LOW( RNG_CR_RNGEN | RNG_CR_IE, RNG->CR );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_DataRdyCallback( RNG_PERIPH_1, &dataRdyCb ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_ErrorCallback( RNG_PERIPH_1, &errorCb ) );
    TEST_ASSERT_NULL( dataRdyCb );
    TEST_ASSERT_NULL( errorCb );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Deinit( RNG_NULL_PTR ) );
    config.PeriphId = RNG_PERIPH_CNT;
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Deinit( &config ) );
}


/**
 * \brief   Rng_Deinit() reports RCC failure.
 *
 * \par Expected results
 * - RNG_REQUEST_ERROR, all release steps are still executed.
 */
void Ut_Rng_Deinit_RccFailure_ReturnsError( void )
{
    rng_ConfigStruct_t config = Ut_Rng_Get_Config( RNG_TRANSFER_BLOCKING );

    Ut_Rng_Init( RNG_TRANSFER_BLOCKING );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( UT_RNG_NVIC_IRQ, NVIC_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAndReturn( RCC_PERIPH_RNG_HSI48, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( RCC_PERIPH_RNG_HSI48, RCC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_RNG_HSI48, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Deinit( &config ) );
}

/* ============================ CONFIGURATION =============================== */

/**
 * \brief   Fixed configuration is reported as NIST selection.
 *
 * \par Expected results
 * - Set NIST: RNG_REQUEST_OK, Get: NIST, registers untouched.
 * - AIS-31 / invalid selection / invalid ID / RNG_NULL_PTR: RNG_REQUEST_ERROR.
 */
void Ut_Rng_Set_Configuration_OnlyFixedNist( void )
{
    rng_ConfigSelection_t selection = RNG_CONFIG_SELECTION_CNT;

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_Configuration( RNG_PERIPH_1, RNG_CONFIG_SELECTION_NIST ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_Configuration( RNG_PERIPH_1, &selection ) );
    TEST_ASSERT_EQUAL( RNG_CONFIG_SELECTION_NIST, selection );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_Configuration( RNG_PERIPH_1, RNG_CONFIG_SELECTION_AIS_31_SPEED ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_Configuration( RNG_PERIPH_1, RNG_CONFIG_SELECTION_AIS_31_ENTROPY ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_Configuration( RNG_PERIPH_1, RNG_CONFIG_SELECTION_CNT ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_Configuration( RNG_PERIPH_CNT, RNG_CONFIG_SELECTION_NIST ) );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_Configuration( RNG_PERIPH_1, RNG_NULL_PTR ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_Configuration( RNG_PERIPH_CNT, &selection ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, RNG->CR );
}


/**
 * \brief   Rng_Set_ClkSource() activates RCC clock of required source.
 *
 * \details Sources are changed one after another (HSI48 -> PLL Q -> HSI48), the
 *          clock of the previous source is reported active or inactive.
 *
 * \par Expected results
 * - Every source maps to its RCC peripheral ID, RNG_REQUEST_OK.
 * - Active clock of the previous source released before the new one is activated,
 *   same source or inactive previous clock: no release.
 * - Release failure, state read failure, RCC failure: RNG_REQUEST_ERROR.
 * - Invalid source / ID: RNG_REQUEST_ERROR without RCC call.
 * - HSI48 selected at the end (state of the following tests in one process).
 */
void Ut_Rng_Set_ClkSource_ActivatesRccClock( void )
{
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RNG_HSI48, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ClkSource( RNG_PERIPH_1, RNG_CLK_SOURCE_HSI48 ) );

    Ut_Rng_Expect_PrevClock( RCC_PERIPH_RNG_HSI48, RCC_FUNCTION_ACTIVE );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_RNG_HSI48, RCC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RNG_PLLQ, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ClkSource( RNG_PERIPH_1, RNG_CLK_SOURCE_PLLQ ) );

    Ut_Rng_Expect_PrevClock( RCC_PERIPH_RNG_PLLQ, RCC_FUNCTION_ACTIVE );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_RNG_PLLQ, RCC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_ClkSource( RNG_PERIPH_1, RNG_CLK_SOURCE_HSI48 ) );

    Rcc_Get_PeriphState_ExpectAndReturn( RCC_PERIPH_RNG_PLLQ, RNG_NULL_PTR, RCC_REQUEST_ERROR );
    Rcc_Get_PeriphState_IgnoreArg_funcState();
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_ClkSource( RNG_PERIPH_1, RNG_CLK_SOURCE_HSI48 ) );

    Ut_Rng_Expect_PrevClock( RCC_PERIPH_RNG_PLLQ, RCC_FUNCTION_INACTIVE );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RNG_HSI48, RCC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_ClkSource( RNG_PERIPH_1, RNG_CLK_SOURCE_HSI48 ) );

    Ut_Rng_Expect_PrevClock( RCC_PERIPH_RNG_PLLQ, RCC_FUNCTION_INACTIVE );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RNG_HSI48, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ClkSource( RNG_PERIPH_1, RNG_CLK_SOURCE_HSI48 ) );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_ClkSource( RNG_PERIPH_1, RNG_CLK_SOURCE_CNT ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_ClkSource( RNG_PERIPH_CNT, RNG_CLK_SOURCE_HSI48 ) );
}


/**
 * \brief   Clock divider is fixed to 1 (no divider on STM32G4).
 *
 * \par Expected results
 * - Divider 1: RNG_REQUEST_OK, read back 1, registers untouched.
 * - Other divider / invalid ID / RNG_NULL_PTR: RNG_REQUEST_ERROR.
 */
void Ut_Rng_Set_ClkDivider_OnlyDiv1( void )
{
    rng_ClkDivider_t divider = RNG_CLK_DIV_CNT;

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ClkDivider( RNG_PERIPH_1, RNG_CLK_DIV_1 ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_ClkDivider( RNG_PERIPH_1, &divider ) );
    TEST_ASSERT_EQUAL( RNG_CLK_DIV_1, divider );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_ClkDivider( RNG_PERIPH_1, RNG_CLK_DIV_2 ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_ClkDivider( RNG_PERIPH_1, RNG_CLK_DIV_CNT ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_ClkDivider( RNG_PERIPH_CNT, RNG_CLK_DIV_1 ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_ClkDivider( RNG_PERIPH_1, RNG_NULL_PTR ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_ClkDivider( RNG_PERIPH_CNT, &divider ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, RNG->CR );
}


/**
 * \brief   Clock error detection activation and state with stopped generator.
 *
 * \par Expected results
 * - Inactive: CED set, state inactive, generator stays stopped.
 * - Active: CED cleared (detection enabled), state active, generator stays stopped.
 * - RNG_NULL_PTR / invalid ID: RNG_REQUEST_ERROR.
 */
void Ut_Rng_Set_ClockErrorDetect_ControlsCedBit( void )
{
    rng_FunctionState_t state = RNG_FUNCTION_ACTIVE;

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ClockErrorDetectInactive( RNG_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_HEX32( RNG_CR_CED, RNG->CR );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_ClockErrorDetectState( RNG_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( RNG_FUNCTION_INACTIVE, state );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ClockErrorDetectActive( RNG_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, RNG->CR );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_ClockErrorDetectState( RNG_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( RNG_FUNCTION_ACTIVE, state );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_ClockErrorDetectState( RNG_PERIPH_1, RNG_NULL_PTR ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_ClockErrorDetectState( RNG_PERIPH_CNT, &state ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_ClockErrorDetectActive( RNG_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_ClockErrorDetectInactive( RNG_PERIPH_CNT ) );
}


/**
 * \brief   Clock error detection change of a running generator restarts it.
 *
 * \details Presets RNGEN | IE (running generator with interrupt), changes CED.
 *
 * \note    CED is taken into account only with RNGEN = 0 (RM0440) - the module
 *          stops the generator for the change. Emulated register keeps the final
 *          state only.
 *
 * \par Expected results
 * - Inactive: RNG_REQUEST_OK, CED set, RNGEN and IE set again.
 * - Active: RNG_REQUEST_OK, CED cleared, RNGEN and IE set again.
 */
void Ut_Rng_Set_ClockErrorDetect_Running_RestartsGenerator( void )
{
    RNG->CR = RNG_CR_RNGEN | RNG_CR_IE;

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ClockErrorDetectInactive( RNG_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_HEX32( RNG_CR_RNGEN | RNG_CR_IE | RNG_CR_CED, RNG->CR );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ClockErrorDetectActive( RNG_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_HEX32( RNG_CR_RNGEN | RNG_CR_IE, RNG->CR );
}


/**
 * \brief   Auto reset is not available (always inactive).
 *
 * \par Expected results
 * - Active: RNG_REQUEST_ERROR, Inactive: RNG_REQUEST_OK, state always inactive.
 * - RNG_NULL_PTR / invalid ID: RNG_REQUEST_ERROR.
 */
void Ut_Rng_Set_AutoReset_AlwaysInactive( void )
{
    rng_FunctionState_t state = RNG_FUNCTION_ACTIVE;

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_AutoResetActive( RNG_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_AutoResetInactive( RNG_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_AutoResetState( RNG_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( RNG_FUNCTION_INACTIVE, state );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_AutoResetState( RNG_PERIPH_1, RNG_NULL_PTR ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_AutoResetState( RNG_PERIPH_CNT, &state ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_AutoResetActive( RNG_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_AutoResetInactive( RNG_PERIPH_CNT ) );
}

/* ============================== EXECUTION ================================= */

/**
 * \brief   Rng_Set_ExecActive() / Rng_Set_ExecInactive() control the generator.
 *
 * \par Expected results
 * - Active: RNGEN set, execution state active.
 * - Inactive: RNGEN cleared, execution state inactive. Invalid ID / RNG_NULL_PTR: error.
 */
void Ut_Rng_Set_Exec_ControlsGenerator( void )
{
    rng_FunctionState_t state = RNG_FUNCTION_ACTIVE;

    Ut_Rng_Init( RNG_TRANSFER_BLOCKING );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_ExecState( RNG_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( RNG_FUNCTION_INACTIVE, state );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ExecActive( RNG_PERIPH_1 ) );
    TEST_ASSERT_BITS_HIGH( RNG_CR_RNGEN, RNG->CR );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_ExecState( RNG_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( RNG_FUNCTION_ACTIVE, state );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ExecInactive( RNG_PERIPH_1 ) );
    TEST_ASSERT_BITS_LOW( RNG_CR_RNGEN, RNG->CR );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_ExecState( RNG_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( RNG_FUNCTION_INACTIVE, state );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_ExecActive( RNG_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_ExecInactive( RNG_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_ExecState( RNG_PERIPH_1, RNG_NULL_PTR ) );
}


/**
 * \brief   Pause in blocking style changes only the execution state.
 *
 * \par Expected results
 * - Pause without running generation: RNG_REQUEST_ERROR.
 * - Pause: pause state active, execution state still active, RNGEN kept.
 * - Second pause: RNG_REQUEST_ERROR. Resume: pause state inactive, second resume error.
 */
void Ut_Rng_Set_ExecPause_Blocking_ChangesState( void )
{
    rng_FunctionState_t state = RNG_FUNCTION_INACTIVE;

    Ut_Rng_Init( RNG_TRANSFER_BLOCKING );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_ExecPauseActive( RNG_PERIPH_1 ) );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ExecActive( RNG_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ExecPauseActive( RNG_PERIPH_1 ) );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_ExecPauseState( RNG_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( RNG_FUNCTION_ACTIVE, state );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_ExecState( RNG_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( RNG_FUNCTION_ACTIVE, state );
    TEST_ASSERT_BITS_HIGH( RNG_CR_RNGEN, RNG->CR );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_ExecPauseActive( RNG_PERIPH_1 ) );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ExecPauseInactive( RNG_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_ExecPauseState( RNG_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( RNG_FUNCTION_INACTIVE, state );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_ExecPauseInactive( RNG_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_ExecPauseState( RNG_PERIPH_1, RNG_NULL_PTR ) );
}


/**
 * \brief   Pause in interrupt style masks the peripheral interrupt.
 *
 * \par Expected results
 * - Pause: IE cleared. Resume: IE set again.
 */
void Ut_Rng_Set_ExecPause_Interrupt_MasksIrq( void )
{
    Ut_Rng_Init_Running( RNG_TRANSFER_INTERRUPT );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ExecPauseActive( RNG_PERIPH_1 ) );
    TEST_ASSERT_BITS_LOW( RNG_CR_IE, RNG->CR );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ExecPauseInactive( RNG_PERIPH_1 ) );
    TEST_ASSERT_BITS_HIGH( RNG_CR_IE, RNG->CR );
}

/* ================================= DATA =================================== */

/**
 * \brief   Rng_Get_Data() reads one block of 4 words.
 *
 * \details Presets DRDY and data register value.
 *
 * \par Expected results
 * - RNG_REQUEST_OK, all 4 words hold the data register value.
 * - Data ready state active.
 */
void Ut_Rng_Get_Data_DataReady_ReadsBlock( void )
{
    rng_RandomData_t    data  = { { 0u } };
    rng_FunctionState_t state = RNG_FUNCTION_INACTIVE;

    RNG->SR = RNG_SR_DRDY;
    RNG->DR = UT_RNG_DATA;

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_DataReadyState( RNG_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( RNG_FUNCTION_ACTIVE, state );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_Data( RNG_PERIPH_1, &data ) );

    for( uint32_t index = 0u; RNG_FIFO_LEN > index; index ++ )
    {
        TEST_ASSERT_EQUAL_HEX32( UT_RNG_DATA, data.Value[ index ] );
    }
}


/**
 * \brief   Rng_Get_Data() rejects missing or invalid data.
 *
 * \par Expected results
 * - No DRDY: RNG_REQUEST_ERROR, data ready state inactive.
 * - DRDY with seed error (SEIS): RNG_REQUEST_ERROR.
 * - RNG_NULL_PTR / invalid ID: RNG_REQUEST_ERROR.
 */
void Ut_Rng_Get_Data_NotReadyOrSeedError_ReturnsError( void )
{
    rng_RandomData_t    data  = { { 0u } };
    rng_FunctionState_t state = RNG_FUNCTION_ACTIVE;

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_Data( RNG_PERIPH_1, &data ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_DataReadyState( RNG_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( RNG_FUNCTION_INACTIVE, state );

    RNG->SR = RNG_SR_DRDY | RNG_SR_SEIS;
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_Data( RNG_PERIPH_1, &data ) );

    RNG->SR = RNG_SR_DRDY;
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_Data( RNG_PERIPH_1, RNG_NULL_PTR ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_Data( RNG_PERIPH_CNT, &data ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_DataReadyState( RNG_PERIPH_1, RNG_NULL_PTR ) );
}

/* ================================ ERRORS ================================== */

/**
 * \brief   Rng_Get_Error() maps status flags to error mask.
 *
 * \par Expected results
 * - No flag: NONE, SEIS: SEED_ERR, CEIS: CLOCK_ERR, both: ALL.
 * - Current state flags (SECS, CECS) are not reported.
 * - RNG_NULL_PTR / invalid ID: RNG_REQUEST_ERROR.
 */
void Ut_Rng_Get_Error_MapsFlags( void )
{
    rng_Error_t errMask = RNG_ERROR_CNT;

    RNG->SR = RNG_SR_SECS | RNG_SR_CECS;
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_Error( RNG_PERIPH_1, &errMask ) );
    TEST_ASSERT_EQUAL( RNG_ERROR_NONE, errMask );

    RNG->SR = RNG_SR_SEIS;
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_Error( RNG_PERIPH_1, &errMask ) );
    TEST_ASSERT_EQUAL( RNG_ERROR_SEED_ERR, errMask );

    RNG->SR = RNG_SR_CEIS;
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_Error( RNG_PERIPH_1, &errMask ) );
    TEST_ASSERT_EQUAL( RNG_ERROR_CLOCK_ERR, errMask );

    RNG->SR = RNG_SR_CEIS | RNG_SR_SEIS;
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_Error( RNG_PERIPH_1, &errMask ) );
    TEST_ASSERT_EQUAL( RNG_ERROR_ALL, errMask );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_Error( RNG_PERIPH_1, RNG_NULL_PTR ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_Error( RNG_PERIPH_CNT, &errMask ) );
}


/**
 * \brief   Rng_Clear_Error() clears requested flags.
 *
 * \par Expected results
 * - CLOCK_ERR: CEIS cleared. SEED_ERR: SEIS cleared. ALL: both cleared.
 * - Invalid mask / ID: RNG_REQUEST_ERROR.
 */
void Ut_Rng_Clear_Error_ClearsFlags( void )
{
    RNG->SR = RNG_SR_CEIS;
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Clear_Error( RNG_PERIPH_1, RNG_ERROR_CLOCK_ERR ) );
    TEST_ASSERT_BITS_LOW( RNG_SR_CEIS, RNG->SR );

    RNG->SR = RNG_SR_SEIS;
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Clear_Error( RNG_PERIPH_1, RNG_ERROR_SEED_ERR ) );
    TEST_ASSERT_BITS_LOW( RNG_SR_SEIS, RNG->SR );

    RNG->SR = RNG_SR_CEIS | RNG_SR_SEIS;
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Clear_Error( RNG_PERIPH_1, RNG_ERROR_ALL ) );
    TEST_ASSERT_BITS_LOW( RNG_SR_SEIS, RNG->SR );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Clear_Error( RNG_PERIPH_1, RNG_ERROR_CNT ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Clear_Error( RNG_PERIPH_CNT, RNG_ERROR_ALL ) );
}


/**
 * \brief   Rng_Clear_Error() restarts running generator after seed error.
 *
 * \details Generator running, SECS and SEIS preset (active seed error).
 *
 * \par Expected results
 * - RNG_REQUEST_OK, SEIS cleared, generator enabled again (RNGEN high),
 *   IE kept.
 */
void Ut_Rng_Clear_Error_SeedRunning_RestartsGenerator( void )
{
    RNG->CR = RNG_CR_RNGEN | RNG_CR_IE;
    RNG->SR = RNG_SR_SECS | RNG_SR_SEIS;

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Clear_Error( RNG_PERIPH_1, RNG_ERROR_SEED_ERR ) );

    TEST_ASSERT_BITS_HIGH( RNG_CR_RNGEN | RNG_CR_IE, RNG->CR );
    TEST_ASSERT_BITS_LOW( RNG_SR_SEIS, RNG->SR );
}


/**
 * \brief   Rng_Clear_Error() keeps stopped generator stopped after seed error.
 *
 * \par Expected results
 * - RNG_REQUEST_OK, SEIS cleared, RNGEN stays low.
 */
void Ut_Rng_Clear_Error_SeedStopped_KeepsGeneratorStopped( void )
{
    RNG->SR = RNG_SR_SECS | RNG_SR_SEIS;

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Clear_Error( RNG_PERIPH_1, RNG_ERROR_SEED_ERR ) );

    TEST_ASSERT_BITS_LOW( RNG_CR_RNGEN, RNG->CR );
    TEST_ASSERT_BITS_LOW( RNG_SR_SEIS, RNG->SR );
}

/* =============================== CALLBACKS ================================ */

/**
 * \brief   Callback setters and getters.
 *
 * \par Expected results
 * - Set callbacks read back, RNG_NULL_PTR is accepted as callback.
 * - RNG_NULL_PTR output pointer / invalid ID: RNG_REQUEST_ERROR.
 */
void Ut_Rng_Set_Callbacks_RoundTrip( void )
{
    rng_DataRdyCallback_t *dataRdyCb = RNG_NULL_PTR;
    rng_ErrCallback_t     *errorCb   = RNG_NULL_PTR;

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_DataRdyCallback( RNG_PERIPH_1, Ut_Rng_DataRdyCallback ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ErrorCallback( RNG_PERIPH_1, Ut_Rng_ErrorCallback ) );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_DataRdyCallback( RNG_PERIPH_1, &dataRdyCb ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_ErrorCallback( RNG_PERIPH_1, &errorCb ) );
    TEST_ASSERT_EQUAL_PTR( Ut_Rng_DataRdyCallback, dataRdyCb );
    TEST_ASSERT_EQUAL_PTR( Ut_Rng_ErrorCallback, errorCb );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_DataRdyCallback( RNG_PERIPH_1, RNG_NULL_PTR ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_DataRdyCallback( RNG_PERIPH_1, &dataRdyCb ) );
    TEST_ASSERT_NULL( dataRdyCb );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_DataRdyCallback( RNG_PERIPH_1, RNG_NULL_PTR ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_ErrorCallback( RNG_PERIPH_1, RNG_NULL_PTR ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_DataRdyCallback( RNG_PERIPH_CNT, RNG_NULL_PTR ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_ErrorCallback( RNG_PERIPH_CNT, RNG_NULL_PTR ) );
}

/* ============================== INTERRUPTS ================================ */

/**
 * \brief   Rng_Set_IrqActive() / Rng_Set_IrqInactive() control NVIC and IE.
 *
 * \par Expected results
 * - Active: handler registered, NVIC activated, IE set, state active.
 * - Inactive: NVIC deactivated, IE cleared, state inactive.
 * - NVIC activation failure: RNG_REQUEST_ERROR, IE not set.
 */
void Ut_Rng_Set_Irq_ControlsNvicAndIe( void )
{
    rng_FunctionState_t state = RNG_FUNCTION_INACTIVE;

    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( UT_RNG_NVIC_IRQ, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_IrqActive( RNG_PERIPH_1 ) );
    TEST_ASSERT_NOT_NULL( utRng_Isr );
    TEST_ASSERT_BITS_HIGH( RNG_CR_IE, RNG->CR );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_IrqState( RNG_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( RNG_FUNCTION_ACTIVE, state );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( UT_RNG_NVIC_IRQ, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_IrqInactive( RNG_PERIPH_1 ) );
    TEST_ASSERT_BITS_LOW( RNG_CR_IE, RNG->CR );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_IrqState( RNG_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( RNG_FUNCTION_INACTIVE, state );

    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( UT_RNG_NVIC_IRQ, NVIC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_IrqActive( RNG_PERIPH_1 ) );
    TEST_ASSERT_BITS_LOW( RNG_CR_IE, RNG->CR );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_IrqActive( RNG_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_IrqInactive( RNG_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_IrqState( RNG_PERIPH_1, RNG_NULL_PTR ) );
}


/**
 * \brief   Interrupt priority is forwarded to NVIC module.
 *
 * \par Expected results
 * - Set / get call NVIC with RNG IRQ, NVIC result is returned.
 * - RNG_NULL_PTR / invalid ID: RNG_REQUEST_ERROR without NVIC call.
 */
void Ut_Rng_Set_IrqPriority_ForwardsToNvic( void )
{
    static nvic_IrqPrio_t nvicPrio = UT_RNG_IRQ_PRIO;
    rng_IrqPrio_t         irqPrio  = 0u;

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_RNG_NVIC_IRQ, UT_RNG_IRQ_PRIO, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_IrqPriority( RNG_PERIPH_1, UT_RNG_IRQ_PRIO ) );

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_RNG_NVIC_IRQ, 99u, NVIC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_IrqPriority( RNG_PERIPH_1, 99u ) );

    Nvic_Get_PeriphIrq_Prio_ExpectAndReturn( UT_RNG_NVIC_IRQ, RNG_NULL_PTR, NVIC_REQUEST_OK );
    Nvic_Get_PeriphIrq_Prio_IgnoreArg_irqPrio();
    Nvic_Get_PeriphIrq_Prio_ReturnThruPtr_irqPrio( &nvicPrio );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_IrqPriority( RNG_PERIPH_1, &irqPrio ) );
    TEST_ASSERT_EQUAL_UINT32( UT_RNG_IRQ_PRIO, irqPrio );

    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Get_IrqPriority( RNG_PERIPH_1, RNG_NULL_PTR ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_ERROR, Rng_Set_IrqPriority( RNG_PERIPH_CNT, 0u ) );
}


/**
 * \brief   ISR delivers data to data ready callback.
 *
 * \par Expected results
 * - Data ready callback called once with data register value, no error callback.
 */
void Ut_Rng_Isr_DataReady_CallsDataCallback( void )
{
    Ut_Rng_Init_Running( RNG_TRANSFER_INTERRUPT );

    RNG->SR = RNG_SR_DRDY;
    RNG->DR = UT_RNG_DATA;

    utRng_Isr();

    TEST_ASSERT_EQUAL_UINT32( 1u, utRng_DataCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utRng_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( UT_RNG_DATA, utRng_LastData.Value[ 0u ] );
    TEST_ASSERT_EQUAL_HEX32( UT_RNG_DATA, utRng_LastData.Value[ RNG_FIFO_LEN - 1u ] );
}


/**
 * \brief   ISR reports and clears errors without data delivery.
 *
 * \par Expected results
 * - Error callback called once with SEED_ERR, SEIS cleared, generator still
 *   enabled (restarted), no data callback.
 */
void Ut_Rng_Isr_SeedError_CallsErrorCallback( void )
{
    Ut_Rng_Init_Running( RNG_TRANSFER_INTERRUPT );

    RNG->SR = RNG_SR_DRDY | RNG_SR_SECS | RNG_SR_SEIS;

    utRng_Isr();

    TEST_ASSERT_EQUAL_UINT32( 1u, utRng_ErrorCnt );
    TEST_ASSERT_EQUAL( RNG_ERROR_SEED_ERR, utRng_LastError );
    TEST_ASSERT_EQUAL_UINT32( 0u, utRng_DataCnt );
    TEST_ASSERT_BITS_LOW( RNG_SR_SEIS, RNG->SR );
    TEST_ASSERT_BITS_HIGH( RNG_CR_RNGEN, RNG->CR );
}


/**
 * \brief   ISR discards data when the generation is not running.
 *
 * \details Interrupt style initialized, generator not started, DRDY preset.
 *
 * \par Expected results
 * - No callback called.
 */
void Ut_Rng_Isr_NotRunning_DiscardsData( void )
{
    Ut_Rng_Init( RNG_TRANSFER_INTERRUPT );

    RNG->SR = RNG_SR_DRDY;

    utRng_Isr();

    TEST_ASSERT_EQUAL_UINT32( 0u, utRng_DataCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utRng_ErrorCnt );
}


/**
 * \brief   RNG interrupt service routine ends with DSB.
 *
 * \details Interrupt style initialized and started, data ready preset, ISR called once.
 *
 * \note    Device errata bug AB#1104 (ES0430 / ES0431 / ES0523 2.1.3 "Store immediate
 *          overlapping exception return operation might vector to incorrect interrupt", Arm ID
 *          838869): a buffered store with immediate offset still pending at the exception return
 *          may vector to an incorrect interrupt. Workaround - DSB before the exception return of
 *          every handler.
 *
 * \par Expected results
 * - ISR executes exactly one DSB, data delivered.
 */
void Ut_Rng_Isr_EndsWithDsb( void )
{
    Ut_Rng_Init_Running( RNG_TRANSFER_INTERRUPT );

    RNG->SR = RNG_SR_DRDY;
    RNG->DR = UT_RNG_DATA;

    const uint32_t dsbCnt = CmsisHost_Get_InstrCnt( CMSISHOST_INSTR_DSB );

    utRng_Isr();

    TEST_ASSERT_EQUAL_UINT32( dsbCnt + 1u, CmsisHost_Get_InstrCnt( CMSISHOST_INSTR_DSB ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utRng_DataCnt );
}

/* ================================= TASK =================================== */

/**
 * \brief   Rng_Task() delivers data in blocking style.
 *
 * \par Expected results
 * - Data ready callback called once with data register value.
 */
void Ut_Rng_Task_Blocking_CallsDataCallback( void )
{
    Ut_Rng_Init_Running( RNG_TRANSFER_BLOCKING );

    RNG->SR = RNG_SR_DRDY;
    RNG->DR = UT_RNG_DATA;

    Rng_Task();

    TEST_ASSERT_EQUAL_UINT32( 1u, utRng_DataCnt );
    TEST_ASSERT_EQUAL_HEX32( UT_RNG_DATA, utRng_LastData.Value[ 0u ] );
    TEST_ASSERT_EQUAL_UINT32( 0u, utRng_ErrorCnt );
}


/**
 * \brief   Rng_Task() reports and clears errors in blocking style.
 *
 * \par Expected results
 * - Error callback called once with CLOCK_ERR, CEIS cleared, no data callback.
 */
void Ut_Rng_Task_Blocking_ClockError_CallsErrorCallback( void )
{
    Ut_Rng_Init_Running( RNG_TRANSFER_BLOCKING );

    RNG->SR = RNG_SR_DRDY | RNG_SR_CEIS;

    Rng_Task();

    TEST_ASSERT_EQUAL_UINT32( 1u, utRng_ErrorCnt );
    TEST_ASSERT_EQUAL( RNG_ERROR_CLOCK_ERR, utRng_LastError );
    TEST_ASSERT_EQUAL_UINT32( 0u, utRng_DataCnt );
    TEST_ASSERT_BITS_LOW( RNG_SR_CEIS, RNG->SR );
}


/**
 * \brief   Rng_Task() does not process paused, stopped or interrupt driven peripheral.
 *
 * \par Expected results
 * - No callback called while paused, after stop and in interrupt style.
 */
void Ut_Rng_Task_PausedOrInterrupt_DoesNothing( void )
{
    Ut_Rng_Init_Running( RNG_TRANSFER_BLOCKING );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ExecPauseActive( RNG_PERIPH_1 ) );
    RNG->SR = RNG_SR_DRDY;
    Rng_Task();
    TEST_ASSERT_EQUAL_UINT32( 0u, utRng_DataCnt );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ExecPauseInactive( RNG_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ExecInactive( RNG_PERIPH_1 ) );
    RNG->SR = RNG_SR_DRDY;
    Rng_Task();
    TEST_ASSERT_EQUAL_UINT32( 0u, utRng_DataCnt );

    Ut_Rng_Init_Running( RNG_TRANSFER_INTERRUPT );
    RNG->SR = RNG_SR_DRDY;
    Rng_Task();
    TEST_ASSERT_EQUAL_UINT32( 0u, utRng_DataCnt );
}

/* =========================== LOCAL FUNCTIONS ============================== */

/** Stub of Nvic_Set_PeriphIrq_Handler - stores registered RNG ISR */
static nvic_RequestState_t Ut_Rng_NvicSetHandlerStub( nvic_PeriphIrqList_t irqId, const nvic_IsrCallback_t irqHandler, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_EQUAL( UT_RNG_NVIC_IRQ, irqId );

    utRng_Isr = irqHandler;

    return ( NVIC_REQUEST_OK );
}


/** Data ready user callback - counts calls and stores data */
static void Ut_Rng_DataRdyCallback( rng_RandomData_t value )
{
    utRng_DataCnt++;
    utRng_LastData = value;
}


/** Error user callback - counts calls and stores error mask */
static void Ut_Rng_ErrorCallback( rng_Error_t errMask )
{
    utRng_ErrorCnt++;
    utRng_LastError = errMask;
}


/** Returns default configuration with test callbacks, priority and transfer style */
static rng_ConfigStruct_t Ut_Rng_Get_Config( rng_TransferStyle_t transferStyle )
{
    rng_ConfigStruct_t config;

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Get_DefaultConfig( &config ) );

    config.TransferStyle   = transferStyle;
    config.IrqPrio         = UT_RNG_IRQ_PRIO;
    config.DataRdyCallback = Ut_Rng_DataRdyCallback;
    config.ErrorCallback   = Ut_Rng_ErrorCallback;

    return ( config );
}


/** Initializes the module with default configuration and required transfer style */
static void Ut_Rng_Init( rng_TransferStyle_t transferStyle )
{
    rng_ConfigStruct_t config = Ut_Rng_Get_Config( transferStyle );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( UT_RNG_NVIC_IRQ, NVIC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_RNG_HSI48, RCC_REQUEST_OK );

    if( RNG_TRANSFER_INTERRUPT == transferStyle )
    {
        Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_RNG_NVIC_IRQ, UT_RNG_IRQ_PRIO, NVIC_REQUEST_OK );
        Nvic_Set_PeriphIrq_Active_ExpectAndReturn( UT_RNG_NVIC_IRQ, NVIC_REQUEST_OK );
    }
    else
    {
        /* Interrupt is not configured */
    }

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Init( &config ) );
}


/** Initializes the module and starts the generator */
static void Ut_Rng_Init_Running( rng_TransferStyle_t transferStyle )
{
    Ut_Rng_Init( transferStyle );

    TEST_ASSERT_EQUAL( RNG_REQUEST_OK, Rng_Set_ExecActive( RNG_PERIPH_1 ) );
}


/** Expects the state read of the peripheral clock of the previous kernel clock source */
static void Ut_Rng_Expect_PrevClock( rcc_PeriphId_t rccId, rcc_FunctionState_t clockState )
{
    static rcc_FunctionState_t state;

    state = clockState;

    Rcc_Get_PeriphState_ExpectAndReturn( rccId, RNG_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphState_IgnoreArg_funcState();
    Rcc_Get_PeriphState_ReturnThruPtr_funcState( &state );
}
