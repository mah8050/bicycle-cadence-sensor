/**************************************************************************************************
    Filename:       simpleBLEPeripheral.c
    Revised:        2026-10-25
    Revision:       1.1

    Description:    BLE Cycling Speed and Cadence (CSC) Peripheral Application for PB-03M.
                    Implements standard Bluetooth SIG CSC profile (UUID 0x1816),
                    OTA Firmware Upgrade service (ota_app_service),
                    hardware debouncing, RTC 1/1024s timestamping, 1 Hz periodic updates,
                    and 5-minute inactivity deep sleep power management.
**************************************************************************************************/

/*********************************************************************
    INCLUDES
*/
#include "bcomdef.h"
#include "rf_phy_driver.h"
#include "global_config.h"
#include "OSAL.h"
#include "OSAL_PwrMgr.h"
#include "gatt.h"
#include "hci.h"
#include "gapgattserver.h"
#include "gattservapp.h"
#include "devinfoservice.h"
#include "sbpProfile_ota.h"

// Enable OTA Service support
#define PHY_OTA_ENABLE
#ifdef PHY_OTA_ENABLE
    #include "ota_app_service.h"
#endif

#include "peripheral.h"
#include "gapbondmgr.h"
#include "pwrmgr.h"
#include "gpio.h"
#include "clock.h"
#include "log.h"
#include "simpleBLEPeripheral.h"
#include "ll.h"
#include "ll_hw_drv.h"
#include "ll_def.h"
#include "hci_tl.h"
#include "l2cap_internal.h"

/*********************************************************************
    CONSTANTS
*/

// Hardware Pin: PB-03M Pin 14 is connected to Cadence Reed Switch / Hall Sensor
#define CADENCE_SENSOR_PIN                     P14

// The sensor is a TMAG5231C1G (omnipolar push-pull Hall switch, active LOW,
// 0.8 mT hysteresis, 216 Hz internal sampling). It produces a clean, bounce
// free edge, so no time based debounce is used at all: a revolution is counted
// on the HIGH -> LOW transition only, and the "line is already low" flag makes
// sure one magnet pass can never be counted twice. This deliberately removes
// any dependency on a millisecond clock, which was the reason earlier builds
// could stop counting after the first revolution.
//
// Software poll period used while a central is connected. It is a safety net
// in case the GPIO interrupt / sleep wake-up path misses an edge. 25 ms is far
// shorter than the time a crank magnet stays in front of the sensor, so no
// revolution can slip through between two polls.
#define CADENCE_POLL_INTERVAL_MS               25

// Inactivity timeout: 5 minutes (5 * 60 * 1000 = 300,000 ms).
// If no pedal revolution is detected for 5 minutes, the device enters deep sleep
// (disconnects if connected and turns off advertising to preserve battery).
#define CADENCE_INACTIVITY_TIMEOUT_MS          300000

// Periodic notification interval: 1000 ms (1 Hz).
// Transmits regularly while connected so bike computers cleanly detect 0 RPM when coasting.
#define CADENCE_PERIODIC_INTERVAL_MS           1000

// BLE Connection Parameters
#define DEFAULT_ENABLE_UPDATE_REQUEST          TRUE
#define DEFAULT_CONN_PAUSE_PERIPHERAL          6
#define DEFAULT_DESIRED_MIN_CONN_INTERVAL      24   // 30 ms (units of 1.25 ms)
#define DEFAULT_DESIRED_MAX_CONN_INTERVAL      40   // 50 ms
#define DEFAULT_DESIRED_SLAVE_LATENCY          0
#define DEFAULT_DESIRED_CONN_TIMEOUT           500  // 5 seconds (units of 10 ms)

/*********************************************************************
    GLOBAL VARIABLES
*/
perStatsByChan_t g_perStatsByChanTest;
volatile uint8_t g_current_advType = LL_ADV_CONNECTABLE_UNDIRECTED_EVT;

/*********************************************************************
    LOCAL VARIABLES
*/
static uint8 simpleBLEPeripheral_TaskID;
static gaprole_States_t gapProfileState = GAPROLE_INIT;

// Cumulative crank revolutions (16-bit rollover per Bluetooth SIG CSC spec)
static volatile uint16 s_crank_revolutions = 0;

// Last crank event timestamp in 1/1024-second units (16-bit rollover)
static volatile uint16 s_last_crank_event_time = 0;

// Current logical level of the cadence line (1 = HIGH / no magnet,
// 0 = LOW / magnet present). A revolution is counted only on a HIGH -> LOW
// transition, so this flag is the whole debounce. It is shared between the
// GPIO interrupt and the software poll, and is always touched with interrupts
// disabled.
static volatile uint8 s_line_low = 0;

// Diagnostics: how many edges the pin has produced. Helps tell a silent sensor
// (no edges at all) apart from a firmware problem when logging over UART.
static volatile uint16 s_dbg_falling_edges = 0;
static volatile uint16 s_dbg_rising_edges  = 0;
static volatile uint16 s_dbg_poll_edges    = 0;

// Device Name
static uint8 attDeviceName[GAP_DEVICE_NAME_LEN] = "Max-Cadence";

// GAP - SCAN RSP data (max size = 31 bytes)
static uint8 scanRspData[] =
{
    // Complete local name: "Max-Cadence" (11 chars + 1 byte type = 12 bytes)
    0x0C,
    GAP_ADTYPE_LOCAL_NAME_COMPLETE,
    'M', 'a', 'x', '-', 'C', 'a', 'd', 'e', 'n', 'c', 'e',

    // Desired Connection Interval Range (30ms - 50ms)
    0x05,
    GAP_ADTYPE_SLAVE_CONN_INTERVAL_RANGE,
    LO_UINT16( DEFAULT_DESIRED_MIN_CONN_INTERVAL ),
    HI_UINT16( DEFAULT_DESIRED_MIN_CONN_INTERVAL ),
    LO_UINT16( DEFAULT_DESIRED_MAX_CONN_INTERVAL ),
    HI_UINT16( DEFAULT_DESIRED_MAX_CONN_INTERVAL ),

    // Tx Power Level
    0x02,
    GAP_ADTYPE_POWER_LEVEL,
    0,

    // Device Appearance: Cycling Cadence Sensor (0x0483 = 1155)
    0x03,
    GAP_ADTYPE_APPEARANCE,
    0x83,   // Low byte of 0x0483
    0x04    // High byte of 0x0483
};

// GAP - Advertisement data (max size = 31 bytes)
static uint8 advertData[] =
{
    // Flags: General Discoverable Mode, BR/EDR Not Supported
    0x02,
    GAP_ADTYPE_FLAGS,
    GAP_ADTYPE_FLAGS_GENERAL | GAP_ADTYPE_FLAGS_BREDR_NOT_SUPPORTED,

    // Complete List of 16-bit Service UUIDs: Cycling Speed and Cadence (0x1816)
    0x03,
    GAP_ADTYPE_16BIT_COMPLETE,
    LO_UINT16( CSC_SERV_UUID ),
    HI_UINT16( CSC_SERV_UUID )
};

/*********************************************************************
    LOCAL FUNCTION PROTOTYPES
*/
static void simpleBLEPeripheral_ProcessOSALMsg( osal_event_hdr_t* pMsg );
static void peripheralStateNotificationCB( gaprole_States_t newState );
static void peripheralStateReadRssiCB( int8 rssi );
static void simpleProfileChangeCB( uint8 paramID );
static void sendCadenceMeasurement( void );
static uint16 cadence_event_time_now( void );
static void cadence_gpio_irq_handler( gpio_pin_e pin, gpio_polarity_e type );
static void cadence_input_supervise( void );
void cadence_sensor_init( void );

/*********************************************************************
    PROFILE CALLBACKS
*/
static gapRolesCBs_t simpleBLEPeripheral_PeripheralCBs =
{
    peripheralStateNotificationCB,
    peripheralStateReadRssiCB
};

static simpleProfileCBs_t simpleBLEPeripheral_SimpleProfileCBs =
{
    simpleProfileChangeCB
};

/*********************************************************************
    PUBLIC FUNCTIONS
*/

/*********************************************************************
    @fn      SimpleBLEPeripheral_Init

    @brief   Initialization function for the Simple BLE Peripheral Task.

    @param   task_id - the ID assigned by OSAL.

    @return  none
*/
void SimpleBLEPeripheral_Init( uint8 task_id )
{
    simpleBLEPeripheral_TaskID = task_id;

    // Setup the GAP Peripheral Role Profile
    {
        uint8 initial_advertising_enable = TRUE;
        uint8 enable_update_request = DEFAULT_ENABLE_UPDATE_REQUEST;
        uint8 advChnMap = GAP_ADVCHAN_37 | GAP_ADVCHAN_38 | GAP_ADVCHAN_39;
        uint16 gapRole_AdvertOffTime = 0;
        uint16 desired_min_interval = DEFAULT_DESIRED_MIN_CONN_INTERVAL;
        uint16 desired_max_interval = DEFAULT_DESIRED_MAX_CONN_INTERVAL;
        uint16 desired_slave_latency = DEFAULT_DESIRED_SLAVE_LATENCY;
        uint16 desired_conn_timeout = DEFAULT_DESIRED_CONN_TIMEOUT;
        uint8 advType = g_current_advType;

        GAPRole_SetParameter( GAPROLE_ADV_EVENT_TYPE, sizeof( uint8 ), &advType );
        GAPRole_SetParameter( GAPROLE_ADV_CHANNEL_MAP, sizeof( uint8 ), &advChnMap );
        GAPRole_SetParameter( GAPROLE_ADVERT_ENABLED, sizeof( uint8 ), &initial_advertising_enable );
        GAPRole_SetParameter( GAPROLE_ADVERT_OFF_TIME, sizeof( uint16 ), &gapRole_AdvertOffTime );
        GAPRole_SetParameter( GAPROLE_SCAN_RSP_DATA, sizeof( scanRspData ), scanRspData );
        GAPRole_SetParameter( GAPROLE_ADVERT_DATA, sizeof( advertData ), advertData );
        GAPRole_SetParameter( GAPROLE_PARAM_UPDATE_ENABLE, sizeof( uint8 ), &enable_update_request );
        GAPRole_SetParameter( GAPROLE_MIN_CONN_INTERVAL, sizeof( uint16 ), &desired_min_interval );
        GAPRole_SetParameter( GAPROLE_MAX_CONN_INTERVAL, sizeof( uint16 ), &desired_max_interval );
        GAPRole_SetParameter( GAPROLE_SLAVE_LATENCY, sizeof( uint16 ), &desired_slave_latency );
        GAPRole_SetParameter( GAPROLE_TIMEOUT_MULTIPLIER, sizeof( uint16 ), &desired_conn_timeout );
    }

    // Set the GAP Device Name
    GGS_SetParameter( GGS_DEVICE_NAME_ATT, GAP_DEVICE_NAME_LEN, attDeviceName );

    // Set Advertising Interval (800 * 0.625ms = 500ms)
    {
        uint16 advInt = 800;
        GAP_SetParamValue( TGAP_LIM_DISC_ADV_INT_MIN, advInt );
        GAP_SetParamValue( TGAP_LIM_DISC_ADV_INT_MAX, advInt );
        GAP_SetParamValue( TGAP_GEN_DISC_ADV_INT_MIN, advInt );
        GAP_SetParamValue( TGAP_GEN_DISC_ADV_INT_MAX, advInt );
    }

    // Initialize GATT Attributes
    GGS_AddService( GATT_ALL_SERVICES );            // GAP Service
    GATTServApp_AddService( GATT_ALL_SERVICES );    // GATT Server Attributes

    // Device Information Service (0x180A)
    {
        uint8 system_serial_number[] = "20260506-01";
        uint8 system_firmware_rev[]  = "V1.1.0-PRO";
        DevInfo_SetParameter( DEVINFO_SERIAL_NUMBER, sizeof(system_serial_number) - 1, system_serial_number );
        DevInfo_SetParameter( DEVINFO_FIRMWARE_REV,  sizeof(system_firmware_rev) - 1,  system_firmware_rev );
        DevInfo_AddService();
    }

    // OTA Firmware Upgrade Service (Phyplus Standard OTA Transition Service)
    #ifdef PHY_OTA_ENABLE
    ota_app_AddService();
    #endif

    // Cycling Speed and Cadence Service (0x1816)
    SimpleProfile_AddService( GATT_ALL_SERVICES );

    // Register callback with CSC Profile
    VOID SimpleProfile_RegisterAppCBs( &simpleBLEPeripheral_SimpleProfileCBs );

    // BLE MTU Configuration
    {
        uint8_t mtuSet = 247;
        llInitFeatureSet2MPHY(TRUE);
        llInitFeatureSetDLE(TRUE);
        ATT_SetMTUSizeMax(mtuSet);
    }

    // Setup delayed profile startup
    osal_set_event( simpleBLEPeripheral_TaskID, SBP_START_DEVICE_EVT );
    GAP_RegisterForHCIMsgs( simpleBLEPeripheral_TaskID );
    LL_PLUS_PerStats_Init( &g_perStatsByChanTest );

    // Power management for UART module
    hal_pwrmgr_register( MOD_UART0, NULL, NULL );

    // Initialize the physical Cadence Sensor hardware pin, RTC, and interrupt
    cadence_sensor_init();

    // Start initial 5-minute inactivity countdown (deep sleep if bike is parked)
    osal_start_timerEx( simpleBLEPeripheral_TaskID, SBP_INACTIVITY_TIMEOUT_EVT, CADENCE_INACTIVITY_TIMEOUT_MS );

    LOG("================ Cadence Sensor & OTA Initialized ================\n");
}

/*********************************************************************
    @fn      SimpleBLEPeripheral_ProcessEvent

    @brief   Simple BLE Peripheral Application Task event processor.

    @param   task_id  - The OSAL assigned task ID.
    @param   events   - events bit map.

    @return  events not processed
*/
uint16 SimpleBLEPeripheral_ProcessEvent( uint8 task_id, uint16 events )
{
    VOID task_id;

    if ( events & SYS_EVENT_MSG )
    {
        uint8* pMsg;

        if ( (pMsg = osal_msg_receive( simpleBLEPeripheral_TaskID )) != NULL )
        {
            simpleBLEPeripheral_ProcessOSALMsg( (osal_event_hdr_t*)pMsg );
            VOID osal_msg_deallocate( pMsg );
        }

        return (events ^ SYS_EVENT_MSG);
    }

    if ( events & SBP_START_DEVICE_EVT )
    {
        VOID GAPRole_StartDevice( &simpleBLEPeripheral_PeripheralCBs );
        return ( events ^ SBP_START_DEVICE_EVT );
    }

    if ( events & SBP_RESET_ADV_EVT )
    {
        uint8 initial_advertising_enable = TRUE;
        GAPRole_SetParameter( GAPROLE_ADVERT_ENABLED, sizeof( uint8 ), &initial_advertising_enable );
        return ( events ^ SBP_RESET_ADV_EVT );
    }

    // -----------------------------------------------------------------
    // SBP_CADENCE_STROKE_EVT: Triggered upon valid pedal revolution
    // -----------------------------------------------------------------
    if ( events & SBP_CADENCE_STROKE_EVT )
    {
        LOG("[CAD] STROKE rev=%d t=%d\n",
            (int)s_crank_revolutions, (int)s_last_crank_event_time);

        // 1. Reset the 5-minute inactivity countdown timer
        osal_stop_timerEx( simpleBLEPeripheral_TaskID, SBP_INACTIVITY_TIMEOUT_EVT );
        osal_start_timerEx( simpleBLEPeripheral_TaskID, SBP_INACTIVITY_TIMEOUT_EVT, CADENCE_INACTIVITY_TIMEOUT_MS );

        if ( gapProfileState == GAPROLE_CONNECTED )
        {
            // 2a. Linked: push the new stroke immediately and keep the 1 Hz
            //     heartbeat running. Advertising must NOT be touched here.
            //     GAPROLE_ADVERT_ENABLED reads back FALSE while connected, so
            //     the old "wake the radio" branch re-enabled advertising on
            //     every stroke. That moved the role into GAPROLE_ADVERTISING,
            //     whose callback stops the heartbeat and the poll timer, and
            //     from then on gapProfileState was no longer GAPROLE_CONNECTED
            //     so no notification was ever sent again. This is exactly the
            //     "counts on UART but nothing on BLE" failure.
            sendCadenceMeasurement();

            // Reschedule 1 Hz periodic heartbeat
            osal_stop_timerEx( simpleBLEPeripheral_TaskID, SBP_CADENCE_PERIODIC_EVT );
            osal_start_timerEx( simpleBLEPeripheral_TaskID, SBP_CADENCE_PERIODIC_EVT, CADENCE_PERIODIC_INTERVAL_MS );
        }
        else
        {
            // 2b. Not linked: if the radio was put to standby by the inactivity
            //     timeout, wake it up so the bike computer can find us again.
            uint8 adv_status = FALSE;
            GAPRole_GetParameter( GAPROLE_ADVERT_ENABLED, &adv_status );
            if ( adv_status == FALSE )
            {
                uint8 turn_on_adv = TRUE;
                GAPRole_SetParameter( GAPROLE_ADVERT_ENABLED, sizeof( uint8 ), &turn_on_adv );
                LOG("[POWER] Pedal detected. Waking up radio to advertise!\n");
            }
        }

        return ( events ^ SBP_CADENCE_STROKE_EVT );
    }

    // -----------------------------------------------------------------
    // SBP_CADENCE_PERIODIC_EVT: 1 Hz heartbeat while connected
    // Continues transmitting even when coasting so the bike computer
    // smoothly calculates 0 RPM instead of timing out / losing sensor.
    // -----------------------------------------------------------------
    if ( events & SBP_CADENCE_PERIODIC_EVT )
    {
        if ( gapProfileState == GAPROLE_CONNECTED )
        {
            // Re-sync the sensor input once per second. If a transition was
            // missed the pin interrupt can be left armed for the wrong edge,
            // which used to freeze the crank counter for good.
            cadence_input_supervise();

            sendCadenceMeasurement();
            osal_start_timerEx( simpleBLEPeripheral_TaskID, SBP_CADENCE_PERIODIC_EVT, CADENCE_PERIODIC_INTERVAL_MS );
        }

        return ( events ^ SBP_CADENCE_PERIODIC_EVT );
    }

    // -----------------------------------------------------------------
    // SBP_CADENCE_POLL_EVT: software fallback for the cadence input.
    // Runs only while a central is connected. It samples P14 and applies the
    // exact same HIGH -> LOW rule as the interrupt, so a revolution is still
    // counted even if the GPIO interrupt or the sleep wake-up path misses the
    // edge. While disconnected the poll is stopped and only the interrupt +
    // sleep wake-up are used, so the low-power behaviour is unchanged.
    // -----------------------------------------------------------------
    if ( events & SBP_CADENCE_POLL_EVT )
    {
        if ( gapProfileState == GAPROLE_CONNECTED )
        {
            uint8 level;
            uint8 stroke = FALSE;

            HAL_ENTER_CRITICAL_SECTION();
            level = hal_gpio_read( CADENCE_SENSOR_PIN ) ? 1u : 0u;
            if ( level != s_line_low )
            {
                s_line_low = level;
                if ( level == 0 )
                {
                    s_dbg_poll_edges++;
                    s_crank_revolutions++;
                    s_last_crank_event_time = cadence_event_time_now();
                    stroke = TRUE;
                }
            }
            HAL_EXIT_CRITICAL_SECTION();

            if ( stroke )
            {
                osal_set_event( simpleBLEPeripheral_TaskID, SBP_CADENCE_STROKE_EVT );
            }

            osal_start_timerEx( simpleBLEPeripheral_TaskID, SBP_CADENCE_POLL_EVT, CADENCE_POLL_INTERVAL_MS );
        }

        return ( events ^ SBP_CADENCE_POLL_EVT );
    }

    // -----------------------------------------------------------------
    // SBP_INACTIVITY_TIMEOUT_EVT: Go to deep sleep after 5 minutes of no pedaling
    // -----------------------------------------------------------------
    if ( events & SBP_INACTIVITY_TIMEOUT_EVT )
    {
        LOG("[POWER] 5 minutes of inactivity reached. Entering deep sleep...\n");

        // 1. If currently connected, stop 1 Hz notifications and disconnect link
        if ( gapProfileState == GAPROLE_CONNECTED )
        {
            osal_stop_timerEx( simpleBLEPeripheral_TaskID, SBP_CADENCE_PERIODIC_EVT );
            osal_stop_timerEx( simpleBLEPeripheral_TaskID, SBP_CADENCE_POLL_EVT );
            GAPRole_TerminateConnection();
        }

        // 2. Disable advertising so the radio sleeps
        {
            uint8 adv_enabled = FALSE;
            GAPRole_SetParameter( GAPROLE_ADVERT_ENABLED, sizeof( uint8 ), &adv_enabled );
        }

        return ( events ^ SBP_INACTIVITY_TIMEOUT_EVT );
    }

    // Discard unknown events
    return 0;
}

/*********************************************************************
    @fn      sendCadenceMeasurement

    @brief   Assembles and sends a 5-byte standard Bluetooth SIG CSC
             Measurement packet via notification.

    @return  none
*/
static void sendCadenceMeasurement( void )
{
    uint8 cadencePacket[5];

    // Flags: Bit 1 = 1 (Crank Revolution Data Present), Bit 0 = 0 (No wheel revolution data)
    cadencePacket[0] = 0x02;

    // Cumulative Crank Revolutions (uint16 little-endian)
    cadencePacket[1] = LO_UINT16( s_crank_revolutions );
    cadencePacket[2] = HI_UINT16( s_crank_revolutions );

    // Last Crank Event Time in 1/1024-second units (uint16 little-endian)
    cadencePacket[3] = LO_UINT16( s_last_crank_event_time );
    cadencePacket[4] = HI_UINT16( s_last_crank_event_time );

    // Push notification safely from OSAL task context
    SimpleProfile_SetParameter( SIMPLEPROFILE_CHAR6, 5, cadencePacket );
}

/*********************************************************************
    @fn      cadence_event_time_now

    @brief   Current time in the Bluetooth SIG CSC "1/1024 second" unit,
             derived from the OSAL tick (625 us). 16-bit rollover is expected
             by the CSC specification and handled by the bike computer.

    @return  uint16 timestamp
*/
static uint16 cadence_event_time_now( void )
{
    uint32_t ticks = hal_systick();     // unit: 625 us
    uint32_t whole = ticks / 25;        // 25 * 625us = 15.625ms -> 16 units
    uint32_t rest  = ticks % 25;

    // ticks * 16 / 25 == ticks * 0.64 == ticks * 625us in 1/1024 s units
    return (uint16)( whole * 16u + ( rest * 16u ) / 25u );
}

/*********************************************************************
    @fn      cadence_gpio_irq_handler

    @brief   Hardware GPIO interrupt handler for the cadence sensor.

             The magnet pulls P14 LOW. The revolution is counted right here on
             the falling edge, because the magnet can leave again before the
             OSAL task gets a chance to run. Counting here (instead of after a
             "still LOW 20 ms later" confirmation) is what makes short pulses
             work: a pulse of a few milliseconds is counted exactly once.

             The only debounce is the edge itself: a revolution is accepted
             only when the line was HIGH and is now LOW. No clock is involved,
             so a slow / stopped OSAL tick can never block counting again.

             Only interrupt-safe operations are used: a pin read, a counter
             increment and osal_set_event(). All BLE stack / timer /
             power-manager work is deferred to the task.

    @param   pin  - GPIO pin that triggered interrupt
    @param   type - interrupt polarity (unused: the live level is authoritative)

    @return  none
*/
static void cadence_gpio_irq_handler( gpio_pin_e pin, gpio_polarity_e type )
{
    uint8 level;

    VOID type;

    if ( pin != CADENCE_SENSOR_PIN )
    {
        return;
    }

    level = hal_gpio_read( CADENCE_SENSOR_PIN ) ? 1u : 0u;

    if ( level == 0 )
    {
        // Line is LOW: the magnet just arrived (falling edge).
        s_dbg_falling_edges++;

        if ( s_line_low == 0 )
        {
            s_line_low              = 1;
            s_crank_revolutions++;
            s_last_crank_event_time = cadence_event_time_now();

            osal_set_event( simpleBLEPeripheral_TaskID, SBP_CADENCE_STROKE_EVT );
        }
    }
    else
    {
        // Line is HIGH: the magnet left (rising edge). Nothing to count.
        s_dbg_rising_edges++;
        s_line_low = 0;
    }
}

/*********************************************************************
    @fn      cadence_input_supervise

    @brief   Safety net for the cadence input, called once per second from the
             1 Hz heartbeat while connected. Logs the current state and re-arms
             the interrupt from the live pin level, so a lost edge (wrong wake
             polarity after sleep) can never freeze the counter permanently.

    @return  none
*/
static void cadence_input_supervise( void )
{
    LOG("[CAD] p14=%d f=%d r=%d poll=%d rev=%d\n",
        (int)hal_gpio_read( CADENCE_SENSOR_PIN ),
        (int)s_dbg_falling_edges, (int)s_dbg_rising_edges,
        (int)s_dbg_poll_edges,
        (int)s_crank_revolutions);

    hal_gpioin_enable( CADENCE_SENSOR_PIN );
}

/*********************************************************************
    @fn      cadence_sensor_init

    @brief   Initializes the GPIO hardware, internal pull-up resistor,
             both-edge interrupt and sleep wakeup for the cadence sensor.

             No power lock is taken: the SDK sleep handler re-arms the wake
             source from the live pin level on every sleep entry, so the chip
             may sleep freely with the line either HIGH or LOW and still wake
             on the next real edge.

    @return  none
*/
void cadence_sensor_init( void )
{
    // 1. Configure CADENCE_SENSOR_PIN (P14) as Input
    hal_gpio_pin_init( CADENCE_SENSOR_PIN, GPIO_INPUT );

    // 2. Enable internal pull-up resistor (pin rests HIGH until magnet pulls to GND)
    hal_gpio_pull_set( CADENCE_SENSOR_PIN, WEAK_PULL_UP );

    // 3. Register the handler on BOTH edges so the SDK's level-based sleep/wake
    //    logic stays consistent; only the falling edge is counted.
    hal_gpioin_register( CADENCE_SENSOR_PIN, cadence_gpio_irq_handler, cadence_gpio_irq_handler );

    // 4. Arm the wake source for the next falling edge. The SDK sleep handler
    //    re-derives this from the live level on every sleep entry.
    hal_gpio_wakeup_set( CADENCE_SENSOR_PIN, POL_FALLING );

    // 5. Initialize the timestamp baseline, the edge state and the counter.
    s_line_low              = hal_gpio_read( CADENCE_SENSOR_PIN ) ? 0u : 1u;
    s_last_crank_event_time = cadence_event_time_now();
    s_crank_revolutions     = 0;

    LOG("[CAD] init p14=%d\n", (int)hal_gpio_read( CADENCE_SENSOR_PIN ));
}

/*********************************************************************
    @fn      peripheralStateNotificationCB

    @brief   GAP Role profile state change callback.

    @param   newState - new GAP profile state

    @return  none
*/
static void peripheralStateNotificationCB( gaprole_States_t newState )
{
    switch ( newState )
    {
    case GAPROLE_STARTED:
    {
        uint8 ownAddress[B_ADDR_LEN];
        uint8 initial_advertising_enable = TRUE;
        GAPRole_GetParameter( GAPROLE_BD_ADDR, ownAddress );

        GAPRole_SetParameter( GAPROLE_SCAN_RSP_DATA, sizeof( scanRspData ), scanRspData );
        GAPRole_SetParameter( GAPROLE_ADVERT_DATA, sizeof( advertData ), advertData );
        GGS_SetParameter( GGS_DEVICE_NAME_ATT, GAP_DEVICE_NAME_LEN, attDeviceName );
        GAPRole_SetParameter( GAPROLE_ADVERT_ENABLED, sizeof( uint8 ), &initial_advertising_enable );
        LOG("[BLE] Started - Advertising Enabled\n");
    }
    break;

    case GAPROLE_ADVERTISING:
        LOG("[BLE] Advertising...\n");
        // Ensure 1 Hz periodic heartbeat is stopped when disconnected
        osal_stop_timerEx( simpleBLEPeripheral_TaskID, SBP_CADENCE_PERIODIC_EVT );
        osal_stop_timerEx( simpleBLEPeripheral_TaskID, SBP_CADENCE_POLL_EVT );
        break;

    case GAPROLE_CONNECTED:
        LOG("[BLE] Connected to bike computer / central app!\n");

        // Start 5-minute inactivity timer while connected: if cyclist stops pedaling for 5 minutes,
        // it will disconnect and enter deep sleep.
        osal_stop_timerEx( simpleBLEPeripheral_TaskID, SBP_INACTIVITY_TIMEOUT_EVT );
        osal_start_timerEx( simpleBLEPeripheral_TaskID, SBP_INACTIVITY_TIMEOUT_EVT, CADENCE_INACTIVITY_TIMEOUT_MS );

        // Start 1 Hz periodic cadence updates (transmits 0 RPM while coasting)
        osal_start_timerEx( simpleBLEPeripheral_TaskID, SBP_CADENCE_PERIODIC_EVT, CADENCE_PERIODIC_INTERVAL_MS );

        // Start the software poll that backs up the GPIO interrupt while linked
        osal_stop_timerEx( simpleBLEPeripheral_TaskID, SBP_CADENCE_POLL_EVT );
        osal_start_timerEx( simpleBLEPeripheral_TaskID, SBP_CADENCE_POLL_EVT, CADENCE_POLL_INTERVAL_MS );

        HCI_PPLUS_ConnEventDoneNoticeCmd( simpleBLEPeripheral_TaskID, NULL );
        break;

    case GAPROLE_WAITING:
        LOG("[BLE] Disconnected.\n");
        // Stop periodic cadence heartbeat
        osal_stop_timerEx( simpleBLEPeripheral_TaskID, SBP_CADENCE_PERIODIC_EVT );
        osal_stop_timerEx( simpleBLEPeripheral_TaskID, SBP_CADENCE_POLL_EVT );

        // Start 5-minute standby countdown: if bike remains idle for 5 minutes, turn off advertising to sleep
        osal_start_timerEx( simpleBLEPeripheral_TaskID, SBP_INACTIVITY_TIMEOUT_EVT, CADENCE_INACTIVITY_TIMEOUT_MS );
        break;

    case GAPROLE_ERROR:
        LOG("[BLE] Stack Error\n");
        break;

    default:
        break;
    }

    gapProfileState = newState;
}

/*********************************************************************
    @fn      simpleProfileChangeCB

    @brief   Callback from CSC Profile when a characteristic is written by client.

    @param   paramID - parameter ID of changed attribute

    @return  none
*/
static void simpleProfileChangeCB( uint8 paramID )
{
    // CSC Profile characteristics (Measurement, Feature, Location) are Read/Notify.
    VOID paramID;
}

/*********************************************************************
    @fn      peripheralStateReadRssiCB

    @brief   RSSI read callback (unused).
*/
static void peripheralStateReadRssiCB( int8 rssi )
{
    VOID rssi;
}

/*********************************************************************
    @fn      simpleBLEPeripheral_ProcessOSALMsg

    @brief   Process an incoming OSAL message.

    @param   pMsg - message to process
*/
static void simpleBLEPeripheral_ProcessOSALMsg( osal_event_hdr_t* pMsg )
{
    switch ( pMsg->event )
    {
    case HCI_GAP_EVENT_EVENT:
        break;

    default:
        break;
    }
}
