/**************************************************************************************************
    Filename:       sbpProfile_ota.c
    Revised:        2026-10-25
    Revision:       1.0

    Description:    Bluetooth SIG Cycling Speed and Cadence (CSC) GATT Service.
                    Compliant with Bluetooth SIG CSC Profile Specification (CSCP v1.0).
**************************************************************************************************/

/*********************************************************************
    INCLUDES
*/
#include "bcomdef.h"
#include "OSAL.h"
#include "linkdb.h"
#include "att.h"
#include "gatt.h"
#include "gatt_uuid.h"
#include "gattservapp.h"
#include "gapbondmgr.h"
#include "sbpProfile_ota.h"
#include "log.h"

/*********************************************************************
    GLOBAL VARIABLES
*/

// Cycling Speed and Cadence Service UUID: 0x1816
CONST uint8 simpleProfileServUUID[ATT_BT_UUID_SIZE] =
{
    LO_UINT16(CSC_SERV_UUID), HI_UINT16(CSC_SERV_UUID)
};

// CSC Measurement Characteristic UUID: 0x2A5B
CONST uint8 simpleProfilechar6UUID[ATT_BT_UUID_SIZE] =
{
    LO_UINT16(CSC_MEAS_CHAR_UUID), HI_UINT16(CSC_MEAS_CHAR_UUID)
};

// CSC Feature Characteristic UUID: 0x2A5C
CONST uint8 simpleProfileCSCFeatureUUID[ATT_BT_UUID_SIZE] =
{
    LO_UINT16(CSC_FEATURE_CHAR_UUID), HI_UINT16(CSC_FEATURE_CHAR_UUID)
};

// Sensor Location Characteristic UUID: 0x2A5D
CONST uint8 simpleProfileCSCSensLocUUID[ATT_BT_UUID_SIZE] =
{
    LO_UINT16(CSC_SENS_LOC_CHAR_UUID), HI_UINT16(CSC_SENS_LOC_CHAR_UUID)
};

/*********************************************************************
    LOCAL VARIABLES
*/
static simpleProfileCBs_t* simpleProfile_AppCBs = NULL;

/*********************************************************************
    PROFILE ATTRIBUTES - VARIABLES
*/

// CSC Service attribute
static CONST gattAttrType_t simpleProfileService = { ATT_BT_UUID_SIZE, simpleProfileServUUID };

// 1. CSC Measurement (0x2A5B): Properties Notify and Read
static uint8 simpleProfileChar6Props = GATT_PROP_NOTIFY | GATT_PROP_READ;

// Characteristic Value: 5 bytes [Flags, CumulRev_L, CumulRev_H, EventTime_L, EventTime_H]
static uint8 simpleProfileChar6[5] = {0x02, 0x00, 0x00, 0x00, 0x00};

// Client Characteristic Configuration Descriptor (CCCD) for notifications
static gattCharCfg_t simpleProfileChar6Config[GATT_MAX_NUM_CONN];

// User Description
static uint8 simpleProfileChar6UserDesp[] = "CSC Measurement\0";

// 2. CSC Feature (0x2A5C): Property Read (MANDATORY per Bluetooth SIG specification)
// Bit 1 = 1: Crank Revolution Data Supported (0x0002)
static uint8 simpleProfileCSCFeatureProps = GATT_PROP_READ;
static uint16 simpleProfileCSCFeature = 0x0002;
static uint8 simpleProfileCSCFeatureUserDesp[] = "CSC Feature\0";

// 3. Sensor Location (0x2A5D): Property Read
// 0x05 = Left Crank
static uint8 simpleProfileCSCSensLocProps = GATT_PROP_READ;
static uint8 simpleProfileCSCSensLoc = 0x05;
static uint8 simpleProfileCSCSensLocUserDesp[] = "Sensor Location\0";

/*********************************************************************
    PROFILE ATTRIBUTES - TABLE
*/
static gattAttribute_t simpleProfileAttrTbl[] =
{
    // CSC Service Declaration (0x1816)
    {
        { ATT_BT_UUID_SIZE, primaryServiceUUID },
        GATT_PERMIT_READ,
        0,
        (uint8*)&simpleProfileService
    },

    // --- Characteristic 1: CSC Measurement (0x2A5B) ---
    // Characteristic Declaration
    {
        { ATT_BT_UUID_SIZE, characterUUID },
        GATT_PERMIT_READ,
        0,
        &simpleProfileChar6Props
    },
    // Characteristic Value
    {
        { ATT_BT_UUID_SIZE, simpleProfilechar6UUID },
        GATT_PERMIT_READ,
        0,
        simpleProfileChar6
    },
    // Characteristic Configuration (CCCD)
    {
        { ATT_BT_UUID_SIZE, clientCharCfgUUID },
        GATT_PERMIT_READ | GATT_PERMIT_WRITE,
        0,
        (uint8*)simpleProfileChar6Config
    },
    // Characteristic User Description
    {
        { ATT_BT_UUID_SIZE, charUserDescUUID },
        GATT_PERMIT_READ,
        0,
        simpleProfileChar6UserDesp
    },

    // --- Characteristic 2: CSC Feature (0x2A5C) ---
    // Characteristic Declaration
    {
        { ATT_BT_UUID_SIZE, characterUUID },
        GATT_PERMIT_READ,
        0,
        &simpleProfileCSCFeatureProps
    },
    // Characteristic Value
    {
        { ATT_BT_UUID_SIZE, simpleProfileCSCFeatureUUID },
        GATT_PERMIT_READ,
        0,
        (uint8*)&simpleProfileCSCFeature
    },
    // Characteristic User Description
    {
        { ATT_BT_UUID_SIZE, charUserDescUUID },
        GATT_PERMIT_READ,
        0,
        simpleProfileCSCFeatureUserDesp
    },

    // --- Characteristic 3: Sensor Location (0x2A5D) ---
    // Characteristic Declaration
    {
        { ATT_BT_UUID_SIZE, characterUUID },
        GATT_PERMIT_READ,
        0,
        &simpleProfileCSCSensLocProps
    },
    // Characteristic Value
    {
        { ATT_BT_UUID_SIZE, simpleProfileCSCSensLocUUID },
        GATT_PERMIT_READ,
        0,
        &simpleProfileCSCSensLoc
    },
    // Characteristic User Description
    {
        { ATT_BT_UUID_SIZE, charUserDescUUID },
        GATT_PERMIT_READ,
        0,
        simpleProfileCSCSensLocUserDesp
    }
};

/*********************************************************************
    LOCAL FUNCTIONS
*/
static uint8 simpleProfile_ReadAttrCB( uint16 connHandle, gattAttribute_t* pAttr,
                                       uint8* pValue, uint16* pLen, uint16 offset, uint8 maxLen );
static bStatus_t simpleProfile_WriteAttrCB( uint16 connHandle, gattAttribute_t* pAttr,
                                            uint8* pValue, uint16 len, uint16 offset );

/*********************************************************************
    PROFILE CALLBACKS
*/
CONST gattServiceCBs_t simpleProfileCBs =
{
    simpleProfile_ReadAttrCB,  // Read callback function pointer
    simpleProfile_WriteAttrCB, // Write callback function pointer
    NULL                       // Authorization callback function pointer
};

/*********************************************************************
    PUBLIC FUNCTIONS
*/

/*********************************************************************
    @fn      SimpleProfile_AddService

    @brief   Initializes the CSC Profile service by registering
             GATT attributes with the GATT server.

    @param   services - services to add (bit map)

    @return  Success or Failure
*/
bStatus_t SimpleProfile_AddService( uint32 services )
{
    uint8 status = SUCCESS;

    // Initialize Client Characteristic Configuration descriptor table
    GATTServApp_InitCharCfg( INVALID_CONNHANDLE, simpleProfileChar6Config );

    if ( services & SIMPLEPROFILE_SERVICE )
    {
        // Register GATT attribute list and callbacks with GATT Server App
        status = GATTServApp_RegisterService( simpleProfileAttrTbl,
                                              GATT_NUM_ATTRS( simpleProfileAttrTbl ),
                                              &simpleProfileCBs );
    }

    return ( status );
}

/*********************************************************************
    @fn      SimpleProfile_RegisterAppCBs

    @brief   Registers the application callback function.

    @param   callbacks - pointer to application callbacks.

    @return  SUCCESS or bleAlreadyInRequestedMode
*/
bStatus_t SimpleProfile_RegisterAppCBs( simpleProfileCBs_t* appCallbacks )
{
    if ( appCallbacks )
    {
        simpleProfile_AppCBs = appCallbacks;
        return ( SUCCESS );
    }
    else
    {
        return ( bleAlreadyInRequestedMode );
    }
}

/*********************************************************************
    @fn      SimpleProfile_SetParameter

    @brief   Set a CSC Profile parameter and push notification if applicable.

    @param   param - Profile parameter ID
    @param   len   - length of data to write
    @param   value - pointer to data to write

    @return  bStatus_t
*/
bStatus_t SimpleProfile_SetParameter( uint8 param, uint8 len, void* value )
{
    bStatus_t ret = SUCCESS;

    switch ( param )
    {
    case SIMPLEPROFILE_CHAR6: // CSC Measurement
        if ( len == 5 )
        {
            osal_memcpy( simpleProfileChar6, value, 5 );

            // Send notification to connected central if enabled by client
            GATTServApp_ProcessCharCfg( simpleProfileChar6Config, simpleProfileChar6, FALSE,
                                        simpleProfileAttrTbl, GATT_NUM_ATTRS( simpleProfileAttrTbl ),
                                        INVALID_TASK_ID );
        }
        else
        {
            ret = bleInvalidRange;
        }
        break;

    case SIMPLEPROFILE_CHAR1: // CSC Feature
        if ( len == sizeof(uint16) )
        {
            osal_memcpy( &simpleProfileCSCFeature, value, sizeof(uint16) );
        }
        else
        {
            ret = bleInvalidRange;
        }
        break;

    case SIMPLEPROFILE_CHAR2: // Sensor Location
        if ( len == sizeof(uint8) )
        {
            simpleProfileCSCSensLoc = *((uint8*)value);
        }
        else
        {
            ret = bleInvalidRange;
        }
        break;

    default:
        ret = INVALIDPARAMETER;
        break;
    }

    return ( ret );
}

/*********************************************************************
    @fn      SimpleProfile_GetParameter

    @brief   Get a CSC Profile parameter.

    @param   param - Profile parameter ID
    @param   value - pointer to buffer for data

    @return  bStatus_t
*/
bStatus_t SimpleProfile_GetParameter( uint8 param, void* value )
{
    bStatus_t ret = SUCCESS;

    switch ( param )
    {
    case SIMPLEPROFILE_CHAR6: // CSC Measurement
        osal_memcpy( value, simpleProfileChar6, 5 );
        break;

    case SIMPLEPROFILE_CHAR1: // CSC Feature
        osal_memcpy( value, &simpleProfileCSCFeature, sizeof(uint16) );
        break;

    case SIMPLEPROFILE_CHAR2: // Sensor Location
        *((uint8*)value) = simpleProfileCSCSensLoc;
        break;

    default:
        ret = INVALIDPARAMETER;
        break;
    }

    return ( ret );
}

/*********************************************************************
    @fn      simpleProfile_ReadAttrCB

    @brief   Read an attribute callback.

    @param   connHandle - connection message was received on
    @param   pAttr      - pointer to attribute
    @param   pValue     - pointer to data to be read
    @param   pLen       - length of data to be read
    @param   offset     - offset of the first octet to be read
    @param   maxLen     - maximum length of data to be read

    @return  Success or Failure
*/
static uint8 simpleProfile_ReadAttrCB( uint16 connHandle, gattAttribute_t* pAttr,
                                       uint8* pValue, uint16* pLen, uint16 offset, uint8 maxLen )
{
    bStatus_t status = SUCCESS;

    // Make sure it's not a blob operation (attributes are <= 5 bytes)
    if ( offset > 0 )
    {
        return ( ATT_ERR_ATTR_NOT_LONG );
    }

    if ( pAttr->type.len == ATT_BT_UUID_SIZE )
    {
        uint16 uuid = BUILD_UINT16( pAttr->type.uuid[0], pAttr->type.uuid[1] );

        switch ( uuid )
        {
        case CSC_MEAS_CHAR_UUID: // 0x2A5B (CSC Measurement)
            *pLen = 5;
            osal_memcpy( pValue, pAttr->pValue, 5 );
            break;

        case CSC_FEATURE_CHAR_UUID: // 0x2A5C (CSC Feature)
            *pLen = sizeof(uint16);
            osal_memcpy( pValue, pAttr->pValue, sizeof(uint16) );
            break;

        case CSC_SENS_LOC_CHAR_UUID: // 0x2A5D (Sensor Location)
            *pLen = sizeof(uint8);
            pValue[0] = *pAttr->pValue;
            break;

        default:
            *pLen = 0;
            status = ATT_ERR_ATTR_NOT_FOUND;
            break;
        }
    }
    else
    {
        *pLen = 0;
        status = ATT_ERR_INVALID_HANDLE;
    }

    return ( status );
}

/*********************************************************************
    @fn      simpleProfile_WriteAttrCB

    @brief   Validate and write attribute data prior to a write operation.

    @param   connHandle - connection message was received on
    @param   pAttr      - pointer to attribute
    @param   pValue     - pointer to data to be written
    @param   len        - length of data
    @param   offset     - offset of the first octet to be written

    @return  Success or Failure
*/
static bStatus_t simpleProfile_WriteAttrCB( uint16 connHandle, gattAttribute_t* pAttr,
                                            uint8* pValue, uint16 len, uint16 offset )
{
    bStatus_t status = SUCCESS;

    // If attribute permissions require authorization to write, return error
    if ( gattPermitAuthorWrite( pAttr->permissions ) )
    {
        return ( ATT_ERR_INSUFFICIENT_AUTHOR );
    }

    if ( pAttr->type.len == ATT_BT_UUID_SIZE )
    {
        uint16 uuid = BUILD_UINT16( pAttr->type.uuid[0], pAttr->type.uuid[1] );

        switch ( uuid )
        {
        case GATT_CLIENT_CHAR_CFG_UUID: // 0x2902 (CCCD)
            status = GATTServApp_ProcessCCCWriteReq( connHandle, pAttr, pValue, len,
                                                     offset, GATT_CLIENT_CFG_NOTIFY );
            break;

        default:
            // Characteristics in CSC profile are Read or Notify, not writable
            status = ATT_ERR_ATTR_NOT_FOUND;
            break;
        }
    }
    else
    {
        status = ATT_ERR_INVALID_HANDLE;
    }

    return ( status );
}
