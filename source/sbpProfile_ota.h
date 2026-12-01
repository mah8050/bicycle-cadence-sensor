/**************************************************************************************************
    Filename:       sbpProfile_ota.h
    Revised:        2026-10-25
    Revision:       1.0

    Description:    Bluetooth SIG Cycling Speed and Cadence (CSC) GATT Profile
                    Header Definitions and Prototypes.
**************************************************************************************************/

#ifndef SBPPROFILE_OTA_H
#define SBPPROFILE_OTA_H

#ifdef __cplusplus
extern "C"
{
#endif

#include "bcomdef.h"

/*********************************************************************
    CONSTANTS
*/

// Profile Parameter IDs for SimpleProfile_SetParameter / SimpleProfile_GetParameter
#define SIMPLEPROFILE_CHAR1                   0  // CSC Feature (uint16, 2 bytes, Read)
#define SIMPLEPROFILE_CHAR2                   1  // Sensor Location (uint8, 1 byte, Read)
#define SIMPLEPROFILE_CHAR6                   5  // CSC Measurement (uint8 array, 5 bytes, Notify/Read)

// Cycling Speed and Cadence Service UUID: 0x1816
#define CSC_SERV_UUID                         0x1816
#define SIMPLEPROFILE_SERV_UUID               CSC_SERV_UUID

// Characteristic UUIDs (Standard Bluetooth SIG)
#define CSC_MEAS_CHAR_UUID                    0x2A5B  // CSC Measurement (Notify, Read)
#define CSC_FEATURE_CHAR_UUID                 0x2A5C  // CSC Feature (Read) - Mandatory
#define CSC_SENS_LOC_CHAR_UUID                0x2A5D  // Sensor Location (Read)

// Compatibility UUID defines
#define SIMPLEPROFILE_CHAR1_UUID              CSC_FEATURE_CHAR_UUID
#define SIMPLEPROFILE_CHAR2_UUID              CSC_SENS_LOC_CHAR_UUID
#define SIMPLEPROFILE_CHAR6_UUID              CSC_MEAS_CHAR_UUID

// CSC Profile Service Bit Field
#define SIMPLEPROFILE_SERVICE                 0x00000001

/*********************************************************************
    TYPEDEFS
*/
typedef void (*simpleProfileChange_t)( uint8 paramID );

typedef struct
{
    simpleProfileChange_t        pfnSimpleProfileChange;  // Called when characteristic value changes
} simpleProfileCBs_t;

/*********************************************************************
    API FUNCTIONS
*/

/*
    SimpleProfile_AddService - Initializes the CSC Profile by registering
    GATT attributes with the GATT server.
*/
extern bStatus_t SimpleProfile_AddService( uint32 services );

/*
    SimpleProfile_RegisterAppCBs - Registers application callback function.
*/
extern bStatus_t SimpleProfile_RegisterAppCBs( simpleProfileCBs_t* appCallbacks );

/*
    SimpleProfile_SetParameter - Set a CSC Profile parameter.
*/
extern bStatus_t SimpleProfile_SetParameter( uint8 param, uint8 len, void* value );

/*
    SimpleProfile_GetParameter - Get a CSC Profile parameter.
*/
extern bStatus_t SimpleProfile_GetParameter( uint8 param, void* value );

#ifdef __cplusplus
}
#endif

#endif /* SBPPROFILE_OTA_H */
