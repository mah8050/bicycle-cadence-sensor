/**************************************************************************************************
    Filename:       simpleBLEPeripheral.h
    Revised:        2026-10-25
    Revision:       1.0

    Description:    Simple BLE Peripheral CSC Cadence Sensor definitions and prototypes.
**************************************************************************************************/

#ifndef SIMPLEBLEPERIPHERAL_H
#define SIMPLEBLEPERIPHERAL_H

#ifdef __cplusplus
extern "C"
{
#endif

#include "types.h"

/*********************************************************************
    CONSTANTS
*/

// OSAL Task Events for Cadence Sensor Application
#define SBP_START_DEVICE_EVT                           0x0001
#define SBP_RESET_ADV_EVT                              0x0002
#define SBP_CADENCE_STROKE_EVT                         0x0004  // Hardware pedal revolution event
#define SBP_CADENCE_PERIODIC_EVT                       0x0008  // 1 Hz periodic CSC heartbeat
#define SBP_INACTIVITY_TIMEOUT_EVT                     0x0010  // Standby sleep when inactive
#define SBP_CADENCE_RELEASE_EVT                        0x0020  // Poll the sensor line until the magnet leaves
#define SBP_CADENCE_DEBOUNCE_EVT                       0x0040  // Confirm a falling edge is a real revolution
#define SBP_CADENCE_EDGE_EVT                           0x0080  // A pin edge was seen (ISR -> task hand-off)
#define SBP_CADENCE_POLL_EVT                           0x0100  // Software poll of the cadence pin (connected only)

/*********************************************************************
    FUNCTIONS
*/

/*
    Task Initialization for the BLE Application
*/
extern void SimpleBLEPeripheral_Init( uint8 task_id );

/*
    Task Event Processor for the BLE Application
*/
extern uint16 SimpleBLEPeripheral_ProcessEvent( uint8 task_id, uint16 events );

#ifdef __cplusplus
}
#endif

#endif /* SIMPLEBLEPERIPHERAL_H */
