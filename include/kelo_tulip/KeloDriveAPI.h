/******************************************************************************
 * Copyright (c) 2021
 * KELO Robotics GmbH
 *
 * Author:
 * Walter Nowak
 * Sebastian Blumenthal
 * Dharmin Bakaraniya
 * Nico Huebel
 * Arthur Ketels
 *
 *
 * This software is published under a dual-license: GNU Lesser General Public
 * License LGPL 2.1 and BSD license. The dual-license implies that users of this
 * code may choose which terms they prefer.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * * Redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer.
 * * Redistributions in binary form must reproduce the above copyright
 * notice, this list of conditions and the following disclaimer in the
 * documentation and/or other materials provided with the distribution.
 * * Neither the name of Locomotec nor the names of its
 * contributors may be used to endorse or promote products derived from
 * this software without specific prior written permission.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License LGPL as
 * published by the Free Software Foundation, either version 2.1 of the
 * License, or (at your option) any later version or the BSD license.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU Lesser General Public License LGPL and the BSD license for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License LGPL and BSD license along with this program.
 *
 ******************************************************************************/

#ifndef KELOTULIP_KELODRIVEAPI_H_
#define KELOTULIP_KELODRIVEAPI_H_

#include <stddef.h>
#include <stdint.h>

// processdata structures and global user defined types

#define STAT1_ENABLED1          0x0001
#define STAT1_ENABLED2          0x0002
#define STAT1_ENC_1_OK			0x0004
#define STAT1_ENC_2_OK			0x0008
#define STAT1_ENC_PIVOT_OK		0x0010
#define STAT1_UNDERVOLTAGE		0x0020
#define STAT1_OVERVOLTAGE		0x0040
#define STAT1_OVERCURRENT_1		0x0080
#define STAT1_OVERCURRENT_2		0x0100
#define STAT1_OVERTEMP_1		0x0200
#define STAT1_OVERTEMP_2		0x0400
#define STAT1_ENABLED_GRIP      0x0800
#define STAT1_INPOS_GRIP        0x1000
#define STAT1_OVERLOAD_GRIP     0x2000
#define STAT1_DETECT            0x4000

#define STAT2_UNUSED			0x0000

/* Drive firmware with a 174-byte TxPDO (KD165 firmware KD_VA_01_22). Several
 * field names are an older drive's; the README lists what each field is. */
typedef struct PACKED{
  uint16_t      ddata;
  uint16_t      status1;            // Status bits as defined in STAT1_
  uint16_t      status2;            // Status bits as defined in STAT2_
  uint64_t      sensor_ts;          // EtherCAT timestamp (ns) on sensor acquisition 
  uint64_t      setpoint_ts;        // EtherCAT timestamp (ns) of last setpoint data
  float         encoder_1;          // encoder 1 value in rad (no wrapping at 2PI)
  float         velocity_1;         // encoder 1 velocity in rad/s
  float         current_1_d;        // motor 1 current direct in amp
  float         current_1_q;        // motor 1 current quadrature in amp
  float         current_1_u;        // motor 1 current phase U in amp
  float         current_1_v;        // motor 1 current phase V in amp
  float         current_1_w;        // motor 1 current phase W in amp
  float         voltage_1;          // motor 1 voltage from pwm in volts
  float         voltage_1_u;        // motor 1 voltage from phase U in volts
  float         voltage_1_v;        // motor 1 voltage from phase V	in volts
  float         voltage_1_w;        // motor 1 voltage from phase W in volts
  float         temperature_1;      // motor 1 estimated temperature in K
  float         encoder_2;          // encoder 2 value in rad (no wrapping at 2PI)
  float         velocity_2;         // encoder 2 velocity in rad/s
  float         current_2_d;        // motor 2 current direct in amp
  float         current_2_q;        // motor 2 current quadrature in amp
  float         current_2_u;        // motor 2 current phase U in amp
  float         current_2_v;        // motor 2 current phase V in amp
  float         current_2_w;        // motor 2 current phase W in amp
  float         voltage_2;          // motor 2 voltage from pwm in volts
  float         voltage_2_u;        // motor 2 voltage from phase U in volts
  float         voltage_2_v;        // motor 2 voltage from phase V	in volts
  float         voltage_2_w;        // motor 2 voltage from phase W in volts
  float         temperature_2;      // motor 2 estimated temperature in K
  float         encoder_pivot;      // encoder pivot value in rad (wrapping at -PI and +PI)
  float         velocity_pivot;     // encoder pivot velocity in rad/s
  float         voltage_bus;        // bus voltage in volts
  uint64_t      imu_ts;             // EtherCAT timestamp (ns) of IMU sensor acquisition
  float         accel_x;            // IMU accelerometer X-axis in m/s2
  float         accel_y;            // IMU accelerometer Y-axis in m/s2
  float         accel_z;            // IMU accelerometer Z-axis in m/s2
  float         gyro_x;             // IMU gyro X-axis in rad/s
  float         gyro_y;             // IMU gyro Y-axis in rad/s
  float         gyro_z;             // IMU gyro Z-axis in rad/s
  float         temperature_imu;    // IMU temperature in K	
  float         pressure;           // barometric pressure in Pa absolute
  float         current_in;         // current input
}txpdo1_t;

/* Drive firmware with a 170-byte TxPDO (KELO KD100a document; the object 0x6000
 * entries in order). The RxPDO is the 38-byte rxpdo1_t below, the same in both
 * layouts. The master takes the layout from the slave's mapped sizes
 * (DriveSample.h), never from the product id.
 *
 * Status bits are the same in both layouts: only the names differ. The
 * STAT1_* names above are the older drive's; those below are KELO's. */
#define STAT1_MOTOR_STATE_B0      0x0001  /* Motor state, 2-bit field B1:B0: 1 stop, 3 run, 0 and 2 transitional */
#define STAT1_MOTOR_STATE_B1      0x0002
#define STAT1_OSSD_OK             0x0004  /* OSSD signals available (1 = OK) */
#define STAT1_PS_OK               0x0008  /* Power stage has no fault (1 = OK) */
#define STAT1_LOW_VOLTAGE_ERR     0x0040
#define STAT1_HIGH_VOLTAGE_ERR    0x0080
#define STAT1_HIGH_CURRENT_ERR    0x0100
#define STAT1_HIGH_TEMP_ERR       0x0200
#define STAT1_EXT_DISABLE_ERR     0x0400  /* An OSSD signal is open or absent: safe torque off */
#define STAT1_OVER_SPEED_ERR      0x0800
#define STAT1_ECAT_WDOG_ERR       0x1000  /* No valid process data for 100 ms */
#define STAT1_M2_ENC_ERR          0x2000
#define STAT1_M1_ENC_ERR          0x4000
#define STAT1_RED_ENC_ERR         0x8000

#define STAT2_M2_SENSOR_OK        0x0001  /* 1 = OK */
#define STAT2_M1_SENSOR_OK        0x0002  /* 1 = OK */
#define STAT2_OVER_VOLTAGE_ERR    0x0004
#define STAT2_UNDER_VOLTAGE_ERR   0x0008
#define STAT2_OVER_CURRENT_ERR    0x0010
#define STAT2_OVER_TEMP_ERR       0x0020
#define STAT2_UNDER_TEMP_ERR      0x0040
#define STAT2_M2_UNDER_TEMP_ERR   0x0080
#define STAT2_M2_OVER_TEMP_ERR    0x0100
#define STAT2_M1_UNDER_TEMP_ERR   0x0200
#define STAT2_M1_OVER_TEMP_ERR    0x0400
#define STAT2_INT_SENSOR_OK       0x0800  /* 1 = OK: set on a healthy drive, not an error */
#define STAT2_DRIVE2_ERR          0x1000
#define STAT2_DRIVE1_ERR          0x2000
#define STAT2_OSSD1_ERR           0x4000
#define STAT2_OSSD2_ERR           0x8000

typedef struct PACKED{
  uint16_t      Ddata;                    /* Reserved */
  uint16_t      Status1;                  /* Status word 1 */
  uint16_t      Status2;                  /* Status word 2 */
  uint64_t      Loop_ts;                  /* ns since power-up, end of each internal control-loop iteration */
  uint64_t      Ecat_ts;                  /* ns since power-up, each EtherCAT process data update */
  float         M1_position;              /* rad, 0..2PI, relative to power-up */
  float         M1_velocity;              /* rad/s */
  float         M1_torque;                /* normalised, -1..+1 */
  float         M1_temperature;           /* raw value, lookup table */
  float         M1_mv1;                   /* Reserved */
  float         M1_mv2;
  float         M1_mv3;
  float         M1_mv4;
  float         M1_mv5;
  float         M2_position;
  float         M2_velocity;
  float         M2_torque;
  float         M2_temperature;
  float         M2_mv1;
  float         M2_mv2;
  float         M2_mv3;
  float         M2_mv4;
  float         M2_mv5;
  float         Pivot_position;           /* rad, 0..2PI, absolute */
  float         Pivot_velocity;           /* rad/s */
  float         Sys_bus_voltage;          /* V */
  float         Sys_bus_current;          /* A, negative while regenerating */
  float         Sys_board_temperature;    /* degC */
  float         Sys_ps_temperature;       /* raw value, lookup table */
  float         Gen_mv1;                  /* Reserved */
  float         Gen_mv2;
  float         Gen_mv3;
  float         Gen_mv4;
  float         Gen_mv5;
  float         Gen_mv6;
  float         Gen_mv7;
  float         Gen_mv8;
  float         Gen_mv9;
  float         Gen_mv10;
  float         Gen_mv11;
  float         Gen_mv12;
  float         Gen_mv13;
}txpdo_kd1xxa_t;

/* SMARTWHEEL SETPOINT MODES
 
 Mode TORQUE
   Setpoint 1		= Current in Amp for motor 1
   Setpoint 2		= Current in Amp for motor 2
   Upper limit 1 	= Most positive velocity (rad/s) allowed for motor 1
   Lower limit 1  = Most negative velocity (rad/s) allowed for motor 1
   Upper limit 2 	= Most positive velocity (rad/s) allowed for motor 2
   Lower limit 2  = Most negative velocity (rad/s) allowed for motor 2

 Mode DTORQUE
   Setpoint 1		= Common current in Amp
   Setpoint 2		= Differential current in Amp
   Upper limit 1 	= Most positive velocity (rad/s) allowed for linear motion
   Lower limit 1  = Most negative velocity (rad/s) allowed for linear motion
   Upper limit 2 	= Most positive velocity (rad/s) allowed for pivot motion
   Lower limit 2  = Most negative velocity (rad/s) allowed for pivot motion

 Mode VELOCITY
   Setpoint 1		= Velocity in rad/s for motor 1
   Setpoint 2		= Velocity in rad/s for motor 2
   Upper limit 1 	= Most positive current (amp) allowed for motor 1
   Lower limit 1  = Most negative current (amp) allowed for motor 1
   Upper limit 2 	= Most positive current (amp) allowed for motor 2
   Lower limit 2  = Most negative current (amp) allowed for motor 2

 Mode DVELOCITY
   Setpoint 1		= Common velocity in rad/s
   Setpoint 2		= Differential velocity in rad/s
   Upper limit 1 	= Most positive current (amp) allowed for linear motion
   Lower limit 1  = Most negative current (amp) allowed for linear motion
   Upper limit 2 	= Most positive current (amp) allowed for pivot motion
   Lower limit 2  = Most negative current (amp) allowed for pivot motion

*/

#define COM1_ENABLE1          0x0001
#define COM1_ENABLE2          0x0002
#define COM1_MODE_TORQUE	  (0x0 << 2)
#define COM1_MODE_DTORQUE	  (0x1 << 2)
#define COM1_MODE_VELOCITY	  (0x2 << 2)
#define COM1_MODE_DVELOCITY	  (0x3 << 2)
#define COM1_EMERGENCY1		  0x0010	
#define COM1_EMERGENCY2		  0x0020
#define COM1_ENABLESERVO      0x0400
#define COM1_SERVOCLOSE       0x0800
#define COM1_USE_TS			  0x8000

#define COM2_MODE_VELOCITY         0x0000
#define COM2_MODE_TORQUE           0x0001
#define COM2_MODE_TORQUE_LIMITED   0x0002


typedef struct PACKED{
  uint16_t      dcmd;
  uint16_t      command1;          // Command bits as defined in COM1_
  uint16_t      command2;          // Command bits as defined in COM2_
  float         setpoint1;         // Setpoint 1
  float         setpoint2;         // Setpoint 2
  float         limit1_p;          // Upper limit 1
  float         limit1_n;          // Lower limit 1
  float         limit2_p;          // Upper limit 2
  float         limit2_n;          // Lower limit 2
  uint64_t      timestamp;         // EtherCAT timestamp (ns) setpoint execution
}rxpdo1_t;

#ifdef __cplusplus
static_assert(sizeof(rxpdo1_t) == 38, "RxPDO is 38 bytes in both drive layouts");
static_assert(offsetof(rxpdo1_t, dcmd) == 0, "RxPDO Dcmd");
static_assert(offsetof(rxpdo1_t, command1) == 2, "RxPDO Command1");
static_assert(offsetof(rxpdo1_t, command2) == 4, "RxPDO Command2");
static_assert(offsetof(rxpdo1_t, setpoint1) == 6, "RxPDO Setpoint1");
static_assert(offsetof(rxpdo1_t, setpoint2) == 10, "RxPDO Setpoint2");
static_assert(offsetof(rxpdo1_t, limit1_p) == 14, "RxPDO Limit1_p");
static_assert(offsetof(rxpdo1_t, limit1_n) == 18, "RxPDO Limit1_n");
static_assert(offsetof(rxpdo1_t, limit2_p) == 22, "RxPDO Limit2_p");
static_assert(offsetof(rxpdo1_t, limit2_n) == 26, "RxPDO Limit2_n");
static_assert(offsetof(rxpdo1_t, timestamp) == 30, "RxPDO Timestamp");

static_assert(sizeof(txpdo1_t) == 174, "legacy TxPDO is 174 bytes");
static_assert(offsetof(txpdo1_t, status1) == 2, "legacy Status1");
static_assert(offsetof(txpdo1_t, status2) == 4, "legacy Status2");
static_assert(offsetof(txpdo1_t, sensor_ts) == 6, "legacy Loop_ts");
static_assert(offsetof(txpdo1_t, setpoint_ts) == 14, "legacy Ecat_ts");
static_assert(offsetof(txpdo1_t, encoder_1) == 22, "legacy M1_position");
static_assert(offsetof(txpdo1_t, velocity_1) == 26, "legacy M1_velocity");
static_assert(offsetof(txpdo1_t, current_1_q) == 34, "legacy M1 torque");
static_assert(offsetof(txpdo1_t, temperature_1) == 66, "legacy M1_temperature");
static_assert(offsetof(txpdo1_t, encoder_2) == 70, "legacy M2_position");
static_assert(offsetof(txpdo1_t, velocity_2) == 74, "legacy M2_velocity");
static_assert(offsetof(txpdo1_t, current_2_q) == 82, "legacy M2 torque");
static_assert(offsetof(txpdo1_t, temperature_2) == 114, "legacy M2_temperature");
static_assert(offsetof(txpdo1_t, encoder_pivot) == 118, "legacy Pivot_position");
static_assert(offsetof(txpdo1_t, velocity_pivot) == 122, "legacy Pivot_velocity");
static_assert(offsetof(txpdo1_t, voltage_bus) == 126, "legacy Sys_bus_voltage");
static_assert(offsetof(txpdo1_t, imu_ts) == 130, "legacy first Gen_mv");
static_assert(offsetof(txpdo1_t, temperature_imu) == 162, "legacy Sys_board_temperature");
static_assert(offsetof(txpdo1_t, pressure) == 166, "legacy Sys_ps_temperature");
static_assert(offsetof(txpdo1_t, current_in) == 170, "legacy Sys_bus_current");

static_assert(sizeof(txpdo_kd1xxa_t) == 170, "KD1xxa TxPDO is 170 bytes");
static_assert(offsetof(txpdo_kd1xxa_t, Status1) == 2, "KD1xxa Status1");
static_assert(offsetof(txpdo_kd1xxa_t, Status2) == 4, "KD1xxa Status2");
static_assert(offsetof(txpdo_kd1xxa_t, Loop_ts) == 6, "KD1xxa Loop_ts");
static_assert(offsetof(txpdo_kd1xxa_t, Ecat_ts) == 14, "KD1xxa Ecat_ts");
static_assert(offsetof(txpdo_kd1xxa_t, M1_position) == 22, "KD1xxa M1_position");
static_assert(offsetof(txpdo_kd1xxa_t, M1_velocity) == 26, "KD1xxa M1_velocity");
static_assert(offsetof(txpdo_kd1xxa_t, M1_torque) == 30, "KD1xxa M1_torque");
static_assert(offsetof(txpdo_kd1xxa_t, M1_temperature) == 34, "KD1xxa M1_temperature");
static_assert(offsetof(txpdo_kd1xxa_t, M2_position) == 58, "KD1xxa M2_position");
static_assert(offsetof(txpdo_kd1xxa_t, M2_velocity) == 62, "KD1xxa M2_velocity");
static_assert(offsetof(txpdo_kd1xxa_t, M2_torque) == 66, "KD1xxa M2_torque");
static_assert(offsetof(txpdo_kd1xxa_t, M2_temperature) == 70, "KD1xxa M2_temperature");
static_assert(offsetof(txpdo_kd1xxa_t, Pivot_position) == 94, "KD1xxa Pivot_position");
static_assert(offsetof(txpdo_kd1xxa_t, Pivot_velocity) == 98, "KD1xxa Pivot_velocity");
static_assert(offsetof(txpdo_kd1xxa_t, Sys_bus_voltage) == 102, "KD1xxa Sys_bus_voltage");
static_assert(offsetof(txpdo_kd1xxa_t, Sys_bus_current) == 106, "KD1xxa Sys_bus_current");
static_assert(offsetof(txpdo_kd1xxa_t, Sys_board_temperature) == 110, "KD1xxa Sys_board_temperature");
static_assert(offsetof(txpdo_kd1xxa_t, Sys_ps_temperature) == 114, "KD1xxa Sys_ps_temperature");
static_assert(offsetof(txpdo_kd1xxa_t, Gen_mv13) == 166, "KD1xxa Gen_mv13");
#endif


#endif // KELOTULIP_KELODRIVEAPI_H_
