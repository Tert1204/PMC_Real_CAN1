  /*
 * variable.h
 *
 *  Created on: Aug 31, 2024
 *      Author: tert1
 */

#ifndef INC_VARIABLE_H_
#define INC_VARIABLE_H_

/* Power-group operation mode.
 * REAL: physical power-group backend (currently intentionally stubbed).
 * SIMULATION: synthesize group feedback for H743 over CAN2.
 */
#define PMC_POWER_GROUP_MODE_REAL       0U
#define PMC_POWER_GROUP_MODE_SIMULATION 1U
#ifndef PMC_POWER_GROUP_MODE
#define PMC_POWER_GROUP_MODE PMC_POWER_GROUP_MODE_REAL
#endif

#if (PMC_POWER_GROUP_MODE != PMC_POWER_GROUP_MODE_REAL) && \
    (PMC_POWER_GROUP_MODE != PMC_POWER_GROUP_MODE_SIMULATION)
#error "PMC_POWER_GROUP_MODE must be REAL(0) or SIMULATION(1)"
#endif


#include "stdint.h"

/* define the capturing TIMER's CLOCK and the Prescalar you are using */
#define TIMCLOCK   90000000
#define PSCALAR    0
/* Define the number of samples to be taken by the DMA
   For lower Frequencies, keep the less number for samples
*/
#define numval   500
#define MIN(a,b) ((a) < (b) ? (a) : (b))
#define CAPTURE_BUFFER_SIZE 16

CAN_TxHeaderTypeDef   TxHeader1,TxHeader2;
CAN_RxHeaderTypeDef   RxHeader1,RxHeader2;

uint32_t ChargerAreaCode = 0x380000, Charger_Number = 1000,
		BatteryManufacturerName=1,
		BatteryPackSerialNumber=0,
		BatteryChargingCounts=0,
		PGN_in_Message=0,
		Rx_ID_2=0,
		pwmData[2] = {500, 500},captureBuffer[CAPTURE_BUFFER_SIZE],TimeRepit_WorkStep=1000,
		TxMailbox1,TxMailbox2,checksum = 0,sum = 0,
		NegotiatVers = 0x200000;

uint16_t DATA[8],DATA_CHM[64]={1,1,0,0,0,0,0,0},// versia

		grupp_power_1 = 160,grupp_power_2 = 160,grupp_power_3 = 160,grupp_power_4 = 160,
		grupp_power_5 = 160,grupp_power_6 = 160,grupp_power_7 = 160,grupp_power_8 = 160,
		grupp_power_9 = 160,grupp_power_10 = 160,grupp_power_11 = 160,grupp_power_12 = 160,
		grupp_power_13 = 160,grupp_power_14 = 160,grupp_power_15 = 160,grupp_power_16 = 160,

//		 DATA_CTS[8]={0,0,0,0,0,0,0,0},
//		 DATA_CML[8]={0x10,0x27,0,0,0xf4,0x1a,0xa0,0x0f},
//		 SingleBatteryVoltage_Mass[514],

//		 BRO_Mass [8] = {0xf0,0x0f,0xff,0xff,0xff,0xff,0xff,0xff},
//		 BHM_Mass [8] = {0xf0,0x0f,0xff,0xff,0xff,0xff,0xff,0xff},
//		 BRM_TP_CM_Mass_0 [8] = {0x10, 0x31, 0x00, 0x07, 0xff, 0x00, 0x02, 0x00},
//		 BRM_TP_CM_Mass_1 [8] = {0x01, 0x01, 0x01, 0x00, 0x06, 0x6a, 0x09, 0xc0},
//		 BRM_TP_CM_Mass_2 [8] = {0x02, 0x0d, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff},
//		 BRM_TP_CM_Mass_3 [8] = {0x03, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff},
//		 BRM_TP_CM_Mass_4 [8] = {0x04, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff},
//		 BRM_TP_CM_Mass_5 [8] = {0x05, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff},
//		 BRM_TP_CM_Mass_6 [8] = {0x06, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff},
//		 BRM_TP_CM_Mass_7 [8] = {0x07, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff},
//		 BST_Mass [8] = {0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},//Vehicle Suspend Reason
//		 BSD_Mass [8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
//		 BCP_TP_CM_Mass_0 [8] = {0x10, 0x31, 0x00, 0x02, 0xff, 0x00, 0x06, 0x00},
//		 BCP_TP_CM_Mass_1 [8] = {0x01, 0x60, 0x09, 0xc4, 0x09, 0x00, 0x64, 0x94},//(400-A)x10 offset
//		 BCP_TP_CM_Mass_2 [8] = {0x02, 0x11, 0x50, 0xf4, 0x01, 0x00, 0x00, 0x00},

//		 BCS_TP_CM_Mass_0 [8] = {0x10, 0x09, 0x00, 0xf02, 0xff, 0x00, 0x11, 0x00},//10 09 00 02 ff 00 11 00
//		 BCS_TP_CM_Mass_1 [8] = {0x01, 0x60, 0x0e, 0xc4, 0x00, 0x00, 0x32,0x00},
//		 BCS_TP_CM_Mass_2 [8] = {0x02, 0x23, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff},
//
//		 BCL_Mass [8] = {0x60, 0x0e, 0xc4, 0x09, 0x02, 0xff,0xff, 0xff},
//		 BSM_Mass [8] = {0x07, 0x52, 0x01, 0x50, 0x01, 0x00, 0xd0,0x00},

		 Send_to_Slave = 0xf456,
//		 Time_BCS = 0,
//		 PGN_in_Long_Mess = 0,
		 Time_Delay_Can1=0,
		 TimeOut_Communication=0,
		 //DATA_CRO[8]={0,0,0,0,0,0,0,0},
//		 DATA_CCS[8]={0,0,0,0,0,0,0,0},
		 NUMBER_GRUPPS_temp = 4,
		 My_addr_Can2 = 0,
		 STATION_ADDRESS = 0xf1,
		 TimeWatch=100,
		 ReasonChargerSuspensionChargingFault=0,
//		 Time_After_Command_Close=2000,
//		 Time_After_Command_Open=2000,
//		 TimeOut_ForsedStop=0,
//		 NumCycl=0,
//		 TemporeryData=0,
//		 PGNrequested=0,
//		 Time_BHM_Waiting=0,
		 My_addr=0xf0,//0x02,
		 //HMI_Addr = 0x01,
		 My_addr_Save=1,
		 TimeOut_ForsedStop_Can2=1000,
		 TimeOut=0,
		 Time_After_Reset=3000,
		 ClockClock=0,
		 ChargingTime=0,
		 CurrentOutPut=0,
		 VoltageOutPut=0,
		 ChargerMaximumVoltage=10000,
		 ChargerMiniChargVoltage=0,
		 ChargerMaxiChargCurrent=6900,
		 ChargerMiniChargCurrent=4000,
		 DATA_Message[8],
		 DATA_Carger_Statistic[8],
		 DATA_TimeOuts[8],
//		 BatteryProductionYear=0,
//		 BatteryCapacity=0,
		 VoltageBatterySystem=0,
//		 Single_Batt_VoltMax_Permit=0,
//		 Charg_CurrentMax_Permit=0,
//		 Voltag_for_SelfTest=0,
//		 Total_Nom_Energ_Bat=0,
		 MaxAllowTotalChargingVoltage=0,
		 StatusChargeBat,
		 ActualVoltBat=0,
		 NumBytesCommon=0,
		 Voltage_demand=0,
		 Current_demand=0,
		 ChargingVoltageMeasurement=0,
		 ChargingCurrentMeasurement=0,
		 MaximumBatteryCellVoltageGroupNumber=0,
		 EstimatedRemainingChargingTime=0,
		 FailureReasonBMSDiscont=0,
		 BatteryCellMinVoltage=0,
		 BatteryCellMaxVoltage=0,
		 Time_Reset_iCC_Volt_State = 0,


		 Clock=0;
		 //TimeOut_LongMessage=5000;



uint8_t  PS=0,PF=0, TemperatBatMax_Permit=0,Toggle=0,NumRequest=0,
		 DATA__to_HMI[8]={1,1,1,1,1,1,1,1},
		 Count_Packets=0,NumPacketsWithoutACK=0,NumStartPacket=0,NumMessage_to_HMI=0,
		 Can1_Tx_Data [8]={0,0,0,0,0,0,0,0},start_stop_pwm=0,start_stop_pwm_Save=1,NumAttempt=0,AttemptAllowed=10,
		 Can2_Tx_Data [8]={0,0,0,0,0,0,0,0},
		 BEM_Mass [8],
		 Num_BST = 0,
		 Time_CST=0,

		 TP_CM_17_Mass [8] = {0x01, 0x01, 0x01, 0x00, 0x06, 0x6a, 0x09, 0xc0},
		 TP_CM_17_1_Mass [8],
		 TP_CM_17_2_Mass [8],
		 num_CML = 0,
		 //xxx=0,
		 EV_Ready_to_Get_Charging = 0,

         //Voltage_demand = can1_rx_data[1]*256 + can1_rx_data[0];
        // Current_demand = can1_rx_data[3]*256 + can1_rx_data[2];
        // Charging_mode =  can1_rx_data[4];
		 num_BCS_TP_CM = 0,
		 num_CCS = 0,
		 num_BSM=0,
		 num_BCP_TP_CM = 0,
		 num_BRM_TP_CM = 0,
		 NumCategory = 'B',
		 NumCategory_Egreement = 0,
		 Protoc_Version_Negotiat_Result = 0,
		 Continue_Negotiat = 0,
		 Success_Negotiat = 1,
		 Failure_Negotiat = 2,
		 Charger_Suspention_Type = 0,
		 Charger_Suspention_Reason = 0,
		 KEKE=0,
		 Flag_TP_CM = 0,
		 Time_CCS = 0,
		 Time_Bst=0,
		 MajorVersion_Categ_A=1,
		 MinorVersion_Categ_A=1,
		 TemporVersion_Categ_A=0,

		 MajorVersion_Categ_B=2,
		 MinorVersion_Categ_B=0,
		 TemporVersion_Categ_B=0,

		 Phaze_of_Station_State=0,//:
		 	 	 Idle=0,
				 Gun_Inserted=1,
				 Gun_Connected=2,
				 Negotiation=3,
				 Self_Test_Ok=4,
				 Protocol_Vers_Ok=5,
				 Vehicle_Charging_Parameter_Received=6,
				 Vehicle_Charging_Ready=7,
			 	 Charging_Phase=8,
				 Charger_Statistica_During_Stop=9,
				 Stopping=10,
				 Any_Err = 0,
				 Num_StepWork_10 = 0,
				 Num_StepWork_17 = 0,


		 Num_of_Command_Open=0,
		 Num_of_Command_Close=0,
		 PowerBatteryTemperature_Mass[130],
		 PowerBatteryReservedField_Mass[18],
		 EVIN[17],
		 KAKU=0,
		 TimeCan2=100,
		 NumToggle = 0,
		 ChargerSuspensionChargingReason=0,
		 ReasonChargerSuspensionChargingError=0,
		 InsulationFault=0,
		 VehicleSocketOverTemperatureFault=0,
		 OverTemperatureVehicleWiring=0,
		 ChargingCouplerConnectionFault=0,
		 BatteryPackTemperatureOverFault=0,
		 HighVoltageRelayFault=0,
		 VoltageDetectionFault_at_DetectionPoint_2=0,
		 OtherStopReasons=0,
		 CurrentTooLarge=0,
		 AbnormalVoltage=0,
		 ChargingParametersMismatch=0,
		 ReachRequired_SOC_Target=0,
		 ReachSetValueTotal_Voltage=0,
		 ReachSetValueSingleBatteryVoltage=0,
		 TheChargerAutomaticallyStops=0,
		 CanVers = 0,
		 PF_Read=0,
		 //Negotiate_Result=0,
		 BatteryOwnershipIdentification=0,
		 BatteryProductionDay=0,
		 BatteryProductionMonth=0,
		 BatteryType=0,
		 failed=2,success=1,contin=0,cheng_vers=4,
		 NegotMajorVersion = 1,
		 NegotMinorVersion = 1,
		 NegotSubMinorVersion = 0,
		 BMSMajorVersion = 1,
		 BMSMinorVersion = 1,
		 BMSSubMinorVersion = 0,
		 Priority_GBT=0,
		 Num_Packets=7,
		 PF_in_Message = 0,
		 Count_Readed_Packetes=0,
		 Sec=0,
		 Minut=0,
		 Hour=0,
		 Day=0,
		 Month=0,
		 Year=0,
		 MilisecHi=0,
		 MilisecLo=0,
		 DA_addr=0,
		 SA_addr=0,
		 BMS_addr_Cat_A=0xF4,
		 BMS_addr_Cat_B=0x25,
		 GBT_Addr_Cat_B=0x5F,
		 HMI_addr=0xF1,
		 Charging_mode=0,
		 Immediate_SOC=0,
		 ReasonBMSDiscontCharging=0,
		 ErrorReasonBMSDiscont=0,
		 Command_for_eLock=1,
		 open=1,close=2,
		 Time_Lock=0,
		 Can1_Rx_Data[8],
		 datacheck1 = 1,
		 datacheck2 = 1,
		 ubKeyNumber = 0,
		 StepWork = 0,
		 StepWork_Save=0,
		 Charger_Phase = 0,
		 Charger_Suspension_Type = 0,
		 Can2_Rx_Data[8],
		 SOC_AbortTime=0,
		 BatteryMaxTemperat=0,
		 BatteryMinTemperat=0,
		 Time_Reset_iCC_Volt=0,
		 iCC_Volt_State=0,
		 MaxPacketsCanSend=0,
		 KUKU=0,
		 State_Command_for_ELock=1,
		 NumbMaxSingleBattVoltage= 0,
		 CurrentMaxTemperatSingleBatt = 0,
		 DetectPointNumMaxPowerBattTemperat = 0,
		 CurrentMinTemperatSingleBatt = 0,
		 DetectPointNumMinPowerBattTemperat = 0,
		 BSM_StatusTemperatVoltCarrent = 0,
		 BSM_PowerBattStatus = 0,
		 SingleBattVoltage_too_High_Low = 0,
		 PowerBattChargingOvercurrent = 0,
		 PowerBattTemperat_too_High=0,
		 PowerBattStatusCharge_SOC_too_HighLow=0,
		 PowerBattInsulatıonStatus=0,
		 PowerBattPackOutputConnectorStatus=0,
		 ChargingAllowed=0,
		 NumPaketSingleBattery=0,NumPaketPowerBatteryTemperature=0,NumPaketPowerBatteryReservedField=0,
		 addrSECC = 0x5f, addrEVCC = 0x25, addrVACC = 0x60;



char FaultMode = 0;

bool 	xNegotiation_Succeeded=false, xRequest_SelfTest_to_HMI=false,xResponce_SelfTest_from_HMI=false,xPGN_BSD=false,xChargingAllowed=false,
		xBRM_Responce=false,xFlag_BCL_can1=false,xFlag_BCL_to_HMI=false,xStopState=false,xPGN_BRO=false,xClearRTS=false,xPGN_Request2=false,
		xLockOpenAllow=false,xStop_from_HMI=false,HandsShake=false,xLastPacket=false,xPGN_BCP_1=false,xPGN_BCS_Measure_to_HMI=false,xEndOfMsgACK_to_Send=false,
		xRequestDischarge_to_HMI=false,xRequestStop_to_HMI=false,xTP_TD=false,xMustSend_EndOfMsgACK=false,xDetect_eLock=false,
		xTP_CM_BAM=false,xTP_CM_RTS=false,xRequest_Synchronisation=false,xRequest_Charger_Ability_Parameters=false,xPGN_BEM=false,
		xRequestChargerNumber_from_HMI=false,xPGN_BCP_2=false,xPGN_BCP=false,xReseived_Charg_Statistic=false,xLongMessage=false,
		xRequest_Charger_Actual_Parameters=false,xRequest_Charg_Statistic=false,xRequest_Stop_from_HMI=false,xPower_Batt_Status=false,
		xRequest_Stop_from_BMS=false,xPGN_BSM_to_HMI=false,xRequestSingleBatteryVoltage_from_HMI=false,xRequestPowerBatteryTemperature_from_HMI=false,
		xTP_CM_CTS=false,xConnectionAbort=false,xPGN_BRM=false,xRequestPowerBatteryReservedField_from_HMI=false,
		xResponce_Fun_Negot_from_Vehicle=false,
		xRequest_Fun_Negot_from_Charger=false,
		xTimeOut_Allowed = false,
		xPause_Charging = false,
		xFlag_can1_init = false,
		xReset = false,
		xDo_Reset_from_HMI_Confirmed = false,
		xCharger_TimeoutStop_Request_to_HMI = false,
		xFlag_Stop = false,
		xRequest_Stop_from_GBTcontr = false,
		xFlag_BCS_Long_Mess = false,
		xCharger_Ready_to_Charg=false,
		xFlag_Charging_Phaza = false,
		xReset_Flags=false,
		xFlag_BCS = false,
		xStop = false,
		xEnd_Cykl_BRN = false,
		xEnd_Cykl_BCP = false,
		xFlag_for_Timeot_Reading_BRM=false,
		xFlag_for_Timeot_Reading_BCP=false,
		xFlag_for_Timeot_Reading_BCS=false,
		xFlag_CST = false,
		xFlag_Start = false,
		xFlag_BRM = false,
		x_eLock_Error=false,
		x_AnyError=false,
		x_GUN_Error=false,
		xFlag_BCP = false,
		xFlag_BSD=false,
		xHeartBeat=false,
		xFlag_CRM = false;


//uint32_t
// 	 	 	 	 	riseData[numval],
//					fallData[numval],
//					Delay_to_Timeout_During_ChargPause = 0,
//					SelfTest_ID = 0x0100F0F1,
//					Sincro_ID = 0x0200F0F1,
//					Charg_Ebility_Param_ID = 0x0300F0F1,
//					Actual_Param_ID = 0x0400F0F1,
//					Request_Charger_Statistic_ID = 0x0500F0F1,
//					Responce_Charger_Statistic_ID = 0x0500F1F0,
//					Power_Batt_Status_ID = 0x0600F0F1,
//					ChargingMeasurement_ID = 0x0700F0F1,
//					VehicleStatusInformation_ID = 0x0800F0F1,
//					VehicleDemand_ID = 0x0900F0F1,
//					ResponseSingleBatteryVoltage_from_GBT_ID = 0x0A00F0F1,
//					Request_ChargerNumber_ID = 0x0B00F0F1,
//					RequestSingleBatteryVoltage_from_HMI_ID = 0x0A00F1F0,//NumPaketSingleBattery = can2_rx_data[0];
//					ResponsePowerBatteryTemperature_from_GBT_ID = 0x0C00F0F1,
//					RequestPowerBatteryTemperature_from_HMI_ID = 0x0C00F1F0,//NumPaket = can2_rx_data[0];
//					BEM_to_HMI_ID = 0x0D00F1F0,
//					To_HMI_BCP_ID = 0x0F00F0F1,
//					To_HMI_BCP_2_ID = 0x1000F0F1,
//					ResponsePowerBatteryReservedField_from_GBT_ID = 0x0E00F0F1,
//					RequestPowerBatteryReservedField_from_HMI_ID = 0x0E00F1F0,
//					Stop_from_BMS_ID = 0x1D00F0F1,
//					Stop_from_HMI_ID = 0x1E00F1F0,
//					Stop_from_GBTcontr_ID = 0x0110F0F1,
//					Heart_Beat_ID = 0x0120F0F1,
//					Time_All_Test = 0,



						//Message classification in charging handshake phase:
					//Charger Handshake Message (CHM), а транспортное средство отвечает
					//Vehicle Handshake Message (BHM), что подтверждает, что устройства готовы к обмену данными.
										//        							     Pr Byte   mS
//					  PGN_CHM=0x002600,//Charger communication protocol version  6 | 3 | 250 | Charger-BMS                              1
//					  PGN_BHM=0x002700,//Battery handshake message               6 | 2 | 250 | BMS-Charger
//					  PGN_BVM=0x002800,//BMS communication protocol version      6 | 3 | 250 | BMS-Charger
//					 // PGN_CDC=0x002900,//Charger compatibility information       6 | 3 | 250 | Charger-BMS   --   Chaoji ???
//					 // PGN_BDC=0x003000,//BMS compatibility information           6 | 3 | 250 | BMS-Charger   --   Chaoji ???
//					  PGN_CPV=0x003800,// Charger protocol version frame         6 | 3 | 250 | Charger-BMS
//					  PGN_CRM=0x000100,//Charger recognition parameter           6 | 8 | 250 | Charger-BMS								2
//					  PGN_BRM=0x000200,//BMS recognition parameter               7 | 49| 250 | BMS-Charger
//
//					   // Charging parameter configuration phase:
//
//					  PGN_BCP=0x000600, //Battery charge parameter.  			 7 | 13| 500 |	BMS-Charger								3
//					  PGN_CTS=0x000700, //Charger time synchronization.          6 | 7 | 500 |  Charger-BMS
//					  PGN_CML=0x000800, //Charger max/min output parameter.      6 | 8 | 250 |  Charger-BMS
//					  PGN_BRO=0x000900, //Battery charging readiness state.      4 | 1 | 250 |  BMS-Charger
//					  PGN_CRO=0x000A00, //Charger output readiness state.        4 | 1 | 250 |  Charger-BMS
//					  PGN_CCD=0x000B00, //charging or discharging requirement. 	 6 | 1 | 250 |	Charger-BMS
//
//					  //  Message classification in charging phase:
//
//					  PGN_BCL=0x001000, //Battery charging demand.  			 6 | 5 |  50 |	BMS-Charger
//					  PGN_BCS=0x001100, //Battery charge status.  			     7 | 11|  250|	BMS-Charger
//					  PGN_CCS=0x001200, //Charger charge state .  			     6 | 7 |  50 |	Charger-BMS
//					  PGN_BSM=0x001300, //Battery cell status .  			     6 | 7 |  250|	BMS-Charger
//					  PGN_BMV=0x001500, //Battery cell voltage .  			     7 | - | 10 s|	BMS-Charger
//					  PGN_BMT=0x001600, //Battery cell status .  			     7 | - | 10 s|	BMS-Charger
//					  PGN_BSP=0x001700, //Battery reserved message .  		     7 | - | 10 s|	BMS-Charger
//					  PGN_BST=0x001900, //BMS stop charging .  		             4 | 4 |  10 |	BMS-Charger
//					  PGN_CST=0x001A00, //Charger stop charging .  	             4 | 4 |  10 |	Charger-BMS
//
//					  //   Message classification in charge ending phase:
//
//					  PGN_BSD=0x001C00, //Battery charge status.  			     6 | 7 |  250|	BMS-Charger
//					  PGN_CSD=0x001D00, //Charger statistical data .  			 6 | 8 |  250|	Charger-BMS
//
//					  //   Classification of error messages:
//
//					  PGN_BEM=0x001E00, //BMS receiving error.  			     2 | 4 |  250|	BMS-Charger
//					  PGN_CEM=0x001F00, //Charger receiving error  .  			 2 | 4 |  250|	Charger-BMS
//					  PGN_TP_CM=0x00EC00,
//					  PGN_TP_DATA=0x00EB00,
//					  PGN_Request2=0x00C900;// запро�? на длинное �?ообщение


//int isMeasured = 0;
//int riseCaptured = 0;
//int fallCaptured = 0;
//
//float frequency = 0;
//float width = 0,fCC_Volt=0;

//volatile uint32_t lastCapture = 0, AD654_frequency=1,iCC_Volt=0;
//volatile uint32_t captureIndex = 0;


/*
	struct GBT_common
	{
	    uint8_t
			CAN20,
			CANFD,
			CANXL,
	    	Status_Ok,
	    	Status_Not_Ok,
	    	PhaseAcknowledgement,

//Public message
			PGI_Charger_Phase_Inform, 						//0x01
			PGI_Vehicl_Phase_Acknowledg, 					//0x02
			PGI_Charger_Suspension_Message, 				//0x03
			PGI_Vehicl_Suspension_Message, 					//0x04
			PGI_Charger_DC_Contact_Status_Message,			//0x05
			PGI_Vehicl_Disconnect_Device_Status_Message,	//0x06
			PGI_Vehicl_Electronic_Lock_Status_Message; 		//0x07

	    uint16_t
			Time_minut;

	};

	struct GBT_common Param_GBT_common;


	struct GBT_negotiat
	{
	    uint8_t
			Negotiat_Result,
			Function_Code,
			Fun_Descript_Code,
			Self_Check_Status,     				//Not detected: 0x00: Detecting: 0x01: Detection completed: 0x02
			Self_Check_Result,      			//failure: 0x00: Success: OXAA
			Electronic_Lock_Status, 			//Unlocked: 0x00: Locked: 0xAA
			Ready_Status, 						//Unready: 0x00: ready: OXAA
			End_Code,  							// See Table M.3
			Suspension_Reason, 					//See Table M.3
			Fault_Code,							//Якщо причиною призупинення є «нормальне вимкнення», значення коду несправності = 0. Якщо причиною зупинки є «аварійне вимкнення» або «аварійна зупинка»,
	    										//код несправності повинен відповідати вимогам NB/T 10905-2021.
	    										//«Коли причиною призупинення є «активний захист на стороні зарядного пристрою». надішліть внутрішній код несправності

			Phase_Acknowledge_Inform,			//Phase acknowledgement failed: 0x00: Phase acknowledgement successful: OxAA
			Contact_Status, 					//Open: 0x00: Close: 0xAA
			Charger_Authentic_Status, 			//Start/Continue: 0x00: Finish: 0xAA
			Vehicle_Waiting_Authentic_Status, 	//Disagree to wait: 0x00: continue to wait: OXAA
			AuthenResult,						//Authentication failed: 0x00: Authentication successful: OXAA
			Extended_Vehicle_ID, 				//Each byte is one bit of EVIN code, ASCI encoding method
			Reservation_Acknowledg, 			//failed: 0x00: Acknowledgement successful: OXAA
			Reservation_Negotiation_Result, 	//Negotiation failed: 0x00: Negotiation successful: OxAA
			Immediate_Charging_Flag,  			//Immediate_Charging not supported: 0x00: immediate charging supported: OxAA: successful acknowledgement: 0xFF
			Pause_Status,						//Pause charging: OxAA: charging: non-OxAA
			Adaptor_Type,						//AdaptorType Type A: 0x01: type B: 0x02

			PGI_Charger_Support_Fun_1, 				//(FDC = 1) 0x11
			PGI_Vehicl_Fun_Negot_Result_1, 			//(FDC = 1) 0x12
			PGI_Charger_Charging_Param_1,			//(FDC = 1) 0x21 Parameter negotiation
			PGI_Vehicl_ChargingParam_1, 			//(FDC = 1) 0x22
			PGI_Charger_Authentic_Param_1,			//(FDC = 1) 0x31
			PGI_Vehicl_Authentic_Waiting_1,			//(FDC = 1) 0x32
			PGI_Authentic_Result_1,					//(FDC = 1) 0x33
			PGI_Authentic_Request_2,				//(FDC = 2) 0x34
			PGI_Vehicl_Authentic_Param_2, 			//(FDC = 2) 0x35
			PGI_Authentic_Result_2,					//(FDC = 2) 0x36

//Reservation
			PGI_Charger_Schedul_Charging_Inform_1, 		//(FDC = 1) 0x41
			PGI_Charger_Schedul_Charging_Acknowledg_1, 	//(FDC = 1) 0x42
			PGI_Vehicl_Schedul_Charging_Inform_1, 		//(FDC = 1) 0x43
			PGI_Vehicl_Schedul_Charging_Negotiat_1, 	//(FDC = 1) 0x44
																	  //Reservation

//System self-check
			PGI_Charger_Self_Check_Status_1,			//(FDC = 1) 0x51
			PGI_Charger_Self_Check_Result_1, 			//(FDC = 1) 0x52
																	  //System self-check

//Power supply mode
			PGI_Charger_Power_Supply_Status_1, 			//(FDC = 1) 0x61
			PGI_Vehicl_Power_Supply_Status_1, 			//(FDC = 1) 0x62
			PGI_Vehicle_Power_Supply_Demand_1, 			//(FDC = 1) 0x63
			PGI_Charger_Dynamic_Output_Capabil_Status_1,//(FDC = 1) 0x64
			PGI_Vehicl_Power_Supply_Completed_1; 		//(FDC = 1) 0x65
																	   //Power supply mode

	    uint16_t
			Voltage_Type1,			// Data resolution: 0.1 V/bit. 0 V offset, data range 0 V ~ 6553.5 V
			Voltage_,Type2,     	//Data resolution: 0.001 V/bit. 0 V offset, data range 0 V ~ 15.000 V. OxFE represents abnormal value, OxFF represents invalid value
			Current,			 	//Data resolution: 0.1 A/bit, 0 A offset. data range 0 A ~ 6553.5 A
			Charging_Mode, 			//Constant current: 0x01: constant voltage: 0x02
			Time_minut;

	    uint32_t
			Protoc_Vers;
	};

	struct GBT_negotiat Param_GBT_negotiat;




	struct GBT_charging
	{
	    uint8_t
			//Negotiat_Result,
			//Function_Code,
			//Fun_Descript_Code,
			//Self_Check_Status,     				//Not detected: 0x00: Detecting: 0x01: Detection completed: 0x02
			//Self_Check_Result,      			//failure: 0x00: Success: OXAA
			//Electronic_Lock_Status, 			//Unlocked: 0x00: Locked: 0xAA
			//Ready_Status, 						//Unready: 0x00: ready: OXAA
			//End_Code,  							// See Table M.3
			//Suspension_Reason, 					//See Table M.3
			//Fault_Code,							//Якщо причиною призупинення є «нормальне вимкнення», значення коду несправності = 0. Якщо причиною зупинки є «аварійне вимкнення» або «аварійна зупинка»,
	    										//код несправності повинен відповідати вимогам NB/T 10905-2021.
	    										//«Коли причиною призупинення є «активний захист на стороні зарядного пристрою». надішліть внутрішній код несправності

			Phase_Acknowledge_Inform,			//Phase acknowledgement failed: 0x00: Phase acknowledgement successful: OxAA
			Contact_Status, 					//Open: 0x00: Close: 0xAA
			Charger_Authentic_Status, 			//Start/Continue: 0x00: Finish: 0xAA
			Vehicle_Waiting_Authentic_Status, 	//Disagree to wait: 0x00: continue to wait: OXAA
			AuthenResult,						//Authentication failed: 0x00: Authentication successful: OXAA
			Extended_Vehicle_ID, 				//Each byte is one bit of EVIN code, ASCI encoding method
			Reservation_Acknowledg, 			//failed: 0x00: Acknowledgement successful: OXAA
			Reservation_Negotiation_Result, 	//Negotiation failed: 0x00: Negotiation successful: OxAA
			Immediate_Charging_Flag,  			//Immediate_Charging not supported: 0x00: immediate charging supported: OxAA: successful acknowledgement: 0xFF
			Pause_Status,						//Pause charging: OxAA: charging: non-OxAA
			Adaptor_Type,						//AdaptorType Type A: 0x01: type B: 0x02


//Service statistics
			PGI_Charger_Statistic_Inform_Message_1, 				//(FDC = 1) Ox81
			PGI_Vehicl_Statistic_Inform_Message_1, 					//(FDC = 1) 0x82


//Reservation
			PGI_Charger_Schedul_Charging_Inform_1, 		//(FDC = 1) 0x41
			PGI_Charger_Schedul_Charging_Acknowledg_1, 	//(FDC = 1) 0x42
			PGI_Vehicl_Schedul_Charging_Inform_1, 		//(FDC = 1) 0x43
			PGI_Vehicl_Schedul_Charging_Negotiat_1, 	//(FDC = 1) 0x44
																	  //Reservation

//System self-check
			PGI_Charger_Self_Check_Status_1,			//(FDC = 1) 0x51
			PGI_Charger_Self_Check_Result_1, 			//(FDC = 1) 0x52
																	  //System self-check

//Power supply mode
			PGI_Charger_Power_Supply_Status_1, 			//(FDC = 1) 0x61
			PGI_Vehicl_Power_Supply_Status_1, 			//(FDC = 1) 0x62
			PGI_Vehicle_Power_Supply_Demand_1, 			//(FDC = 1) 0x63
			PGI_Charger_Dynamic_Output_Capabil_Status_1,//(FDC = 1) 0x64
			PGI_Vehicl_Power_Supply_Completed_1, 		//(FDC = 1) 0x65
																	   //Power supply mode

//Precharge and energy transfer
	    	PGI_Charger_Ready_Status_1, 							//(FDC = 1) Ox71
	    	PGI_Vehicl_Ready_Status_1, 								//(FDC = 1) 0x72
	    	PGI_Vehicl_Charging_Demand_1, 							//(FDC = 1) 0x73
	    	PGI_Vehicl_Charging_Basic_Inform_1, 					//(FDC = 1) 0x74
	    	PGI_Vehicl_Rechargeabl_Batt_Basic_Inform_1, 			//(FDC = 1) Ox75
	    	PGI_Charger_Dynamic_Output_Capabil_1, 					//(FDC = 1) Ox76
	    	PGI_Charger_Pause_Charging_1, 							//(FDC = 1) Ox77
	    	PGI_Vehicl_Pause_Charging_1, 							//(FDC = 1) Ox78
	    	PGI_Charger_and_Discharger_Ready_Status_2, 				//(FDC = 2) 0x91
	    	PGI_Vehicl_Ready_Status_2, 								//(FDC = 2) 0x92
	    	PGI_Vehicl_Discharge_Request_2, 						//(FDC = 2) 0x93
	    	PGI_Vehicl_Discharge_Status_2, 							//(FDC = 2) 0x94
	    	PGI_Vehicl_Discharge_Basic_Inform_2, 					//(FDC = 2) 0x95
	    	PGI_Charger_and_Discharger_Dynamic_Discharge_Capabil_2, //(FDC = 2) 0x96
	    	PGI_Charger_Discharge_Status_2; 						//(FDC = 2) 0x97
	    																				  //Precharge and energy transfer

	    uint16_t
			Voltage_Type1,			// Data resolution: 0.1 V/bit. 0 V offset, data range 0 V ~ 6553.5 V
			Voltage_,Type2,     	//Data resolution: 0.001 V/bit. 0 V offset, data range 0 V ~ 15.000 V. OxFE represents abnormal value, OxFF represents invalid value
			Current,			 	//Data resolution: 0.1 A/bit, 0 A offset. data range 0 A ~ 6553.5 A
			Charging_Mode, 			//Constant current: 0x01: constant voltage: 0x02
			Time_minut;

	    uint32_t
			Protoc_Vers;
	};

	struct GBT_charging Param_GBT_charging;




	struct Suspension_Message_Table
		{
		    uint8_t
			Suspension_Type_Shutdown,					//1
			Suspension_Type_Timeout,					//2
			Suspension_Type_Execution_Failed,			//3
			Suspension_Type_Other,						//4

			Charger_Shutdown_Reason_Normally,							//0x01
			Charger_Shutdown_Reason_Fault,								//0x02  (except communication timeout)
			Charger_Shutdown_Reason_Emergency,							//0x03
			Charger_Shutdown_Reason_Charger_Active_Protection,			//0x04
			//Charger_Shutdown_Reason_Version_Mismutch,					//0x05

			Charger_Timeout_Reason_Function_Negotiation, 				//0x01
			Charger_Timeout_Reason_Param_Configur, 						//0x02
			Charger_Timeout_Reason_Authentication, 						//0x03
			Charger_Timeout_Reason_Reservation, 						//0x04
			Charger_Timeout_Reason_Self_Check, 							//0x05
			Charger_Timeout_Reason_Power_Supply_Mode, 					//0x06
			Charger_Timeout_Reason_Precharge, 							//0x07
			Charger_Timeout_Reason_Service_Statistics, 					//0x08
			Charger_Timeout_Reason_Service_Idle, 						//0x09

			Charger_Execution_Failed_Reason_Function_Negotiat, 			//0x01
			Charger_Execution_Failed_Reason_Parameter_Mismatch, 		//0x02
			Charger_Execution_Failed_Reason_Authentication_Execution, 	//0x03
			Charger_Execution_Failed_Reason_Reservation_Execution, 		//0x04
			Charger_Execution_Failed_Reason_Electronic_Lock_Abnormal,	//0x05
			Charger_Execution_Failed_Reason_Power_Supply_Mode,			//0x06
			Charger_Execution_Failed_Reason_Precharge_Vehicle_Logic,	//0x07
			Charger_Execution_Failed_Reason_Service_Statistics,			//0x08
			Charger_Execution_Failed_Reason_Service_Idle,				//0x09
			Charger_Execution_Failed_Reason_Phase_Acknowledg,			//0x0A
//////////////////////////////////////////////////////////////////////////////////

			Vehicle_Shutdown_Reason_Normally,							//0x01
			Vehicle_Shutdown_Reason_Fault,								//0x02  (except communication timeout)
			Vehicle_Shutdown_Reason_Emergency,							//0x03

			Vehicle_Timeout_Reason_Function_Negotiation, 				//0x01
			Vehicle_Timeout_Reason_Param_Configur, 						//0x02
			Vehicle_Timeout_Reason_Authentication, 						//0x03
			Vehicle_Timeout_Reason_Reservation, 						//0x04
			Vehicle_Timeout_Reason_Self_Check, 							//0x05
			Vehicle_Timeout_Reason_Power_Supply_Mode, 					//0x06
			Vehicle_Timeout_Reason_Precharge, 							//0x07
			Vehicle_Timeout_Reason_Service_Statistics, 					//0x08
			Vehicle_Timeout_Reason_Service_Idle, 						//0x09

			Vehicle_Execution_Failed_Reason_Function_Negotiat, 			//0x01
			Vehicle_Execution_Failed_Reason_Parameter_Mismatch, 		//0x02
			Vehicle_Execution_Failed_Reason_Authentication_Execution, 	//0x03
			Vehicle_Execution_Failed_Reason_Reservation_Execution, 		//0x04
			Vehicle_Execution_Failed_Reason_Electronic_Lock_Abnormal,	//0x05
			Vehicle_Execution_Failed_Reason_Power_Supply_Mode,			//0x06
			Vehicle_Execution_Failed_Reason_Precharge_Vehicle_Logic,	//0x07
			Vehicle_Execution_Failed_Reason_Service_Statistics,			//0x08
			Vehicle_Execution_Failed_Reason_Service_Idle,				//0x09
			Vehicle_Execution_Failed_Reason_Phase_Acknowledg;			//0x0A


		};

		struct Suspension_Message_Table Param_Suspension_Table;
*/
uint8_t
 CAN20 = 0,
 CANFD = 1,
 CANXL = 2,
 Status_Not_Ok = 0,
 Status_Ok = 0xAA,
 Num_CRM_00 = 0;

// PGI_Charger_Phase_Inform = 0x01,
// PGI_Vehicl_Phase_Acknowledg = 0x02,
// PGI_Charger_Suspension_Message = 0x03,
// PGI_Vehicl_Suspension_Message = 0x04,
// PGI_Charger_DC_Contact_Status_Message = 0x05,
// PGI_Vehicl_Disconnect_Device_Status_Message = 0x06,
// PGI_Vehicl_Electronic_Lock_Status_Message = 0x07,


// PGI_Charger_Support_Fun_1 = 0x11,
// PGI_Vehicl_Fun_Negot_Result_1 = 0x12,
// PGI_Charger_Charging_Param_1 = 0x21,
// PGI_Vehicl_ChargingParam_1 = 0x22,
// PGI_Charger_Authentic_Param_1 = 0x31,
// PGI_Vehicl_Authentic_Waiting_1 = 0x32,
// PGI_Authentic_Result_1 = 0x33,
// PGI_Authentic_Request_2 = 0x34,
// PGI_Vehicl_Authentic_Param_2 = 0x35,
// PGI_Authentic_Result_2 = 0x36,

//Reservation
// PGI_Charger_Schedul_Charging_Inform_1 = 0x41,
// PGI_Charger_Schedul_Charging_Acknowledg_1 = 0x42,
// PGI_Vehicl_Schedul_Charging_Inform_1 = 0x43,
// PGI_Vehicl_Schedul_Charging_Negotiat_1 = 0x44,
//																	  //Reservation
//
////System self-check
// PGI_Charger_Self_Check_Status_1 = 0x51,
// PGI_Charger_Self_Check_Result_1 = 0x52,
//																	  //System self-check
//
////Power supply mode
// PGI_Charger_Power_Supply_Status_1 = 0x61,
// PGI_Vehicl_Power_Supply_Status_1 = 0x62,
// PGI_Vehicle_Power_Supply_Demand_1 = 0x63,
// PGI_Charger_Dynamic_Output_Capabil_Status_1 = 0x64,
// PGI_Vehicl_Power_Supply_Completed_1 = 0x65,
//																	   //Power supply mode
//
////Service statistics
// PGI_Charger_Statistic_Inform_Message_1 = 0x81,
// PGI_Vehicl_Statistic_Inform_Message_1 = 0x82,
//

//Precharge and energy transfer
// PGI_Charger_Ready_Status_1 = 0x71,
// PGI_Vehicl_Ready_Status_1 = 0x72,
// PGI_Vehicl_Charging_Demand_1 = 0x73,
// PGI_Vehicl_Charging_Basic_Inform_1 = 0x74,
// PGI_Vehicl_Rechargeabl_Batt_Basic_Inform_1 = 0x75,
// PGI_Charger_Dynamic_Output_Capabil_1 = 0x76,
// PGI_Charger_Pause_Charging_1 = 0x77,
// PGI_Vehicl_Pause_Charging_1 = 0x78,
// PGI_Charger_and_Discharger_Ready_Status_2 = 0x91,
// PGI_Vehicl_Ready_Status_2 = 0x92,
// PGI_Vehicl_Discharge_Request_2 = 0x93,
// PGI_Vehicl_Discharge_Status_2 = 0x94,
// PGI_Vehicl_Discharge_Basic_Inform_2 = 0x95,
// PGI_Charger_and_Discharger_Dynamic_Discharge_Capabil_2 = 0x96,
// PGI_Charger_Discharge_Status_2 = 0x97,
																         //Precharge and energy transfer



// Suspension_Type_Shutdown = 1,
// Suspension_Type_Timeout = 2,
// Suspension_Type_Execution_Failed = 3,
// Suspension_Type_Other = 4,
//
// Charger_Shutdown_Reason_Normally = 0x01,
// Charger_Shutdown_Reason_Fault = 0x02,//  (except communication timeout)
// Charger_Shutdown_Reason_Emergency = 0x03,
// Charger_Shutdown_Reason_Charger_Active_Protection = 0x04,
//// Charger_Shutdown_Reason_Version_Mismutch = 0x05,
//
// Charger_Timeout_Reason_Function_Negotiation = 0x01,
// Charger_Timeout_Reason_Param_Configur = 0x02,
// Charger_Timeout_Reason_Authentication = 0x03,
// Charger_Timeout_Reason_Reservation = 0x04,
// Charger_Timeout_Reason_Self_Check = 0x05,
// Charger_Timeout_Reason_Power_Supply_Mode = 0x06,
// Charger_Timeout_Reason_Precharge = 0x07,
// Charger_Timeout_Reason_Service_Statistics = 0x08,
// Charger_Timeout_Reason_Service_Idle = 0x09,

// Charger_Execution_Failed_Reason_Function_Negotiat = 0x01,
// Charger_Execution_Failed_Reason_Parameter_Mismatch = 0x02,
// Charger_Execution_Failed_Reason_Authentication_Execution = 0x03,
// Charger_Execution_Failed_Reason_Reservation_Execution = 0x04,
// Charger_Execution_Failed_Reason_Electronic_Lock_Abnormal = 0x05,
// Charger_Execution_Failed_Reason_Power_Supply_Mode = 0x06,
// Charger_Execution_Failed_Reason_Precharge_Vehicle_Logic = 0x07,
// Charger_Execution_Failed_Reason_Service_Statistics = 0x08,
// Charger_Execution_Failed_Reason_Service_Idle = 0x09,
// Charger_Execution_Failed_Reason_Phase_Acknowledg = 0x0A,
////////////////////////////////////////////////////////////////////////////////////
//
// Vehicle_Shutdown_Reason_Normally = 0x01,
// Vehicle_Shutdown_Reason_Fault = 0x02,//  (except communication timeout)
// Vehicle_Shutdown_Reason_Emergency = 0x03,
//
// Vehicle_Timeout_Reason_Function_Negotiation = 0x01,
// Vehicle_Timeout_Reason_Param_Configur = 0x02,
// Vehicle_Timeout_Reason_Authentication = 0x03,
// Vehicle_Timeout_Reason_Reservation = 0x04,
// Vehicle_Timeout_Reason_Self_Check = 0x05,
// Vehicle_Timeout_Reason_Power_Supply_Mode = 0x06,
// Vehicle_Timeout_Reason_Precharge = 0x07,
// Vehicle_Timeout_Reason_Service_Statistics = 0x08,
// Vehicle_Timeout_Reason_Service_Idle = 0x09,

// Vehicle_Execution_Failed_Reason_Function_Negotiat = 0x01,
// Vehicle_Execution_Failed_Reason_Parameter_Mismatch = 0x02,
// Vehicle_Execution_Failed_Reason_Authentication_Execution = 0x03,
// Vehicle_Execution_Failed_Reason_Reservation_Execution = 0x04,
// Vehicle_Execution_Failed_Reason_Electronic_Lock_Abnormal = 0x05,
// Vehicle_Execution_Failed_Reason_Power_Supply_Mode = 0x06,
// Vehicle_Execution_Failed_Reason_Precharge_Vehicle_Logic = 0x07,
// Vehicle_Execution_Failed_Reason_Service_Statistics = 0x08,
// Vehicle_Execution_Failed_Reason_Service_Idle = 0x09,
// Vehicle_Execution_Failed_Reason_Phase_Acknowledg = 0x0A;





		//Не описано:
		/*
		 * Table N.1 Adaptor communication messages.
		 * Table N.2  Adaptor identity information
		 * Table N.3. Monitoring point temperature
		 */

#endif /* INC_VARIABLE_H_ */



#if PMC_POWER_GROUP_MODE != PMC_POWER_GROUP_MODE_REAL
#error "PMC_Real_CAN1 is a physical-backend project, not a simulator"
#endif
