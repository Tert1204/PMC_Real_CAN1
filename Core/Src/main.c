/* USER CODE BEGIN Header */
/**
 *
 *
 * REPITER last with dip-address    26_03_2026
 *
 *
 *
 *
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "green_power_can1.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdbool.h"
#include <stdint.h>
#include <stdio.h>
#include <variable.h>
//#include "tools.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */



typedef struct
{
    CAN_RxHeaderTypeDef Header;
    uint8_t Data[8];
} CanRxMessage_t;

typedef struct
{
    CAN_TxHeaderTypeDef Header;
    uint8_t Data[8];
} CanTxMessage_t;


/* Local control bookkeeping. Physical feedback is not synthesized here. */
typedef struct
{
    uint8_t running;
    uint8_t ready;
    uint8_t fault;
    uint8_t requestedOn;
    uint8_t controlPending;
    uint8_t controlStage;
    uint8_t moduleCount;
    uint32_t nextControlTick;
    uint32_t controlDeadline;
    uint16_t targetVoltage_dV;
    uint16_t targetCurrent_dA;
    uint16_t actualVoltage_dV;
    uint16_t actualCurrent_dA;
    uint32_t lastUpdateTick;
    uint32_t currentTargetTick;
} PowerGroupBackend_t;

static PowerGroupBackend_t g_powerGroups[4];
static uint16_t g_lastCommandId[4];
static uint16_t g_lastConfigurationId[4];
static uint8_t g_lastCommandStatus[4];
static uint8_t g_lastPowerCommand[4];
static uint16_t g_lastFaultCode[4];
/* Protocol-v2 post/group ownership bookkeeping. */
static uint8_t g_groupOwner[16];

#define PMC_CMD_STATUS_UNKNOWN    0U
#define PMC_CMD_STATUS_RECEIVED   1U
#define PMC_CMD_STATUS_ACCEPTED   2U
#define PMC_CMD_STATUS_REJECTED   3U
#define PMC_CMD_STATUS_COMPLETED  4U
#define PMC_CMD_STATUS_FAULT      5U
#define PMC_SIM_DEFAULT_VOLTAGE_DV  4000U
#define PMC_SIM_DEFAULT_CURRENT_DA  1000U



/* CAN2 DiscoveryResponse status values must match the H743 protocol. */
#define PMC_PROTOCOL_VERSION               2U
/* Individual PMC nodes occupy 0x90..0x9E. 0x9F is reserved for the
 * station-wide STOP broadcast and must never be assigned from DIP switches. */
#define PMC_ADDRESS_FIRST                  0x90U
#define PMC_ADDRESS_LAST                   0x9EU
#define PMC_STOP_BROADCAST_ADDRESS         0x9FU
#define PMC_STOP_BROADCAST_FUNCTION        0x0EU
#define PMC_STOP_BROADCAST_PRIORITY        1U
#define PMC_STOP_BROADCAST_PROTOCOL_VERSION 2U
#define PMC_STOP_BROADCAST_COMMAND         0x01U /* STOP_ALL_POWER_GROUPS */
#define PMC_STOP_BROADCAST_REASON_POST_IO_MISMATCH 0x01U
#define PMC_DISCOVERY_STATUS_UNKNOWN       0U
#define PMC_DISCOVERY_STATUS_INITIALIZING  1U
#define PMC_DISCOVERY_STATUS_READY         2U
#define PMC_DISCOVERY_STATUS_FAULT         3U

/* Real CAN1 project: discovery/readiness is based on fresh group telemetry. */

CAN_FilterTypeDef canfil; //CAN Bus Filter

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;

/* Definitions for Task_Can1 */
osThreadId_t Task_Can1Handle;
const osThreadAttr_t Task_Can1_attributes = {
  .name = "Task_Can1",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Task_Can2 */
osThreadId_t Task_Can2Handle;
const osThreadAttr_t Task_Can2_attributes = {
  .name = "Task_Can2",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */

osMessageQueueId_t can1RxQueueHandle;
volatile uint32_t can1RxQueueErrors;
volatile uint32_t can1RxHalErrors;
osMessageQueueId_t can2RxQueueHandle;
osMessageQueueId_t can2TxQueueHandle;
volatile uint32_t can2TxQueueErrors = 0U;
volatile uint32_t can2TxHalErrors = 0U;
volatile uint32_t can2TxLastHalStatus = HAL_OK;

/*
 * STOP_BROADCAST diagnostics. These counters are deliberately local to PMC:
 * the protocol defines no ACK or Station API response for this broadcast.
 * They can be inspected with the debugger during HIL. Do not interpret a
 * valid-frame counter as proof that physical PowerGroups stopped; GroupStatus
 * remains the station-side confirmation mechanism.
 */
volatile uint32_t g_stopBroadcastValidCount = 0U;
volatile uint32_t g_stopBroadcastInvalidCount = 0U;
volatile uint32_t g_stopBroadcastLastInvalidReason = 0U;
volatile uint32_t g_stopBroadcastLastInvalidExtId = 0U;
volatile uint8_t  g_stopBroadcastLastInvalidDlc = 0U;

#define PMC_STOP_DIAG_INVALID_IDE       1U
#define PMC_STOP_DIAG_INVALID_RTR       2U
#define PMC_STOP_DIAG_INVALID_SOURCE    3U
#define PMC_STOP_DIAG_INVALID_DEST      4U
#define PMC_STOP_DIAG_INVALID_FUNCTION  5U
#define PMC_STOP_DIAG_INVALID_PRIORITY  6U
#define PMC_STOP_DIAG_INVALID_DLC       7U
#define PMC_STOP_DIAG_INVALID_VERSION   8U
#define PMC_STOP_DIAG_INVALID_COMMAND   9U
#define PMC_STOP_DIAG_INVALID_REASON    10U
#define PMC_STOP_DIAG_INVALID_RESERVED  11U

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_CAN2_Init(void);
void StartTask_Can1(void *argument);
void StartTask_Can2(void *argument);

/* USER CODE BEGIN PFP */
static osStatus_t Can2_QueueTx(
    const CAN_TxHeaderTypeDef *header,
    const uint8_t data[8]);
static void Pmc_SendCommandResponse(uint16_t commandId, uint8_t status, uint16_t faultCode);
static void Pmc_HandleSetTargetConfiguration(const CanRxMessage_t *message);
static void Pmc_HandleResetGroupFault(const CanRxMessage_t *message);
static void Pmc_UpdatePowerGroups(void);
static void Pmc_ServicePowerGroupPolling(uint32_t now);
static bool Pmc_ServicePowerGroupControl(uint32_t now);

static uint8_t Pmc_HandleStopBroadcast(const CanRxMessage_t *message);
static void Pmc_StopAllLocalPowerGroups(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static osStatus_t Can2_QueueTx(
    const CAN_TxHeaderTypeDef *header,
    const uint8_t data[8])
{
    CanTxMessage_t message;

    if ((header == NULL) || (data == NULL))
    {
        return osErrorParameter;
    }

    message.Header = *header;

    for (uint8_t i = 0U; i < 8U; i++)
    {
        message.Data[i] = data[i];
    }

    return osMessageQueuePut(
        can2TxQueueHandle,
        &message,
        0U,
        0U);
}

// Обработчик прерываний CAN1
void CAN1_RX_IRQHandler(void) {
    HAL_CAN_IRQHandler(&hcan1);
}

// Обработчик прерываний CAN2
void CAN2_RX_IRQHandler(void) {
    HAL_CAN_IRQHandler(&hcan2);
}

////////////////////////////
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();


  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  MX_GPIO_Init();
  HAL_Delay(1000);
      	bool addr_Slave_0 = HAL_GPIO_ReadPin (GPIOB, GPIO_PIN_15);
      	bool addr_Slave_1 = HAL_GPIO_ReadPin (GPIOB, GPIO_PIN_14);
      	bool addr_Slave_2 = HAL_GPIO_ReadPin (GPIOB, GPIO_PIN_13);
      	bool addr_Slave_3 = HAL_GPIO_ReadPin (GPIOB, GPIO_PIN_12);
      	bool addr_Slave_4 = HAL_GPIO_ReadPin (GPIOB, GPIO_PIN_11);
      	bool addr_Slave_5 = HAL_GPIO_ReadPin (GPIOB, GPIO_PIN_10);
      	bool addr_Slave_6 = HAL_GPIO_ReadPin (GPIOD, GPIO_PIN_11);
      	bool addr_Slave_7 = HAL_GPIO_ReadPin (GPIOD, GPIO_PIN_10);

      	uint8_t PMC_addr_temp = 0;
      	PMC_addr_temp |= (!addr_Slave_0)  << 0;
      	PMC_addr_temp |= (!addr_Slave_1)  << 1;
      	PMC_addr_temp |= (!addr_Slave_2) << 2;
      	PMC_addr_temp |= (!addr_Slave_3) << 3;
      	PMC_addr_temp |= (!addr_Slave_4)  << 4;
      	PMC_addr_temp |= (!addr_Slave_5)  << 5;
      	PMC_addr_temp |= (!addr_Slave_6)  << 6;
      	PMC_addr_temp |= (!addr_Slave_7)  << 7;

          if ((PMC_addr_temp >= PMC_ADDRESS_FIRST) &&
              (PMC_addr_temp <= PMC_ADDRESS_LAST))
          {
              /* Only individual PMC addresses are accepted here. The value
               * 0x9F is reserved for the shared STOP-broadcast destination. */
              My_addr_Can2 = PMC_addr_temp;
          }
          else
          {
              /* Keep the node address invalid. The independent 0x9F filter
               * below remains active so a station-wide STOP can still reach
               * this controller even when the DIP address is misconfigured. */
              My_addr_Can2 = 0U;
          }

      	//uint8_t STATION_ADDRESS = 0;
      	bool num_grupps_0 = HAL_GPIO_ReadPin (GPIOE, GPIO_PIN_8);
      	bool num_grupps_1 = HAL_GPIO_ReadPin (GPIOE, GPIO_PIN_9);
      	bool num_grupps_2 = HAL_GPIO_ReadPin (GPIOE, GPIO_PIN_10);
      	bool num_grupps_3 = HAL_GPIO_ReadPin (GPIOE, GPIO_PIN_11);
      	bool num_grupps_4 = HAL_GPIO_ReadPin (GPIOC, GPIO_PIN_8);
      	bool num_grupps_5 = HAL_GPIO_ReadPin (GPIOA, GPIO_PIN_3);
      	bool num_grupps_6 = HAL_GPIO_ReadPin (GPIOD, GPIO_PIN_9);
      	bool num_grupps_7 = HAL_GPIO_ReadPin (GPIOD, GPIO_PIN_8);

      	NUMBER_GRUPPS_temp |= (!num_grupps_0)  << 0;
      	NUMBER_GRUPPS_temp |= (!num_grupps_1)  << 1;
      	NUMBER_GRUPPS_temp |= (!num_grupps_2) << 2;
      	NUMBER_GRUPPS_temp |= (!num_grupps_3) << 3;
      	NUMBER_GRUPPS_temp |= (!num_grupps_4)  << 4;
      	NUMBER_GRUPPS_temp |= (!num_grupps_5)  << 5;
      	NUMBER_GRUPPS_temp |= (!num_grupps_6)  << 6;
      	NUMBER_GRUPPS_temp |= (!num_grupps_7)  << 7;


  	if((My_addr_Can2 >= PMC_ADDRESS_FIRST)&&(My_addr_Can2 <= PMC_ADDRESS_LAST)&&(Time_After_Reset > 0))
  		HAL_GPIO_WritePin(TLed_GPIO_Port, TLed_Pin, GPIO_PIN_SET);


  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_CAN1_Init();
  MX_CAN2_Init();
  /* USER CODE BEGIN 2 */
  HAL_CAN_Start(&hcan1); //Initialize CAN Bus
  //HAL_CAN_Start(&hcan2); //Initialize CAN Bus

//  HAL_CAN_Start(&hcan1); //Initialize CAN Bus
//  HAL_CAN_Start(&hcan2); //Initialize CAN Bus
   /* TIM2 Channel 1 is set to rising edge, so it will store the data in 'riseData' */
 // HAL_TIM_IC_Start_DMA(&htim2, TIM_CHANNEL_1, riseData, numval);


   // TIM2 Channel 2 is set to falling edge, so it will store the data in 'fallData'
 // HAL_TIM_IC_Start_DMA(&htim2, TIM_CHANNEL_2, fallData, numval);



   //Inside the main Function, we will Activate the Notification for the Received message.

     // Activate the notification

//  HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
  /* CAN1 RX notification is enabled only after its RTOS queue exists. */

  TxHeader1.DLC = 8;  // data length
     //TxHeader.IDE = CAN_ID_STD;
  TxHeader1.IDE = CAN_ID_EXT;
  TxHeader1.RTR = CAN_RTR_DATA;
     //TxHeader.StdId = 0x0201;  // ID
  TxHeader1.ExtId = 0U; /* CAN1 IDs are populated by the real protocol encoder. */
  TxHeader1.TransmitGlobalTime = DISABLE;  //????????
  TxHeader1.DLC = 8;

  TxHeader2.IDE = CAN_ID_EXT;
  TxHeader2.RTR = CAN_RTR_DATA;
  TxHeader2.TransmitGlobalTime = DISABLE;

 /*
     NegotMajorVersion = NegotiatVers & 0xff;
     NegotMinorVersion = (NegotiatVers>>8) & 0xff;
     NegotSubMinorVersion = (NegotiatVers>>16) & 0xff;
 */
     /*
 	0x0: Тип зар�?дного у�?трой�?тва по CAN не определен (не и�?пользует�?�?)
 	0x1: Зар�?дное у�?трой�?тво поддерживает CAN V2.0
 	*/


   //  HAL_TIM_IC_Start_DMA(&htim2, TIM_CHANNEL_1, captureBuffer, CAPTURE_BUFFER_SIZE);
    // HAL_TIM_Base_Start_IT(&htim3);

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */

  GpCan1_Init();
  for (uint8_t i = 0U; i < 4U; ++i) {
      g_powerGroups[i].fault = 1U;
      g_powerGroups[i].ready = 0U;
  }
  can1RxQueueHandle = osMessageQueueNew(32U, sizeof(CanRxMessage_t), NULL);
  if (can1RxQueueHandle == NULL) Error_Handler();
  if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
      Error_Handler();

  /* CAN2 RX queue: 8 received frames */
  can2RxQueueHandle = osMessageQueueNew(
      8,
      sizeof(CanRxMessage_t),
      NULL
  );

  if (can2RxQueueHandle == NULL)
  {
      Error_Handler();
  }

  /* CAN2 TX queue: 8 outgoing frames */
  can2TxQueueHandle = osMessageQueueNew(
      8,
      sizeof(CanTxMessage_t),
      NULL
  );

  if (can2TxQueueHandle == NULL)
  {
      Error_Handler();
  }
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of Task_Can1 */
  Task_Can1Handle = osThreadNew(StartTask_Can1, NULL, &Task_Can1_attributes);

  /* creation of Task_Can2 */
  Task_Can2Handle = osThreadNew(StartTask_Can2, NULL, &Task_Can2_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */

  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  /*
  Param_GBT_common.CAN20 = 0;
  Param_GBT_common.CANFD = 1;
  Param_GBT_common.CANXL = 2;
  Param_GBT_common.Status_Not_Ok = 0;
  Param_GBT_common.Status_Ok = 0xAA;

  Param_GBT_common.PGI_Charger_Phase_Inform = 0x01;
  Param_GBT_common.PGI_Vehicl_Phase_Acknowledg = 0x02;
  Param_GBT_common.PGI_Charger_Suspension_Message = 0x03;
  Param_GBT_common.PGI_Vehicl_Suspension_Message = 0x04;
  Param_GBT_common.PGI_Charger_DC_Contact_Status_Message = 0x05;
  Param_GBT_common.PGI_Vehicl_Disconnect_Device_Status_Message = 0x06;
  Param_GBT_common.PGI_Vehicl_Electronic_Lock_Status_Message = 0x07;








  Param_GBT_negotiat.PGI_Charger_Support_Fun_1 = 0x11;
  Param_GBT_negotiat.PGI_Vehicl_Fun_Negot_Result_1 = 0x12;
  Param_GBT_negotiat.PGI_Charger_Charging_Param_1 = 0x21;
  Param_GBT_negotiat.PGI_Vehicl_ChargingParam_1 = 0x22;
  Param_GBT_negotiat.PGI_Charger_Authentic_Param_1 = 0x31;
  Param_GBT_negotiat.PGI_Vehicl_Authentic_Waiting_1 = 0x32;
  Param_GBT_negotiat.PGI_Authentic_Result_1 = 0x33;
  Param_GBT_negotiat.PGI_Authentic_Request_2 = 0x34;
  Param_GBT_negotiat.PGI_Vehicl_Authentic_Param_2 = 0x35;
  Param_GBT_negotiat.PGI_Authentic_Result_2 = 0x36;

  //Reservation
  Param_GBT_negotiat.PGI_Charger_Schedul_Charging_Inform_1 = 0x41;
  Param_GBT_negotiat.PGI_Charger_Schedul_Charging_Acknowledg_1 = 0x42;
  Param_GBT_negotiat.PGI_Vehicl_Schedul_Charging_Inform_1 = 0x43;
  Param_GBT_negotiat.PGI_Vehicl_Schedul_Charging_Negotiat_1 = 0x44;
  																	  //Reservation

  //System self-check
  Param_GBT_negotiat.PGI_Charger_Self_Check_Status_1 = 0x51;
  Param_GBT_negotiat.PGI_Charger_Self_Check_Result_1 = 0x52;
  																	  //System self-check

  //Power supply mode
  Param_GBT_negotiat.PGI_Charger_Power_Supply_Status_1 = 0x61;
  Param_GBT_negotiat.PGI_Vehicl_Power_Supply_Status_1 = 0x62;
  Param_GBT_negotiat.PGI_Vehicle_Power_Supply_Demand_1 = 0x63;
  Param_GBT_negotiat.PGI_Charger_Dynamic_Output_Capabil_Status_1 = 0x64;
  Param_GBT_negotiat.PGI_Vehicl_Power_Supply_Completed_1 = 0x65;
  																	   //Power supply mode

  //Service statistics
  Param_GBT_charging.PGI_Charger_Statistic_Inform_Message_1 = 0x81;
  Param_GBT_charging.PGI_Vehicl_Statistic_Inform_Message_1 = 0x82;


  //Reservation
  Param_GBT_charging.PGI_Charger_Schedul_Charging_Inform_1 = 0x41;
  Param_GBT_charging.PGI_Charger_Schedul_Charging_Acknowledg_1 = 0x42;
  Param_GBT_charging.PGI_Vehicl_Schedul_Charging_Inform_1 = 0x43;
  Param_GBT_charging.PGI_Vehicl_Schedul_Charging_Negotiat_1 = 0x44;
  																	  //Reservation

  //System self-check
  Param_GBT_charging.PGI_Charger_Self_Check_Status_1 = 0x51;
  Param_GBT_charging.PGI_Charger_Self_Check_Result_1 = 0x52;
  																	  //System self-check

  //Power supply mode
  Param_GBT_charging.PGI_Charger_Power_Supply_Status_1 = 0x61;
  Param_GBT_charging.PGI_Vehicl_Power_Supply_Status_1 = 0x62;
  Param_GBT_charging.PGI_Vehicle_Power_Supply_Demand_1 = 0x63;
  Param_GBT_charging.PGI_Charger_Dynamic_Output_Capabil_Status_1 = 0x64;
  Param_GBT_charging.PGI_Vehicl_Power_Supply_Completed_1 = 0x65;
  																	   //Power supply mode

  //Precharge and energy transfer
  Param_GBT_charging.PGI_Charger_Ready_Status_1 = 0x71;
  Param_GBT_charging.PGI_Vehicl_Ready_Status_1 = 0x72;
  Param_GBT_charging.PGI_Vehicl_Charging_Demand_1 = 0x73;
  Param_GBT_charging.PGI_Vehicl_Charging_Basic_Inform_1 = 0x74;
  Param_GBT_charging.PGI_Vehicl_Rechargeabl_Batt_Basic_Inform_1 = 0x75;
  Param_GBT_charging.PGI_Charger_Dynamic_Output_Capabil_1 = 0x76;
  Param_GBT_charging.PGI_Charger_Pause_Charging_1 = 0x77;
  Param_GBT_charging.PGI_Vehicl_Pause_Charging_1 = 0x78;
  Param_GBT_charging.PGI_Charger_and_Discharger_Ready_Status_2 = 0x91;
  Param_GBT_charging.PGI_Vehicl_Ready_Status_2 = 0x92;
  Param_GBT_charging.PGI_Vehicl_Discharge_Request_2 = 0x93;
  Param_GBT_charging.PGI_Vehicl_Discharge_Status_2 = 0x94;
  Param_GBT_charging.PGI_Vehicl_Discharge_Basic_Inform_2 = 0x95;
  Param_GBT_charging.PGI_Charger_and_Discharger_Dynamic_Discharge_Capabil_2 = 0x96;
  Param_GBT_charging.PGI_Charger_Discharge_Status_2 = 0x97;
  																         //Precharge and energy transfer



  Param_Suspension_Table.Suspension_Type_Shutdown = 1;
  Param_Suspension_Table.Suspension_Type_Timeout = 2;
  Param_Suspension_Table.Suspension_Type_Execution_Failed = 3;
  Param_Suspension_Table.Suspension_Type_Other = 4;

  Param_Suspension_Table.Charger_Shutdown_Reason_Normally = 0x01;
  Param_Suspension_Table.Charger_Shutdown_Reason_Fault = 0x02;//  (except communication timeout)
  Param_Suspension_Table.Charger_Shutdown_Reason_Emergency = 0x03;
  Param_Suspension_Table.Charger_Shutdown_Reason_Charger_Active_Protection = 0x04;
  //Param_Suspension_Table.Charger_Shutdown_Reason_Version_Mismutch = 0x05;

  Param_Suspension_Table.Charger_Timeout_Reason_Function_Negotiation = 0x01;
  Param_Suspension_Table.Charger_Timeout_Reason_Param_Configur = 0x02;
  Param_Suspension_Table.Charger_Timeout_Reason_Authentication = 0x03;
  Param_Suspension_Table.Charger_Timeout_Reason_Reservation = 0x04;
  Param_Suspension_Table.Charger_Timeout_Reason_Self_Check = 0x05;
  Param_Suspension_Table.Charger_Timeout_Reason_Power_Supply_Mode = 0x06;
  Param_Suspension_Table.Charger_Timeout_Reason_Precharge = 0x07;
  Param_Suspension_Table.Charger_Timeout_Reason_Service_Statistics = 0x08;
  Param_Suspension_Table.Charger_Timeout_Reason_Service_Idle = 0x09;

  Param_Suspension_Table.Charger_Execution_Failed_Reason_Function_Negotiat = 0x01;
  Param_Suspension_Table.Charger_Execution_Failed_Reason_Parameter_Mismatch = 0x02;
  Param_Suspension_Table.Charger_Execution_Failed_Reason_Authentication_Execution = 0x03;
  Param_Suspension_Table.Charger_Execution_Failed_Reason_Reservation_Execution = 0x04;
  Param_Suspension_Table.Charger_Execution_Failed_Reason_Electronic_Lock_Abnormal = 0x05;
  Param_Suspension_Table.Charger_Execution_Failed_Reason_Power_Supply_Mode = 0x06;
  Param_Suspension_Table.Charger_Execution_Failed_Reason_Precharge_Vehicle_Logic = 0x07;
  Param_Suspension_Table.Charger_Execution_Failed_Reason_Service_Statistics = 0x08;
  Param_Suspension_Table.Charger_Execution_Failed_Reason_Service_Idle = 0x09;
  Param_Suspension_Table.Charger_Execution_Failed_Reason_Phase_Acknowledg = 0x0A;
//////////////////////////////////////////////////////////////////////////////////

  Param_Suspension_Table.Vehicle_Shutdown_Reason_Normally = 0x01;
  Param_Suspension_Table.Vehicle_Shutdown_Reason_Fault = 0x02;//  (except communication timeout)
  Param_Suspension_Table.Vehicle_Shutdown_Reason_Emergency = 0x03;

  Param_Suspension_Table.Vehicle_Timeout_Reason_Function_Negotiation = 0x01;
  Param_Suspension_Table.Vehicle_Timeout_Reason_Param_Configur = 0x02;
  Param_Suspension_Table.Vehicle_Timeout_Reason_Authentication = 0x03;
  Param_Suspension_Table.Vehicle_Timeout_Reason_Reservation = 0x04;
  Param_Suspension_Table.Vehicle_Timeout_Reason_Self_Check = 0x05;
  Param_Suspension_Table.Vehicle_Timeout_Reason_Power_Supply_Mode = 0x06;
  Param_Suspension_Table.Vehicle_Timeout_Reason_Precharge = 0x07;
  Param_Suspension_Table.Vehicle_Timeout_Reason_Service_Statistics = 0x08;
  Param_Suspension_Table.Vehicle_Timeout_Reason_Service_Idle = 0x09;

  Param_Suspension_Table.Vehicle_Execution_Failed_Reason_Function_Negotiat = 0x01;
  Param_Suspension_Table.Vehicle_Execution_Failed_Reason_Parameter_Mismatch = 0x02;
  Param_Suspension_Table.Vehicle_Execution_Failed_Reason_Authentication_Execution = 0x03;
  Param_Suspension_Table.Vehicle_Execution_Failed_Reason_Reservation_Execution = 0x04;
  Param_Suspension_Table.Vehicle_Execution_Failed_Reason_Electronic_Lock_Abnormal = 0x05;
  Param_Suspension_Table.Vehicle_Execution_Failed_Reason_Power_Supply_Mode = 0x06;
  Param_Suspension_Table.Vehicle_Execution_Failed_Reason_Precharge_Vehicle_Logic = 0x07;
  Param_Suspension_Table.Vehicle_Execution_Failed_Reason_Service_Statistics = 0x08;
  Param_Suspension_Table.Vehicle_Execution_Failed_Reason_Service_Idle = 0x09;
  Param_Suspension_Table.Vehicle_Execution_Failed_Reason_Phase_Acknowledg = 0x0A;

*/
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 160;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */
//	HAL_NVIC_SetPriority(CAN1_RX1_IRQn, 0, 0);
//	HAL_NVIC_EnableIRQ(CAN1_RX1_IRQn);
//
//
//
  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */
//
  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  //if(HMI_Addr == 0x56)
  //hcan1.Init.Prescaler = 10;
//  else
  hcan1.Init.Prescaler = 40;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_3TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_4TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  CAN_FilterTypeDef  sFilterConfig1;

    sFilterConfig1.FilterBank = 0;
    sFilterConfig1.FilterMode = CAN_FILTERMODE_IDMASK;
    sFilterConfig1.FilterScale = CAN_FILTERSCALE_32BIT;
    sFilterConfig1.FilterIdHigh = 0x1000U;
    sFilterConfig1.FilterIdLow = 0;

    sFilterConfig1.FilterIdLow = CAN_ID_EXT;
    sFilterConfig1.FilterMaskIdHigh = 0x7000U;

    sFilterConfig1.FilterMaskIdLow = CAN_ID_EXT | CAN_RTR_REMOTE;
    sFilterConfig1.FilterFIFOAssignment = CAN_RX_FIFO0;
    sFilterConfig1.FilterActivation = ENABLE;
    sFilterConfig1.SlaveStartFilterBank = 14;
//  /* Configure the CAN Filter */
//  CAN_FilterTypeDef  sFilterConfig1;
//
//    sFilterConfig1.FilterBank = 0;
//    sFilterConfig1.FilterMode = CAN_FILTERMODE_IDMASK;
//    sFilterConfig1.FilterScale = CAN_FILTERSCALE_32BIT;
//    sFilterConfig1.FilterIdHigh = 0;
//    sFilterConfig1.FilterIdLow = 0;
//    sFilterConfig1.FilterIdLow = (My_addr  << 3);
//    sFilterConfig1.FilterMaskIdHigh = 0x0000;
//    sFilterConfig1.FilterMaskIdLow = 0x00f0 <<3;
//    sFilterConfig1.FilterFIFOAssignment = CAN_RX_FIFO0;
//    sFilterConfig1.FilterActivation = ENABLE;
//    sFilterConfig1.SlaveStartFilterBank = 14;
//    /*
//  sFilterConfig2.FilterIdHigh = 0;
//  sFilterConfig2.FilterIdLow = ((My_addr << 8) | Sender_addr) << 3;
//  sFilterConfig2.FilterMaskIdHigh = 0;
//  sFilterConfig2.FilterMaskIdLow = 0xff00 <<3;// 0xffff<<3;
//     */

    if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig1) != HAL_OK)
    {
      /* Filter configuration Error */
      Error_Handler();
    }

    // Включение NVIC дл�? CAN1 RX0
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief CAN2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN2_Init(void)
{

  /* USER CODE BEGIN CAN2_Init 0 */
//	HAL_NVIC_SetPriority(CAN2_RX1_IRQn, 0, 0);
//	HAL_NVIC_EnableIRQ(CAN2_RX1_IRQn);
  /* USER CODE END CAN2_Init 0 */

  /* USER CODE BEGIN CAN2_Init 1 */

  /* USER CODE END CAN2_Init 1 */
  hcan2.Instance = CAN2;
//  if(HMI_Addr == 0x56)
	  hcan2.Init.Prescaler = 10;
//  else
//	  hcan2.Init.Prescaler = 40;
  hcan2.Init.Mode = CAN_MODE_NORMAL;
  hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan2.Init.TimeSeg1 = CAN_BS1_3TQ;
  hcan2.Init.TimeSeg2 = CAN_BS2_4TQ;
  hcan2.Init.TimeTriggeredMode = DISABLE;
  hcan2.Init.AutoBusOff = DISABLE;
  hcan2.Init.AutoWakeUp = DISABLE;
  hcan2.Init.AutoRetransmission = DISABLE;
  hcan2.Init.ReceiveFifoLocked = DISABLE;
  hcan2.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN2_Init 2 */
  /*
   * CAN1 and CAN2 share the bxCAN filter bank array. CAN1 owns banks 0..13;
   * SlaveStartFilterBank=14 assigns banks 14..27 to CAN2. Bank 14 is already
   * the CAN2 individual-address filter, so bank 15 is used for the dedicated
   * STOP-broadcast destination.
   *
   * Both filters use 32-bit IDMASK mode rather than IDLIST: IDLIST compares
   * the complete 29-bit extended identifier, including Function and Priority,
   * while this PMC must receive multiple protocol functions/priorities.
   * The mask fixes Source (bits 0..7), Destination (bits 8..15), IDE and RTR;
   * Function and Priority remain don't-care bits in hardware and are checked
   * by the software dispatcher after reception.
   */
  CAN_FilterTypeDef sFilterConfig2 = {0};
  const uint32_t filterMask = 0x0000FFFFU;
  uint32_t filterId = 0U;

  sFilterConfig2.FilterMode = CAN_FILTERMODE_IDMASK;
  sFilterConfig2.FilterScale = CAN_FILTERSCALE_32BIT;
  sFilterConfig2.FilterFIFOAssignment = CAN_RX_FIFO0;
  sFilterConfig2.FilterActivation = ENABLE;
  sFilterConfig2.SlaveStartFilterBank = 14U;

  /* Filter 14: accept H743 frames addressed to this PMC's individual ID. */
  sFilterConfig2.FilterBank = 14U;
  filterId = ((uint32_t)My_addr_Can2 << 8U) |
             (uint32_t)STATION_ADDRESS;
  sFilterConfig2.FilterIdHigh = (filterId >> 13U) & 0xFFFFU;
  sFilterConfig2.FilterIdLow = ((filterId << 3U) & 0xFFF8U) | CAN_ID_EXT;
  sFilterConfig2.FilterMaskIdHigh = (filterMask >> 13U) & 0xFFFFU;
  sFilterConfig2.FilterMaskIdLow = ((filterMask << 3U) & 0xFFF8U) |
                                  CAN_ID_EXT | CAN_RTR_REMOTE;
  if (HAL_CAN_ConfigFilter(&hcan2, &sFilterConfig2) != HAL_OK)
  {
      Error_Handler();
  }

  /* Filter 15: independently accept H743 STOP-broadcast frames addressed to
   * 0x9F. This filter remains active even when the DIP address is invalid;
   * the software handler must still validate the complete STOP frame before
   * acting on it. */
  sFilterConfig2.FilterBank = 15U;
  filterId = ((uint32_t)PMC_STOP_BROADCAST_ADDRESS << 8U) |
             (uint32_t)STATION_ADDRESS;
  sFilterConfig2.FilterIdHigh = (filterId >> 13U) & 0xFFFFU;
  sFilterConfig2.FilterIdLow = ((filterId << 3U) & 0xFFF8U) | CAN_ID_EXT;
  sFilterConfig2.FilterMaskIdHigh = (filterMask >> 13U) & 0xFFFFU;
  sFilterConfig2.FilterMaskIdLow = ((filterMask << 3U) & 0xFFF8U) |
                                  CAN_ID_EXT | CAN_RTR_REMOTE;
  if (HAL_CAN_ConfigFilter(&hcan2, &sFilterConfig2) != HAL_OK)
  {
      Error_Handler();
  }

  HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_CAN_Start(&hcan2);

  // Включение NVIC дл�? CAN2 RX0
  HAL_NVIC_SetPriority(CAN2_RX0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(CAN2_RX0_IRQn);
  /* USER CODE END CAN2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, TLed_Pin|rele_Lck_Up_Pin|rele_Lck_Dwn_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(WatchRes_GPIO_Port, WatchRes_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(pwm_rele_GPIO_Port, pwm_rele_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : TLed_Pin rele_Lck_Up_Pin rele_Lck_Dwn_Pin */
  GPIO_InitStruct.Pin = TLed_Pin|rele_Lck_Up_Pin|rele_Lck_Dwn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA3 */
  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PE8 PE9 PE10 PE11 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : WatchRes_Pin */
  GPIO_InitStruct.Pin = WatchRes_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(WatchRes_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PB10 PB11 PB12 PB13
                           PB14 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_13
                          |GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PD8 PD9 PD10 PD11 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : PC8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : pwm_rele_Pin */
  GPIO_InitStruct.Pin = pwm_rele_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(pwm_rele_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/*
void Start_PWM_DMA()
{
  if (HAL_TIM_PWM_Start_DMA(&htim1, TIM_CHANNEL_1, pwmData, 2) != HAL_OK)
  {
    Error_Handler();
  }
}
void Stop_PWM_DMA() {
    if (HAL_TIM_PWM_Stop_DMA(&htim1, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
}*/

/* CAN2 response uses function 0x04, matching the request function. */
static void Pmc_SendCommandResponse(uint16_t commandId, uint8_t status, uint16_t faultCode)
{
    CanTxMessage_t response = {0};
    response.Header.IDE = CAN_ID_EXT;
    response.Header.RTR = CAN_RTR_DATA;
    response.Header.ExtId = ((uint32_t)5U << 24) |
                         ((uint32_t)0x04U << 16) |
                         ((uint32_t)STATION_ADDRESS << 8) |
                         (uint32_t)My_addr_Can2;
    response.Header.DLC = 8U;
    response.Header.TransmitGlobalTime = DISABLE;
    response.Data[0] = (uint8_t)(commandId >> 8);
    response.Data[1] = (uint8_t)commandId;
    response.Data[2] = status;
    response.Data[3] = (uint8_t)(faultCode >> 8);
    response.Data[4] = (uint8_t)faultCode;
    response.Data[5] = 0U;
    response.Data[6] = 0U;
    response.Data[7] = PMC_PROTOCOL_VERSION;
    if (Can2_QueueTx(&response.Header, response.Data) != osOK)
    {
        can2TxQueueErrors++;
    }
}

static bool Pmc_SendCan1GroupFrame(uint8_t group, uint8_t messageType,
                                   uint8_t command, uint32_t value)
{
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U ||
        !GpCan1_EncodeGroupFrame(group, messageType, command, value,
                                 &TxHeader1.ExtId, Can1_Tx_Data))
        return false;
    TxHeader1.IDE = CAN_ID_EXT;
    TxHeader1.RTR = CAN_RTR_DATA;
    TxHeader1.DLC = 8U;
    TxHeader1.TransmitGlobalTime = DISABLE;
    return HAL_CAN_AddTxMessage(&hcan1, &TxHeader1, Can1_Tx_Data,
                                &TxMailbox1) == HAL_OK;
}

/* Refresh measured group values from module replies; never synthesize feedback. */
static void Pmc_UpdatePowerGroups(void)
{
    const uint32_t now = HAL_GetTick();
    for (uint8_t i = 0U; i < GP_LOCAL_GROUP_COUNT; ++i) {
        GpGroupFeedback feedback;
        PowerGroupBackend_t *group = &g_powerGroups[i];
        if (!GpCan1_GetGroupFeedback((uint8_t)(i + 1U), now, &feedback) ||
            !feedback.statusValid || !feedback.voltageValid) {
            group->ready = 0U;
            group->fault = 1U;
            group->running = 0U;
            continue;
        }
        group->moduleCount = feedback.moduleCount;
        group->actualVoltage_dV = (uint16_t)(feedback.voltage_mV / 100U);
        {
            uint32_t current_dA = feedback.current_mA / 100U;
            group->actualCurrent_dA = (uint16_t)(current_dA > UINT16_MAX
                ? UINT16_MAX : current_dA);
        }
        group->running = feedback.allModulesOn;
        group->fault = (feedback.faultFlags != 0U) ? 1U : 0U;
        group->ready = (group->fault == 0U && feedback.modeValid) ? 1U : 0U;
    }

    for (uint8_t post = 1U; post <= 4U; ++post) {
        uint8_t assigned = 0U;
        bool complete = true;
        bool fault = false;
        for (uint8_t i = 0U; i < GP_LOCAL_GROUP_COUNT; ++i) {
            if (g_groupOwner[i] != post) continue;
            ++assigned;
            if (g_powerGroups[i].fault != 0U) fault = true;
            if (g_lastPowerCommand[post - 1U] == 1U) {
                if (g_powerGroups[i].running == 0U ||
                    g_powerGroups[i].actualVoltage_dV <
                    (uint16_t)(((uint32_t)g_powerGroups[i].targetVoltage_dV * 90U) / 100U))
                    complete = false;
            } else if (g_powerGroups[i].running != 0U) {
                complete = false;
            }
        }
        if (assigned != 0U && g_lastCommandStatus[post - 1U] == PMC_CMD_STATUS_ACCEPTED) {
            if (fault) {
                g_lastCommandStatus[post - 1U] = PMC_CMD_STATUS_FAULT;
                g_lastFaultCode[post - 1U] = 4U;
                Pmc_SendCommandResponse(g_lastCommandId[post - 1U], PMC_CMD_STATUS_FAULT, 4U);
            } else if (complete) {
                g_lastCommandStatus[post - 1U] = PMC_CMD_STATUS_COMPLETED;
                g_lastFaultCode[post - 1U] = 0U;
                Pmc_SendCommandResponse(g_lastCommandId[post - 1U], PMC_CMD_STATUS_COMPLETED, 0U);
            }
        }
    }
}

/* Group numbers are already assigned (1..4); no renumbering is performed. */
static void Pmc_ServicePowerGroupPolling(uint32_t now)
{
    static uint32_t nextFastPoll[GP_LOCAL_GROUP_COUNT];
    static uint32_t nextModePoll[GP_LOCAL_GROUP_COUNT];
    static uint32_t nextTemperaturePoll[GP_LOCAL_GROUP_COUNT];
    static uint32_t nextSetpointPoll[GP_LOCAL_GROUP_COUNT];
    static uint8_t fastCommandIndex[GP_LOCAL_GROUP_COUNT];
    static uint8_t setpointCommandIndex[GP_LOCAL_GROUP_COUNT];
    static uint8_t initialized;
    static const uint8_t fastCommands[] = {0x00U, 0x01U, 0x08U};

    if (initialized == 0U) {
        for (uint8_t i = 0U; i < GP_LOCAL_GROUP_COUNT; ++i) {
            nextFastPoll[i] = now;
            nextModePoll[i] = now;
            nextTemperaturePoll[i] = now;
            nextSetpointPoll[i] = now + 500U;
        }
        initialized = 1U;
    }

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U)
        return;

    for (uint8_t i = 0U; i < GP_LOCAL_GROUP_COUNT; ++i) {
        uint8_t command;
        if ((int32_t)(now - nextFastPoll[i]) >= 0) {
            command = fastCommands[fastCommandIndex[i]];
            if (Pmc_SendCan1GroupFrame((uint8_t)(i + 1U), 2U, command, 0U)) {
                    fastCommandIndex[i]++;
                    if (fastCommandIndex[i] >= sizeof(fastCommands)) {
                        fastCommandIndex[i] = 0U;
                        nextFastPoll[i] = now + 500U;
                    }
            }
            return;
        }
        if ((int32_t)(now - nextModePoll[i]) >= 0) {
            command = 0x60U; /* Read high-voltage mode */
            if (Pmc_SendCan1GroupFrame((uint8_t)(i + 1U), 2U, command, 0U))
                nextModePoll[i] = now + 2000U;
            return;
        }
        if ((int32_t)(now - nextSetpointPoll[i]) >= 0) {
            command = (setpointCommandIndex[i] == 0U) ? 0x02U : 0x03U;
            if (Pmc_SendCan1GroupFrame((uint8_t)(i + 1U), 2U, command, 0U)) {
                setpointCommandIndex[i] ^= 1U;
                nextSetpointPoll[i] = now + 2000U;
            }
            return;
        }
        if ((int32_t)(now - nextTemperaturePoll[i]) >= 0) {
            command = 0x1EU; /* Read temperature */
            if (Pmc_SendCan1GroupFrame((uint8_t)(i + 1U), 2U, command, 0U))
                nextTemperaturePoll[i] = now + 60000U;
            return;
        }
    }
}

/* Execute START/STOP against a whole numbered group. Readback, not TX success,
 * determines completion. CAN1 group writes use MessageType=0, Data[1]=command. */
static bool Pmc_ServicePowerGroupControl(uint32_t now)
{
    for (uint8_t i = 0U; i < GP_LOCAL_GROUP_COUNT; ++i) {
        PowerGroupBackend_t *group = &g_powerGroups[i];
        GpGroupFeedback feedback;
        uint32_t value = 0U;
        uint8_t command = 0U;

        if (group->controlPending == 0U ||
            (int32_t)(now - group->nextControlTick) < 0)
            continue;

        (void)GpCan1_GetGroupFeedback((uint8_t)(i + 1U), now, &feedback);
        if (group->requestedOn != 0U &&
            (group->fault != 0U || group->moduleCount == 0U)) {
            group->controlPending = 0U;
            group->fault = 1U;
            group->ready = 0U;
            if (g_groupOwner[i] != 0U) {
                uint8_t post = (uint8_t)(g_groupOwner[i] - 1U);
                if (g_lastCommandStatus[post] == PMC_CMD_STATUS_ACCEPTED) {
                    g_lastCommandStatus[post] = PMC_CMD_STATUS_FAULT;
                    g_lastFaultCode[post] = 4U;
                    Pmc_SendCommandResponse(g_lastCommandId[post], PMC_CMD_STATUS_FAULT, 4U);
                }
            }
            continue;
        }

        if (group->requestedOn == 0U) {
            if (group->controlStage == 0U) {
                command = 0x04U;
                value = 1U;
                if (!Pmc_SendCan1GroupFrame((uint8_t)(i + 1U), 0U, command, value))
                    return false;
                group->controlStage = 1U;
                group->controlDeadline = now + 8000U;
                group->nextControlTick = now + 100U;
                return true;
            }
            if (feedback.allModulesOff != 0U) {
                group->controlPending = 0U;
                group->running = 0U;
                group->ready = 1U;
                continue;
            }
            if ((int32_t)(now - group->controlDeadline) >= 0) {
                group->controlPending = 0U;
                group->fault = 1U;
                if (g_groupOwner[i] != 0U) {
                    uint8_t post = (uint8_t)(g_groupOwner[i] - 1U);
                    if (g_lastCommandStatus[post] == PMC_CMD_STATUS_ACCEPTED) {
                        g_lastCommandStatus[post] = PMC_CMD_STATUS_FAULT;
                        g_lastFaultCode[post] = 8U;
                        Pmc_SendCommandResponse(g_lastCommandId[post], PMC_CMD_STATUS_FAULT, 8U);
                    }
                }
            } else {
                group->nextControlTick = now + 100U;
            }
            continue;
        }

        switch (group->controlStage) {
        case 0U: /* Ensure group is off before changing its voltage mode. */
            command = 0x04U; value = 1U; break;
        case 1U: /* Wait for real off feedback. */
            if (feedback.allModulesOff != 0U) {
                group->controlStage = 2U;
                group->controlDeadline = now + 8000U;
                group->nextControlTick = now;
            } else if ((int32_t)(now - group->controlDeadline) >= 0) {
                group->controlPending = 0U;
                group->fault = 1U;
                group->ready = 0U;
                if (g_groupOwner[i] != 0U) {
                    uint8_t post = (uint8_t)(g_groupOwner[i] - 1U);
                    if (g_lastCommandStatus[post] == PMC_CMD_STATUS_ACCEPTED) {
                        g_lastCommandStatus[post] = PMC_CMD_STATUS_FAULT;
                        g_lastFaultCode[post] = 8U;
                        Pmc_SendCommandResponse(g_lastCommandId[post], PMC_CMD_STATUS_FAULT, 8U);
                    }
                }
            } else {
                group->nextControlTick = now + 100U;
            }
            continue;
        case 2U: /* Select 1000 V (1) or 500 V (2), only while off. */
            command = 0x5FU;
            value = group->targetVoltage_dV > 5000U ? 1U : 2U;
            break;
        case 3U: /* Wait for every module to report the requested voltage mode. */
            if (feedback.modeValid && feedback.highVoltageMode ==
                (group->targetVoltage_dV > 5000U ? 1U : 2U)) {
                group->controlStage = 4U;
                group->controlDeadline = now + 30000U;
                group->nextControlTick = now;
            } else if ((int32_t)(now - group->controlDeadline) >= 0) {
                group->controlPending = 0U;
                group->fault = 1U;
            } else {
                group->nextControlTick = now + 100U;
            }
            continue;
        case 4U: { /* Current is divided among groups, then modules in this group. */
            uint32_t perModule_dA = group->targetCurrent_dA / group->moduleCount;
            if (perModule_dA == 0U) {
                group->controlPending = 0U;
                group->fault = 1U;
                continue;
            }
            command = 0x03U;
            value = perModule_dA * 100U; /* mA */
            break;
        }
        case 5U: /* Wait for readback of the per-module current limit. */ {
            uint32_t expected_dA = group->targetCurrent_dA / group->moduleCount;
            if (feedback.currentLimitValid &&
                feedback.currentLimit_mA == expected_dA * 100U) {
                group->controlStage = 6U;
                group->controlDeadline = now + 30000U;
                group->nextControlTick = now;
            } else if ((int32_t)(now - group->controlDeadline) >= 0) {
                group->controlPending = 0U;
                group->fault = 1U;
            } else {
                group->nextControlTick = now + 100U;
            }
            continue;
        }
        case 6U:
            command = 0x02U;
            value = (uint32_t)group->targetVoltage_dV * 100U; /* mV */
            break;
        case 7U: /* Wait for readback of the group voltage reference. */
            if (feedback.voltageReferenceValid && feedback.voltageReference_mV ==
                (uint32_t)group->targetVoltage_dV * 100U) {
                group->controlStage = 8U;
                group->controlDeadline = now + 30000U;
                group->nextControlTick = now;
            } else if ((int32_t)(now - group->controlDeadline) >= 0) {
                group->controlPending = 0U;
                group->fault = 1U;
            } else {
                group->nextControlTick = now + 100U;
            }
            continue;
        case 8U:
            command = 0x04U; value = 0U; break;
        case 9U:
            if (feedback.allModulesOn != 0U && feedback.voltageValid != 0U &&
                feedback.voltage_mV >= ((uint32_t)group->targetVoltage_dV * 90U)) {
                group->controlPending = 0U;
                group->running = 1U;
                group->ready = 1U;
                continue;
            }
            if ((int32_t)(now - group->controlDeadline) >= 0) {
                group->controlPending = 0U;
                group->fault = 1U;
                group->ready = 0U;
                if (g_groupOwner[i] != 0U) {
                    uint8_t post = (uint8_t)(g_groupOwner[i] - 1U);
                    if (g_lastCommandStatus[post] == PMC_CMD_STATUS_ACCEPTED) {
                        g_lastCommandStatus[post] = PMC_CMD_STATUS_FAULT;
                        g_lastFaultCode[post] = 8U;
                        Pmc_SendCommandResponse(g_lastCommandId[post], PMC_CMD_STATUS_FAULT, 8U);
                    }
                }
            } else {
                group->nextControlTick = now + 100U;
            }
            continue;
        default:
            group->controlPending = 0U;
            group->fault = 1U;
            continue;
        }

        if (!Pmc_SendCan1GroupFrame((uint8_t)(i + 1U), 0U, command, value))
            return false;
        ++group->controlStage;
        group->controlDeadline = now + 30000U;
        group->nextControlTick = now + 150U;
        return true;
    }
    return false;
}


/* SetTargetConfiguration: post, local-group mask, target current/voltage, sequence. */
static void Pmc_HandleSetTargetConfiguration(const CanRxMessage_t *message)
{
    CanTxMessage_t response = {0};
    uint8_t postId = message->Data[0];
    uint16_t groupMask = ((uint16_t)message->Data[1] << 8U) | message->Data[2];
    uint16_t targetCurrent_dA = ((uint16_t)message->Data[3] << 8U) | message->Data[4];
    uint16_t targetVoltage_dV = ((uint16_t)message->Data[5] << 8U) | message->Data[6];
    uint8_t sequence = (uint8_t)(message->Data[7] >> 4U);
    uint8_t status = 1U; /* Accepted */
    uint8_t selectedCount = 0U;

    if (message->Header.DLC != 8U || (message->Data[7] & 0x0FU) != 0U ||
        postId == 0U || postId > 4U || groupMask == 0U ||
        (groupMask & (uint16_t)~0x000FU) != 0U ||
        targetCurrent_dA == 0U || targetVoltage_dV == 0U)
        status = 4U; /* InvalidParameters */

    for (uint8_t i = 0U; status == 1U && i < GP_LOCAL_GROUP_COUNT; ++i) {
        if ((groupMask & (1U << i)) != 0U) {
            ++selectedCount;
            if (g_groupOwner[i] != 0U && g_groupOwner[i] != postId)
                status = 5U; /* GroupAssignmentConflict */
            else if (g_powerGroups[i].fault != 0U)
                status = 7U; /* GroupFault */
        }
    }
    if (status == 1U && targetCurrent_dA < selectedCount)
        status = 4U; /* Non-zero current share required for each selected group. */

    if (status == 1U) {
        /* Replace this post's previous mapping atomically, preserving others. */
        for (uint8_t i = 0U; i < GP_LOCAL_GROUP_COUNT; ++i) {
            if (g_groupOwner[i] == postId) {
                g_groupOwner[i] = 0U;
                g_powerGroups[i].targetCurrent_dA = 0U;
                g_powerGroups[i].targetVoltage_dV = 0U;
            }
        }
        uint16_t currentShare = (uint16_t)(targetCurrent_dA / selectedCount);
        uint16_t remainder = (uint16_t)(targetCurrent_dA % selectedCount);
        for (uint8_t i = 0U; i < GP_LOCAL_GROUP_COUNT; ++i) {
            if ((groupMask & (1U << i)) == 0U) continue;
            g_groupOwner[i] = postId;
            g_powerGroups[i].targetCurrent_dA = currentShare;
            if (remainder != 0U) {
                ++g_powerGroups[i].targetCurrent_dA;
                --remainder;
            }
            g_powerGroups[i].targetVoltage_dV = targetVoltage_dV;
        }
    }

    response.Header.IDE = CAN_ID_EXT;
    response.Header.RTR = CAN_RTR_DATA;
    response.Header.ExtId = ((uint32_t)5U << 24) | ((uint32_t)0x01U << 16) |
        ((uint32_t)STATION_ADDRESS << 8) | (uint32_t)My_addr_Can2;
    response.Header.DLC = 8U;
    response.Data[0] = postId;
    response.Data[1] = (uint8_t)(targetCurrent_dA >> 8U);
    response.Data[2] = (uint8_t)targetCurrent_dA;
    response.Data[3] = 0U; /* Actual current is supplied by GroupStatus. */
    response.Data[4] = 0U;
    response.Data[5] = 0U; /* Actual voltage is supplied by GroupStatus. */
    response.Data[6] = 0U;
    response.Data[7] = (uint8_t)((sequence << 4U) | status);
    if (Can2_QueueTx(&response.Header, response.Data) != osOK) ++can2TxQueueErrors;
}

/* ResetGroupFault: software reset only; an active backend fault remains set. */
static void Pmc_HandleResetGroupFault(const CanRxMessage_t *message)
{
    uint8_t groupId = message->Data[0];
    uint8_t sequence = (uint8_t)(message->Data[1] >> 4);
    uint8_t result = 0U; /* ResetAccepted */
    CanTxMessage_t response = {0};
    if (message->Header.DLC != 4U || (message->Data[1] & 0x0FU) != 0U ||
        message->Data[2] != 0U || message->Data[3] != 0U)
        result = 5U; /* InternalError / malformed request */
    else if (groupId == 0U || groupId > 4U)
        result = 2U; /* GroupNotFound in this four-group controller */
    else if (g_powerGroups[groupId - 1U].fault != 0U)
        result = 3U; /* FaultStillActive: never mask the cause */

    response.Header.IDE = CAN_ID_EXT;
    response.Header.RTR = CAN_RTR_DATA;
    response.Header.ExtId = ((uint32_t)1U << 24) | ((uint32_t)0x05U << 16) |
                            ((uint32_t)STATION_ADDRESS << 8) | (uint32_t)My_addr_Can2;
    response.Header.DLC = 4U;
    response.Header.TransmitGlobalTime = DISABLE;
    response.Data[0] = groupId;
    response.Data[1] = (uint8_t)((sequence << 4) | (result & 0x0FU));
    if (Can2_QueueTx(&response.Header, response.Data) != osOK) can2TxQueueErrors++;
}

/*
 * Apply the station-wide STOP to every locally configured PowerGroup.
 * This path deliberately does not consult g_groupOwner[]: an emergency stop
 * is PMC-wide and must include groups that are currently unassigned to posts.
 *
 * This is sent to every locally numbered group, including unassigned groups.
 */
static void Pmc_StopAllLocalPowerGroups(void)
{
    for (uint8_t i = 0U; i < GP_LOCAL_GROUP_COUNT; ++i) {
        g_powerGroups[i].requestedOn = 0U;
        g_powerGroups[i].controlStage = 0U;
        g_powerGroups[i].controlPending = 1U;
        g_powerGroups[i].nextControlTick = HAL_GetTick();
        g_powerGroups[i].controlDeadline = HAL_GetTick() + 8000U;
    }
}

/*
 * Validate and execute Function 0x0E STOP_BROADCAST.
 * No CAN response is generated by design. H743 repeats the same event five
 * times; each valid repeat simply reapplies the same safe state (idempotent).
 */
static uint8_t Pmc_HandleStopBroadcast(const CanRxMessage_t *message)
{
    uint32_t extId;
    uint8_t source;
    uint8_t destination;
    uint8_t function;
    uint8_t priority;
    uint32_t invalidReason = 0U;

    if (message == NULL)
    {
        return 0U;
    }

    extId = message->Header.ExtId;
    source = (uint8_t)(extId & 0xFFU);
    destination = (uint8_t)((extId >> 8U) & 0xFFU);
    function = (uint8_t)((extId >> 16U) & 0xFFU);
    priority = (uint8_t)((extId >> 24U) & 0x1FU);

    /*
     * Validate the complete wire contract before touching any PowerGroup.
     * Keep the first failing field as a compact diagnostic reason. The
     * hardware filters already limit reception to the station source and
     * either this PMC's individual address or 0x9F; therefore these software
     * counters describe candidate frames delivered by those filters, not all
     * arbitrary traffic present on the physical bus.
     */
    if (message->Header.IDE != CAN_ID_EXT)
        invalidReason = PMC_STOP_DIAG_INVALID_IDE;
    else if (message->Header.RTR != CAN_RTR_DATA)
        invalidReason = PMC_STOP_DIAG_INVALID_RTR;
    else if (source != STATION_ADDRESS)
        invalidReason = PMC_STOP_DIAG_INVALID_SOURCE;
    else if (destination != PMC_STOP_BROADCAST_ADDRESS)
        invalidReason = PMC_STOP_DIAG_INVALID_DEST;
    else if (function != PMC_STOP_BROADCAST_FUNCTION)
        invalidReason = PMC_STOP_DIAG_INVALID_FUNCTION;
    else if (priority != PMC_STOP_BROADCAST_PRIORITY)
        invalidReason = PMC_STOP_DIAG_INVALID_PRIORITY;
    else if (message->Header.DLC != 8U)
        invalidReason = PMC_STOP_DIAG_INVALID_DLC;
    else if (message->Data[0] != PMC_STOP_BROADCAST_PROTOCOL_VERSION)
        invalidReason = PMC_STOP_DIAG_INVALID_VERSION;
    else if (message->Data[1] != PMC_STOP_BROADCAST_COMMAND)
        invalidReason = PMC_STOP_DIAG_INVALID_COMMAND;
    else if (message->Data[2] != PMC_STOP_BROADCAST_REASON_POST_IO_MISMATCH)
        invalidReason = PMC_STOP_DIAG_INVALID_REASON;
    else if ((message->Data[4] != 0U) || (message->Data[5] != 0U) ||
             (message->Data[6] != 0U) || (message->Data[7] != 0U))
        invalidReason = PMC_STOP_DIAG_INVALID_RESERVED;

    if (invalidReason != 0U)
    {
        /* No response is sent: invalid broadcasts are exposed through these
         * local diagnostics, while the no-ACK wire contract is preserved. */
        ++g_stopBroadcastInvalidCount;
        g_stopBroadcastLastInvalidReason = invalidReason;
        g_stopBroadcastLastInvalidExtId = extId;
        g_stopBroadcastLastInvalidDlc = message->Header.DLC;
        return 0U;
    }

    Pmc_StopAllLocalPowerGroups();
    ++g_stopBroadcastValidCount;
    return 1U;
}

static void ProcessPowerGroupCommand(
    uint16_t commandId,
    uint16_t configurationId,
    uint8_t postId,
    uint8_t command)
{
    uint8_t idx;
    uint8_t ownedCount = 0U;
    uint8_t rejectionCode = 0U;

    if ((postId < 1U) || (postId > 4U))
    {
        Pmc_SendCommandResponse(commandId, PMC_CMD_STATUS_REJECTED, 1U);
        return;
    }

    idx = (uint8_t)(postId - 1U);

    /*
     * STOP is a safety-state request: do not block it because of command ID,
     * configuration ID, missing targets, group faults, or an empty assignment.
     * Unknown commands are rejected; START is validated before changing state.
     */
    if (command == 1U) /* START */
    {
        for (uint8_t i = 0U; i < 4U; ++i)
        {
            PowerGroupBackend_t *g = &g_powerGroups[i];
            if (g_groupOwner[i] != postId)
                continue;

            ++ownedCount;
            /* START-only validation. STOP permits zero U_Charging_Max/current. */
            if (g->fault != 0U)
                rejectionCode = 4U; /* Power group fault */
            else if (g->ready == 0U || g->moduleCount == 0U)
                rejectionCode = 4U; /* No complete live group feedback */
            else if (g->targetVoltage_dV == 0U && rejectionCode == 0U)
                rejectionCode = 5U; /* U_Charging_Max not set */
            else if (g->targetCurrent_dA == 0U && rejectionCode == 0U)
                rejectionCode = 6U; /* Target current not set */
        }

        if (ownedCount == 0U)
        {
            g_lastCommandId[idx] = commandId;
            g_lastConfigurationId[idx] = configurationId;
            g_lastFaultCode[idx] = 3U;
            g_lastCommandStatus[idx] = PMC_CMD_STATUS_REJECTED;
            Pmc_SendCommandResponse(commandId, PMC_CMD_STATUS_REJECTED, 3U);
            return;
        }
        if (rejectionCode != 0U)
        {
            g_lastCommandId[idx] = commandId;
            g_lastConfigurationId[idx] = configurationId;
            g_lastFaultCode[idx] = rejectionCode;
            g_lastCommandStatus[idx] = PMC_CMD_STATUS_REJECTED;
            Pmc_SendCommandResponse(commandId, PMC_CMD_STATUS_REJECTED, rejectionCode);
            return;
        }
    }
    else if (command != 2U) /* STOP is the only other supported command. */
    {
        g_lastCommandId[idx] = commandId;
        g_lastConfigurationId[idx] = configurationId;
        g_lastFaultCode[idx] = 2U;
        g_lastCommandStatus[idx] = PMC_CMD_STATUS_REJECTED;
        Pmc_SendCommandResponse(commandId, PMC_CMD_STATUS_REJECTED, 2U);
        return;
    }

    /* Queue physical group actions; completion waits for module status/U feedback. */
    g_lastCommandId[idx] = commandId;
    g_lastConfigurationId[idx] = configurationId;
    g_lastFaultCode[idx] = 0U;
    g_lastPowerCommand[idx] = command;
    g_lastCommandStatus[idx] = PMC_CMD_STATUS_ACCEPTED;
    for (uint8_t i = 0U; i < GP_LOCAL_GROUP_COUNT; ++i) {
        if (g_groupOwner[i] != postId) continue;
        g_powerGroups[i].requestedOn = (command == 1U) ? 1U : 0U;
        g_powerGroups[i].controlStage = 0U;
        g_powerGroups[i].controlPending = 1U;
        g_powerGroups[i].nextControlTick = HAL_GetTick();
        g_powerGroups[i].controlDeadline = HAL_GetTick() + 30000U;
    }
    Pmc_SendCommandResponse(commandId, PMC_CMD_STATUS_ACCEPTED, 0U);
    if (command == 2U && ownedCount == 0U) {
        g_lastCommandStatus[idx] = PMC_CMD_STATUS_COMPLETED;
        Pmc_SendCommandResponse(commandId, PMC_CMD_STATUS_COMPLETED, 0U);
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        CanRxMessage_t message;
        while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) != 0U) {
            if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &message.Header, message.Data) != HAL_OK) {
                ++can1RxHalErrors;
                break;
            }
            if (can1RxQueueHandle == NULL ||
                osMessageQueuePut(can1RxQueueHandle, &message, 0U, 0U) != osOK)
                ++can1RxQueueErrors;
        }
        return;
    }

    if (hcan->Instance == CAN2)
    {
        CanRxMessage_t message;

        if (HAL_CAN_GetRxMessage(
                hcan,
                CAN_RX_FIFO0,
                &message.Header,
                message.Data) != HAL_OK)
        {
            Error_Handler();
        }
        else
        {
            if (osMessageQueuePut(
                    can2RxQueueHandle,
                    &message,
                    0U,
                    0U) != osOK)
            {
                /* TODO: increment CAN2 RX queue overflow counter */
            }

            HAL_GPIO_TogglePin(TLed_GPIO_Port, TLed_Pin);
        }
    }

}
/*
void configureMessageHeader  (uint32_t pgn, uint16_t *data, uint32_t priority)
{
	priority <<= 18;
	pgn &= 0x3FFFF;

    for(int i=0;i<8;i++) {
    	Can1_Tx_Data[i]=data[i];
    }
	PF = pgn >> 8;
	PS = pgn & 0xFF;

	TxHeader1.ExtId = (priority+ pgn) << 8;
	if((PF<240)&&(PS==0)) {
	//	if(NumCategory == 'A')
			TxHeader1.ExtId |= 0x56f4;
		//if(NumCategory == 'B')
		//	TxHeader1.ExtId |= 0x5F25;
	}
	}
*/






/*

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{

	// If the Interrupt is triggered by 1st Channel
	if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)	{
		riseCaptured = 1;

	}

	// If the Interrupt is triggered by 2nd Channel
	if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2) {
		fallCaptured = 1;
	}


}*/

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartTask_Can1 */
/**
  * @brief  Function implementing the Task_Can1 thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartTask_Can1 */
void StartTask_Can1(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Do not transmit the former 0x000201F0 pseudo frame. Start the reserved
   * individual-module search hook; numbered-group read polling is independent. */
  GpCan1_SearchModules();
  /* Infinite loop */
  for(;;)
  {
    CanRxMessage_t message;
    for (unsigned batch = 0U; batch < 32U &&
         osMessageQueueGet(can1RxQueueHandle, &message, NULL, 0U) == osOK; ++batch) {
        GpCan1_Observe(message.Header.ExtId, message.Header.IDE == CAN_ID_EXT,
            message.Header.RTR == CAN_RTR_REMOTE, (uint8_t)message.Header.DLC,
            message.Data, HAL_GetTick());
    }
    GpCan1_Tick(HAL_GetTick());
    Pmc_UpdatePowerGroups();
    if (!Pmc_ServicePowerGroupControl(HAL_GetTick()))
        Pmc_ServicePowerGroupPolling(HAL_GetTick());
    osDelay(1);


    ///////////////////


    	if((My_addr_Can2 > 0)&&(Time_After_Reset > 0))
    		HAL_GPIO_WritePin(TLed_GPIO_Port, TLed_Pin, GPIO_PIN_SET);


    	 if((xDo_Reset_from_HMI_Confirmed == true)&&(xReset == false))
    	 	{
    	 		NVIC_SystemReset();
    	 		xReset = true;
    	 	}
        /////////////////////////////
    	if(Time_After_Reset > 0)
    		Time_After_Reset--;
        if(TimeWatch>0)
        	TimeWatch--;
        else {
        	TimeWatch=100;
        	HAL_GPIO_TogglePin(WatchRes_GPIO_Port, WatchRes_Pin);

        }

    ////////////////////

    if(TimeWatch>0)
    	TimeWatch--;
    else {
    	TimeWatch=100;
    	HAL_GPIO_TogglePin(WatchRes_GPIO_Port, WatchRes_Pin);

    }
/*
		if(datacheck1 == 1) {
			datacheck1=0;
			for (uint8_t i=0;i<8;i++) Can2_Tx_Data[i] = Can1_Rx_Data[i];
			TxHeader2.ExtId=RxHeader1.ExtId;
			HAL_CAN_AddTxMessage(&hcan2, &TxHeader2, Can2_Tx_Data, &TxMailbox2);
			//HAL_GPIO_TogglePin(TLed_GPIO_Port, TLed_Pin);
		}
*/

		if(datacheck2 == 1) {
			datacheck2=0;
			/*for (uint8_t i=0;i<8;i++) Can1_Tx_Data[i] = Can2_Rx_Data[i];
			TxHeader1.ExtId=RxHeader2.ExtId;
			HAL_CAN_AddTxMessage(&hcan1, &TxHeader1, Can1_Tx_Data, &TxMailbox1);*/
			//HAL_GPIO_TogglePin(TLed_GPIO_Port, TLed_Pin);
		}
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartTask_Can2 */
/**
* @brief Function implementing the Task_Can2 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask_Can2 */


void StartTask_Can2(void *argument)
{
    CanRxMessage_t message;
    CanTxMessage_t txMessage;
    uint32_t txMailbox;


    /* USER CODE BEGIN StartTask_Can2 */
    for (;;)
    {
    	if (osMessageQueueGet(
    	        can2RxQueueHandle,
    	        &message,
    	        NULL,
    	        1U) == osOK)

        {
            if (message.Header.IDE == CAN_ID_EXT)
            {
                uint32_t id = message.Header.ExtId;

                uint8_t source =
                    (uint8_t)(id & 0xFFU);

                uint8_t destination =
                    (uint8_t)((id >> 8) & 0xFFU);

                uint8_t function =
                    (uint8_t)((id >> 16) & 0xFFU);

                uint8_t priority =
                    (uint8_t)((id >> 24) & 0x1FU);


                /*
                 * Station-wide STOP broadcast: Function 0x0E, Priority 1,
                 * Destination 0x9F, DLC 8. This branch is intentionally tested
                 * before individual-address commands because 0x9F is not this
                 * PMC's individual address. The hardware filter only narrows
                 * Source/Destination; validate Function/Priority and every
                 * payload byte here before invoking the safety action.
                 * No ACK/response is sent, as required by the broadcast contract.
                 */
                if ((source == STATION_ADDRESS) &&
                    ((destination == PMC_STOP_BROADCAST_ADDRESS) ||
                     ((destination == (uint8_t)My_addr_Can2) &&
                      (function == PMC_STOP_BROADCAST_FUNCTION))))
                {
                    /* The handler validates Function, Priority, frame type,
                     * DLC and payload itself. Do not pre-filter malformed
                     * candidates here: they must be visible to diagnostics. */
                    (void)Pmc_HandleStopBroadcast(&message);
                }

                /* SetTargetConfiguration v2: one frame, function 0x01. */
                if ((source == STATION_ADDRESS) &&
                    (destination == (uint8_t)My_addr_Can2) &&
                    (function == 0x01U) && (priority == 5U) &&
                    (message.Header.DLC == 8U))
                {
                    Pmc_HandleSetTargetConfiguration(&message);
                }

                /* ResetGroupFault v2: function 0x05, request DLC=4. */
                if ((source == STATION_ADDRESS) &&
                    (destination == (uint8_t)My_addr_Can2) &&
                    (function == 0x05U) && (priority == 1U) &&
                    (message.Header.DLC == 4U))
                {
                    Pmc_HandleResetGroupFault(&message);
                }

                /*
                 * GroupStatusRequest: function 0x06
                 */
                if ((source == STATION_ADDRESS) &&
                    (destination == (uint8_t)My_addr_Can2) &&
                    (function == 0x06U) &&
                    (priority == 5U) &&
                    (message.Header.DLC == 8U))
                {
                    const uint8_t requestedGroup = message.Data[0];
                    if (requestedGroup >= 1U && requestedGroup <= GP_LOCAL_GROUP_COUNT) {
                        Pmc_UpdatePowerGroups();
                        GpGroupFeedback feedback;
                        const uint32_t now = HAL_GetTick();
                        const bool haveFeedback = GpCan1_GetGroupFeedback(requestedGroup, now, &feedback);
                        CanTxMessage_t response = {0};
                        response.Header.IDE = CAN_ID_EXT;
                        response.Header.RTR = CAN_RTR_DATA;
                        response.Header.ExtId = ((uint32_t)20U << 24) |
                            ((uint32_t)0x06U << 16) |
                            ((uint32_t)STATION_ADDRESS << 8) | (uint32_t)My_addr_Can2;
                        response.Header.DLC = 8U;
                        response.Header.TransmitGlobalTime = DISABLE;
                        response.Data[0] = requestedGroup;
                        if (haveFeedback && feedback.statusValid && feedback.voltageValid &&
                            feedback.currentValid) {
                            response.Data[1] = 0x07U; /* presence, state, availability */
                            response.Data[2] = (g_powerGroups[requestedGroup - 1U].fault != 0U)
                                ? 2U : ((g_powerGroups[requestedGroup - 1U].ready != 0U) ? 0U : 1U);
                            response.Data[3] = (g_powerGroups[requestedGroup - 1U].fault != 0U) ? 1U : 0U;
                            response.Data[4] = (uint8_t)(g_powerGroups[requestedGroup - 1U].actualVoltage_dV >> 8U);
                            response.Data[5] = (uint8_t)g_powerGroups[requestedGroup - 1U].actualVoltage_dV;
                            response.Data[6] = (uint8_t)(g_powerGroups[requestedGroup - 1U].actualCurrent_dA >> 8U);
                            response.Data[7] = (uint8_t)g_powerGroups[requestedGroup - 1U].actualCurrent_dA;
                        } else {
                            response.Data[1] = 0U;
                            response.Data[2] = 2U; /* Fault / no valid physical snapshot */
                            response.Data[3] = 1U;
                        }
                        if (Can2_QueueTx(&response.Header, response.Data) != osOK)
                            can2TxQueueErrors++;
                    }
                }


                /*
                 * PostCommand: function 0x04
                 */
                if ((source == STATION_ADDRESS) &&
                    (destination == (uint8_t)My_addr_Can2) &&
                    (function == 0x04U) &&
                    (priority == 5U) &&
                    (message.Header.DLC == 8U))
                {
                    uint16_t commandId =
                        ((uint16_t)message.Data[0] << 8) |
                         (uint16_t)message.Data[1];

                    uint16_t configurationId =
                        ((uint16_t)message.Data[2] << 8) |
                         (uint16_t)message.Data[3];

                    uint8_t postId = message.Data[4];
                    uint8_t command = message.Data[5];

                    if ((message.Data[6] == PMC_PROTOCOL_VERSION) &&
                        (message.Data[7] == 0U) &&
                        (postId >= 1U) &&
                        (postId <= 4U) &&
                        ((command == 1U) || (command == 2U)))
                    {
                        ProcessPowerGroupCommand(
                            commandId,
                            configurationId,
                            postId,
                            command);
                    }
                }

                /*
                * Diagnostic function 0x0B
                * Request: H743 -> PMC, priority 20, DLC 0
                * Response: PMC -> H743, priority 20, DLC 2
                */
                 if ((source == STATION_ADDRESS) &&
                     (destination == (uint8_t)My_addr_Can2) &&
                     (function == 0x0BU) &&
                     (priority == 20U) &&
                     (message.Header.DLC == 0U))
                 {
                     CanTxMessage_t response = {0};

                     response.Header.IDE = CAN_ID_EXT;
                     response.Header.RTR = CAN_RTR_DATA;
                     response.Header.ExtId =
                     ((uint32_t)My_addr_Can2)
                     | ((uint32_t)STATION_ADDRESS << 8)
                     | ((uint32_t)0x0BU << 16)
                     | ((uint32_t)20U << 24);
                     response.Header.DLC = 2U;

                     response.Data[0] = PMC_PROTOCOL_VERSION;
                     response.Data[1] = 0U;

                     if (Can2_QueueTx(
                         &response.Header,
                         response.Data) != osOK)
                     {
                            can2TxQueueErrors++;
                     }
                 }
                 /* DiscoveryRequest 0x08: configured groups, physical backend readiness. */
                 if ((source == STATION_ADDRESS) &&
                     (destination == (uint8_t)My_addr_Can2) &&
                     (function == 0x08U) &&
                     (priority == 20U) &&
                     (message.Header.DLC == 0U))
                 {
                     CanTxMessage_t response = {0};
                     const bool physicalBackendReady = GpCan1_ControlReady();

                     response.Header.IDE = CAN_ID_EXT;
                     response.Header.RTR = CAN_RTR_DATA;
                     response.Header.ExtId =
                           ((uint32_t)My_addr_Can2)
                         | ((uint32_t)STATION_ADDRESS << 8)
                         | ((uint32_t)0x08U << 16)
                         | ((uint32_t)20U << 24);
                     response.Header.DLC = 8U;
                     response.Header.TransmitGlobalTime = DISABLE;

                     /* DiscoveryResponse fields: protocol, hardware, type,
                      * status, groupCount, packetCount. */
                     response.Data[0] = PMC_PROTOCOL_VERSION;
                     response.Data[1] = 0U;
                     response.Data[2] = 0x08U;
                     response.Data[3] = physicalBackendReady
                         ? PMC_DISCOVERY_STATUS_READY
                         : PMC_DISCOVERY_STATUS_FAULT;
                     response.Data[4] = physicalBackendReady ? GP_LOCAL_GROUP_COUNT : 0U;
                     response.Data[5] = physicalBackendReady ? 0x0FU : 0U; /* group mask low byte */
                     response.Data[6] = 0U; /* group mask high byte */
                     response.Data[7] = 0;
                     if (Can2_QueueTx(
                             &response.Header,
                             response.Data) != osOK)
                     {
                         can2TxQueueErrors++;
                     }
                 }
                     /* Never send a GroupList before reporting READY. */
                 if ((source == STATION_ADDRESS) &&
                     (destination == (uint8_t)My_addr_Can2) &&
                     (function == 0x0AU) &&
                     (priority == 20U) &&
                     (message.Header.DLC == 0U) &&
                     (GpCan1_ControlReady()))
                     {
                	 CanTxMessage_t response = {0};
                         response.Header.ExtId =
                               ((uint32_t)My_addr_Can2)
                             | ((uint32_t)STATION_ADDRESS << 8)
                             | ((uint32_t)0x0AU << 16)
                             | ((uint32_t)20U << 24);
                         response.Header.DLC = 8U;

                         response.Header.IDE = CAN_ID_EXT;
                         response.Header.RTR = CAN_RTR_DATA;
                         response.Header.TransmitGlobalTime = DISABLE;
                         response.Data[0] = 1U; /* first and only packet */
                         response.Data[1] = 1U;
                         response.Data[2] = 2U;
                         response.Data[3] = 3U;
                         response.Data[4] = 4U;
                         response.Data[5] = 0U;
                         response.Data[6] = 0U;
                         response.Data[7] = 0U;
                         if (Can2_QueueTx(
                                 &response.Header,
                                 response.Data) != osOK)
                         {
                             can2TxQueueErrors++;
                         }
                     }
//                 if ((source == STATION_ADDRESS) &&
//                     (destination == (uint8_t)My_addr_Can2) &&
//                     (function == 0x0CU) &&
//                     (priority == 10U) &&
//                     (message.Header.DLC == 8U))
//                     {
//                	 uint8_t grupp_id = message.Data[0];
//                	 uint16_t grupp_power;
//                	 CanTxMessage_t response = {0};
//                         response.Header.ExtId =
//                               ((uint32_t)My_addr_Can2)
//                             | ((uint32_t)STATION_ADDRESS << 8)
//                             | ((uint32_t)0x0CU << 16)
//                             | ((uint32_t)10U << 24);
//                         response.Header.DLC = 8U;
//
//                         if (Can2_QueueTx(
//                                 &response.Header,
//                                 response.Data) != osOK)
//                         {
//                             can2TxQueueErrors++;
//                         }
//                     }
                 if ((source == STATION_ADDRESS) &&
                                     (destination == (uint8_t)My_addr_Can2) &&
                                     (function == 0x0CU) &&
                                     (priority == 10U) &&
                                     (message.Header.DLC == 8U))
                                 {
                                     uint8_t requestedGroup = message.Data[0];
                                     uint8_t reservedIsZero = 1U;
                                     uint16_t grupp_power;

                                     for (uint8_t byteIndex = 1U; byteIndex < 8U; ++byteIndex)
                                     {
                                         if (message.Data[byteIndex] != 0U)
                                         {
                                             reservedIsZero = 0U;
                                             break;
                                         }
                                     }

                                     if ((reservedIsZero != 0U) &&
                                         (requestedGroup >= 1U) &&
                                         (requestedGroup <= 16U))
                                     {
                                         Pmc_UpdatePowerGroups();

                                         /* Values below come from the legacy per-group
                                            power variables; do not index g_powerGroups
                                            with a protocol group ID in the range 1..16. */

                                         CanTxMessage_t response = {0};
                                         response.Header.IDE = CAN_ID_EXT;
                                         response.Header.RTR = CAN_RTR_DATA;
                                         response.Header.ExtId =
                                               ((uint32_t)10U << 24)
                                             | ((uint32_t)0x0CU << 16)
                                             | ((uint32_t)STATION_ADDRESS << 8)
                                             | (uint32_t)My_addr_Can2;
                                         response.Header.DLC = 8U;
                                         response.Header.TransmitGlobalTime = DISABLE;

//                                         response.Data[0] = requestedGroup;
//                                         response.Data[1] = (uint8_t)(availablePowerKw >> 8);
//                                         response.Data[2] = (uint8_t)availablePowerKw;
                                         switch (requestedGroup)
                                         {
                                         case 1:
                                        	 grupp_power = grupp_power_1;
                                        	 break;
                                         case 2:
                                        	 grupp_power = grupp_power_2;
                                        	 break;
                                         case 3:
                                        	 grupp_power = grupp_power_3;
                                        	 break;
                                         case 4:
                                        	 grupp_power = grupp_power_4;
                                        	 break;
                                         case 5:
                                        	 grupp_power = grupp_power_5;
                                        	 break;
                                         case 6:
                                        	 grupp_power = grupp_power_6;
                                        	 break;
                                         case 7:
                                        	 grupp_power = grupp_power_7;
                                        	 break;
                                         case 8:
                                        	 grupp_power = grupp_power_8;
                                        	 break;
                                         case 9:
                                        	 grupp_power = grupp_power_9;
                                        	 break;
                                         case 10:
                                        	 grupp_power = grupp_power_10;
                                        	 break;
                                         case 11:
                                        	 grupp_power = grupp_power_11;
                                        	 break;
                                         case 12:
                                        	 grupp_power = grupp_power_12;
                                        	 break;
                                         case 13:
                                        	 grupp_power = grupp_power_13;
                                        	 break;
                                         case 14:
                                        	 grupp_power = grupp_power_14;
                                        	 break;
                                         case 15:
                                        	 grupp_power = grupp_power_15;
                                        	 break;
                                         case 16:
                                        	 grupp_power = grupp_power_16;
                                        	 break;
                                         }
                                         if ((requestedGroup <= 4U) &&
                                             ((g_powerGroups[requestedGroup - 1U].ready == 0U) ||
                                              (g_powerGroups[requestedGroup - 1U].fault != 0U)))
                                         {
                                             grupp_power = 0U;
                                         }
                                         response.Data[0] = requestedGroup;
                                         grupp_power = 0U; /* Physical power has not been decoded. */
                                         response.Data[1] = (grupp_power >> 8);
                                         response.Data[2] = grupp_power & 0xFF;
                                         response.Data[3] = 0U;
                                         response.Data[4] = 0U;
                                         response.Data[5] = 0U;
                                         response.Data[6] = 0U;
                                         response.Data[7] = 0U;

                                         /* response.Data[3..7] remain zero. */

                                         if (Can2_QueueTx(
                                                 &response.Header,
                                                 response.Data) != osOK)
                                         {
                                             can2TxQueueErrors++;
                                         }
                                     }
                                 }

            }

        }

        /*
         * CAN2 TX queue service
         */
        if ((HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0U) &&
            (osMessageQueueGet(
                can2TxQueueHandle,
                &txMessage,
                NULL,
                0U) == osOK))
        {

        	HAL_StatusTypeDef txStatus = HAL_CAN_AddTxMessage(
        	    &hcan2,
        	    &txMessage.Header,
        	    txMessage.Data,
        	    &txMailbox);

        	if (txStatus != HAL_OK)
        	{
        	    can2TxHalErrors++;
        	    can2TxLastHalStatus = (uint32_t)txStatus;
        	}

        }
    }
    /* USER CODE END StartTask_Can2 */

}


/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
