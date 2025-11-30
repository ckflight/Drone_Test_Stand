/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "timer.h"
#include "stdio.h"
#include "string.h"
#include "math.h"
COM_InitTypeDef BspCOMInit;
#include "stdbool.h"
#include "stdlib.h"

#include "riedon.h"
#include "batt_monitor.h"

#include "usbd_cdc_if.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

FDCAN_HandleTypeDef hfdcan1;

TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart4;
UART_HandleTypeDef huart5;
UART_HandleTypeDef huart7;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */

// Matek parameters
#define MATEK_START_BYTE			'$'
#define MATEK_DATA_SIZE				26

#define MATEK_DATA_LEN 10
#define MATEK_DATA_BUFFER_SIZE		32

float MatekVoltage = 0.0f;
float MatekCurrent = 0.0f;
bool is_matek_rx;

unsigned char uart5_matek_rx_buffer[MATEK_DATA_SIZE];


// Main loop parameters -----------------------------------------------*/
#define MAIN_LOOP_TIME_MICROSEC			10000 	// 100 Hz
#define DATA_SEND_TIME_MICROSEC			10000 	// 10 Hz
#define RPM_UPDATE_TIME_MICROSEC		10000	// 100 Hz
#define THRUST_UPDATE_TIME_MICROSEC		10000	// 100 Hz
#define RIEDON_UPDATE_TIME_MICROSEC		100		// 2000 Hz
#define ENTES_UPDATE_TIME_MICROSEC		10000	// 10Hz
#define MATEK_UPDATE_TIME_MICROSEC		10000	// 10Hz

#define CANBUS_UPDATE_TIME_MICROSEC		5000	// 200 Hz


uint32_t loopTimer;

uint32_t loop_time_start1;
uint32_t loop_time_end1;
uint32_t loop_time_end2;

uint32_t data_send_timer;

uint32_t max_loop_time = 0; // start from 0 to get bigger numbers
uint32_t min_loop_time = 10000000; // start from a big number to get smaller values


uint32_t entes_voltage_update_timer;
uint32_t entes_current_update_timer;
uint32_t rpm_update_timer;
uint32_t thrust_update_timer;
uint32_t matek_update_timer;
uint32_t canbus_update_timer;

// ESC Parameters -----------------------------------------------*/
int duty_cycle = 0; // Esc pwm 50 hz 0->1000micro, 100->2000micros

bool dir = true;
bool Esc_Incremental_Or_Manual = true;


// Thrust RS485 Parameters -----------------------------------------------*/
uint8_t uart2_thrust_rx_buffer[20];
float weight_rs485_module = 0;
bool is_thrust_rx = false;

// Riedon variables -----------------------------------------------*/
float riedon_adc_calibrated_result = 0.0f;
float riedon_amp_calibrated_result = 0.0f;

// Entes variables -----------------------------------------------*/
uint8_t uart6_entes_voltage_rx_buffer[16];
uint8_t uart7_entes_current_rx_buffer[8];

float current_entes = 0.0;
float voltage_entes = 0.0;

bool is_entes_voltage_tx = false;
bool is_entes_voltage_rx = false;

bool is_entes_current_tx = false;
bool is_entes_current_rx = false;

uint8_t entes_readvolt_command[8]={0x01,0x03,0x00,0x00,0x00,0x01,0x84,0x0A};
uint8_t entes_readcurrent_command[8]={0x01,0x03,0x40,0x00,0x00,0x02,0xD1,0xCB};

// Rpm variables -----------------------------------------------*/
uint8_t uart4_rpm_tx_buffer[16];
uint8_t uart4_rpm_rx_buffer[48];

bool is_rpm_rx = false;
bool is_rpm_tx = false;

uint32_t rpm_data = 0;
float rpm_data_f = 0;


// Riedon FDCAN variables -----------------------------------------*/
bool rx_flag = false;
FDCAN_TxHeaderTypeDef tx_header;
FDCAN_RxHeaderTypeDef rx_header;

uint8_t command_data[8];

uint8_t rx_data[8];

int32_t current_canbus_mA;
int32_t temperature_canbus_celcius;
int32_t vbus_canbus_mV;
int64_t coulomb_canbus;
int32_t power_canbus;
int64_t energy_canbus;

typedef enum{
    READ_CURRENT,
	READ_TEMPERATURE,
	READ_VBUS,
	READ_COULOMB,
	READ_POWER,
    READ_ENERGY
}riedon_canbus_states;

riedon_canbus_states state = READ_CURRENT;

// It is blinking too fast for 200hz i used counter.
uint8_t led_counter = 0;
uint8_t led_counter2 = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM1_Init(void);
static void MX_UART4_Init(void);
static void MX_UART5_Init(void);
static void MX_UART7_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_FDCAN1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void thrust_calculateWeightFromRS485Module(){

	// Converts uart string to float weight data
	weight_rs485_module = atof((const char *)uart2_thrust_rx_buffer);

}

void ESC_Start_PWM(void){

	// Esc pwm 50 hz 100->1000micro, 200->2000micros
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
}

void ESC_Set_Duty(int duty){

	int duty_esc = duty;
	if(duty_esc < 0) duty_esc = 0;
	if(duty_esc > 100) duty_esc = 100;
	// Esc pwm 50 hz 100->1000micro, 200->2000micros
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1, duty_esc+100);

}

void HOST_UartSendAllData(void){

	char buffer[80];
	uint16_t length;

	length = sprintf(buffer,"  $%s,%.2f,%.3f,%d,%.2f,%d,%.2f,%.2f,%.3f,%.3f\n",
			"usb",voltage_entes, current_entes, (int)rpm_data_f, weight_rs485_module,
			duty_cycle, MatekCurrent, MatekVoltage,
			riedon_adc_calibrated_result, riedon_amp_calibrated_result);
	HAL_UART_Transmit(&hcom_uart[COM1],(uint8_t *)buffer,length, 1000);

	CDC_Transmit_FS((uint8_t*)buffer, length);

}

void calculatedMaxMinLoopTime(uint32_t time){

	if(time < min_loop_time){
		min_loop_time = time;
	}
	if(time > max_loop_time){
		max_loop_time = time;
	}

}

void RPM_SendReadCommand(){

	uart4_rpm_tx_buffer[0] = 0x02;
	uart4_rpm_tx_buffer[1] = 0x04;
	uart4_rpm_tx_buffer[2] = 0x00;
	uart4_rpm_tx_buffer[3] = 0x00;
	uart4_rpm_tx_buffer[4] = 0x00;
	uart4_rpm_tx_buffer[5] = 0x10;
	uart4_rpm_tx_buffer[6] = 0xF1;
	uart4_rpm_tx_buffer[7] = 0xF5;

	HAL_UART_Transmit_IT(&huart4, uart4_rpm_tx_buffer, 8);

}

void RPM_DecodeData(void){

	rpm_data = uart4_rpm_rx_buffer[21] << 24 | uart4_rpm_rx_buffer[22] << 16 | uart4_rpm_rx_buffer[23] << 8 | uart4_rpm_rx_buffer[24];

	float temp = 0.0f;
	if(rpm_data != 0){
		temp = 1.0f / rpm_data;
	}

	rpm_data_f = 1000000.0f * temp * 60.0f;
}

void matekL431_calculate(void)
{
	if(!batt_monitor_insert_msg(uart5_matek_rx_buffer, MATEK_DATA_BUFFER_SIZE)) {
		batt_monitor_calculate_averages();

		MatekVoltage = batt_monitor_get_voltage_av();
		MatekCurrent = batt_monitor_get_current_av();

		batt_monitor_reset();
		batt_monitor_insert_msg(uart5_matek_rx_buffer, MATEK_DATA_BUFFER_SIZE);
	}
}

void entes_calculate_voltage(void)
{
	voltage_entes = ((uart6_entes_voltage_rx_buffer[3]<<8) | uart6_entes_voltage_rx_buffer[4]) / 100.0f;
}

void entes_calculate_current(void)
{
	float currentRs = (uart7_entes_current_rx_buffer[4]<<16) | (uart7_entes_current_rx_buffer[5]<<8) | uart7_entes_current_rx_buffer[6];
	current_entes = currentRs / 1000.0f;
}

void configure_canbus_headers_tx(void){

	tx_header.Identifier 			= 0X3FB;                  	//
	tx_header.IdType 				= FDCAN_STANDARD_ID;      	// Use 11-bit ID
	tx_header.TxFrameType 			= FDCAN_DATA_FRAME;     	// Send a data frame (not remote request)
	tx_header.DataLength 			= FDCAN_DLC_BYTES_1;     	// 1-byte data length
	tx_header.ErrorStateIndicator 	= FDCAN_ESI_PASSIVE; 		// Active error state
	tx_header.BitRateSwitch 		= FDCAN_BRS_OFF;      		// Classic CAN (no bit rate switch)
	tx_header.FDFormat 				= FDCAN_CLASSIC_CAN;       	// Use classic CAN mode (not FD)
	tx_header.TxEventFifoControl 	= FDCAN_NO_TX_EVENTS; 		// No Tx event tracking needed
	tx_header.MessageMarker 		= 0;                  		// No special marker

}

void configure_riedon_command(void){

	tx_header.Identifier 			= 0X3FA;                  	//
	tx_header.IdType 				= FDCAN_STANDARD_ID;      	// Use 11-bit ID
	tx_header.TxFrameType 			= FDCAN_DATA_FRAME;     	// Send a data frame (not remote request)
	tx_header.DataLength 			= FDCAN_DLC_BYTES_3;     	// 1-byte data length
	tx_header.ErrorStateIndicator 	= FDCAN_ESI_PASSIVE; 		// Active error state
	tx_header.BitRateSwitch 		= FDCAN_BRS_OFF;      		// Classic CAN (no bit rate switch)
	tx_header.FDFormat 				= FDCAN_CLASSIC_CAN;       	// Use classic CAN mode (not FD)
	tx_header.TxEventFifoControl 	= FDCAN_NO_TX_EVENTS; 		// No Tx event tracking needed
	tx_header.MessageMarker 		= 0;                  		// No special marker

	// Reset coulomb and energy counter
	command_data[0] = 0x10;
	command_data[1] = 0x00;
	command_data[2] = 0x01;
	if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, command_data) != HAL_OK) {
		rx_flag = true;
	}
	else{
		rx_flag = false;
		BSP_LED_Toggle(LED_GREEN);
	}

	HAL_Delay(5);

	// Reset errors
	command_data[0] = 0x10;
	command_data[1] = 0x00;
	command_data[2] = 0x04;
	if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, command_data) != HAL_OK) {
		rx_flag = true;
	}
	else{
		rx_flag = false;
		BSP_LED_Toggle(LED_GREEN);
	}

	HAL_Delay(5);

	// 200 Hz reading
	command_data[0] = 0x16;
	command_data[1] = 0x00;
	command_data[2] = 0x05;
	if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, command_data) != HAL_OK) {
		rx_flag = true;
	}
	else{
		rx_flag = false;
		BSP_LED_Toggle(LED_GREEN);
	}

}

// todo: Canbus jumper
void send_canbus_data(void){

    switch (state) {
        case READ_CURRENT:
        	command_data[0] = 0x01;

        	rx_header.Identifier 			= 0X3F1;                  	// read all
        	rx_header.IdType 				= FDCAN_STANDARD_ID;      	// Use 11-bit ID
        	rx_header.RxFrameType 			= FDCAN_DATA_FRAME;     	// Send a data frame (not remote request)
        	rx_header.DataLength 			= FDCAN_DLC_BYTES_4;     	// 4-byte data length
        	rx_header.ErrorStateIndicator 	= FDCAN_ESI_PASSIVE; 		// Active error state
        	rx_header.BitRateSwitch 		= FDCAN_BRS_OFF;      		// Classic CAN (no bit rate switch)
        	rx_header.FDFormat 				= FDCAN_CLASSIC_CAN;       	// Use classic CAN mode (not FD)

            break;
        case READ_TEMPERATURE:
        	command_data[0] = 0x02;

        	rx_header.Identifier 			= 0X3F2;                  	// read all
        	rx_header.IdType 				= FDCAN_STANDARD_ID;      	// Use 11-bit ID
        	rx_header.RxFrameType 			= FDCAN_DATA_FRAME;     	// Send a data frame (not remote request)
        	rx_header.DataLength 			= FDCAN_DLC_BYTES_4;     	// 4-byte data length
        	rx_header.ErrorStateIndicator 	= FDCAN_ESI_PASSIVE; 		// Active error state
        	rx_header.BitRateSwitch 		= FDCAN_BRS_OFF;      		// Classic CAN (no bit rate switch)
        	rx_header.FDFormat 				= FDCAN_CLASSIC_CAN;       	// Use classic CAN mode (not FD)

        	break;

        case READ_VBUS:
        	command_data[0] = 0x03;

        	rx_header.Identifier 			= 0X3F3;                  	// read all
        	rx_header.IdType 				= FDCAN_STANDARD_ID;      	// Use 11-bit ID
        	rx_header.RxFrameType 			= FDCAN_DATA_FRAME;     	// Send a data frame (not remote request)
        	rx_header.DataLength 			= FDCAN_DLC_BYTES_4;     	// 4-byte data length
        	rx_header.ErrorStateIndicator 	= FDCAN_ESI_PASSIVE; 		// Active error state
        	rx_header.BitRateSwitch 		= FDCAN_BRS_OFF;      		// Classic CAN (no bit rate switch)
        	rx_header.FDFormat 				= FDCAN_CLASSIC_CAN;       	// Use classic CAN mode (not FD)
        	break;

        case READ_COULOMB:
        	command_data[0] = 0x04;

        	rx_header.Identifier 			= 0X3F4;                  	// read all
        	rx_header.IdType 				= FDCAN_STANDARD_ID;      	// Use 11-bit ID
        	rx_header.RxFrameType 			= FDCAN_DATA_FRAME;     	// Send a data frame (not remote request)
        	rx_header.DataLength 			= FDCAN_DLC_BYTES_8;     	// 4-byte data length
        	rx_header.ErrorStateIndicator 	= FDCAN_ESI_PASSIVE; 		// Active error state
        	rx_header.BitRateSwitch 		= FDCAN_BRS_OFF;      		// Classic CAN (no bit rate switch)
        	rx_header.FDFormat 				= FDCAN_CLASSIC_CAN;       	// Use classic CAN mode (not FD)
        	break;

        case READ_POWER:
        	command_data[0] = 0x05;

        	rx_header.Identifier 			= 0X3F5;                  	// read all
        	rx_header.IdType 				= FDCAN_STANDARD_ID;      	// Use 11-bit ID
        	rx_header.RxFrameType 			= FDCAN_DATA_FRAME;     	// Send a data frame (not remote request)
        	rx_header.DataLength 			= FDCAN_DLC_BYTES_4;     	// 4-byte data length
        	rx_header.ErrorStateIndicator 	= FDCAN_ESI_PASSIVE; 		// Active error state
        	rx_header.BitRateSwitch 		= FDCAN_BRS_OFF;      		// Classic CAN (no bit rate switch)
        	rx_header.FDFormat 				= FDCAN_CLASSIC_CAN;       	// Use classic CAN mode (not FD)
        	break;

        case READ_ENERGY:
        	command_data[0] = 0x06;

        	rx_header.Identifier 			= 0X3F6;                  	// read all
        	rx_header.IdType 				= FDCAN_STANDARD_ID;      	// Use 11-bit ID
        	rx_header.RxFrameType 			= FDCAN_DATA_FRAME;     	// Send a data frame (not remote request)
        	rx_header.DataLength 			= FDCAN_DLC_BYTES_8;     	// 4-byte data length
        	rx_header.ErrorStateIndicator 	= FDCAN_ESI_PASSIVE; 		// Active error state
        	rx_header.BitRateSwitch 		= FDCAN_BRS_OFF;      		// Classic CAN (no bit rate switch)
        	rx_header.FDFormat 				= FDCAN_CLASSIC_CAN;       	// Use classic CAN mode (not FD)
        	break;

        default:
        	break;
    }

    // tx header defines numbe of byte transfer
	if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, command_data) != HAL_OK) {
		rx_flag = true;
	}
	else{
		rx_flag = false;

		led_counter++;
		if(led_counter == 10){
			BSP_LED_Toggle(LED_GREEN);
			led_counter = 0;
		}

	}


}

void decode_canbus_data(void){

    switch (state) {
        case READ_CURRENT:
        	// The sensor measures the current wiht sign. Which indicates the curennt's way.
        	current_canbus_mA = (int32_t)(rx_data[3] << 24 | rx_data[2] << 16 | rx_data[1] << 8 | rx_data[0]);

            break;
        case READ_TEMPERATURE:

        	temperature_canbus_celcius = (int32_t)(rx_data[3] << 24 | rx_data[2] << 16 | rx_data[1] << 8 | rx_data[0]);
        	break;

        case READ_VBUS:
        	vbus_canbus_mV = (int32_t)(rx_data[3] << 24 | rx_data[2] << 16 | rx_data[1] << 8 | rx_data[0]);

        	// Vbus sense is connected to gnd and it is negative

        	vbus_canbus_mV = abs(vbus_canbus_mV);
        	break;

        case READ_COULOMB:
        	coulomb_canbus = (int64_t)(
        	    ((uint64_t)rx_data[7] << 56) |
        	    ((uint64_t)rx_data[6] << 48) |
        	    ((uint64_t)rx_data[5] << 40) |
        	    ((uint64_t)rx_data[4] << 32) |
        	    ((uint64_t)rx_data[3] << 24) |
        	    ((uint64_t)rx_data[2] << 16) |
        	    ((uint64_t)rx_data[1] << 8)  |
        	    ((uint64_t)rx_data[0])
        	);
        	break;

        case READ_POWER:
        	power_canbus = (int32_t)(rx_data[3] << 24 | rx_data[2] << 16 | rx_data[1] << 8 | rx_data[0]);
        	break;

        case READ_ENERGY:
        	// The sensor measures the current wiht sign. Which indicates the curennt's way.
        	energy_canbus = (int64_t)(
        	    ((uint64_t)rx_data[7] << 56) |
        	    ((uint64_t)rx_data[6] << 48) |
        	    ((uint64_t)rx_data[5] << 40) |
        	    ((uint64_t)rx_data[4] << 32) |
        	    ((uint64_t)rx_data[3] << 24) |
        	    ((uint64_t)rx_data[2] << 16) |
        	    ((uint64_t)rx_data[1] << 8)  |
        	    ((uint64_t)rx_data[0])
        	);
        	break;

        default:
        	break;
    }

	state++;
	if(state == READ_ENERGY+1){
		state = READ_CURRENT;
	}


}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	/* Enable I-Cache */
	SCB_EnableICache();
	/* Enable D-Cache */
	SCB_EnableDCache();
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

	uint32_t freq = HAL_RCC_GetSysClockFreq(); 	// 480 MHz
	freq = HAL_RCC_GetHCLKFreq(); 				// 240 MHz
	freq = HAL_RCC_GetPCLK1Freq(); 				// 120 MHz
	freq = HAL_RCC_GetPCLK2Freq(); 				// 120 MHz
	UNUSED(freq);

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_UART4_Init();
  MX_UART5_Init();
  MX_UART7_Init();
  MX_USART2_UART_Init();
  MX_USART6_UART_Init();
  MX_USB_DEVICE_Init();
  MX_ADC1_Init();
  MX_FDCAN1_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);
  BSP_LED_Init(LED_BLUE);
  BSP_LED_Init(LED_RED);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  BspCOMInit.BaudRate   = 115200;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  ESC_Start_PWM();

  batt_monitor_init();

  // Riedon current sensor adc
  configure_riedon_command();
  configure_canbus_headers_tx();

  riedon_init();

  // Matek and thrust just receives data therefore start listening them as soon as possible
  // Their rx interrupt start reception again and calculates data one it is received.
  HAL_UARTEx_ReceiveToIdle_IT(&huart2, uart2_thrust_rx_buffer, 20);
  HAL_UARTEx_ReceiveToIdle_IT(&huart5, uart5_matek_rx_buffer, MATEK_DATA_SIZE);

  // Wait Blue button push
  //while(!HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_13));

  HAL_UART_Transmit(&hcom_uart[COM1], (uint8_t *)"Start\n", strlen("Start\n"), 1000);

  // Enter code with true
  is_rpm_rx		 	= true;
  is_rpm_tx 		= true;

  is_entes_voltage_tx = true;
  is_entes_voltage_rx = true;

  is_entes_current_tx = true;
  is_entes_current_rx = true;

  is_thrust_rx	= true;

  is_matek_rx = true;

  rx_flag = true;

  loopTimer = TIME_GetMicroSec();
  data_send_timer = TIME_GetMicroSec();

  entes_current_update_timer = TIME_GetMicroSec();
  entes_voltage_update_timer = TIME_GetMicroSec();

  rpm_update_timer = TIME_GetMicroSec();

  thrust_update_timer = TIME_GetMicroSec();

  matek_update_timer = TIME_GetMicroSec();

  canbus_update_timer = TIME_GetMicroSec();

  // todo: // while loop entry point
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	  loop_time_start1 = TIME_GetMicroSec();

	  if(TIME_GetMicroSec() - canbus_update_timer > CANBUS_UPDATE_TIME_MICROSEC){

		  // FDCan Riedon Reading
		  if (rx_flag == true){

			// Add messages to TX FIFO
			send_canbus_data();

		  }

		  canbus_update_timer = TIME_GetMicroSec();

	  }

	  // Thrust Reading
	  if(TIME_GetMicroSec() - thrust_update_timer > THRUST_UPDATE_TIME_MICROSEC){

		  if(is_thrust_rx){
			  HAL_UARTEx_ReceiveToIdle_IT(&huart2, uart2_thrust_rx_buffer, 20);
			  is_thrust_rx = false;

		  }
		  thrust_update_timer = TIME_GetMicroSec();

	  }

	  // Matek Reading
	  if(TIME_GetMicroSec() - matek_update_timer > MATEK_UPDATE_TIME_MICROSEC){

		  if(is_matek_rx){
			  HAL_UARTEx_ReceiveToIdle_IT(&huart5, uart5_matek_rx_buffer, MATEK_DATA_SIZE);
			  is_matek_rx = false;
		  }

		  matek_update_timer = TIME_GetMicroSec();

	  }

	  // Entes Current Reading
	  if(TIME_GetMicroSec() - entes_current_update_timer > ENTES_UPDATE_TIME_MICROSEC){

		  if(is_entes_current_tx && is_entes_current_rx){

			  is_entes_current_tx = false;
			  is_entes_current_rx = false;
			  HAL_UARTEx_ReceiveToIdle_IT(&huart7, uart7_entes_current_rx_buffer, 10);
			  HAL_UART_Transmit_IT(&huart7, (uint8_t *)entes_readcurrent_command, 8);

		  }

		  entes_current_update_timer = TIME_GetMicroSec();

	  }

	  // Entes Voltage Reading
	  if(TIME_GetMicroSec() - entes_voltage_update_timer > ENTES_UPDATE_TIME_MICROSEC){

		  if(is_entes_voltage_tx && is_entes_voltage_rx){

			  is_entes_voltage_tx = false;
			  is_entes_voltage_rx = false;
			  HAL_UARTEx_ReceiveToIdle_IT(&huart6, uart6_entes_voltage_rx_buffer, 10);
			  HAL_UART_Transmit_IT(&huart6, (uint8_t*)entes_readvolt_command, 8);

		  }

		  entes_voltage_update_timer = TIME_GetMicroSec();
	  }


	  // RPM Reading
	  if(TIME_GetMicroSec() - rpm_update_timer > RPM_UPDATE_TIME_MICROSEC){

		  if(is_rpm_tx && is_rpm_rx){

			  is_rpm_tx = false;
			  is_rpm_rx	= false;
			  HAL_UARTEx_ReceiveToIdle_IT(&huart4, uart4_rpm_rx_buffer, 37);
			  RPM_SendReadCommand();

		  }

		  rpm_update_timer = TIME_GetMicroSec();
	  }


	  if(TIME_GetMicroSec() - thrust_update_timer > THRUST_UPDATE_TIME_MICROSEC){

		  if(is_thrust_rx == true){

			  is_thrust_rx = false;

		  }

		  thrust_update_timer = TIME_GetMicroSec();

	  }

	  // Mates starts listening and calculates wiht interrupt
	  // This part is not used now
	  if(TIME_GetMicroSec() - matek_update_timer > MATEK_UPDATE_TIME_MICROSEC){

		  if(is_matek_rx == true){

			  is_matek_rx = false;

		  }

		  matek_update_timer = TIME_GetMicroSec();

	  }

	  if(!riedon_is_adc_data_ready()){
		  // Start adc sample for the current sensor
		  riedon_sample_adc();
	  }

	  if(riedon_is_adc_data_ready()){
		  // Process adc data
		  riedon_calculate();

		  // Adc calibrated current data
		  riedon_adc_calibrated_result = riedon_get_adcf_average();

		  // Calibrated with a,b parameters according to entes with linear regression
		  riedon_amp_calibrated_result = riedon_get_amp_result();

	  }

	  // Send data in 10Hz but code needs to run faster for filters to converge etc.
	  if((TIME_GetMicroSec() - data_send_timer > DATA_SEND_TIME_MICROSEC)){

		  HOST_UartSendAllData();

		  // On board leds as indication of transmission and code run
		  BSP_LED_Toggle(LED_RED);

		  data_send_timer = TIME_GetMicroSec();

	  }

	  ESC_Set_Duty(duty_cycle);

	  loop_time_end1 = TIME_GetMicroSec() - loop_time_start1; // Around 4.8 ms

	  while((TIME_GetMicroSec() - loopTimer) < MAIN_LOOP_TIME_MICROSEC);
	  loopTimer = TIME_GetMicroSec();
	  loop_time_end2 = loopTimer - loop_time_start1;
	  calculatedMaxMinLoopTime(loop_time_end1);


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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 60;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 8;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_16B;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_ONESHOT;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc1.Init.OversamplingMode = ENABLE;
  hadc1.Init.Oversampling.Ratio = 8;
  hadc1.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_3;
  hadc1.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_SINGLE_TRIGGER;
  hadc1.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_CONTINUED_MODE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  sConfig.SingleDiff = ADC_DIFFERENTIAL_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = DISABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 10;
  hfdcan1.Init.NominalSyncJumpWidth = 1;
  hfdcan1.Init.NominalTimeSeg1 = 16;
  hfdcan1.Init.NominalTimeSeg2 = 7;
  hfdcan1.Init.DataPrescaler = 1;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 4;
  hfdcan1.Init.DataTimeSeg2 = 1;
  hfdcan1.Init.MessageRAMOffset = 0;
  hfdcan1.Init.StdFiltersNbr = 1;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.RxFifo0ElmtsNbr = 1;
  hfdcan1.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.RxFifo1ElmtsNbr = 0;
  hfdcan1.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.RxBuffersNbr = 0;
  hfdcan1.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.TxEventsNbr = 0;
  hfdcan1.Init.TxBuffersNbr = 0;
  hfdcan1.Init.TxFifoQueueElmtsNbr = 1;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  hfdcan1.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* Configure Rx filter */

  FDCAN_FilterTypeDef sFilterConfig;

  sFilterConfig.IdType 			= FDCAN_STANDARD_ID;
  sFilterConfig.FilterIndex 	= 0;
  sFilterConfig.FilterType 		= FDCAN_FILTER_MASK;
  sFilterConfig.FilterConfig 	= FDCAN_FILTER_TO_RXFIFO0;
  sFilterConfig.FilterID1 		= 0x3F1;
  sFilterConfig.FilterID2 		= 0x3FF;
  sFilterConfig.RxBufferIndex = 0;
  HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig);

  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
      Error_Handler(); // Ensure CAN is running
  }

  // Activate the notification for new data in FIFO0 for FDCAN1
  if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
  {
    /* Notification Error */
    Error_Handler();
  }

	// Activate the interrupt
	if (HAL_FDCAN_ConfigInterruptLines(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, FDCAN_INTERRUPT_LINE0) != HAL_OK)
	{
		/* Notification Error */
		Error_Handler();
	}

  /* USER CODE END FDCAN1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 2400;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 2000;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 38400;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  huart4.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart4.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart4, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart4, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

}

/**
  * @brief UART5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART5_Init(void)
{

  /* USER CODE BEGIN UART5_Init 0 */

  /* USER CODE END UART5_Init 0 */

  /* USER CODE BEGIN UART5_Init 1 */

  /* USER CODE END UART5_Init 1 */
  huart5.Instance = UART5;
  huart5.Init.BaudRate = 57600;
  huart5.Init.WordLength = UART_WORDLENGTH_8B;
  huart5.Init.StopBits = UART_STOPBITS_1;
  huart5.Init.Parity = UART_PARITY_NONE;
  huart5.Init.Mode = UART_MODE_TX_RX;
  huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart5.Init.OverSampling = UART_OVERSAMPLING_16;
  huart5.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart5.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart5.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart5) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart5, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart5, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart5) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART5_Init 2 */

  /* USER CODE END UART5_Init 2 */

}

/**
  * @brief UART7 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART7_Init(void)
{

  /* USER CODE BEGIN UART7_Init 0 */

  /* USER CODE END UART7_Init 0 */

  /* USER CODE BEGIN UART7_Init 1 */

  /* USER CODE END UART7_Init 1 */
  huart7.Instance = UART7;
  huart7.Init.BaudRate = 9600;
  huart7.Init.WordLength = UART_WORDLENGTH_8B;
  huart7.Init.StopBits = UART_STOPBITS_1;
  huart7.Init.Parity = UART_PARITY_NONE;
  huart7.Init.Mode = UART_MODE_TX_RX;
  huart7.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart7.Init.OverSampling = UART_OVERSAMPLING_16;
  huart7.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart7.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart7.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart7) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart7, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart7, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart7) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART7_Init 2 */

  /* USER CODE END UART7_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 9600;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  huart6.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart6.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart6.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart6, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart6, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
// todo
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{

	// Entes voltage command sent
	if(huart->Instance == USART6){
		is_entes_voltage_tx = true;
	}

	// Entes current command sent
	if(huart->Instance == UART7){
		is_entes_current_tx = true;
	}

	// RPM rs485 command sent
	if(huart->Instance == UART4){
		is_rpm_tx = true;
	}

}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{

	// Thrust rs485
	if(huart->Instance == USART2){
		  thrust_calculateWeightFromRS485Module();
		  HAL_UARTEx_ReceiveToIdle_IT(&huart2, uart2_thrust_rx_buffer, 20);
		  is_thrust_rx = true;
	}

	// Matek
	if(huart->Instance == UART5) {
		matekL431_calculate();
		HAL_UARTEx_ReceiveToIdle_IT(&huart5, uart5_matek_rx_buffer, MATEK_DATA_SIZE);
		is_matek_rx = true;
	}

	// Entes voltage rs485
	if(huart->Instance == USART6){
		entes_calculate_voltage();
		is_entes_voltage_rx = true;
	}

	// Entes current rs485
	if(huart->Instance == UART7){
		entes_calculate_current();
		is_entes_current_rx = true;
	}

	// RPM rs485
	if(huart->Instance == UART4){
		RPM_DecodeData();
		is_rpm_rx = true;
	}

}

// FDCAN1 Callback
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
  {

	  // Retreive Rx messages from RX FIFO0
	  if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
	  {
		  // Reception Error
		  Error_Handler();
	  }
	  else{

			led_counter2++;
			if(led_counter2 == 10){
				  BSP_LED_Toggle(LED_BLUE);
				led_counter2 = 0;
			}
		  rx_flag = true;
		  decode_canbus_data();
	  }

	  if (HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
	  {
		  // Notification Error
		  Error_Handler();
	  }

  }
}

/* USER CODE END 4 */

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

#ifdef  USE_FULL_ASSERT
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
