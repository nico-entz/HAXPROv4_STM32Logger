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
#include "fatfs.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
//#include <stdlib.h>  // für rand(), srand()
//#include <time.h>    // für time()
#include <stdio.h>
#include <string.h>
#include <stdarg.h> //for va_list var arg functions
#include "RTTY.h"
#include <stdint.h>
#include "bmp280.h"
#include "gps.h"
#include "sht3x.h"

#define NSS_LOW() HAL_GPIO_WritePin(NSS_GPIO_Port, NSS_Pin, GPIO_PIN_RESET)
#define NSS_HIGH() HAL_GPIO_WritePin(NSS_GPIO_Port, NSS_Pin, GPIO_PIN_SET)

#define RESET_LOW() HAL_GPIO_WritePin(RESET_GPIO_Port, RESET_Pin, GPIO_PIN_RESET)
#define RESET_HIGH() HAL_GPIO_WritePin(RESET_GPIO_Port, RESET_Pin, GPIO_PIN_SET)

#define RTTY_BAUD 50 // 50 Baud
#define RTTY_SHIFT 850 // Frequenzshift total (z. B. 850 Hz → ±425 Hz)

#define GPS_DEBUG	0
#define	GPS_USART	&huart2

#define MYOLO_USART &huart1;

extern SPI_HandleTypeDef hspi1;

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
I2C_HandleTypeDef hi2c2;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
//LoRa myLoRa;
extern USBD_HandleTypeDef hUsbDeviceFS;

// Create the handle for the sensor.
sht3x_handle_t handle = {
    .i2c_handle = &hi2c2,
    .device_address = SHT3X_I2C_DEVICE_ADDRESS_ADDR_PIN_LOW
};

BMP280_HandleTypedef bmp280;

float pressure, temperature, sht3x_temperature, humidity, ext_temperature;

uint16_t size;
uint8_t Data[256];

char datastring[46];

char c;
bool newData;
bool ir_act = true;
char messageType[6];
uint8_t data_number;
uint8_t data_offset;
char gpsTime[] = "000000";
char gpsLat[] = "0000000000";
char gpsHemLat = 'X';
char gpsLon[] = "00000000000";
char gpsHemLon = 'X';
char gpsAlt[] = "0000000";
char log_filename[32];
uint8_t line_counter = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SPI1_Init(void);
static void MX_SPI2_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
float read_temp_celsius();
FRESULT write_string_to_file(const char* filename, const char* str, bool append);
FRESULT create_incremented_logfile(char* out_filename, size_t maxlen);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint8_t rx_buff;
uint8_t rx_buff2;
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

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USB_DEVICE_Init();
  MX_USART2_UART_Init();
  MX_SPI1_Init();
  MX_FATFS_Init();
  MX_SPI2_Init();
  MX_I2C2_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_UART_Receive_IT(&huart2, &rx_buff, 1);
  HAL_UART_Receive_IT(&huart1, &rx_buff2, 1);
  HAL_TIM_Base_Start(&htim1);
  /*
  myLoRa = newLoRa();
  myLoRa.CS_port         = NSS_GPIO_Port;
  myLoRa.CS_pin          = NSS_Pin;
  myLoRa.reset_port      = RESET_GPIO_Port;
  myLoRa.reset_pin       = RESET_Pin;
  myLoRa.DIO0_port       = DIO0_GPIO_Port;
  myLoRa.DIO0_pin        = DIO0_Pin;
  myLoRa.hSPIx           = &hspi1;
  char   send_data[200];
  uint16_t LoRa_status = LoRa_init(&myLoRa);

  srand(4545454);

  for (int i = 0; i < sizeof(send_data); i++) {
      send_data[i] = (char)(rand() % 256);
  }*/

  //myprintf("\r\n~ SD card demo by kiwih ~\r\n\r\n");
  // wait 2 seconds for usb serial connection

  /*
  int count = 0;
  while ((hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) && (count < 2)) {
      HAL_Delay(1000);
      count++;
  }
  */

    HAL_Delay(1000); //a short delay is important to let the SD card settle

    //some variables for FatFs
    FATFS FatFs; 	//Fatfs handle
    FIL fil; 		//File handle
    FRESULT fres; //Result after operations

    //Open the file system
    fres = f_mount(&FatFs, "", 1); //1=mount now
    if (fres != FR_OK) {
    	serial_print("sd error!\n");
  	//myprintf("f_mount error (%i)\r\n", fres);
    } else {
    	serial_print("sd ok!\n");
    }

    //Let's get some statistics from the SD card
    DWORD free_clusters, free_sectors, total_sectors;

    FATFS* getFreeFs;
    char msg[64];
    fres = f_getfree("", &free_clusters, &getFreeFs);
    if (fres == FR_OK) {
        // Formel aus ChaN's Doku
        total_sectors = (getFreeFs->n_fatent - 2) * getFreeFs->csize;
        free_sectors = free_clusters * getFreeFs->csize;

        snprintf(msg, sizeof(msg), "Total Sectors: %lu\n", total_sectors);
        serial_print(msg);

        snprintf(msg, sizeof(msg), "Free Sectors : %lu\n", free_sectors);
        serial_print(msg);

        uint32_t free_mb = (uint32_t)((uint64_t)free_sectors * 512 / (1024 * 1024));
        snprintf(msg, sizeof(msg), "Free Space   : %lu MB\n", free_mb);
        serial_print(msg);
    } else {
        snprintf(msg, sizeof(msg), "f_getfree() failed: %d\n", fres);
        serial_print(msg);
    }

    //Formula comes from ChaN's documentation
    total_sectors = (getFreeFs->n_fatent - 2) * getFreeFs->csize;
    free_sectors = free_clusters * getFreeFs->csize;

    /*
    //Now let's try and write a file "write.txt"
    fres = f_open(&fil, "write.txt", FA_WRITE | FA_OPEN_ALWAYS | FA_CREATE_ALWAYS);
    if(fres == FR_OK) {
    	snprintf(msg, sizeof(msg), "file opened for writing!\n", fres);
    	serial_print(msg);
    } else {
    	snprintf(msg, sizeof(msg), "write open failed!\n", fres);
    	serial_print(msg);
    }
    */

    FRESULT res = create_incremented_logfile(log_filename, sizeof(log_filename));

    if (res == FR_OK) {
        write_string_to_file(log_filename, "PRE, TEMP1, HUM, TEMP2, EXTTEMP, TIME, LAT, HEMLAT, LON, HEMLON, ALT\n", false);
    } else {
        serial_print("Konnte Logdatei nicht erstellen!\n");
    }

    /*
    char writeBuf[64];
    //Copy in a string
    strncpy((char*)writeBuf, "a new file is made!", 19);
    UINT bytesWrote;
    fres = f_write(&fil, writeBuf, 19, &bytesWrote);
    if(fres == FR_OK) {
    	snprintf(msg, sizeof(msg), "write succeeded!\n", fres);
    	serial_print(msg);
    } else {
    	snprintf(msg, sizeof(msg), "write failed!\n", fres);
    	serial_print(msg);
  	//myprintf("f_write error (%i)\r\n");
    }*/

    //Be a tidy kiwi - don't forget to close your file!
    //f_close(&fil);

    //We're done, so de-mount the drive
    //f_mount(NULL, "", 0);

    bmp280_init_default_params(&bmp280.params);
    bmp280.addr = BMP280_I2C_ADDRESS_0;
    bmp280.i2c = &hi2c2;

    uint8_t bmp_init_counter = 0;
    while ((!bmp280_init(&bmp280, &bmp280.params)) && (bmp_init_counter < 5)) {
    	size = sprintf((char *)Data, "BMP280 init failed!\n");
    	serial_print(Data);
    	HAL_Delay(2000);
    	bmp_init_counter++;
    }
    if (bmp_init_counter < 5) {
        bool bme280p = bmp280.id == BME280_CHIP_ID;
        size = sprintf((char *)Data, "BMP280: found %s\n", bme280p ? "BME280" : "BMP280");
        serial_print(Data);
    }

    // Initialise sensor (tests connection by reading the status register).
    if (!(sht3x_init(&handle))) {
        serial_print("SHT3x access failed!\n\r");
    } else {
    	serial_print("SHT3x access ok!\n\r");
    }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* USER CODE BEGIN 3 */


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  //RTTY_Init();

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  //RTTY_Init();

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  //RTTY_Init();

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  RTTY_Init();

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  //RTTY_Init();

  //while (1)
  //{
	  //if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) {
	      //CDC_Transmit_FS((uint8_t*)"Hello from main!\n", 17);
	  //}
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  //RTTY_Init();

  while (1)
  {
	  //if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) {
	      //CDC_Transmit_FS((uint8_t*)"Hello from main!\n", 17);
	  //}
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	    if (bmp_init_counter < 5) {
		    bmp280_read_float(&bmp280, &temperature, &pressure, &humidity);
	    } else {
	    	temperature = 0;
	    	pressure = 0;
	    	humidity = 0;
	    }
	    sht3x_read_temperature_and_humidity(&handle, &sht3x_temperature, &humidity);

	    ext_temperature = 10;

	    pressure = pressure/100;

	    ir_act = false;
	    ext_temperature = read_temp_celsius();

	    size = sprintf((char *)Data,"%.2f,%.2f,%.2f,%.2f,%.2f,%s,%s,%c,%s,%c,%s\n", pressure, temperature, humidity, sht3x_temperature, ext_temperature, gpsTime, gpsLat, gpsHemLat, gpsLon, gpsHemLon, gpsAlt);
	    serial_print(Data);

	    // create a new log file every 100 lines
	    if (line_counter == 100) {
	    	line_counter = 0;
	    	FRESULT res = create_incremented_logfile(log_filename, sizeof(log_filename));
	    }
	    write_string_to_file(log_filename, Data, true);
	    line_counter++;

	    ir_act = true;
	    HAL_UART_Receive_IT(&huart2, &rx_buff, 1);
	    HAL_UART_Receive_IT(&huart1, &rx_buff2, 1);
	    HAL_Delay(1000);

		//if (newData) {
			//serial_print("GPS:");
			//serial_print(gpsTime);
			//serial_print(gpsLat);
			//serial_print(gpsHemLat);
			//serial_print(gpsLon);
			//serial_print(gpsHemLon);
			//serial_print(gpsAlt);
			//serial_print("\n");
		//}

	    ir_act = false;
	    RTTY_TXString(Data);
	    ir_act = true;
	    //HAL_UART_Receive_IT(&huart2, &rx_buff, 1);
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
  RCC_OscInitStruct.PLL.PLLM = 15;
  RCC_OscInitStruct.PLL.PLLN = 144;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 5;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_128;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 59;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_HalfDuplex_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(DS18B20_DATA_GPIO_Port, DS18B20_DATA_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(NSS_GPIO_Port, NSS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(RESET_GPIO_Port, RESET_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : DS18B20_DATA_Pin */
  GPIO_InitStruct.Pin = DS18B20_DATA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(DS18B20_DATA_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : NSS_Pin */
  GPIO_InitStruct.Pin = NSS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(NSS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : DIO0_Pin */
  GPIO_InitStruct.Pin = DIO0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(DIO0_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : RESET_Pin SD_CS_Pin */
  GPIO_InitStruct.Pin = RESET_Pin|SD_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
int __io_putchar(int ch) {
    ITM_SendChar(ch);
    return ch;
}

void serial_print(const char* str) {
    //if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) {
        CDC_Transmit_FS((uint8_t*)str, strlen(str));
    //}
}

void delay_us(uint16_t us)
{
	__HAL_TIM_SET_COUNTER(&htim1, 0);  // setzt CNT auf 0
	while (__HAL_TIM_GET_COUNTER(&htim1) < us);
}

int gpsstrcmp(const char *str1, const char *str2) {
  str1 += 2;
  while (*str1 && *str1 == *str2)
    ++str1, ++str2;
  return *str1;
}

bool gps_encode(char chr) {
  bool found_data = false;
  switch(chr) {
    case '$':
      data_number = 0;
      data_offset = 0;
      return false;
    case '\r':
      return false;
    case '\n':
      return false;
    case '*':
      if (!gpsstrcmp(messageType, "GGA")) {
        return true;
      } else {
        return false;
      }
    case ',':
      data_number++;
      data_offset = 0;
      return false;
  }

  if ((data_number == 0) && (data_offset < 5)) {
      messageType[data_offset] = chr;
      data_offset++;
  }

  if ((data_number == 1) && (data_offset < 6) && (!gpsstrcmp(messageType, "GGA"))) {
      gpsTime[data_offset] = chr;
      data_offset++;
  }

  if ((data_number == 2) && (data_offset < 10) && (!gpsstrcmp(messageType, "GGA"))) {
      gpsLat[data_offset] = chr;
      data_offset++;
  }

  if ((data_number == 3) && (data_offset < 1) && (!gpsstrcmp(messageType, "GGA"))) {
      gpsHemLat = chr;
      data_offset++;
  }

  if ((data_number == 4) && (data_offset < 11) && (!gpsstrcmp(messageType, "GGA"))) {
      gpsLon[data_offset] = chr;
      data_offset++;
  }

  if ((data_number == 5) && (data_offset < 1) && (!gpsstrcmp(messageType, "GGA"))) {
      gpsHemLon = chr;
      data_offset++;
  }

  if ((data_number == 9) && (data_offset < 7) && (!gpsstrcmp(messageType, "GGA"))) {
      gpsAlt[data_offset] = chr;
      data_offset++;
  }

  return found_data;
}

void set_data_pin(bool on)
{
	return HAL_GPIO_WritePin(DS18B20_DATA_GPIO_Port, DS18B20_DATA_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void toggle_data_pin()
{
	return HAL_GPIO_TogglePin(DS18B20_DATA_GPIO_Port, DS18B20_DATA_Pin);
}

GPIO_PinState read_data_pin()
{
	return HAL_GPIO_ReadPin(DS18B20_DATA_GPIO_Port, DS18B20_DATA_Pin);
}

void set_pin_output()
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	GPIO_InitStruct.Pin = DS18B20_DATA_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Speed = GPIO_SPEED_HIGH;
	return HAL_GPIO_Init(DS18B20_DATA_GPIO_Port, &GPIO_InitStruct);
}

void set_pin_input()
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	GPIO_InitStruct.Pin = DS18B20_DATA_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Speed = GPIO_SPEED_HIGH;
	GPIO_InitStruct.Pull = GPIO_PULLUP;
	return HAL_GPIO_Init(DS18B20_DATA_GPIO_Port, &GPIO_InitStruct);
}

void start_sensor()
{
	set_pin_output();
	set_data_pin(false);

	delay_us(480);
	set_pin_input();
	delay_us(80);
	read_data_pin();
	delay_us(400);
}

void writeData(uint8_t data)
{
	set_pin_output();

	for (uint8_t i = 0; i < 8; i++)
	{

		if (data & (1 << i))
		{
			set_pin_output();
			set_data_pin(false);
			delay_us(1);

			set_pin_input();
			delay_us(60);
			continue;
		}

		set_pin_output();
		set_data_pin(false);
		delay_us(60);

		set_pin_input();
	}
}

uint8_t read_data()
{
	uint8_t value = 0;
	set_pin_input();

	for (uint8_t i = 0; i < 8; i++)
	{
		set_pin_output();

		set_data_pin(false);
		delay_us(2);
		set_pin_input();

		if (read_data_pin())
		{
			value |= 1 << i;
		}

		delay_us(60);
	}
	return value;
}

float read_temp_celsius()
{
	start_sensor();
	HAL_Delay(1);
	writeData(0xCC);
	writeData(0x44);
	HAL_Delay(800);
	start_sensor();
	writeData(0xCC);
	writeData(0xBE);

	uint8_t temp1 = read_data();
	uint8_t temp2 = read_data();

	uint16_t temp_com = (temp2 << 8) | temp1;

	return (float)(temp_com / 16.0);
}

#include "ff.h"
#include <string.h>
#include <stdio.h>
#include <stdbool.h>

// Serielle Debugausgabe
extern void serial_print(const char* msg);

FRESULT create_incremented_logfile(char* out_filename, size_t maxlen) {
       char filename[32];
       FIL fil;
       FRESULT fres;

       for (int i = 0; i < 1000; i++) {  // Sicherheit: max. 1000 Dateien
           snprintf(filename, sizeof(filename), "log%d.txt", i);
           FILINFO fno;
           fres = f_stat(filename, &fno);  // Prüfen ob Datei existiert

           if (fres == FR_NO_FILE) {
               // Datei existiert noch nicht → Erstellen
               fres = f_open(&fil, filename, FA_WRITE | FA_CREATE_NEW);
               if (fres == FR_OK) {
                   f_close(&fil);

                   // Name zurückgeben
                   strncpy(out_filename, filename, maxlen);
                   out_filename[maxlen - 1] = '\0';  // Nullterminierung
                   char msg[64];
                   snprintf(msg, sizeof(msg), "Neue Logdatei: %s\n", filename);
                   serial_print(msg);
                   return FR_OK;
               } else {
                   // Fehler beim Öffnen (z. B. kein Platz)
                   serial_print("Fehler beim Erstellen der Logdatei\n");
                   return fres;
               }
           } else if (fres != FR_OK) {
               // f_stat hat aus anderem Grund versagt
               serial_print("f_stat() Fehler beim Suchen nach freier Datei\n");
               return fres;
           }
           // sonst: Datei existiert → nächste Zahl probieren
       }

       serial_print("Kein freier Dateiname gefunden\n");
       return FR_INT_ERR;  // oder eigener Fehlercode
   }

FRESULT write_string_to_file(const char* filename, const char* str, bool append) {
    FIL fil;
    FRESULT fres;
    char msg[128];

    // Modus setzen
    BYTE mode = FA_WRITE;
    if (append) {
        mode |= FA_OPEN_ALWAYS;
    } else {
        mode |= FA_CREATE_ALWAYS;
    }

    // Datei öffnen
    fres = f_open(&fil, filename, mode);
    snprintf(msg, sizeof(msg), "f_open(\"%s\", mode=0x%02X): %d\n", filename, mode, fres);
    serial_print(msg);

    if (fres != FR_OK) return fres;

    // Wenn Append, an das Ende springen
    if (append) {
        fres = f_lseek(&fil, f_size(&fil));
        snprintf(msg, sizeof(msg), "f_lseek to end: %d\n", fres);
        serial_print(msg);

        if (fres != FR_OK) {
            f_close(&fil);
            return fres;
        }
    }

    // Schreiben
    UINT bytesWrote = 0;
    size_t len = strlen(str);
    fres = f_write(&fil, str, len, &bytesWrote);

    snprintf(msg, sizeof(msg), "f_write: %d, wrote %u of %u bytes\n", fres, bytesWrote, (unsigned int)len);
    serial_print(msg);

    // Datei schließen
    FRESULT closeRes = f_close(&fil);
    snprintf(msg, sizeof(msg), "f_close: %d\n", closeRes);
    serial_print(msg);

    // Wenn f_write erfolgreich war, Rückgabe von f_close zurückgeben (zur Sicherheit)
    return (fres == FR_OK) ? closeRes : fres;
}



void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	// GPS DATA
    if (huart->Instance == USART2) {
    	serial_print("GPS\n");
		if (gps_encode(rx_buff)) {
			newData = true;
		}

		if (ir_act) {
			HAL_UART_Receive_IT(&huart2, &rx_buff, 1);  // Empfang neu starten
			HAL_UART_Receive_IT(&huart1, &rx_buff2, 1);  // Empfang neu starten
		}
	// MYOLO DATA
    } else if (huart->Instance == USART1) {
    	serial_print("MYOLO\n");
    	if (ir_act) {
			HAL_UART_Receive_IT(&huart2, &rx_buff, 1);  // Empfang neu starten
    		HAL_UART_Receive_IT(&huart1, &rx_buff2, 1);  // Empfang neu starten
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
